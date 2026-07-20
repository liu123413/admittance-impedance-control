#!/usr/bin/env python3
"""
main.py — Pure Impedance Control (DM4310 over SocketCAN, 500 Hz)

Sends MIT frames with Kp=0, Kd=0, t_ff=τ_cmd so the motor driver's
internal PD loop is bypassed — torque is fully determined by the host-side
impedance model defined in ``impedance_control.py``.

Usage:
    sudo python main.py --slave 5
"""

from __future__ import annotations

import argparse
import signal
import sys
import time
from dataclasses import dataclass

try:
    import can
except ImportError:
    sys.exit("python-can is required.\n  pip install python-can")

from impedance_control import ImpedanceController, ImpedanceParams


# ═══════════════════════════════════════════════════════════════════════════
#  DM4310 MIT Protocol — Float ⇄ Uint Mapping
# ═══════════════════════════════════════════════════════════════════════════

# Motor register limits (DM4310 hardware spec)
P_MIN, P_MAX   = -12.5,  12.5   # [rad]        16-bit
V_MIN, V_MAX   = -30.0,  30.0   # [rad/s]      12-bit
KP_MIN, KP_MAX =   0.0, 500.0   # [N·m/rad]    12-bit
KD_MIN, KD_MAX =   0.0,   5.0   # [N·m·s/rad]  12-bit
T_MIN, T_MAX   = -10.0,  10.0   # [N·m]        12-bit

MIT_ENABLE  = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC])
MIT_DISABLE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD])


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    """Map float in [x_min, x_max] to uint in [0, 2^bits-1]."""
    span = x_max - x_min
    val = (max(min(x, x_max), x_min) - x_min) * ((1 << bits) - 1) / span
    return int(val)


def uint_to_float(x_int: int, x_min: float, x_max: float, bits: int) -> float:
    """Inverse of float_to_uint."""
    span = x_max - x_min
    return x_int * span / ((1 << bits) - 1) + x_min


def pack_mit_command(pos: float, vel: float,
                     kp: float, kd: float, tff: float) -> bytearray:
    """Pack 5 floats into an 8-byte MIT-mode CAN command frame.

    TX bit layout (64 bits):
        Byte 0     pos[15:8]
        Byte 1     pos[7:0]
        Byte 2     vel[11:4]
        Byte 3     vel[3:0]  | kp[11:8]
        Byte 4     kp[7:0]
        Byte 5     kd[11:4]
        Byte 6     kd[3:0]   | tor[11:8]
        Byte 7     tor[7:0]

    For pure impedance (torque) mode: pos=0, vel=0, kp=0, kd=0, tff=τ_cmd.
    """
    p_u  = float_to_uint(pos, P_MIN, P_MAX, 16)
    v_u  = float_to_uint(vel, V_MIN, V_MAX, 12)
    kp_u = float_to_uint(kp,  KP_MIN, KP_MAX, 12)
    kd_u = float_to_uint(kd,  KD_MIN, KD_MAX, 12)
    t_u  = float_to_uint(tff, T_MIN, T_MAX, 12)

    data = bytearray(8)
    data[0] = (p_u >> 8) & 0xFF
    data[1] = p_u & 0xFF
    data[2] = (v_u >> 4) & 0xFF
    data[3] = ((v_u & 0x0F) << 4) | ((kp_u >> 8) & 0x0F)
    data[4] = kp_u & 0xFF
    data[5] = (kd_u >> 4) & 0xFF
    data[6] = ((kd_u & 0x0F) << 4) | ((t_u >> 8) & 0x0F)
    data[7] = t_u & 0xFF
    return data


def unpack_mit_response(data: bytes) -> tuple[float, float, float] | None:
    """Decode an 8-byte MIT-mode motor response frame.

    RX bit layout (Damytech Standard):
        Byte 0     slave_id (low 4 bits)
        Byte 1-2   position   (16 bit, P_MIN ~ P_MAX)
        Byte 3-4   velocity   (12 bit, V_MIN ~ V_MAX, split across bytes)
        Byte 4-5   torque     (12 bit, T_MIN ~ T_MAX, split across bytes)
    """
    if len(data) < 6:
        return None

    p_u = (data[1] << 8) | data[2]
    v_u = (data[3] << 4) | ((data[4] >> 4) & 0x0F)
    t_u = ((data[4] & 0x0F) << 8) | data[5]

    return (
        uint_to_float(p_u, P_MIN, P_MAX, 16),
        uint_to_float(v_u, V_MIN, V_MAX, 12),
        uint_to_float(t_u, T_MIN, T_MAX, 12),
    )


# ═══════════════════════════════════════════════════════════════════════════
#  CAN Driver & DM Motor (SocketCAN)
# ═══════════════════════════════════════════════════════════════════════════

@dataclass
class MotorState:
    position: float = 0.0
    velocity: float = 0.0
    torque:   float = 0.0
    valid:    bool  = False


class CANDriver:
    """Thin wrapper around python-can SocketCAN bus."""

    def __init__(self) -> None:
        self._bus: can.Bus | None = None

    def initialize(self, iface: str) -> bool:
        try:
            self._bus = can.Bus(channel=iface, interface='socketcan')
        except Exception as e:
            print(f"[CAN] Failed to open {iface}: {e}")
            return False
        print(f"[CAN] Opened {iface}")
        return True

    def open(self) -> bool:
        return self._bus is not None

    def close(self) -> None:
        if self._bus is not None:
            self._bus.shutdown()
            self._bus = None
        print("[CAN] Closed")

    def send(self, arb_id: int, data: bytes) -> bool:
        if self._bus is None:
            return False
        try:
            msg = can.Message(arbitration_id=arb_id, data=data,
                              is_extended_id=False)
            self._bus.send(msg)
            return True
        except Exception:
            return False

    def recv(self, timeout: float = 0.001) -> can.Message | None:
        if self._bus is None:
            return None
        try:
            return self._bus.recv(timeout=timeout)
        except Exception:
            return None


class DMMotor:
    """DM4310 motor driver over SocketCAN.

    TX ID = master_id (motor listens here).
    RX ID = slave_id  (motor talks here, decoded from data[0]).
    """

    def __init__(self, can: CANDriver, slave_id: int = 1) -> None:
        self._can = can
        self._slave = slave_id
        self._master = slave_id

    def enable(self) -> bool:
        return self._can.send(self._master, MIT_ENABLE)

    def disable(self) -> bool:
        return self._can.send(self._master, MIT_DISABLE)

    def read_state(self, state: MotorState) -> bool:
        """Drain ALL queued CAN frames, keep only the latest matching our slave ID."""
        updated = False
        while True:
            msg = self._can.recv(timeout=0.0)
            if msg is None:
                break
            if len(msg.data) >= 6 and (msg.data[0] & 0x0F) == self._slave:
                decoded = unpack_mit_response(msg.data)
                if decoded is not None:
                    state.position = decoded[0]
                    state.velocity = decoded[1]
                    state.torque   = decoded[2]
                    state.valid    = True
                    updated = True
        return updated

    def send_torque_command(self, tau: float) -> bool:
        """Send a pure torque MIT frame: pos=0, vel=0, kp=0, kd=0, t_ff=τ."""
        data = pack_mit_command(0.0, 0.0, 0.0, 0.0, tau)
        return self._can.send(self._master, bytes(data))

    def send_damping_command(self) -> bool:
        """Send a zero-torque frame with Kd for warmup (safe idle mode)."""
        data = pack_mit_command(0.0, 0.0, 0.0, 1.0, 0.0)
        return self._can.send(self._master, bytes(data))


# ═══════════════════════════════════════════════════════════════════════════
#  High-Precision 500 Hz Scheduler
# ═══════════════════════════════════════════════════════════════════════════

class PreciseLoop:
    """Busy-wait timer achieving ~500 Hz with perf_counter."""

    def __init__(self, freq: float = 500.0) -> None:
        self._period: float = 1.0 / freq

    def run(self, callback, stop_flag) -> None:
        next_wake = time.perf_counter()
        while not stop_flag():
            callback()
            next_wake += self._period
            now = time.perf_counter()
            sleep_for = next_wake - now - 0.0003
            if sleep_for > 0:
                time.sleep(sleep_for)
            while time.perf_counter() < next_wake:
                pass


# ═══════════════════════════════════════════════════════════════════════════
#  Main
# ═══════════════════════════════════════════════════════════════════════════

def main() -> None:
    ap = argparse.ArgumentParser(
        description="DM4310 Pure Impedance Control (Torque Mode)")
    ap.add_argument("--iface", default="can0", help="SocketCAN interface")
    ap.add_argument("--slave", type=int, default=1, help="Motor slave ID")
    args_p = ap.parse_args()

    # ── 1. Controller parameters ─────────────────────────────────────
    params = ImpedanceParams()
    params.k_imp      = 2.0     # [N·m/rad]    虚拟刚度 — 越大越硬
    params.b_imp      = 0.15    # [N·m·s/rad]  虚拟阻尼 — 越大越粘
    params.max_torque = 3.0     # [N·m]         安全力矩限幅

    imp = ImpedanceController(params)

    FREQ = 500.0
    DT   = 1.0 / FREQ

    # ── 2. Hardware ──────────────────────────────────────────────────
    can_drv = CANDriver()
    motor   = DMMotor(can_drv, slave_id=args_p.slave)

    if not can_drv.initialize(args_p.iface) or not can_drv.open():
        print("[FATAL] CAN interface not available.\n"
              "  Run: sudo ip link set up can0 type can bitrate 1000000")
        return

    # ── 3. Enable & Warmup ───────────────────────────────────────────
    motor.enable()
    time.sleep(0.05)

    # Send damping-only frames during warmup (kp=0, kd=1 prevents motor
    # from going limp before we start the control loop)
    motor.send_damping_command()
    time.sleep(0.05)

    st = MotorState()
    wu = 0
    while wu < 1000:
        if motor.read_state(st):
            break
        motor.send_damping_command()
        time.sleep(0.002)
        wu += 1

    if wu >= 1000:
        print("[FATAL] No motor feedback after 2s. "
              "Check power (24V) and CAN wiring.")
        motor.disable()
        can_drv.close()
        return

    print(f"[IMP] Motor online: θ={st.position:.3f} rad, "
          f"θ̇={st.velocity:.3f} rad/s, τ={st.torque:.3f} N·m")

    # ── 4. Smooth trajectory (ramp from current → target) ────────────
    start_pos  = st.position
    final_pos  = 2.0                     # [rad] target position
    ramp_cyc   = int(2.0 * FREQ)         # 2-second ramp
    ramp_progress: float = 0.0

    print(f"[IMP] Pure Impedance Control @ {int(FREQ)} Hz")
    print(f"[IMP] K_imp={params.k_imp:.2f} N·m/rad  "
          f"B_imp={params.b_imp:.3f} N·m·s/rad  "
          f"MaxTorque={params.max_torque:.1f} N·m")
    print(f"[IMP] Mode: TORQUE (kp=0, kd=0, t_ff=τ_cmd)")
    print(f"[IMP] Ramp: {start_pos:.3f} → {final_pos:.3f} rad "
          f"over {ramp_cyc/FREQ:.1f} s\n")

    # ── 5. Loop state ────────────────────────────────────────────────
    cyc: int = 0
    target_pos: float = start_pos

    MAX_ALLOWABLE_ERR = 0.3  # [rad] 允许的最大位置滞后误差（撞墙时自适应暂停）

    shutdown = False

    def on_signal(signum, frame):
        nonlocal shutdown
        shutdown = True
        print("\n[IMP] Shutdown (Ctrl+C). Disabling motor ...")

    signal.signal(signal.SIGINT,  on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    # ── 6. 500 Hz callback ───────────────────────────────────────────
    def loop_callback() -> None:
        nonlocal cyc, ramp_progress, target_pos

        # --- Read motor state ---
        motor.read_state(st)

        # --- Ramp target position (adaptive: pauses when hitting obstacle) ---
        pos_err = abs(target_pos - st.position)
        s = 1.0 - max(0.0, min(1.0, pos_err / MAX_ALLOWABLE_ERR))

        if ramp_progress < float(ramp_cyc):
            ramp_progress += s
            if ramp_progress > float(ramp_cyc):
                ramp_progress = float(ramp_cyc)
        t_ramp = ramp_progress / float(ramp_cyc)
        target_pos = start_pos + (final_pos - start_pos) * t_ramp

        # --- Pure impedance: compute torque from error ---
        tau_cmd = imp.update(st.position, st.velocity, target_pos, 0.0)

        # --- Send pure torque command (kp=0, kd=0) ---
        motor.send_torque_command(tau_cmd)

        # --- 1-second log ---
        if cyc % int(FREQ) == 0:
            pos_err = target_pos - st.position
            print(f"[IMP] t={cyc/FREQ:.0f}s"
                  f" | θ={st.position:.3f} rad"
                  f" | θ̇={st.velocity:.3f} rad/s"
                  f" | target={target_pos:.3f}"
                  f" | err={pos_err:.3f}"
                  f" | τ_cmd={tau_cmd:.3f} N·m"
                  f" | τ_fb={st.torque:.3f} N·m")

        cyc += 1

    # ── 7. Run ───────────────────────────────────────────────────────
    loop = PreciseLoop(FREQ)
    loop.run(loop_callback, lambda: shutdown)

    # ── 8. Cleanup ───────────────────────────────────────────────────
    motor.disable()
    can_drv.close()
    print(f"[IMP] Done.  {cyc} cycles.")


if __name__ == "__main__":
    main()

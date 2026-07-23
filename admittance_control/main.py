#!/usr/bin/env python3
"""
main.py — Admittance Control (Real Hardware, 500 Hz)

Target: DM4310 motor over SocketCAN (can0).

Physical behaviour with inertia J_imp:
  - Push the motor: it accelerates smoothly (not just spring-back).
  - Release: it glides on virtual ice, then the spring gently pulls it home.
  - Feels like pushing a weighted sled on low-friction surface.

Dependencies:
    pip install python-can

Usage:
    sudo python main.py
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import time
from dataclasses import dataclass

try:
    import can
except ImportError:
    sys.exit("python-can is required.\n  pip install python-can")

from admittance_control import AdmittanceController, AdmittanceParams


# ═══════════════════════════════════════════════════════════════════════
#  DM4310 MIT Protocol — Float <-> Uint Mapping
# ═══════════════════════════════════════════════════════════════════════

P_MIN, P_MAX   = -12.5, 12.5      # [rad]       16-bit
V_MIN, V_MAX   = -30.0, 30.0      # [rad/s]     12-bit
KP_MIN, KP_MAX =   0.0, 500.0     # [N.m/rad]   12-bit
KD_MIN, KD_MAX =   0.0, 5.0       # [N.m.s/rad] 12-bit
T_MIN, T_MAX   = -10.0, 10.0      # [N.m]       12-bit

MIT_ENABLE  = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC])
MIT_DISABLE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD])


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    """Map float in [x_min, x_max] to uint in [0, 2^bits-1].

    All float math done first, int cast at the very end for max precision.
    """
    span = x_max - x_min
    val = (max(min(x, x_max), x_min) - x_min) * ((1 << bits) - 1) / span
    return int(val)


def uint_to_float(x_int: int, x_min: float, x_max: float, bits: int) -> float:
    span = x_max - x_min
    return x_int * span / ((1 << bits) - 1) + x_min


def pack_mit_command(pos: float, vel: float,
                     kp: float, kd: float, tff: float) -> bytearray:
    """Pack 5 floats into an 8-byte MIT-mode CAN command frame.

    TX bit layout:
        Byte 0     pos[15:8]
        Byte 1     pos[7:0]
        Byte 2     vel[11:4]
        Byte 3     vel[3:0]  | kp[11:8]
        Byte 4     kp[7:0]
        Byte 5     kd[11:4]
        Byte 6     kd[3:0]   | tor[11:8]
        Byte 7     tor[7:0]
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
    """
    Decode an 8-byte MIT-mode motor response frame.

    RX bit layout (Damytech Standard):
        Byte 0     master_id (MST_ID, default 0 or 0x10+slave_id)
        Byte 1     ID | ERR << 4  (low 4 bits is motor slave_id)
        Byte 2-3   position   (16 bit)
        Byte 4-5   velocity   (12 bit)
        Byte 5-6   torque     (12 bit)
    """
    if len(data) < 6:  # 力控解析需要至少 7 个字节
        return None

    # 还原回标准位置：数据从 data[1] 开始截取
    p_u = (data[1] << 8) | data[2]
    v_u = (data[3] << 4) | ((data[4] >> 4) & 0x0F)
    t_u = ((data[4] & 0x0F) << 8) | data[5]

    return (
        uint_to_float(p_u, P_MIN, P_MAX, 16),
        uint_to_float(v_u, V_MIN, V_MAX, 12),
        uint_to_float(t_u, T_MIN, T_MAX, 12),
    )


# ═══════════════════════════════════════════════════════════════════════
#  Real Hardware Layer — SocketCAN via python-can
# ═══════════════════════════════════════════════════════════════════════

@dataclass
class MotorState:
    position:    float = 0.0
    velocity:    float = 0.0
    torque:      float = 0.0
    temperature: float = 0.0
    valid:       bool  = False


class CANDriver:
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
    """DM4310 motor driver over SocketCAN."""

    def __init__(self, can: CANDriver, slave_id: int = 1,
                 master_id: int | None = None) -> None:
        self._can = can
        self._slave = slave_id
        self._master = master_id if master_id is not None else slave_id
        self._pos: float = 0.0

    def enable(self) -> bool:
        return self._can.send(self._master, MIT_ENABLE)

    def disable(self) -> bool:
        return self._can.send(self._master, MIT_DISABLE)

    def read_state(self, state: MotorState) -> bool:
        """Drain ALL queued CAN frames non-blockingly, keep only the LATEST.

        D[1] is ID | ERR << 4, so we extract the low 4 bits (D[1] & 0x0F)
        to match our motor slave ID.
        """
        updated = False
        while True:
            msg = self._can.recv(timeout=0.0)  # 严格非阻塞读取
            if msg is None:
                break

            # 恢复长度 6 校验，并将判断位从 msg.data[1] 改回 msg.data[0]
            if len(msg.data) >= 6 and (msg.data[0] & 0x0F) == self._slave:
                decoded = unpack_mit_response(msg.data)
                if decoded is not None:
                    state.position = decoded[0]
                    state.velocity = decoded[1]
                    state.torque   = decoded[2]
                    state.valid    = True
                    self._pos = state.position
                    updated = True
        return updated

    def send_mit_command(self, pos: float, vel: float,
                         kp: float, kd: float, tff: float) -> bool:
        data = pack_mit_command(pos, vel, kp, kd, tff)
        return self._can.send(self._master, bytes(data))

    @property
    def last_position(self) -> float:
        return self._pos


# ═══════════════════════════════════════════════════════════════════════
#  High-Precision 500 Hz Scheduler
# ═══════════════════════════════════════════════════════════════════════

class PreciseLoop:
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


# ═══════════════════════════════════════════════════════════════════════
#  Main
# ═══════════════════════════════════════════════════════════════════════

def main() -> None:
    ap = argparse.ArgumentParser(
        description="DM4310 Second-Order Admittance Control (Real HW)")
    ap.add_argument("--iface", default="can0", help="SocketCAN interface")
    ap.add_argument("--slave", type=int, default=1, help="Motor slave ID")
    args_p = ap.parse_args()

    # -- 1. Tuned parameters (second-order) --------------------------
    p = AdmittanceParams()
    p.theta_target = 2.0
    p.kp_fixed     = 24.0     # stiffer inner loop for inertial tracking
    p.kd_fixed     = 0.3
    #刚度k_imp(决定软硬);阻尼b_imp(决定粘滞);惯量j_imp(决定滑行距离)
    #可以滑行比较远的参数⬇
    # p.k_imp        = 0.20      # virtual spring
    # p.b_imp        = 0.20     # virtual damper — dissipates glide energy
    # p.j_imp        = 0.14     # virtual inertia — the "weight" feel 
    # 松手之后回来的比较慢的参数⬇(比较好的参数)
    # p.k_imp        = 0.15      # virtual spring
    # p.b_imp        = 0.2     # virtual damper — dissipates glide energy
    # p.j_imp        = 0.02    # virtual inertia — the "weight" feel 
    #和位置型阻抗控制效果差不多的参数⬇
    # p.k_imp        = 6.0      # virtual spring
    # p.b_imp        = 1.8     # virtual damper — dissipates glide energy
    # p.j_imp        = 0.01     # virtual inertia — the "weight" feel 
    # 很硬同时可以稍微滑行一点的参数⬇  
    # p.k_imp        = 3.5      # virtual spring
    # p.b_imp        = 0.72     # virtual damper — dissipates glide energy
    # p.j_imp        = 0.32     # virtual inertia — the "weight" feel
    # 打造“中庸均衡、质感滑行”的二阶中间值参数⬇ （但是松手后会在目标位置附近左右晃几下，想让他不晃增大b_imp）
    # p.k_imp        = 1.2      # virtual spring
    # p.b_imp        = 0.16     # virtual damper — dissipates glide energy
    # p.j_imp        = 0.45     # virtual inertia — the "weight" feel
    # 第一组测试参数较软的情况（称）
    # p.k_imp        = 0.2   # virtual spring
    # p.b_imp        = 0.15     # virtual damper — dissipates glide energy
    # p.j_imp        = 0.05     # virtual inertia — the "weight" feel 
    p.k_imp        = 1.25   # virtual spring
    p.b_imp        = 0.3    # virtual damper — dissipates glide energy
    p.j_imp        = 0.05    # virtual inertia — the "weight" feel
    p.max_delta    = 2.0

    adm = AdmittanceController(p)
    adm.set_bypass(False)

    FREQ = 500.0
    DT   = 1.0 / FREQ

    # -- 2. Hardware -------------------------------------------------
    can   = CANDriver()
    motor = DMMotor(can, slave_id=args_p.slave)

    if not can.initialize(args_p.iface) or not can.open():
        print("[FATAL] CAN not available.")
        return

    motor.enable()
    time.sleep(0.05)
    # DM4310 needs MIT command frames to start sending feedback.
    motor.send_mit_command(0.0, 0.0, 0.0, 1.0, 0.0)
    time.sleep(0.05)

    st = MotorState()
    wu = 0
    while wu < 1000:
        motor.read_state(st)           # non-blocking drain
        if st.valid:                   # got at least one frame
            break
        motor.send_mit_command(0.0, 0.0, 0.0, 1.0, 0.0)  # keep motor alive
        time.sleep(0.002)
        wu += 1

    if wu >= 1000:
        print("[FATAL] No motor feedback. Check power (24V) and CAN wiring.")
        motor.disable()
        can.close()
        return

    print(f"[ADM2] Motor online: pos={st.position:.3f} rad, "
          f"tau={st.torque:.3f} N.m")

    adm.set_target(st.position)

    start_pos = st.position
    final_pos = 2.0
    ramp_cyc  = int(2.0 * FREQ)

    print(f"[ADM2] Second-Order Admittance @ {int(FREQ)}Hz")
    print(f"[ADM2] Inner: kp={p.kp_fixed} kd={p.kd_fixed}")
    print(f"[ADM2] Outer: J_imp={p.j_imp} B_imp={p.b_imp} "
          f"K_imp={p.k_imp} MaxDelta={p.max_delta}")
    print(f"[ADM2] Formula: J*delta_ddot + B*delta_dot + K*delta = tau\n")

    # -- 3. Loop state ------------------------------------------------
    cyc: int = 0
    ramp_progress: float = 0.0
    KD_LIMIT:    float = 0.5
    TORQUE_DZ:   float = 0.11

    shutdown = False

    def on_signal(signum, frame):
        nonlocal shutdown
        shutdown = True
        print("\n[ADM2] Shutdown (Ctrl+C). Disabling motor ...")

    signal.signal(signal.SIGINT,  on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    # -- 4. 500 Hz callback -------------------------------------------
    def loop_callback() -> None:
        nonlocal cyc, ramp_progress

        motor.read_state(st)

        # --- torque deadzone ---
        tau_f = st.torque
        if abs(tau_f) < TORQUE_DZ:
            tau_f = 0.0
        else:
            tau_f = tau_f - math.copysign(TORQUE_DZ, tau_f)

        # --- adaptive trajectory scaling ---
        s = 1.0 - max(0.0, min(1.0, abs(adm.delta_theta) / KD_LIMIT))

        if ramp_progress < float(ramp_cyc):
            ramp_progress += s
            if ramp_progress > float(ramp_cyc):
                ramp_progress = float(ramp_cyc)

        t_ramp = ramp_progress / float(ramp_cyc)
        adm.set_target(start_pos + (final_pos - start_pos) * t_ramp)

        # --- second-order admittance ---
        pos_cmd = adm.update(tau_f, DT)

        # --- MIT send ---
        motor.send_mit_command(pos_cmd, 0.0, adm.kp_fixed, adm.kd_fixed, 0.0)

        # --- 1-second log ---
        if cyc % int(FREQ) == 0:
            print(f"[ADM2] t={cyc/FREQ:.0f}s"
                  f" | s={s:.2f}"
                  f" | θ={st.position:.3f} rad"
                  f" | τ={st.torque:.3f} N.m"
                  f" | pos_cmd={pos_cmd:.3f}"
                  f" | δθ={adm.delta_theta:.3f}"
                  f" | δθ̇={adm.d_theta:.3f}"
                  f" | target={adm.target:.3f}")

        cyc += 1

    # -- 5. Run -------------------------------------------------------
    loop = PreciseLoop(FREQ)
    loop.run(loop_callback, lambda: shutdown)

    # -- 6. Cleanup ---------------------------------------------------
    motor.disable()
    can.close()
    print(f"[ADM2] Done.  {cyc} cycles.")


if __name__ == "__main__":
    main()

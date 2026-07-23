#!/usr/bin/env python3
"""
force_pi_controller.py — 传感器力闭环 PI 控制器 + DM4310 硬件层

双模块合一：
  1. 力闭环 PI 控制器（无传感器力估计 + PI + 限幅 + 限位）
  2. DM4310 MIT 协议 + SocketCAN 驱动 + 高精度定时器

无外部文件依赖，可直接被 main 脚本 import。
"""

from __future__ import annotations
from dataclasses import dataclass
import time

try:
    import can
except ImportError:
    pass  # 允许纯算法导入时不装 can


# ═══════════════════════════════════════════════════════════════════════════
#  1. DM4310 MIT Protocol — Float ⇄ Uint
# ═══════════════════════════════════════════════════════════════════════════

P_MIN, P_MAX   = -12.5,  12.5   # [rad]        16-bit
V_MIN, V_MAX   = -30.0,  30.0   # [rad/s]      12-bit
KP_MIN, KP_MAX =   0.0, 500.0   # [N·m/rad]    12-bit
KD_MIN, KD_MAX =   0.0,   5.0   # [N·m·s/rad]  12-bit
T_MIN, T_MAX   = -10.0,  10.0   # [N·m]        12-bit

MIT_ENABLE  = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC])
MIT_DISABLE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD])


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    span = x_max - x_min
    val = (max(min(x, x_max), x_min) - x_min) * ((1 << bits) - 1) / span
    return int(val)


def uint_to_float(x_int: int, x_min: float, x_max: float, bits: int) -> float:
    span = x_max - x_min
    return x_int * span / ((1 << bits) - 1) + x_min


def pack_mit_command(pos: float, vel: float,
                     kp: float, kd: float, tff: float) -> bytearray:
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
    if len(data) < 6:
        return None
    p_u = (data[1] << 8) | data[2]
    v_u = (data[3] << 4) | ((data[4] >> 4) & 0x0F)
    t_u = ((data[4] & 0x0F) << 8) | data[5]
    return (uint_to_float(p_u, P_MIN, P_MAX, 16),
            uint_to_float(v_u, V_MIN, V_MAX, 12),
            uint_to_float(t_u, T_MIN, T_MAX, 12))


# ═══════════════════════════════════════════════════════════════════════════
#  2. CAN Driver & DM Motor
# ═══════════════════════════════════════════════════════════════════════════

@dataclass
class MotorState:
    position: float = 0.0
    velocity: float = 0.0
    torque:   float = 0.0
    valid:    bool  = False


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
    def __init__(self, can_drv: CANDriver, slave_id: int = 1) -> None:
        self._can = can_drv
        self._slave = slave_id
        self._master = slave_id

    def enable(self) -> bool:
        return self._can.send(self._master, MIT_ENABLE)

    def disable(self) -> bool:
        return self._can.send(self._master, MIT_DISABLE)

    def read_state(self, state: MotorState) -> bool:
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

    def send_mit_command(self, pos: float, vel: float,
                         kp: float, kd: float, tff: float) -> bool:
        data = pack_mit_command(pos, vel, kp, kd, tff)
        return self._can.send(self._master, bytes(data))


# ═══════════════════════════════════════════════════════════════════════════
#  3. High-Precision 500 Hz Scheduler
# ═══════════════════════════════════════════════════════════════════════════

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


# ═══════════════════════════════════════════════════════════════════════════
#  4. Force PI Controller (Pure Algorithm)
# ═══════════════════════════════════════════════════════════════════════════

@dataclass
class ForcePIParams:
    """力闭环 PI 控制器参数。"""

    f_target:        float = 2.0     # [N·m] 目标抓握力矩
    kp_force:        float = 5.0     # [rad/s / (N·m)] 比例增益
    ki_force:        float = 50.0    # [rad/s / (N·m·s)] 积分增益
    v_max:           float = 15.0    # [rad/s] 最大合拢速度
    pos_close_limit: float = -3.0    # [rad]  闭合极限
    pos_open_limit:  float =  3.0    # [rad]  张开极限
    close_direction: int   =  1      # 1 或 -1：合拢的方向
    kp_fixed:        float = 15.0    # [N·m/rad]    MIT 内层 Kp
    kd_fixed:        float = 0.3     # [N·m·s/rad]  MIT 内层 Kd
    torque_deadzone: float = 0.05    # [N·m] 空载摩擦死区


class SensorlessForcePIController:
    """无传感器力闭环 PI 控制器。

    Usage::

        params = ForcePIParams()
        ctrl = SensorlessForcePIController(params)
        # 在 500 Hz 循环中：
        pos_cmd, v_cmd, f_est = ctrl.update(torque_fb, dt)
    """

    def __init__(self, p: ForcePIParams) -> None:
        self._p = p
        self._integral: float = 0.0
        self._pos_cmd:   float = 0.0
        self._v_cmd:     float = 0.0
        self._f_est:     float = 0.0

    def update(self, torque_fb: float, dt: float) -> tuple[float, float, float]:
        """单步力闭环 PI 更新。

        Returns:
            (pos_cmd, v_cmd, f_est): 位置指令 [rad], 速度 [rad/s], 估计力 [N·m]
        """
        # 力估计：绝对值 + 死区
        tau_abs = abs(torque_fb)
        f_est = max(0.0, tau_abs - self._p.torque_deadzone) if tau_abs > self._p.torque_deadzone else 0.0

        # PI
        error = self._p.f_target - f_est
        v_raw = self._p.kp_force * error + self._p.ki_force * self._integral

        # 速度限幅
        v_max = self._p.v_max
        v_cmd = max(-v_max, min(v_max, v_raw))

        # 抗积分饱和
        if not (v_raw > v_max or v_raw < -v_max):
            self._integral += error * dt

        # 位置积分
        self._pos_cmd += self._p.close_direction * v_cmd * dt

        # 软件限位
        lo = min(self._p.pos_close_limit, self._p.pos_open_limit)
        hi = max(self._p.pos_close_limit, self._p.pos_open_limit)
        self._pos_cmd = max(lo, min(hi, self._pos_cmd))
        if self._pos_cmd <= lo or self._pos_cmd >= hi:
            self._integral = 0.0

        self._v_cmd = v_cmd
        self._f_est = f_est
        return self._pos_cmd, v_cmd, f_est

    # -- 查询 / 设置 ---------------------------------------------------------
    @property
    def pos_cmd(self) -> float:   return self._pos_cmd
    @property
    def v_cmd(self) -> float:     return self._v_cmd
    @property
    def f_est(self) -> float:     return self._f_est
    @property
    def integral(self) -> float:  return self._integral
    @property
    def f_target(self) -> float:  return self._p.f_target
    @property
    def kp_fixed(self) -> float:  return self._p.kp_fixed
    @property
    def kd_fixed(self) -> float:  return self._p.kd_fixed

    def set_f_target(self, f: float) -> None:
        self._p.f_target = f
        self._integral = 0.0

    def reset(self, current_pos: float) -> None:
        self._integral = 0.0
        self._pos_cmd = current_pos
        self._v_cmd = 0.0
        self._f_est = 0.0

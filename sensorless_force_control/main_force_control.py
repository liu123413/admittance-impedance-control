#!/usr/bin/env python3
"""
main_force_control.py — 无传感器力闭环 PI 控制  (入口脚本)

用法：
    sudo python main_force_control.py --slave 8 --target 0.5

启动流程：先张开 → 保持 2s → 力闭环合拢
"""

from __future__ import annotations
import argparse
import signal
import sys
import time

from force_pi_controller import (
    ForcePIParams, SensorlessForcePIController,
    MotorState, CANDriver, DMMotor, PreciseLoop,
)

# ═══════════════════════════════════════════════════════════════════════════
#  参数默认值（集中在此，方便修改）
# ═══════════════════════════════════════════════════════════════════════════

FREQ       = 500.0      # 控制频率 [Hz]
OPEN_SPEED = 0.5        # 张开阶段速度 [rad/s]
HOLD_DUR   = 1.0        # 张开后保持时间 [s]
TARGET_OPEN = -1.12     # 张开目标 [rad]（比极限 -1.1255 稍内缩）


def main() -> None:
    ap = argparse.ArgumentParser(description="DM4310 Sensorless Force PI Control")
    ap.add_argument("--iface",       default="can0",    help="SocketCAN interface")
    ap.add_argument("--slave",       type=int,   default=1,    help="Motor slave ID")
    ap.add_argument("--target",      type=float, default=0.5,  help="Target gripping torque [N·m]")
    ap.add_argument("--vmax",        type=float, default=0.5,  help="Max closing speed [rad/s]")
    ap.add_argument("--kp",          type=float, default=5.0,  help="Force PI: proportional gain")
    ap.add_argument("--ki",          type=float, default=50.0, help="Force PI: integral gain")
    ap.add_argument("--kp-fixed",    type=float, default=15.0, help="MIT inner-loop Kp")
    ap.add_argument("--kd-fixed",    type=float, default=0.3,  help="MIT inner-loop Kd")
    ap.add_argument("--deadzone",    type=float, default=0.05, help="Torque deadzone [N·m]")
    ap.add_argument("--open-limit",  type=float, default=-1.1255, help="Open position limit [rad]")
    ap.add_argument("--close-limit", type=float, default=0.05, help="Close position limit [rad]")
    args_p = ap.parse_args()

    # ── 参数 ──────────────────────────────────────────────────────────
    p = ForcePIParams()
    p.f_target        = args_p.target
    p.kp_force        = args_p.kp
    p.ki_force        = args_p.ki
    p.v_max           = args_p.vmax
    p.close_direction = 1
    p.kp_fixed        = args_p.kp_fixed
    p.kd_fixed        = args_p.kd_fixed
    p.torque_deadzone = args_p.deadzone
    p.pos_open_limit  = args_p.open_limit
    p.pos_close_limit = args_p.close_limit

    ctrl = SensorlessForcePIController(p)
    DT   = 1.0 / FREQ

    # ── 硬件 ──────────────────────────────────────────────────────────
    can_drv = CANDriver()
    motor   = DMMotor(can_drv, slave_id=args_p.slave)
    if not can_drv.initialize(args_p.iface) or not can_drv.open():
        sys.exit("[FATAL] CAN not available.")

    # ── 使能 & warmup ────────────────────────────────────────────────
    motor.enable()
    time.sleep(0.05)
    motor.send_mit_command(0.0, 0.0, 0.0, 1.0, 0.0)
    time.sleep(0.05)

    st = MotorState()
    for _ in range(1000):
        if motor.read_state(st):
            break
        motor.send_mit_command(0.0, 0.0, 0.0, 1.0, 0.0)
        time.sleep(0.002)
    else:
        motor.disable(); can_drv.close()
        sys.exit("[FATAL] No motor feedback.")

    print(f"[FCTL] Motor online: θ={st.position:.3f} rad, τ={st.torque:.3f} N·m")

    # ── 状态机 ────────────────────────────────────────────────────────
    S_OPEN, S_HOLD, S_FORCE = 0, 1, 2
    state = S_OPEN
    hold_cyc = 0
    HOLD_CYCLES = int(HOLD_DUR * FREQ)

    pos_cmd = st.position
    ctrl.reset(st.position)

    print(f"[FCTL] F_target={p.f_target:.2f} N·m  Kp={p.kp_force}  Ki={p.ki_force}  "
          f"Vmax={p.v_max:.1f} rad/s")
    print(f"[FCTL] Limits: close={p.pos_close_limit:.3f}  open={p.pos_open_limit:.3f} rad")
    print(f"[FCTL] Opening to {TARGET_OPEN:.3f} → hold {HOLD_DUR:.0f}s → force control\n")

    # ── 信号 & 循环 ───────────────────────────────────────────────────
    cyc = 0
    shutdown = False

    def on_signal(signum, frame):
        nonlocal shutdown
        shutdown = True
        print("\n[FCTL] Shutdown (Ctrl+C). Disabling motor ...")
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    def loop_callback() -> None:
        nonlocal cyc, state, pos_cmd, hold_cyc

        motor.read_state(st)

        # 阶段切换
        if state == S_OPEN:
            pos_cmd -= OPEN_SPEED * DT
            if pos_cmd <= TARGET_OPEN:
                pos_cmd = TARGET_OPEN
                state = S_HOLD
                hold_cyc = 0
                print(f"[FCTL] Opened. Holding {HOLD_DUR:.0f}s ...")
        elif state == S_HOLD:
            hold_cyc += 1
            if hold_cyc >= HOLD_CYCLES:
                state = S_FORCE
                ctrl.reset(st.position)
                print(f"[FCTL] Force control start. F_target={p.f_target:.2f} N·m")
        else:
            pos_cmd, _, _ = ctrl.update(st.torque, DT)

        motor.send_mit_command(pos_cmd, 0.0, ctrl.kp_fixed, ctrl.kd_fixed, 0.0)

        # 日志
        if cyc % int(FREQ) == 0:
            phase = {S_OPEN: "OPEN", S_HOLD: "HOLD", S_FORCE: "FORCE"}[state]
            f_est, v_cmd = ctrl.f_est, ctrl.v_cmd
            print(f"[FCTL] t={cyc/FREQ:.0f}s [{phase}]"
                  f" | θ={st.position:.3f} | τ={st.torque:.3f}"
                  f" | F_est={f_est:.3f} | err={p.f_target-f_est:.3f}"
                  f" | v={v_cmd:.2f} | pos={pos_cmd:.3f}")
        cyc += 1

    PreciseLoop(FREQ).run(loop_callback, lambda: shutdown)

    # ── 清理 ──────────────────────────────────────────────────────────
    motor.disable()
    can_drv.close()
    print(f"[FCTL] Done. {cyc} cycles.")


if __name__ == "__main__":
    main()

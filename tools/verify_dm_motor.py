#!/usr/bin/env python3
"""
verify_dm_motor.py — 达妙 DM-J4310-2EC 电机轻量级诊断工具
============================================================

功能：在硬件到场后，作为第一号诊断脚本，验证：
  1. 电气走线 (CAN_H / CAN_L) 是否正确
  2. CAN 波特率 (1 Mbps) 是否匹配
  3. 达妙 MIT 协议在 SocketCAN 上的编解码通路是否正常

依赖：纯 Python 3 标准库（socket, struct, threading）
      无需 pip install 任何第三方包

用法：python3 verify_dm_motor.py --slave 5
      启动后输入命令字母并回车：
        e — 电机使能
        d — 电机关闭
        z — 保存当前机械零点
        t — 发送安全测试 MIT 指令（纯阻尼制动，Kp=0, Kd=1.0）
        s — 显示当前最新电机状态
        q — 自动失能并退出

硬件前置条件：
      $ sudo ip link set can0 type can bitrate 1000000
      $ sudo ip link set up can0

作者：lzy2204
日期：2026-07-07
"""

import argparse
import os
import select
import socket
import struct
import sys
import threading
import time

# =============================================================================
#  1. 达妙 MIT 协议常量（与 C++ constants.h 严格一致）
# =============================================================================

# --- 物理映射边界 (V1.4 手册第 34 页) ---
P_MIN   = -12.5   # rad,   position 下界
P_MAX   =  12.5   # rad,   position 上界
V_MIN   = -30.0   # rad/s, velocity 下界
V_MAX   =  30.0   # rad/s, velocity 上界
T_MIN   = -10.0   # N·m,   torque 下界
T_MAX   =  10.0   # N·m,   torque 上界
KP_MIN  =   0.0   # N·m/rad
KP_MAX  = 500.0   # N·m/rad
KD_MIN  =   0.0   # N·m·s/rad
KD_MAX  =   5.0   # N·m·s/rad

# --- 位宽 ---
POS_BITS = 16
VEL_BITS = 12
TOR_BITS = 12
KP_BITS  = 12
KD_BITS  = 12

# --- 默认 CAN 参数（可被命令行覆盖） ---
DEFAULT_IFACE = "can0"
DEFAULT_SLAVE = 5

# --- 系统命令令牌 ---
CMD_ENABLE     = 0xFC  # data[7] = 0xFC
CMD_DISABLE    = 0xFD  # data[7] = 0xFD
CMD_CLEAR_ERR  = 0xFB  # data[7] = 0xFB
CMD_SAVE_ZERO  = 0xFE  # data[7] = 0xFE


# =============================================================================
#  2. MIT 定点数编解码（与 C++ dm_motor.cpp 算法一致）
# =============================================================================

def float_to_uint(value: float, vmin: float, vmax: float, bits: int) -> int:
    """
    将浮点物理量线性映射到 N-bit 无符号定点整数
    映射公式: uint = (value - min) / (max - min) * (2^bits - 1)
    """
    scale = float((1 << bits) - 1)
    normalized = (value - vmin) / (vmax - vmin)
    # 钳位到 [0, 1] 防止越界
    normalized = max(0.0, min(1.0, normalized))
    return int(normalized * scale + 0.5)  # 四舍五入


def uint_to_float(value: int, vmin: float, vmax: float, bits: int) -> float:
    """
    将 N-bit 定点整数还原为浮点物理量
    逆映射: float = uint / (2^bits - 1) * (max - min) + min
    """
    scale = float((1 << bits) - 1)
    normalized = float(value) / scale
    return normalized * (vmax - vmin) + vmin


# =============================================================================
#  3. CAN 帧打包（发送端）
# =============================================================================

def build_system_cmd_frame(motor_id: int, cmd_byte: int) -> bytes:
    """
    构造系统命令 CAN 帧（使能 / 失能 / 清错 / 保存零点）
    格式：前 7 字节 = 0xFF，第 8 字节 = cmd_byte
    返回：16 字节 CAN 帧（SocketCAN 格式）
    """
    data = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd_byte]
    return struct.pack('<IB3x8B', motor_id, 8, *data)


def build_mit_cmd_frame(motor_id: int,
                         pos: float, vel: float,
                         kp: float, kd: float,
                         torque_ff: float) -> bytes:
    """
    构造 MIT 控制 CAN 帧
    位布局（严格遵循达妙官方源码 V1.4）：
      Data[0] = pos[15:8]
      Data[1] = pos[7:0]
      Data[2] = vel[11:4]
      Data[3] = (vel[3:0] << 4) | (kp[11:8])
      Data[4] = kp[7:0]
      Data[5] = kd[11:4]
      Data[6] = (kd[3:0] << 4) | (torque[11:8])
      Data[7] = torque[7:0]
    """
    # 1. float → uint
    pos_uint    = float_to_uint(pos,       P_MIN,  P_MAX,  POS_BITS)
    vel_uint    = float_to_uint(vel,       V_MIN,  V_MAX,  VEL_BITS)
    kp_uint     = float_to_uint(kp,        KP_MIN, KP_MAX, KP_BITS)
    kd_uint     = float_to_uint(kd,        KD_MIN, KD_MAX, KD_BITS)
    torque_uint = float_to_uint(torque_ff, T_MIN,  T_MAX,  TOR_BITS)

    # 2. 位拼装
    data = [0] * 8
    data[0] = (pos_uint >> 8) & 0xFF
    data[1] = pos_uint & 0xFF
    data[2] = (vel_uint >> 4) & 0xFF
    data[3] = ((vel_uint & 0x0F) << 4) | ((kp_uint >> 8) & 0x0F)
    data[4] = kp_uint & 0xFF
    data[5] = (kd_uint >> 4) & 0xFF
    data[6] = ((kd_uint & 0x0F) << 4) | ((torque_uint >> 8) & 0x0F)
    data[7] = torque_uint & 0xFF

    return struct.pack('<IB3x8B', motor_id, 8, *data)


# =============================================================================
#  4. CAN 帧解析（接收端）
# =============================================================================

def parse_feedback_frame(can_packet: bytes) -> dict | None:
    """
    解析电机反馈帧 (8 字节数据)
    返回 dict 或 None（解析失败时）

    反馈帧布局（严格遵循达妙官方源码）：
      data[0] = 错误码[7:4] | 电机ID[3:0]
      p_int   = (data[1] << 8) | data[2]              (16-bit 位置)
      v_int   = (data[3] << 4) | (data[4] >> 4)       (12-bit 速度)
      t_int   = ((data[4] & 0x0F) << 8) | data[5]     (12-bit 力矩)
      data[6] = MOS 管温度 (℃)
      data[7] = 线圈温度  (℃)
    """
    try:
        can_id, can_dlc, d0, d1, d2, d3, d4, d5, d6, d7 = \
            struct.unpack('<IB3x8B', can_packet)
    except struct.error:
        return None

    if can_dlc < 8:
        return None  # 短帧，忽略

    # 错误码 (高 4 位) 和 电机 ID (低 4 位)
    error_code   = (d0 >> 4) & 0x0F
    motor_id_in_frame = d0 & 0x0F

    # 位置 (16-bit)
    p_int = (d1 << 8) | d2

    # 速度 (12-bit)
    v_int = (d3 << 4) | (d4 >> 4)

    # 力矩 (12-bit)
    t_int = ((d4 & 0x0F) << 8) | d5

    # 温度 (℃, 直接 uint8)
    mos_temp  = d6
    coil_temp = d7

    # uint → float
    pos    = uint_to_float(p_int, P_MIN, P_MAX, POS_BITS)
    vel    = uint_to_float(v_int, V_MIN, V_MAX, VEL_BITS)
    torque = uint_to_float(t_int, T_MIN, T_MAX, TOR_BITS)

    return {
        'can_id':       can_id,
        'motor_id':     motor_id_in_frame,
        'error_code':   error_code,
        'position':     pos,
        'velocity':     vel,
        'torque':       torque,
        'mos_temp':     mos_temp,
        'coil_temp':    coil_temp,
    }


# =============================================================================
#  5. 全局状态（线程安全）
# =============================================================================

# 锁，保护打印输出不被两个线程交错撕裂
print_lock = threading.Lock()

# 最新电机状态快照
latest_state: dict | None = None
state_lock = threading.Lock()

# 接收统计
receive_count = 0
error_count   = 0


def safe_print(*args, **kwargs):
    """线程安全打印"""
    with print_lock:
        print(*args, **kwargs)


# =============================================================================
#  6. 后台接收线程
# =============================================================================

def receiver_thread(sock: socket.socket, motor_id: int, stop_event: threading.Event):
    """
    后台线程：持续以非阻塞方式接收 CAN 帧，解析并更新全局状态
    """
    global latest_state, receive_count, error_count

    # 设置 socket 接收超时 0.1s，以便定期检查 stop_event
    sock.settimeout(0.1)

    while not stop_event.is_set():
        try:
            packet = sock.recv(16)  # SocketCAN 帧固定 16 字节
        except socket.timeout:
            continue  # 超时，检查是否继续
        except OSError as e:
            safe_print(f"\n[ERR] 接收错误: {e}")
            error_count += 1
            continue

        if len(packet) < 16:
            continue

        result = parse_feedback_frame(packet)
        if result is None:
            error_count += 1
            continue

        # 过滤：仅处理来自 Master ID (0x15) 的反馈帧
        if result['can_id'] != (motor_id & 0x1FFFFFFF):
            continue

        receive_count += 1

        with state_lock:
            latest_state = result

        # 每接收 10 帧打印一次状态（避免刷屏）
        if receive_count % 10 == 0:
            display_state(result)


def display_state(state: dict):
    """格式化打印电机状态"""
    err_str = "OK" if state['error_code'] == 0 else f"ERR={state['error_code']}"
    safe_print(
        f"\r[RECV #{receive_count}] "
        f"Pos={state['position']:+8.4f} rad | "
        f"Vel={state['velocity']:+8.3f} rad/s | "
        f"τ={state['torque']:+7.3f} N·m | "
        f"MOS={state['mos_temp']}°C | "
        f"Coil={state['coil_temp']}°C | "
        f"Err={err_str}",
        end="", flush=True
    )


# =============================================================================
#  7. 主函数 — 键盘交互循环
# =============================================================================

def main():
    global latest_state, receive_count, error_count

    ap = argparse.ArgumentParser(
        description="DM4310 电机轻量级诊断工具")
    ap.add_argument("--iface", default=DEFAULT_IFACE, help="SocketCAN interface")
    ap.add_argument("--slave", type=int, default=DEFAULT_SLAVE,
                    help="Motor slave ID (TX=slave, RX=slave+0x10)")
    args = ap.parse_args()

    motor_tx_id = args.slave          # 发送用 (master ID)
    motor_rx_id = args.slave + 0x10   # 接收过滤用 (feedback ID)
    can_if      = args.iface

    # ---- 打印启动横幅 ----
    print("=" * 60)
    print("  dm_hybrid_control — 电机诊断工具 v1.0")
    print("  目标: DM-J4310-2EC  |  CAN: {}  |  TX_ID: 0x{:02X}  |  RX_ID: 0x{:02X}".format(
        can_if, motor_tx_id, motor_rx_id))
    print("=" * 60)
    print()

    # ---- 打开 SocketCAN ----
    try:
        sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((can_if,))
    except OSError as e:
        print(f"[FATAL] 无法打开 CAN 接口 '{can_if}': {e}")
        print("  请先执行:")
        print("    sudo ip link set can0 type can bitrate 1000000")
        print("    sudo ip link set up can0")
        sys.exit(1)

    print(f"[INFO] CAN 接口 '{can_if}' 已打开，等待数据...")

    # ---- 启动接收线程 ----
    stop_event = threading.Event()
    recv_thread = threading.Thread(
        target=receiver_thread,
        args=(sock, motor_rx_id, stop_event),
        daemon=True
    )
    recv_thread.start()

    # ---- 命令帮助 ----
    print()
    print("命令列表 (输入字母后按 Enter):")
    print("  e — 电机使能")
    print("  d — 电机关闭")
    print("  z — 保存当前机械零点")
    print("  t — 发送安全测试 MIT 指令 (Kp=0, Kd=1.0, 纯阻尼制动)")
    print("  s — 显示当前最新电机状态")
    print("  q — 自动失能并安全退出")
    print()

    def send_frame(frame: bytes, desc: str):
        """发送 CAN 帧并打印确认"""
        try:
            sock.send(frame)
            print(f"[SEND] {desc}  →  CAN ID=0x{motor_tx_id:02X}")
        except OSError as e:
            print(f"[ERR]  发送失败 ({desc}): {e}")

    # ---- 主交互循环 ----
    running = True
    while running:
        try:
            cmd = input(">>> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            cmd = "q"

        if cmd == "e":
            # ── 使能 ──
            frame = build_system_cmd_frame(motor_tx_id, CMD_ENABLE)
            send_frame(frame, "ENABLE (0xFC)")
            # 同时发送一次零指令的 MIT 帧，部分固件需要在使能后立即收到控制帧
            mit_frame = build_mit_cmd_frame(motor_tx_id, 0.0, 0.0, 0.0, 0.0, 0.0)
            sock.send(mit_frame)
            print("       (已跟随发送零指令 MIT 帧)")

        elif cmd == "d":
            # ── 失能 ──
            frame = build_system_cmd_frame(motor_tx_id, CMD_DISABLE)
            send_frame(frame, "DISABLE (0xFD)")

        elif cmd == "z":
            # ── 保存零点 ──
            print("[WARN] 即将把当前机械位置保存为 EEPROM 零点，确认？(y/n)")
            confirm = input(">>> ").strip().lower()
            if confirm == "y":
                frame = build_system_cmd_frame(motor_tx_id, CMD_SAVE_ZERO)
                send_frame(frame, "SAVE_ZERO (0xFE)")
                print("       零点已保存到 EEPROM。")
            else:
                print("       已取消。")

        elif cmd == "t":
            # ── 安全测试 MIT 指令 (纯阻尼制动) ──
            #  p_des=0.0, v_des=0.0, Kp=0.0, Kd=1.0, t_ff=0.0
            #  含义：位置环完全卸载 (Kp=0)，仅施加速度阻尼 (Kd=1.0)
            #  效果：电机变得"黏滞"，用手转动会感到阻力，但绝不会自行暴走
            frame = build_mit_cmd_frame(motor_tx_id,
                                        pos=0.0, vel=0.0,
                                        kp=0.0, kd=1.0,
                                        torque_ff=0.0)
            send_frame(frame, "MIT TEST (Kp=0, Kd=1.0, 纯阻尼制动)")

        elif cmd == "s":
            # ── 显示状态 ──
            with state_lock:
                state = latest_state
            if state is not None:
                print("  ── 最新电机状态 ──")
                print(f"  CAN ID     : 0x{state['can_id']:03X}")
                print(f"  电机 ID    : 0x{state['motor_id']:01X}")
                print(f"  错误码     : {state['error_code']}")
                print(f"  位置       : {state['position']:+9.4f} rad")
                print(f"  速度       : {state['velocity']:+9.3f} rad/s")
                print(f"  力矩       : {state['torque']:+9.3f} N·m")
                print(f"  MOS 温度   : {state['mos_temp']} °C")
                print(f"  线圈温度   : {state['coil_temp']} °C")
                print(f"  ── 统计 ──")
                print(f"  接收帧数   : {receive_count}")
                print(f"  错误帧数   : {error_count}")
            else:
                print("  [INFO] 尚未收到任何电机反馈帧。")
                print("         请检查: CAN 接线 / 电机是否通电 / CAN ID 是否匹配")

        elif cmd == "q":
            # ── 安全退出 ──
            print("[INFO] 正在执行安全退出序列...")
            # 1. 先发送零 MIT 指令
            mit_frame = build_mit_cmd_frame(motor_tx_id, 0.0, 0.0, 0.0, 0.0, 0.0)
            sock.send(mit_frame)
            time.sleep(0.05)
            # 2. 发送失能指令
            frame = build_system_cmd_frame(motor_tx_id, CMD_DISABLE)
            sock.send(frame)
            print("[INFO] 已发送失能指令。")
            running = False

        elif cmd == "":
            pass  # 空输入，忽略

        else:
            print(f"[INFO] 未知命令: '{cmd}'。请输入 e/d/z/t/s/q")

    # ---- 清理 ----
    print("[INFO] 正在关闭...")
    stop_event.set()
    recv_thread.join(timeout=0.5)
    sock.close()
    print(f"[INFO] 会话结束。共接收 {receive_count} 帧, {error_count} 错误帧。")
    print("[INFO] 诊断工具已退出。")


if __name__ == "__main__":
    main()

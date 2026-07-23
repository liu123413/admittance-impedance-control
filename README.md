# DM4310 Admittance / Impedance Control

基于达妙 DM4310 电机的柔顺控制实验平台。

### 实现

| 控制器 | 文件夹 | 原理 |
|--------|--------|------|
| 一阶导纳控制 | `admittance_control_firstorder/` | 读 τ_ext → 算 δθ → 发位置指令（驱动器 PD 伺服） |
| 二阶导纳控制 | `admittance_control/` | 同上，但加入虚拟惯量 J_imp（有滑行惯性） |
| 纯阻抗控制 | `impedance_control/` | 读 θ, θ̇ → 算 τ_cmd → 发力矩指令（Kp=Kd=0，PD 旁路） |
| 无传感器力控 | `sensorless_force_control/` | 读 τ_fb → 力闭环 PI → 位置积分（夹爪/碰撞检测） |

### 控制关系

```
导纳控制（Admittance）：     τ_ext  →  δθ  →  pos_cmd  →  驱动器 PD  →  电机
阻抗控制（Impedance）：  position error  →  τ_cmd  →  torque mode  →  电机
力控（Force Control）：    τ_fb  →  PI(F_target)  →  pos_cmd  →  驱动器 PD  →  电机
```

---

## 环境要求

### 硬件

| 设备 | 型号 |
|------|------|
| 电机 | DM-J4310-2EC |
| USB-CAN | candleLight (gs_usb) |

### 软件

| 项目 | 版本 |
|------|------|
| 操作系统 | Ubuntu 20.04 / 22.04 |
| Python | ≥ 3.8 |
| CAN 库 | python-can |

### 已测试环境

- WSL2 Ubuntu 22.04 (Windows 11)
- Ubuntu 22.04 纯 Linux（直装系统）

---

## 安装依赖

```bash
pip install python-can
```

> 如果系统 Python 受保护导致安装失败，加 `--break-system-packages` 或使用虚拟环境（见纯 Linux 第二节）。

---

> **注意：** 文档中所有 `<项目路径>` 请替换为你实际 clone 的项目目录路径。
> - WSL 下示例：`/mnt/d/WSL/admittance_impedance_control`
> - 纯 Linux 下示例：`~/admittance_impedance_control`

---

## 一、硬件连接

| 步骤 | 操作 | 检查点 |
|------|------|--------|
| 1 | 电机 **24V 电源** 插入插座，打开开关 | 驱动器指示灯亮起 |
| 2 | **USB-CAN 盒子** 插入电脑 USB 口 | candleLight 绿灯闪烁 |
| 3 | **CAN 线** 连接 USB-CAN 盒子和电机驱动器 | 两端插紧，无松动 |
| 4 | 等 2 秒，确认驱动器灯 + USB-CAN 灯都亮 | 两个灯都亮 |

---

## 二、将 USB-CAN 从 Windows 挂载到 WSL

> **重要：** 必须以 **管理员身份** 打开 PowerShell（右键 → 以管理员身份运行）

### 2.1 查看 USB-CAN 设备

```powershell
usbipd list
```

找到 candleLight 设备行，记下 BUSID（如 `3-1`）。输出示例：

```
BUSID  VID:PID    DEVICE                          STATE
3-1    1d50:606f  candleLight USB to CAN adapter  Not shared
```

### 2.2 绑定并挂载到 WSL（需要先开一个WSL）

```powershell
usbipd bind   --busid 3-1
usbipd attach --wsl --busid 3-1
```

如果报 `Access denied`，说明没以管理员身份运行。如果之前已 attach 过但状态异常，先 detach 再重新 attach：

```powershell
usbipd detach --busid 3-1
usbipd bind   --busid 3-1
usbipd attach --wsl --busid 3-1
```

---

## 三、WSL 中配置 CAN 接口

打开 WSL 终端，执行：

```bash
# 3.1 确认 USB-CAN 设备被 WSL 识别
lsusb | grep 1d50:606f
# 应看到：Bus 001 Device 003: ID 1d50:606f OpenMoko, Inc. ...（看到这个直接跳到3.3步）

# 3.2 关闭旧接口（如果存在）
sudo ip link set can0 down 2>/dev/null

# 3.3 设置 1Mbps 波特率并启动
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0

# 3.4 确认状态正常
ip -details link show can0 | grep -E "state|ERROR|bitrate"
```

期望看到：

```
can state ERROR-ACTIVE
bitrate 1000000
```

> **如果 `ip link` 报 `Cannot find device "can0"`：** 回到第二步，重新 attach USB-CAN。

---

## 四、验证电机通信（可选但推荐）

```bash
sudo python3 <项目路径>/tools/verify_dm_motor.py
```

进入后：
- 按 `e` → 使能电机（灯变绿）
- 按 `s` → 查看电机状态（确认位置/力矩有数据）
- 按 `d` → 失能电机
- 按 `q` → 退出

如果按 `e` 后 `s` 看不到数据：检查 24V 电源、CAN 线、驱动器灯。

> **注：** `verify_dm_motor.py` 脚本内默认 CAN ID 为 `0x05`（常量 `MOTOR_TX_ID` / `MOTOR_RX_ID`），若你的电机 ID 不是 5，可修改脚本顶部这两个常量。

---

## 五、运行控制器

本项目提供四种控制器，按原理分为**导纳控制**、**阻抗控制**和**力控**三类。

### 导纳控制（Admittance Control）

**共同特征：** 外层读取力矩反馈 τ_ext，计算虚拟柔顺位移 δθ，下发**位置指令** pos_cmd 给驱动器。驱动器内部 PD 负责位置伺服（MIT 帧中 Kp/Kd ≠ 0）。

#### 一阶导纳控制 

```bash
sudo python3 <项目路径>/admittance_control_firstorder/main.py --slave 5
```

- 物理模型：B_imp·δθ̇ + K_imp·δθ = τ_ext（弹簧 + 阻尼器，无质量）
- 推它像推弹簧，松手直接弹回，**不会滑行**

#### 二阶导纳控制

```bash
sudo python3 <项目路径>/admittance_control/main.py --slave 5
```

- 物理模型：J_imp·δθ̈ + B_imp·δθ̇ + K_imp·δθ = τ_ext（质量 + 弹簧 + 阻尼器）
- 推它会加速，松手后靠惯性**滑行一段**再被弹簧拉回

### 阻抗控制（Impedance Control）

```bash
sudo python3 <项目路径>/impedance_control/main.py --slave 5
```

- 物理模型：τ_cmd = K_imp·(θ_target - θ) + B_imp·(0 - θ̇)
- 下发 MIT 帧时 **Kp=0, Kd=0**，力矩完全由主机决定，驱动器 PD 被旁路

#### 无传感器力控 — 夹爪抓取 / 碰撞急停

```bash
sudo python3 <项目路径>/sensorless_force_control/main_force_control.py --slave 5 --target 0.5
```

- 物理模型：τ_fb → PI 力闭环 → 速度 → 位置积分
- 空中匀速合拢，碰到物体自动停住并保持 `--target` 力矩
- 无需外部力传感器，详细说明见 `sensorless_force_control/README.md`

> **一阶导纳 vs 纯阻抗 — 现象相似，原理不同：**
>
> 两者手感非常接近（都是弹簧阻尼感），但底层机制截然不同：
>
> |       | 一阶导纳控制 | 纯阻抗控制 |
> |-------|-------------|-----------|
> | 读什么 | 力矩反馈 τ_ext | 位置 θ、速度 θ̇ |
> | 算什么 | 柔顺位移 δθ（积分 τ_ext） | 力矩 τ_cmd（代数计算） |
> | 发什么 | 位置指令 pos_cmd + 非零 Kp/Kd | 力矩指令 t_ff=τ_cmd（Kp=Kd=0） |
> | 驱动器 PD | **启用**，做位置伺服 | **旁路**，工作在力矩模式 |
> | 有状态 | 有（δθ 是积分累积量） | 无（纯代数，无历史依赖） |

### 通用参数

- `--slave 5`：电机的 slave ID（0x05），必须和你电机的实际 ID 一致（我测试的ID是05）
- 停止：按 `Ctrl+C`，电机自动失能
- 默认运行时间不限，加上 `timeout 20` 可在 20 秒后自动停止

---

## 六、常见故障排查

| 现象 | 可能原因 | 解决方法 |
|------|----------|----------|
| `Cannot find device "can0"` | USB-CAN 未挂载 | 回到第二步重新 attach |
| `write() failed — No buffer space available` | CAN 总线无应答 | 检查电机 24V 电源、CAN 线；或 detach+reattach USB-CAN |
| `write() failed — Network is down` | can0 被重置 | 执行第三步重新配置 can0 |
| `No motor feedback after 2s` | slave ID 不匹配 | 确认 `--slave 5`（你的电机 ID=5） |
| `No motor feedback` 但灯变绿 | MIT 协议字节偏移错误 | 检查 main.py 中的 `unpack_mit_response` 和 `read_state` |
| python-can 未安装 | 缺少依赖 | `pip install --break-system-packages python-can` |

---

## 七、快速备忘卡

> 如果终端已经 `cd` 进入项目目录，可直接用相对路径（如 `sudo python3 admittance_control_firstorder/main.py --slave 5`），无需写 `<项目路径>`。

```bash
# === Windows PowerShell (管理员) ===
usbipd list
usbipd bind --busid 3-1
usbipd attach --wsl --busid 3-1

# === WSL 终端 ===
# 配 CAN
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0

# 跑一阶导纳
sudo python3 <项目路径>/admittance_control_firstorder/main.py --slave 5

# 跑二阶导纳
sudo python3 <项目路径>/admittance_control/main.py --slave 5

# 跑纯阻抗
sudo python3 <项目路径>/impedance_control/main.py --slave 5

# 跑力控
sudo python3 <项目路径>/sensorless_force_control/main_force_control.py --slave 5 --target 0.5

```

---

# 纯 Linux 环境操作指南

> 适用场景：Ubuntu 20.04/22.04/24.04 直装系统（非 WSL），USB-CAN 直插电脑。

---

## 一、硬件连接

| 步骤 | 操作 | 检查点 |
|------|------|--------|
| 1 | 电机 **24V 电源** 插入插座，打开开关 | 驱动器指示灯亮起 |
| 2 | **USB-CAN 盒子** 插入电脑 USB 口 | candleLight 绿灯闪烁（或 `lsusb` 看到 `1d50:606f`） |
| 3 | **CAN 线** 连接 USB-CAN 和电机驱动器 | 两端插紧 |
| 4 | 等 2 秒，确认驱动器灯 + USB-CAN 灯都亮 | 两个灯都亮 |

---

## 二、安装依赖（仅首次）

```bash
# 系统工具：CAN 配置
sudo apt update
sudo apt install -y can-utils

# Python 依赖（二选一）

# 方式 A：虚拟环境（推荐，不污染系统）
python3 -m venv ~/venv_admittance
source ~/venv_admittance/bin/activate
pip install python-can
# 注意：后续用 sudo 运行时必须指定 venv 中的 python 路径（见第六节）

# 方式 B：系统安装（简单粗暴）
sudo apt install -y python3-can
```

---

## 三、配置 udev 规则（仅首次）

> 插上 USB-CAN 后生成固定的 `can0` 接口名，普通用户也能用。

```bash
# 创建 udev 规则文件
sudo tee /etc/udev/rules.d/99-usb-can.rules << 'EOF'
# candleLight / gs_usb CAN 适配器
# 使用 SUBSYSTEM=="net" 确保网卡接口已在内核建立完毕再触发
SUBSYSTEM=="net", ACTION=="add", KERNEL=="can*", \
    RUN+="/sbin/ip link set %k type can bitrate 1000000", \
    RUN+="/sbin/ip link set up %k"
EOF

# 重新加载规则
sudo udevadm control --reload-rules
sudo udevadm trigger
```

以后每次插 USB-CAN，`can0` 自动配好 1Mbps 并 UP。跳过第四步直接验证。

---

## 四、手动配置 CAN 接口（没配 udev 的话）

```bash
# 4.1 确认内核识别了 USB-CAN
lsusb | grep 1d50:606f
dmesg | tail -20 | grep -i "can\|gs_usb\|candle"

# 4.2 查看系统分配的接口名（通常是 can0）
ip link show | grep can

# 4.3 设置 1Mbps 并启动
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0

# 4.4 验证状态
ip -details link show can0 | grep -E "state|ERROR|bitrate"
```

期望：

```
can state ERROR-ACTIVE
bitrate 1000000
```

---

## 五、验证电机通信

```bash
# 先试 cansend 发一条使能帧，确认总线上有应答
cansend can0 005#FFFFFFFFFFFFFFFC
# 无报错 = CAN 总线正常

# 看电机的回传帧（按 Ctrl+C 停止）
candump can0
```

如果可以的话，运行完整诊断脚本：

```bash
sudo python3 tools/verify_dm_motor.py
```

按 `e` 使能，按 `s` 看状态，按 `d` 失能，按 `q` 退出。

> **注：** `verify_dm_motor.py` 脚本内默认 CAN ID 为 `0x05`（常量 `MOTOR_TX_ID` / `MOTOR_RX_ID`），若你的电机 ID 不是 5，可修改脚本顶部这两个常量。

---

## 六、运行控制器

假设代码放在 `<项目路径>` 目录下。

> **重要：** `sudo` 会重置环境变量，导致 `sudo python3` 调用的是系统全局 Python，找不到 venv 中安装的 `python-can`。如果用了虚拟环境，必须使用 venv 内 python 的绝对路径（见下方方式 A）。

本项目提供四种控制器，按原理分为**导纳控制**、**阻抗控制**和**力控**三类。

### 导纳控制（Admittance Control）

**共同特征：** 外层读取力矩反馈，计算虚拟柔顺位移，下发**位置指令**给驱动器，驱动器内部 PD 负责位置伺服。

#### 一阶导纳控制

```bash
# 方式 A：虚拟环境
sudo ~/venv_admittance/bin/python3 <项目路径>/admittance_control_firstorder/main.py --slave 5
# 方式 B：系统安装
sudo python3 <项目路径>/admittance_control_firstorder/main.py --slave 5
```

- 物理模型：B_imp·δθ̇ + K_imp·δθ = τ_ext（弹簧 + 阻尼器，无质量）
- 推它像推弹簧，松手直接弹回，**不会滑行**

#### 二阶导纳控制

```bash
# 方式 A：虚拟环境
sudo ~/venv_admittance/bin/python3 <项目路径>/admittance_control/main.py --slave 5
# 方式 B：系统安装
sudo python3 <项目路径>/admittance_control/main.py --slave 5
```

- 物理模型：J_imp·δθ̈ + B_imp·δθ̇ + K_imp·δθ = τ_ext（质量 + 弹簧 + 阻尼器）
- 推它会加速，松手后靠惯性**滑行一段**再被弹簧拉回

### 阻抗控制（Impedance Control）

```bash
# 方式 A：虚拟环境
sudo ~/venv_admittance/bin/python3 <项目路径>/impedance_control/main.py --slave 5
# 方式 B：系统安装
sudo python3 <项目路径>/impedance_control/main.py --slave 5
```

- 物理模型：τ_cmd = K_imp·(θ_target - θ) + B_imp·(0 - θ̇)
- 下发 MIT 帧时 **Kp=0, Kd=0**，力矩完全由主机决定，驱动器 PD 被旁路

#### 无传感器力控 — 夹爪抓取 / 碰撞急停

```bash
# 方式 A：虚拟环境
sudo ~/venv_admittance/bin/python3 <项目路径>/sensorless_force_control/main_force_control.py --slave 5 --target 0.5
# 方式 B：系统安装
sudo python3 <项目路径>/sensorless_force_control/main_force_control.py --slave 5 --target 0.5
```

- 物理模型：τ_fb → PI 力闭环 → 速度 → 位置积分
- 空中匀速合拢，碰到物体自动停住并保持 `--target` 力矩
- 无需外部力传感器，详细说明见 `sensorless_force_control/README.md`

> **一阶导纳 vs 纯阻抗 — 现象相似，原理不同：**
>
> 两者手感非常接近（都是弹簧阻尼感），但底层机制截然不同：
>
> |  | 一阶导纳控制 | 纯阻抗控制 |
> |------|-------------|-----------|
> | 读什么 | 力矩反馈 τ_ext | 位置 θ、速度 θ̇ |
> | 算什么 | 柔顺位移 δθ（积分 τ_ext） | 力矩 τ_cmd（代数计算） |
> | 发什么 | 位置指令 pos_cmd + 非零 Kp/Kd | 力矩指令 t_ff=τ_cmd（Kp=Kd=0） |
> | 驱动器 PD | **启用**，做位置伺服 | **旁路**，工作在力矩模式 |
> | 有状态 | 有（δθ 是积分累积量） | 无（纯代数，无历史依赖） |

### 通用参数

- `--slave 5`：电机的 slave ID，必须和实际 ID 一致
- `Ctrl+C` 停止，自动失能
- `timeout 20` 前缀可设 20 秒自动停

---

## 七、开机自启 CAN 接口（可选）

> **提示：** 如果已经在第三节配置了 udev 规则（推荐），此步骤可直接跳过。

如果不想每次手动配 CAN：

```bash
# 创建 systemd 服务
sudo tee /etc/systemd/system/can0-setup.service << 'EOF'
[Unit]
Description=Setup can0 at 1Mbps
After=multi-user.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/ip link set can0 type can bitrate 1000000
ExecStart=/sbin/ip link set up can0
ExecStop=/sbin/ip link set down can0

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable can0-setup
sudo systemctl start can0-setup
```

---

## 八、常见故障排查

| 现象 | 可能原因 | 解决方法 |
|------|----------|----------|
| `lsusb` 看不到 `1d50:606f` | USB-CAN 没插好或驱动缺失 | 换 USB 口；`sudo modprobe gs_usb` |
| `Cannot find device "can0"` | 接口未创建 | 执行第四步手动配置 |
| `write(): No buffer space available` | 总线无应答 | 检查电机 24V 电源、CAN 线两端 |
| `Network is down` | can0 被关闭 | `sudo ip link set up can0` |
| 普通用户 `cansend` 权限不足 | socket 权限 | 加 `sudo` 或配 udev |
| `No motor feedback` | slave ID 不对 | 确认 `--slave 5`，电机 ID=5 |
| `pip install` 被 apt 锁 | 系统 Python 保护 | 用虚拟环境（方式 A）或 `--break-system-packages` |

---

## 九、快速备忘卡（纯 Linux）

> 如果终端已经 `cd` 进入项目目录，可直接用相对路径（如 `sudo python3 admittance_control_firstorder/main.py --slave 5`），无需写 `<项目路径>`。

```bash
# === 首次安装 ===
sudo apt install -y can-utils python3-can

# === 每次插 USB-CAN 后 ===
# 如果配了 udev：啥也不用做
# 如果没配 udev：
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0

# === 验证通信 ===
cansend can0 005#FFFFFFFFFFFFFFFC        # 发使能帧（不报错即 OK）
candump can0                              # 看回传帧

# === 跑一阶导纳 ===
# 虚拟环境：sudo ~/venv_admittance/bin/python3 <项目路径>/admittance_control_firstorder/main.py --slave 5
# 系统安装：sudo python3 <项目路径>/admittance_control_firstorder/main.py --slave 5

# === 跑二阶导纳 ===
# 虚拟环境：sudo ~/venv_admittance/bin/python3 <项目路径>/admittance_control/main.py --slave 5
# 系统安装：sudo python3 <项目路径>/admittance_control/main.py --slave 5

# === 跑纯阻抗 ===
# 虚拟环境：sudo ~/venv_admittance/bin/python3 <项目路径>/impedance_control/main.py --slave 5
# 系统安装：sudo python3 <项目路径>/impedance_control/main.py --slave 5

# === 跑力控 ===
# 虚拟环境：sudo ~/venv_admittance/bin/python3 <项目路径>/sensorless_force_control/main_force_control.py --slave 5 --target 0.5
# 系统安装：sudo python3 <项目路径>/sensorless_force_control/main_force_control.py --slave 5 --target 0.5

```

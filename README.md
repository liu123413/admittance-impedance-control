# 导纳控制 — 从硬件连接到运行的完整步骤

---

## 一、硬件连接

| 步骤 | 操作 | 检查点 |
|------|------|--------|
| 1 | 电机 **24V 电源** 插入插座，打开开关 | 驱动器指示灯亮起 |
| 2 | **USB-CAN 盒子** 插入电脑 USB 口 | candleLight 蓝灯闪烁 |
| 3 | **CAN 线**（DB9 或端子）连接 USB-CAN 盒子和电机驱动器 | 两端插紧，无松动 |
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

### 2.2 绑定并挂载到 WSL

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
# 应看到：Bus 001 Device 003: ID 1d50:606f OpenMoko, Inc. ...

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
cd /mnt/d/WSL/dm_hybrid_control
sudo python3 scripts/verify_dm_motor.py
```

进入后：
- 按 `e` → 使能电机（灯变绿）
- 按 `s` → 查看电机状态（确认位置/力矩有数据）
- 按 `d` → 失能电机
- 按 `q` → 退出

如果按 `e` 后 `s` 看不到数据：检查 24V 电源、CAN 线、驱动器灯。

---

## 五、运行导纳控制

### Python 版本（推荐，即开即用）

```bash
# 一阶导纳（虚拟阻尼，手感像弹簧）
sudo python3 /mnt/d/WSL/admittancecontrol2jie/1st_order/main.py --slave 5

# 二阶导纳（虚拟惯性，手感像推重物）
sudo python3 /mnt/d/WSL/admittancecontrol2jie/2nd_order/main_2nd_order.py --slave 5
```

- `--slave 5`：电机的 slave ID（0x05），必须和你电机的实际 ID 一致
- 停止：按 `Ctrl+C`，电机自动失能
- 默认运行时间不限，加上 `timeout 20` 可在 20 秒后自动停止

### C++ 版本（硬实时，性能更强）

**首次编译：**
```bash
cd /mnt/d/WSL/admittancecontrol2jie/cpp
mkdir -p build && cd build
cmake .. && make -j$(nproc)
```

**运行：**
```bash
cd /mnt/d/WSL/admittancecontrol2jie/cpp/build
sudo timeout 20 ./admittance_control
```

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

# 跑一阶
sudo python3 /mnt/d/WSL/admittancecontrol2jie/1st_order/main.py --slave 5

# 跑二阶
sudo python3 /mnt/d/WSL/admittancecontrol2jie/2nd_order/main_2nd_order.py --slave 5

# 跑 C++
cd /mnt/d/WSL/admittancecontrol2jie/cpp/build
sudo timeout 20 ./admittance_control
```

---

# 纯 Linux 环境操作指南

> 适用场景：Ubuntu 20.04/22.04/24.04 直装系统（非 WSL），USB-CAN 直插电脑。

---

## 一、硬件连接

| 步骤 | 操作 | 检查点 |
|------|------|--------|
| 1 | 电机 **24V 电源** 插入插座，打开开关 | 驱动器指示灯亮起 |
| 2 | **USB-CAN 盒子** 插入电脑 USB 口 | `dmesg` 尾部看到 gs_usb 或 candleLight 信息 |
| 3 | **CAN 线** 连接 USB-CAN 和电机驱动器 | 两端插紧 |
| 4 | 等 2 秒，确认驱动器灯 + USB-CAN 灯都亮 | 两个灯都亮 |

---

## 二、安装依赖（仅首次）

```bash
# 系统工具：CAN 配置 + 编译
sudo apt update
sudo apt install -y can-utils cmake build-essential

# Python 依赖（二选一）

# 方式 A：虚拟环境（推荐，不污染系统）
python3 -m venv ~/venv_admittance
source ~/venv_admittance/bin/activate
pip install python-can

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
SUBSYSTEM=="usb", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", \
    ACTION=="add", RUN+="/sbin/ip link set can0 type can bitrate 1000000", \
    RUN+="/sbin/ip link set up can0"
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

如果可以的话，运行完整诊断脚本（需要从原项目拷贝 `verify_dm_motor.py` 到本目录的 `tools/` 下）：

```bash
sudo python3 tools/verify_dm_motor.py
```

按 `e` 使能，按 `s` 看状态，按 `d` 失能，按 `q` 退出。

---

## 六、运行导纳控制

假设代码放在 `~/admittancecontrol2jie/` 目录下。

### Python 版本

```bash
# 如果用虚拟环境先激活
source ~/venv_admittance/bin/activate

# 一阶导纳
sudo python3 ~/admittancecontrol2jie/1st_order/main.py --slave 5

# 二阶导纳
sudo python3 ~/admittancecontrol2jie/2nd_order/main_2nd_order.py --slave 5
```

- `Ctrl+C` 停止，自动失能
- `timeout 20` 前缀可设 20 秒自动停
- 如果用虚拟环境但 `sudo` 会丢失 venv，改用 `sudo ~/venv_admittance/bin/python3 ...`

### C++ 版本

```bash
cd ~/admittancecontrol2jie/cpp
mkdir -p build && cd build
cmake .. && make -j$(nproc)
sudo timeout 20 ./admittance_control
```

以后改了代码只需：

```bash
cd ~/admittancecontrol2jie/cpp/build
make -j$(nproc) && sudo timeout 20 ./admittance_control
```

---

## 七、开机自启 CAN 接口（可选）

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

```bash
# === 首次安装 ===
sudo apt install -y can-utils cmake build-essential python3-can

# === 每次插 USB-CAN 后 ===
# 如果配了 udev：啥也不用做
# 如果没配 udev：
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0

# === 验证通信 ===
cansend can0 005#FFFFFFFFFFFFFFFC        # 发使能帧（不报错即 OK）
candump can0                              # 看回传帧

# === 跑一阶 ===
sudo python3 ~/admittancecontrol2jie/1st_order/main.py --slave 5

# === 跑二阶 ===
sudo python3 ~/admittancecontrol2jie/2nd_order/main_2nd_order.py --slave 5

# === 跑 C++ ===
cd ~/admittancecontrol2jie/cpp/build
cmake .. && make -j$(nproc)
sudo timeout 20 ./admittance_control
```

# 无传感器力闭环 PI 控制 — 使用说明

## 一、原理

**不依赖外部力传感器**，直接用电机的扭矩反馈 τ_fb 估计夹爪接触力，通过 PI 闭环维持目标抓握力。

### 控制流程

```
τ_fb ─→ |abs| ─→ 扣死区 ─→ f_est
                               ↓
error = F_target - f_est
    ↓
v_raw = Kp × error + Ki × ∫error dt
    ↓
v_cmd = clamp(v_raw, ±v_max)          ← 空载时限速保护
    ↓
pos_cmd += close_direction × v_cmd × dt
    ↓
pos_cmd = clamp(pos_cmd, open_limit, close_limit)  ← 软件限位兜底
    ↓
MIT 帧: pos=pos_cmd, kp=kp_fixed, kd=kd_fixed
```

### 三个阶段

```
张开（OPEN）  →  保持张开 2s（HOLD）  →  力闭环合拢（FORCE）
   ↑                    ↑                        ↑
匀速向 open_limit      固定在张开位            PI 驱动，碰到物体自动停
```

---

## 二、运行

```bash
# 基本用法（所有参数有默认值）
sudo python3 sensorless_force_control/main_force_control.py --slave 8

# 带参数
sudo python3 sensorless_force_control/main_force_control.py \
    --slave 8 \
    --target 0.5 \
    --vmax 0.5 \
    --kp 5.0 \
    --ki 50.0
```

`Ctrl+C` 停止，自动失能。

---

## 三、全部参数说明

### 命令行一览

| 参数 | 默认值 | 单位 | 说明 |
|------|--------|------|------|
| `--iface` | can0 | — | SocketCAN 接口名 |
| `--slave` | 1 | — | 电机 slave ID |
| `--target` | 0.5 | N·m | **目标抓握力矩** |
| `--vmax` | 0.5 | rad/s | **最大合拢速度** |
| `--kp` | 5.0 | (rad/s)/(N·m) | **力 PI 比例增益** |
| `--ki` | 50.0 | (rad/s)/(N·m·s) | **力 PI 积分增益** |
| `--kp-fixed` | 15.0 | N·m/rad | MIT 内层位置刚度 |
| `--kd-fixed` | 0.3 | N·m·s/rad | MIT 内层速度阻尼 |
| `--deadzone` | 0.05 | N·m | 扭矩死区（过滤空载摩擦） |
| `--open-limit` | -1.1255 | rad | 张开位置极限 |
| `--close-limit` | 0.05 | rad | 闭合位置极限 |

### 核心参数详解

#### `--target`（目标抓握力矩）

```
夹爪在物体表面施加的稳态保持力矩。

  太小 → 夹不住，物体滑脱
  太大 → 可能损坏被夹物体

典型值：
  薄纸     0.10 ~ 0.20 N·m
  硬纸板   0.30 ~ 0.80 N·m
  硬物体   1.00 ~ 3.00 N·m
```

实际停止力矩 ≈ `--target` + `--deadzone`（因为死区在力估计中被扣除了）。

#### `--vmax`（最大合拢速度）

```
空载时夹爪的匀速合拢速度上限。

  太大 → 危险，来不及急停
  太小 → 动作太慢

建议：初次使用设 0.3 ~ 0.5 rad/s，确认安全后再调快。
```

张开阶段的速度是**硬编码的 0.5 rad/s**（文件顶部 `OPEN_SPEED`），和 `--vmax` 无关，可以独立修改代码。

#### `--kp`（力 PI 比例增益）

```
力误差 → 速度的转换系数。决定了"碰到物体后刹车有多猛"。

  Kp 太大 → 一碰就猛刹，可能反弹振荡
  Kp 太小 → 响应迟钝，碰了后慢慢减速，可能多夹一段

类比：刹车踏板的灵敏度
```

#### `--ki`（力 PI 积分增益）

```
累积力误差，消除稳态静差。

  Ki 太大 → 力会"过冲"（超过目标），然后来回振荡
  Ki 太小 → 最终保持的力可能离目标差一点（静差）

注意：空载时被 v_max 限幅，Ki 不影响速度（有抗积分饱和保护）。
```

#### `--deadzone`（扭矩死区）

```
空载时电机自身有摩擦阻力（轴承、齿轮）。低于这个值的扭矩
在力估计时视为 0。

  太大 → 小接触力被忽略，夹到轻物体检测不到
  太小 → 空载噪声被当成接触力，夹爪可能提前减速
```

#### `--close-limit` / `--open-limit`（位置极限）

```
软件硬限位，是最后一层安全兜底。

  close_limit 必须略大于机械闭合极限，给 PI 留"往前推"的空间。
  如果 close_limit 设得太保守（刚好等于机械极限），PI 还没把
  力推上去就被截断，夹不紧。
```

---

## 四、调参流程

### 第一步：确认硬件正常

```bash
sudo python3 tools/verify_dm_motor.py --slave 8
# e→使能, s→看状态, q→退出
```

确认电机有位置、力矩反馈。

### 第二步：安全空跑

```bash
sudo python3 sensorless_force_control/main_force_control.py \
    --slave 8 --target 0.3 --vmax 0.3
```

不放物体，观察夹爪张开、保持、再合拢到极限位置。确认：
- 张开速度合适
- 合拢到底后力矩会上升、pos_cmd 停住
- 无异常抖动或啸叫

### 第三步：测试夹持

放一张纸在夹爪中间，从小到大试 `--target`：

```bash
--target 0.10   # 几乎没力，纸会滑
--target 0.15   # 轻轻夹住
--target 0.25   # 稳定夹持，纸不会掉
```

找到"刚好不滑脱"的最小值，然后稍加一点余量作为最终 target。

### 第四步：调 PI 响应

如果碰到物体后**太慢停住**（软绵绵）：增大 `--kp`（如 10 → 20）

如果碰到物体后**猛刹反弹**：减小 `--kp`（如 5 → 2）

如果停住了但**力不够**（和 target 差一截）：增大 `--ki`（如 50 → 100）

如果力**过冲后来回振荡**：减小 `--ki`（如 50 → 20）

---

## 五、常见问题

| 现象 | 可能原因 | 解决 |
|------|----------|------|
| 夹爪完全不动，θ 固定在一个值 | 电机不在 MIT 模式 | 确认固件模式，用 verify 脚本测试 |
| 空载合拢到底后力矩飙很高 | 正常——撞到机械限位了 | 不放心就调小 `--close-limit` |
| 夹了物体但停不住，一直往前顶 | Kp 太小或 deadzone 太大 | 加大 `--kp`，检查 `--deadzone` |
| 夹住了但力明显不到 target | close_limit 太保守 | 稍微加大 `--close-limit` |
| 碰到物体后位置来回震荡 | Kp 太大 或 Ki 太大 | 先降 Kp，不行再降 Ki |
| 松开物体后夹爪不回到目标力 | 正常——没东西挡着，PI 又会满载推 | 手动 Ctrl+C 停止 |

---

## 六、文件结构

```
sensorless_force_control/
├── force_pi_controller.py    ← 基础设施（MIT协议 + CAN驱动 + PI控制器）
└── main_force_control.py     ← 入口脚本（参数 + 状态机 + 循环）
```

`force_pi_controller.py` 可直接被其他脚本 import 复用。

# Dynamixel 2.0 从站实现计划（控制表按 XL330-M288）

> 状态（2026-12-18）：除保护动作类外，控制表核心功能已通过 release 回归测试。
> MG996Pro 控制表、与
> XL330-M288 的差异及未实现功能见
> [MG996Pro_control_table.md](MG996Pro_control_table.md)；本文保留原始分步计划，
> 并在各步标注当前完成情况。

## 协议与硬件基础

| 项目 | 值 |
|---|---|
| 帧头 | `FF FF FD 00` |
| 指令帧 | 头4 + ID + LEN(2) + INST + PARAM... + CRC16(2) |
| 状态帧 | 头4 + ID + LEN(2) + INST(0x55) + ERR(1) + PARAM... + CRC16(2) |
| CRC16 | poly 0x8005, init 0x0000, LSB-first |
| LEN | 从 LEN 字段（2 字节）起，含 INST 与全部 PARAM；不含 ID 和 CRC |
| 总线 | USART1 半双工（PA9），4 Mbps |
| 波特率表 | 0=9600 1=57600 2=115200 3=1M 4=2M 5=3M 6=4M |

## 控制表（XL330-M288）

> 下表是 XL330-M288 的**官方初值**，用于协议兼容与对表。本工程实际使用的
  > EEPROM 默认值、RAM 增益与自定义寄存器差异见
> [MG996Pro_control_table.md](MG996Pro_control_table.md)。

### EEPROM
| 地址 | 长度 | 名称 | 初值 | 单位 |
|---|---|---|---|---|
| 0 | 2 | Model Number | 1200 | - |
| 2 | 4 | Model Information | - | - |
| 6 | 1 | Firmware Version | - | - |
| 7 | 1 | ID | 1 | - |
| 8 | 1 | Baud Rate | 1 | - |
| 9 | 1 | Return Delay Time | 250 | 2 usec |
| 10 | 1 | Drive Mode | 0 | - |
| 11 | 1 | Operating Mode | 3 | - |
| 12 | 1 | Secondary ID | 255 | - |
| 13 | 1 | Protocol Type | 2 | - |
| 20 | 4 | Homing Offset | 0 | pulse |
| 24 | 4 | Moving Threshold | 10 | 0.229 rev/min |
| 31 | 1 | Temperature Limit | 70 | degC |
| 32 | 2 | Max Voltage Limit | 70 | 0.1 V |
| 34 | 2 | Min Voltage Limit | 35 | 0.1 V |
| 36 | 2 | PWM Limit | 885 | 0.113 % |
| 38 | 2 | Current Limit | 1750 | mA |
| 44 | 4 | Velocity Limit | 445 | 0.229 rev/min |
| 48 | 4 | Max Position Limit | 4095 | pulse |
| 52 | 4 | Min Position Limit | 0 | pulse |
| 60 | 1 | Startup Configuration | 0 | - |
| 62 | 1 | PWM Slope | 140 | 1.977 mV/ms |
| 63 | 1 | Shutdown | 53 | - |

### RAM
| 地址 | 长度 | 名称 | 单位 |
|---|---|---|---|
| 64 | 1 | Torque Enable | - |
| 65 | 1 | LED | - |
| 68 | 1 | Status Return Level | - |
| 69 | 1 | Registered Instruction | - |
| 70 | 1 | Hardware Error Status | - |
| 76 | 2 | Velocity I Gain | - |
| 78 | 2 | Velocity P Gain | - |
| 80 | 2 | Position D Gain | - |
| 82 | 2 | Position I Gain | - |
| 84 | 2 | Position P Gain | - |
| 88 | 2 | Feedforward 2nd Gain | - |
| 90 | 2 | Feedforward 1st Gain | - |
| 98 | 1 | Bus Watchdog | 20 ms |
| 100 | 2 | Goal PWM | - |
| 102 | 2 | Goal Current | mA |
| 104 | 4 | Goal Velocity | 0.229 rev/min |
| 108 | 4 | Profile Acceleration | 214.577 rev/min^2 |
| 112 | 4 | Profile Velocity | 0.229 rev/min |
| 116 | 4 | Goal Position | pulse |
| 120 | 2 | Realtime Tick | 1 ms |
| 122 | 1 | Moving | - |
| 123 | 1 | Moving Status | - |
| 124 | 2 | Present PWM | - |
| 126 | 2 | Present Current | mA |
| 128 | 4 | Present Velocity | 0.229 rev/min |
| 132 | 4 | Present Position | pulse |
| 136 | 4 | Velocity Trajectory | 0.229 rev/min |
| 140 | 4 | Position Trajectory | pulse |
| 144 | 2 | Present Input Voltage | 0.1 V |
| 146 | 1 | Present Temperature | degC |
| 147 | 1 | Backup Ready | - |

## 单位换算（固件内部 -> 寄存器）

| 量 | 内部单位 | 寄存器单位 | 换算 |
|---|---|---|---|
| 位置 | deg | pulse (4096/rev) | `pulse = deg * 4096/360` |
| 速度 | rpm | 0.229 rev/min | `raw = rpm / 0.229` |
| 加速度 | rpm/s | 214.577 rev/min^2 | `raw = rpm_per_s * 60 / 214.577` |
| 电流 | mA | mA | 1:1 |
| 电压 | mV | 0.1 V | `raw = mV / 100` |
| 温度 | degC | degC | 1:1 |
| PWM | duty -1000..1000 | 0.113 % | `raw = duty * 885 / 1000` |

## 实施步骤（从常用到不常用）

### 第 1 步：协议框架 + PING + 只读寄存器（已完成）
- 帧收发、CRC16、错误码、ID 过滤
- PING(0x01)
- 只读：Model Number(0) / Model Info(2) / Firmware(6) / Protocol Type(13)
- **验证**：Dynamixel Wizard 扫描到设备，型号 1200，固件版本可读，PING 无超时

### 第 2 步：READ / WRITE + ID / 波特率（已完成）
- READ(0x02) / WRITE(0x03) 任意连续地址
- EEPROM 写保护（Torque Enable=0 才可写）
- ID(7) / Baud Rate(8) / Return Delay Time(9)
- **验证**：Wizard 改 ID 后能按新 ID 通信；改波特率后重连成功；读回生效值

### 第 3 步：位置控制最小闭环（已完成）
- Torque Enable(64) / Operating Mode(11)
- Goal Position(116) / Present Position(132)
- Goal PWM(100) / Present PWM(124)
- **验证**：Wizard 拖动目标位置，电机跟随；读回 Present Position 与实测一致

### 第 4 步：轨迹寄存器 + Moving 状态（已完成）
- Profile Velocity(112) / Profile Acceleration(108)
- Drive Mode(10) bit3（Torque On by Goal Update：写 Goal PWM/Current/Velocity/Position 自动使能）
- Moving(122) / Moving Status(123)
- Position Trajectory(140) / Velocity Trajectory(136)
- **验证**：Wizard 改 Profile Vel/Acc，观察运动形状变化；Moving 位在运动中为 1
- 说明：Moving Status(123) 当前为简化实现（bit0 运动、bit2 轨迹运行）

### 第 5 步：增益寄存器映射（已完成）
- Position P/I/D (84/82/80)
- Velocity P/I (78/76)
- Feedforward 1st/2nd (90/88)
- **验证**：Wizard 改 Position P，阶跃响应变快/振荡；改 Velocity P 观察跟随

### 第 6 步：多控制模式（已完成）
- Operating Mode：0=Current、1=Velocity、3=Position、4=Extended Position、
  5=Current-based Position、16=PWM
- Goal Velocity(104) / Present Velocity(128)
- Goal Current(102) / Present Current(126)
- 安全默认差异：切入或上电进入 Current(0) 时 Goal Current=0，进入 PWM(16) 时
  Goal PWM=0；其余模式 Goal Current/Goal PWM 仍按 Limit 作为限幅基准
- **验证**：Wizard 切模式，速度模式给目标速度并读回实际速度

### 第 7 步：限幅与保护（已实现；保护动作未纳入当前自动测试）
- Current Limit(38) / Velocity Limit(44) / PWM Limit(36)
- Temperature Limit(31) / Max/Min Voltage Limit(32/34)
- Shutdown(63) / Hardware Error Status(70)
- Present Temperature(146) / Present Input Voltage(144)
- Goal PWM/Current 写入超过对应 Limit 返回 `Data Limit`，整帧不生效；降低 Limit
  而不写 Goal 仍允许，实际输出立即按新限值收窄
- **验证**：Wizard 把 Current Limit 调小，观察 Goal Current 被限；读回温度和电压合理

### 第 8 步：回零与位置限位（已完成）
- Homing Offset(20) / Max Position Limit(48) / Min Position Limit(52)
- Moving Threshold(24)
- **验证**：设 Homing Offset 后 Present Position 偏移正确；越限时被限制

### 第 9 步：多机同步（已完成）
- SYNC_READ(0x82) / SYNC_WRITE(0x83)
- **验证**：Wizard 多机同步写目标位置
- 2026-12-27 两台 MG996Pro 实机补齐 Sync Read、Bulk Read/Write 和广播 PING；
  修复列表序号错峰、Bulk Read 条目偏移和广播 PING 冲突，详见
  [tests/multi_device_test_plan.md](../tests/multi_device_test_plan.md)。
- 同日 ID1 校准后用 Sync Write 完成两台 +100 counts 的位置同步往返；
  后续修复了 Profile 轨迹跨多圈重基准和直接 Goal 未取消旧轨迹的边界，
  修复与回归记录在上述测试计划中。

### 第 10 步：少用指令与剩余寄存器（已完成）
- REG_WRITE(0x04) / ACTION(0x05)
- FACTORY_RESET(0x06) / REBOOT(0x08)
- BULK_READ(0x92) / BULK_WRITE(0x93)
- Secondary ID(12) / Startup Configuration(60) / PWM Slope(62) / Bus Watchdog(98)
- **验证**：Wizard 逐个试
- FACTORY_RESET 已支持 0xFF / 0x01 / 0x02 三种语义，以及“广播 + 0xFF 不执行”的
  安全限制；成功后自动重启并闪灯 4 次

### 第 11 步：MG996Pro 出厂校准（项目自定义）
- 扩展指令 `0x60`：GET_STATUS / CALIBRATE / CLEAR
- 保存编码器方向反转和电流零点（ADC 中点 + 零电流整流底噪），不占控制表寄存器
- 记录独立于用户 EEPROM 备份，不改变 `Backup Ready(147)`
- 协议、持久性和工具见 [FACTORY_CALIBRATION.md](FACTORY_CALIBRATION.md)

## 验收流程

当前以自动化回归测试为主：

1. 编译 release 固件并烧录
2. 通过 CH343 串口（4 Mbps）运行 `python3 tests/ct_test.py`
   （串口可通过 `MG996PRO_PORT` 指定，默认 `/dev/ttyUSB0`）
3. 对照 [tests/ct_test_plan.md](../tests/ct_test_plan.md) 检查覆盖和结果
4. 保护动作类（过压/欠压、过温、过流/过载、Shutdown 掩码）见测试计划第 5 节，
   按需要单独验证

各步中提到的 Wizard 操作仍可作为手工可视化验证的补充。

## 当前限制

- 仅支持 Protocol 2.0，不实现 Protocol 1.0
- Drive Mode 只实现 bit0（方向反转）和 bit3（写任意 Goal Value 自动使能）；其余位仅保存
- 控制表备份使用 0xE000~0xEFFF 专用页；自定义 RAM 148~161 也随 Backup 保存
- Moving Status(123) 为简化实现
- 自动回归测试中保护动作类为 SKIP，尚未完成硬件在环验证
- 未自动覆盖项与测试缺口以 [tests/ct_test_plan.md](../tests/ct_test_plan.md) 为准
- 完整的未实现 / 简化功能清单见
  [MG996Pro_control_table.md](MG996Pro_control_table.md)

## 风险与对策

| 风险 | 对策 |
|---|---|
| 半双工方向切换延迟 | 发送完等 TC 标志再切回接收 |
| CRC 算错 | 先用手算的固定帧做单元测试 |
| EEPROM 写保护漏判 | 所有 EEPROM 地址写入前检查 Torque Enable |
| 波特率切换后失联 | 先写 Baud Rate，延时后再切，失败可断电重连 |
| Wizard 兼容性 | 优先实现 Protocol 2.0，不实现 1.0 |

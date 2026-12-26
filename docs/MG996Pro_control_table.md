# MG996Pro 舵机控制表（兼容 XL330-M288）

MG996Pro 是本项目的舵机名称。MG996Pro 的控制表地址布局和 DYNAMIXEL Protocol 2.0
交互方式与 XL330-M288 兼容，便于 Dynamixel Wizard 2.0 等工具直接加载
XL330-M288 的控制表进行调试。

- Model Number(0) = 1200：沿用 XL330-M288 的型号编号，让 Wizard 自动套用其控制表；
  这不是 MG996Pro 的独立型号编号
- Model Information(2) = 996：MG996Pro 项目标识
  - Firmware Version(6) = 编译期常量（`firmware/fw_version.h`，当前 2，范围 1~255）
- Protocol Type(13) = 2：仅支持 Protocol 2.0

参考基准：[ROBOTIS XL330-M288 e-Manual](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)

## 实现总览

- 下文控制表中的所有寄存器地址在固件中都有访问入口；默认值和部分语义与
  XL330-M288 不同，见“与 XL330-M288 的差异”和“未实现 / 简化功能”
- 支持的 Operating Mode：0（Current）、1（Velocity）、3（Position）、
  4（Extended Position）、5（Current-based Position）、16（PWM）
- 支持的协议指令：PING(0x01)、READ(0x02)、WRITE(0x03)、REG_WRITE(0x04)、
  ACTION(0x05)、FACTORY_RESET(0x06)、REBOOT(0x08)、
  CONTROL_TABLE_BACKUP(0x20)、MG_FACTORY_CAL(0x60)、SYNC_READ(0x82)、
  SYNC_WRITE(0x83)、BULK_READ(0x92)、BULK_WRITE(0x93)
- 控制表备份、Restore EEPROM、Backup Ready 和上电 RAM Restore 见
  [CONTROL_TABLE_BACKUP.md](CONTROL_TABLE_BACKUP.md)
- 出厂校准扩展指令 `0x60`（方向反转、电流零点、记录格式）见
  [FACTORY_CALIBRATION.md](FACTORY_CALIBRATION.md)
- 自动测试覆盖见 [tests/ct_test_plan.md](../tests/ct_test_plan.md) 第 4 节

## 说明

- **EEPROM 区：地址 0~63（64 字节）**，共 23 个寄存器
  - 写入要求 `Torque Enable(64) = 0`（ROM Lock）
- **RAM 区：地址 64 起**，官方表含 31 个常规寄存器，以及 Indirect Address 1..28
  （168~222）和 Indirect Data 1..28（224~251），共 87 个寄存器
  - 下表为便于阅读，Indirect 区只列出首尾项
- 表中 `Address` 是**字节地址**，`Size(Byte)` 是该寄存器的字节宽度
  （1/2/4 字节不等）。所以 EEPROM 区按裸字节存储时是 64 字节，
  这正是 EEPROM 镜像 `uint8_t ct[64]` 的由来 —— 但语义应参照本表。

## XL330-M288 控制表（地址基准）

> 下表“Initial”为 XL330-M288 的官方初值，作为兼容基准。MG996Pro 的实际初值、
> 可写范围与实现状态见后面各节。

| Address | Size | Data Name | Access | Initial | Range | Unit |
|---:|---:|---|---|---|---|---|
| 0 | 2 | Model Number **E** | R | 1,200 | - | - |
| 2 | 4 | Model Information **E** | R | - | - | - |
| 6 | 1 | Firmware Version **E** | R | 固件编译常量 | 1~255 | - |
| 7 | 1 | ID **E** | RW | 1 | 0 ~ 252 | - |
| 8 | 1 | Baud Rate **E** | RW | 1 | 0 ~ 6 | - |
| 9 | 1 | Return Delay Time **E** | RW | 250 | 0 ~ 254 | 2  [μsec ] |
| 10 | 1 | Drive Mode **E** | RW | 0 | 0 ~ 13 | - |
| 11 | 1 | Operating Mode **E** | RW | 3 | 0 ~ 16 | - |
| 12 | 1 | Secondary(Shadow) ID **E** | RW | 255 | 0 ~ 252 | - |
| 13 | 1 | Protocol Type **E** | RW | 2 | 2 ~ 22 | - |
| 20 | 4 | Homing Offset **E** | RW | 0 | -1,044,479 ~1,044,479 | 1  [pulse ] |
| 24 | 4 | Moving Threshold **E** | RW | 10 | 0 ~ 1,023 | 0.229  [rev/min] |
| 31 | 1 | Temperature Limit **E** | RW | 70 | 0 ~ 100 | 1  [°C] |
| 32 | 2 | Max Voltage Limit **E** | RW | 70 | 31 ~ 70 | 0.1  [V] |
| 34 | 2 | Min Voltage Limit **E** | RW | 35 | 31 ~ 70 | 0.1  [V] |
| 36 | 2 | PWM Limit **E** | RW | 885 | 0 ~ 885 | 0.113  [%] |
| 38 | 2 | Current Limit **E** | RW | 1,750 | 0 ~ 1,750 | 1  [mA ] |
| 44 | 4 | Velocity Limit **E** | RW | 445 | 0 ~ 2,047 | 0.229  [rev/min] |
| 48 | 4 | Max Position Limit **E** | RW | 4,095 | 0 ~ 4,095 | 1  [pulse] |
| 52 | 4 | Min Position Limit **E** | RW | 0 | 0 ~ 4,095 | 1  [pulse] |
| 60 | 1 | Startup Configuration **E** | RW | 0 | 3 | - |
| 62 | 1 | PWM Slope **E** | RW | 140 | 1 ~ 255 | 1.977 [mV/msec] |
| 63 | 1 | Shutdown **E** | RW | 53 | - | - |
| 64 | 1 | Torque Enable | RW | 0 | 0 ~ 1 | - |
| 65 | 1 | LED | RW | 0 | 0 ~ 1 | - |
| 68 | 1 | Status Return Level | RW | 2 | 0 ~ 2 | - |
| 69 | 1 | Registered Instruction | R | 0 | 0 ~ 1 | - |
| 70 | 1 | Hardware Error Status | R | 0 | - | - |
| 76 | 2 | Velocity I Gain | RW | 1,600 | 0 ~ 16,383 | - |
| 78 | 2 | Velocity P Gain | RW | 180 | 0 ~ 16,383 | - |
| 80 | 2 | Position D Gain | RW | 0 | 0 ~ 16,383 | - |
| 82 | 2 | Position I Gain | RW | 0 | 0 ~ 16,383 | - |
| 84 | 2 | Position P Gain | RW | 400 | 0 ~ 16,383 | - |
| 88 | 2 | Feedforward 2nd Gain | RW | 0 | 0 ~ 16,383 | - |
| 90 | 2 | Feedforward 1st Gain | RW | 0 | 0 ~ 16,383 | - |
| 98 | 1 | Bus Watchdog | RW | 0 | 1 ~ 127 | 20 [msec] |
| 100 | 2 | Goal PWM | RW | - | -PWM Limit(36) ~PWM Limit(36) | - |
| 102 | 2 | Goal Current | RW | - | -Current Limit(38) ~Current Limit(38) | 1 [mA] |
| 104 | 4 | Goal Velocity | RW | - | -Velocity Limit(44) ~Velocity Limit(44) | 0.229 [rev/min] |
| 108 | 4 | Profile Acceleration | RW | 0 | 0 ~ 32,767 (rev/min²) / 0 ~ 32,737 (ms) | 214.577 [rev/min²] / 1 [ms] |
| 112 | 4 | Profile Velocity | RW | 0 | 0 ~ 32,767 | 0.229 [rev/min] |
| 116 | 4 | Goal Position | RW | - | Min Position Limit(52) ~Max Position Limit(48) | 1 [pulse] |
| 120 | 2 | Realtime Tick | R | - | 0 ~ 32,767 | 1 [msec] |
| 122 | 1 | Moving | R | 0 | 0 ~ 1 | - |
| 123 | 1 | Moving Status | R | 0 | - | - |
| 124 | 2 | Present PWM | R | - | - | - |
| 126 | 2 | Present Current | R | - | - | 1 [mA] |
| 128 | 4 | Present Velocity | R | - | - | 0.229 [rev/min] |
| 132 | 4 | Present Position | R | - | - | 1 [pulse] |
| 136 | 4 | Velocity Trajectory | R | - | - | 0.229 [rev/min] |
| 140 | 4 | Position Trajectory | R | - | - | 1 [pulse] |
| 144 | 2 | Present Input Voltage | R | - | - | 0.1 [V] |
| 146 | 1 | Present Temperature | R | - | - | 1 [°C] |
| 147 | 1 | Backup Ready | R | - | 0 ~ 1 | - |
| 168 | 2 | Indirect Address 1 | RW | 224 | 64 ~ 251 | - |
| 170 | 2 | Indirect Address 2 | RW | 225 | 64 ~ 251 | - |
| 172 | 2 | Indirect Address 3 | RW | 226 | 64 ~ 251 | - |
| … | … | Indirect Address 4..25 | … | … | … | … |
| 218 | 2 | Indirect Address 26 | RW | 249 | 64 ~ 251 | - |
| 220 | 2 | Indirect Address 27 | RW | 250 | 64 ~ 251 | - |
| 222 | 2 | Indirect Address 28 | RW | 251 | 64 ~ 251 | - |
| 224 | 1 | Indirect Data 1 | RW | 0 | 0 ~ 255 | - |
| 225 | 1 | Indirect Data 2 | RW | 0 | 0 ~ 255 | - |
| 226 | 1 | Indirect Data 3 | RW | 0 | 0 ~ 255 | - |
| … | … | Indirect Data 4..25 | … | … | … | … |
| 249 | 1 | Indirect Data 26 | RW | 0 | 0 ~ 255 | - |
| 250 | 1 | Indirect Data 27 | RW | 0 | 0 ~ 255 | - |
| 251 | 1 | Indirect Data 28 | RW | 0 | 0 ~ 255 | - |

> **E** = 属于 EEPROM 区（0~63），需要 Torque OFF 才能写。

## MG996Pro 与 XL330-M288 的默认值差异

| 寄存器 | XL330-M288 初值 | MG996Pro 初值 | 原因 |
|---|---:|---:|---|
| `Model Information(2)` | - | **996** | MG996Pro 项目标识 |
| `Firmware Version(6)` | - | **固件编译常量（当前 2）** | 直接来自 `fw_version.h`，烧入工具不可写 |
| `Baud Rate(8)` | 1 (57600) | **6 (4 Mbps)** | 项目要求 4 Mbps |
| `Max Voltage Limit(32)` | 70 (7.0 V) | **85 (8.5 V)** | 硬件供电 6~8.5 V |
| `Min Voltage Limit(34)` | 35 (3.5 V) | **60 (6.0 V)** | 硬件供电 6~8.5 V |
| `Current Limit(38)` | 1750 mA | **2200 mA** | 实测 6 V 堵转 2231 mA |
| `Moving Threshold(24)` | 10 (2.29 rpm) | **13 (2.98 rpm)** | 与位置死区转速门限 3 rpm 对齐 |
| `Velocity Limit(44)` | 445 (101.9 rpm) | **1000 (229 rpm)** | 特意放宽；同时用作位置环输出速度上限，并作为速度模式 Goal Velocity(104) 的上限 |
| `PWM Slope(62)` | 140 | **0** | 默认关闭输出斜坡，避免位置环相位滞后/抖动 |
| `Velocity I/P(76/78)` | 1600 / 180 | **600 / 3000** | MG996Pro 重新整定的速度环默认增益 |
| `Position D/I/P(80/82/84)` | 0 / 0 / 400 | **50 / 200 / 800** | MG996Pro 重新整定的位置环默认增益 |

其中 `Velocity I/P` 和 `Position D/I/P` 为 RAM 区初值，其余为 EEPROM 默认值差异；
除这些外，其余可写 EEPROM 默认值与 XL330-M288 相同。

### 可写范围差异（当前固件）

| 寄存器 | XL330-M288 范围 | MG996Pro 当前可写范围 |
|---|---|---|
| `Max Voltage Limit(32)` / `Min Voltage Limit(34)` | 31 ~ 70（3.1 ~ 7.0 V） | **30 ~ 150（3.0 ~ 15.0 V）**，高字节必须为 0 |
| `Current Limit(38)` | 0 ~ 1750 mA | **0 ~ 2500 mA**；超过 2500 按 2500 生效 |

> **Flash 中的默认阈值是 `Max=85 (8.5 V)`、`Min=60 (6.0 V)`**；上表的
> `30~150 (3.0~15.0 V)` 是寄存器允许写入的范围，不是当前阈值。
> 放宽范围是为了与母线电压测量合理范围（3000~15000 mV）一致，并让 8.5 V
> 默认值可写入；MG996Pro 硬件设计供电仍为 6~8.5 V，调高压限不会改变硬件耐压能力。

## MG996Pro 与 XL330-M288 的语义差异

| 项目 | XL330-M288 | MG996Pro 当前实现 |
|---|---|---|
| `Current Limit(38)` | 用于 Torque Control 和 Current-based Position Control 的电流限值 | Torque 模式(0)的 Goal Current 不超过 Current Limit；Current-based Position(5)的电流上限为 `min(abs(Goal Current), Current Limit)`；速度/位置/PWM 模式继续作为电流上限 |
| `Velocity Limit(44)` | 速度模式 `Goal Velocity(104)` 的上限 | 除速度模式限幅外，还换算为位置环输出速度上限 |
| 增益寄存器 `76/78/80/82/84/88/90` | 各寄存器使用的内部标度不同 | 统一按 `raw / 100` 映射到内部控制增益；相同数值不代表与 XL330 有相同响应 |
| 模式切换 | Goal PWM/Current 回到 Limit，Profile Velocity/Acceleration 清零，增益按模式复位，Goal Velocity 不复位 | 进入 Current Control(0) 时 Goal Current=0；进入 PWM Control(16) 时 Goal PWM=0；另一项仍保留对应 Limit 作为限幅基准。其余模式 Goal Current/Goal PWM 仍以 Limit 为基准；Profile 清零、增益复位，Goal Velocity 不复位 |
| Drive Mode(10) bit3 `Torque On by Goal Update` | XL330：Torque Enable=0 时收到 Goal 指令会将其置 1 并执行；手册没有把 Goal 限定为 Goal Position | 任一 Goal Value（Goal PWM/Current/Velocity/Position）写入生效即触发，与 Operating Mode 无关；若配置正在落盘，自动使能会延后到落盘结束 |

> MG996Pro 额外把 `Velocity Limit(44)` 换算成 rpm 后作为位置环输出速度上限
> （`dxl_reset_goal_limits()` → `ctrl_pos_set_vmax()`），因此 Release 默认
> 位置环上限为 229 rpm；位置轨迹还会受 `Profile Velocity(112)` 限制。

> **直接输出模式安全默认**：XL330 手册写的是切模式时 Goal PWM/Goal Current
> 复位到 Limit。MG996Pro 有意对 Current Control Mode(0) 和 PWM Control Mode(16)
> 偏离这条规则：切入或上电进入 Current Control(0) 时 Goal Current 默认置 0，
> 进入 PWM Control(16) 时 Goal PWM 默认置 0；另一项仍保留对应 Limit 作为限幅。
> 这样可避免主机还没给直接目标、一使能扭矩就满电流/PWM 输出；主机需要随后写入目标。
> 其他模式中的 Goal Current/Goal PWM 是限幅值而非直接目标，仍按 Limit 复位。
>
> 速度控制模式的有效给定同样受 `Velocity Limit(44)` 限制：ROBOTIS
> [XL330-M288 e-Manual](https://docs.robotis.com/docs/dxl/model_reference/x_series/xl_series/xl330-m288/)
> 规定 `Goal Velocity(104)` 的范围为 `-Velocity Limit(44) ~ Velocity Limit(44)`，
> 且明确“Goal Velocity(104) can not exceed Velocity Limit(44)”。MG996Pro 在
> `dxl_apply_goal_velocity()` 中按当前限值做有效值钳位（Goal Velocity 寄存器
> 仍保留主机写入值），并在写 Goal Velocity、写 Velocity Limit 和切换模式时重新应用。

## 未实现 / 简化功能

| 功能 | XL330-M288 | MG996Pro 当前实现 |
|---|---|---|
| Drive Mode(10) bit2：Profile Configuration | 支持速度型 / 时间型两种 Profile | **未实现**；始终按速度型 Profile 处理，bit2 只保存不生效 |
| Profile Acceleration(108) 时间型 | 按时间（ms）解释 | **未实现**；只按 `rev/min²` 解释 |
| Fast Sync Read(0x8A) / Fast Bulk Read(0x9A) | X330 系列 Fw v46+ 支持 | **未实现** |
| Clear(0x10) | Protocol 2.0 通用指令（多圈位置复位等） | **未实现** |
| Byte Stuffing（`0xFF 0xFF 0xFD` 后插入 `0xFD`） | Protocol 2.0 要求的收发转义 | **未实现** |
| Protocol Type(13) = 20/21/22 | Experimental S.BUS / iBUS / RC-PWM | **未实现**；只支持 Protocol 2.0，写入其他值仅保存/回读 |
| Moving Status(123) | bit0 In-Position、bit1 Profile Ongoing、bit3 Following Error、bit5:4 Profile 类型 | **简化实现**：bit0 = `Moving(122)`，bit2 = 轨迹运行中；其余位未实现。bit0/bit2 的语义与官方不同 |
| Electrical Shock Error（Hardware Error / Shutdown bit4） | 支持电气冲击检测 | **未实现**；该错误位不会被置位 |

## MG996Pro 自定义寄存器

以下地址是 MG996Pro 自用的 RAM 参数/诊断项，不属于 XL330-M288 官方控制表：

| 地址 | 大小 | 内容 |
|---:|---:|---|
| 148 | 1 | 死区开关：0=关闭，1=启用，默认 1 |
| 149 | 1 | PDB 死区半宽，单位 0.01°，默认 70（0.70°），范围 0~255 |
| 150 | 1 | PHOLD 死区预紧电流幅值，单位 mA，默认 3，范围 0~255；方向固定为 HDIR=3（与误差反向） |
| 151 | 1 | PDIG 进死区电流门限，单位 mA，默认 10，范围 0~255；0=不限制 |
| 152 | 1 | PDIH 电流门限迟滞，单位 mA，默认 5，范围 0~255 |
| 153 | 1 | PILIM 位置环积分限幅，单位 %，默认 50，范围 0~100 |
| 154 | 1 | VILIM 速度环积分限幅，单位 %，默认 50，范围 0~100 |
| 155 | 1 | CILIM 电流环积分限幅，单位 %，默认 100，范围 0~100 |
| 156~157 | 2 | CUR_KP 电流环 Kp，16 位小端，单位 0.001 duty/mA，默认 2000（2.000），范围 0~10000（0~10.0） |
| 158~159 | 2 | CUR_KI 电流环 Ki，16 位小端，单位 0.1，默认 6000（600.0），范围 0~30000（0~3000.0） |
| 160~161 | 2 | CUR_LPF 电流反馈低通 α，16 位小端，单位 0.0001，默认 400（0.04），范围 100~10000（0.01~1.0） |
| 162~164 | 3 | 保留，读取为 0，写入返回 Data Range |
| 165~166 | 2 | 未经出厂方向校准和 DriveMode 反转的原始 14 位编码器角度（小端，只读） |
| 167 | 1 | OTA 触发（只写）：写 1 在整帧写入成功后关闭扭矩并复位进入 Bootloader；读回 0 |

说明：

- 148~161 是普通 RAM 参数，写入立即生效，重启后恢复编译默认值；不进入配置日志，不掉电保存。
  需要持久化时使用 [Control Table Backup](CONTROL_TABLE_BACKUP.md)（0x20）显式备份，
  并由 Startup Configuration(60) bit1 控制上电恢复。
- 149~152 是 0~255 无符号字节参数，内部控制层必须按无符号值读取，不能把 >=128 的值符号扩展为负数。
- 156~161 是 16 位小端参数，写入后立即下发到电流环；超出范围会被夹紧，
  DXL 读回与控制层实际生效值一致。Kp/Ki/α 的单位与 host_ui 参数帧 25/26/27 一致。
- 旧配置诊断（落盘结果/槽位/序号、主循环间隔、编码器 CRC 计数）已全部移除；除上表外不再有旧地址定义。
- 测试脚本的 U8 用例使用 165~166 验证 DriveMode bit0 的物理转向相反。

## MG996Pro 自定义指令：出厂校准(0x60)

不使用控制表寄存器。`GET_STATUS`、`CALIBRATE`、`CLEAR` 三个子命令分别
读取校准、采电流零点并保存、清除校准；数据放在状态包参数中。校准记录在
备份页高地址独立保存，不影响 `Backup Ready(147)`，也不进入 EEPROM 备份
payload。完整协议、校验约束、持久性和上位机用法见
[FACTORY_CALIBRATION.md](FACTORY_CALIBRATION.md)。

### 写入事务

`WRITE`、`SYNC_WRITE`、`BULK_WRITE` 和 `REG_WRITE`/`ACTION` 采用两阶段写入：

- 先收集本帧涉及的全部地址、权限、ROM Lock、取值范围和 Indirect Data 解析目标；
- 整帧全部通过后才按原顺序提交，任一字节失败则整帧不生效，不留下半写的多字节值；
- 提交前还会按整帧最终值校验 `Goal PWM(100)` 不超过 `PWM Limit(36)`、
  `Goal Current(102)` 不超过 `Current Limit(38)`；超限返回 `Data Limit(6)`，
  整帧不生效。只降低 Limit 而不写 Goal 时仍允许，提交后立即按新 Limit 收紧
  实际输出（寄存器读回保留原值）；
- `Indirect Data(224~251)` 的目标也在提交前解析，同一帧内修改 Indirect Address 会生效；
- OTA 触发（`167=1`）不是逐字节副作用，只有整帧写入成功且确实写到 167 时才执行。

上位机普通写入工具会拒绝任何覆盖地址 167 的写区间，避免 166/2 字节这类跨地址写误触发升级。

## 关于存储格式

EEPROM 区 = **地址 0~63，共 64 字节**。寄存器宽度有 1/2/4 字节三种：
- 1 字节：ID(7)、Baud(8)、Return Delay(9)、Drive Mode(10)、Op Mode(11)…
- 2 字节：Max/Min Voltage(32/34)、PWM Limit(36)、Current Limit(38)…
- 4 字节：Homing Offset(20)、Moving Threshold(24)、Velocity Limit(44)、
  Max/Min Position Limit(48/52)…

所以 EEPROM 区按裸字节 dump 存 Flash 时正好 64 字节 —— `uint8_t ct[64]`
存的是**字节镜像**，不是"每个寄存器一字节"。读写大端/小端由各寄存器的
`ct_read_le()` / `ct_write_le()` 负责，与存储层无关。

## 配置保存（Flash 追加日志）

配置保存在 `0x0800F000` 的 4KB Flash 页中，按槽位追加（`0x0800E000` 是独立的
控制表备份页，两者互不覆盖）：

- 页大小 4096 B，槽位大小 204 B，共 20 个槽位（剩余 16 B）
- 每个槽位：`magic(4) + seq(4) + crc(4) + ct[64] + ext[128]`
- `ext[128]` 预留给后续配置字段，目前保持芯片擦除态
- CH32V20x 擦除后读值为 `0xE339E339`（字），不是 `0xFFFFFFFF`；
  代码用该值判断槽位是否为空，并跳过对空白字的编程
- 保存时先写剩余字段，最后写 `magic` 作为提交标记
- 正常保存只追加一个槽位；20 个槽位写满后，下一次保存才擦除整页并从 slot 0 重新写
- 写入槽位时每个 32 位字之间会继续服务 DXL 总线，避免整条记录写入期间
  主机读回或下一条指令超时；整页擦除仍会产生一次较长停顿
- 落盘只在 Torque Enable=0 时启动；去抖期间若主机重新使能，则保留 dirty，
  等 Torque Enable=0 后再写 Flash
- 落盘期间收到 Torque Enable=1（含 Drive Mode bit3 的 Goal 自动使能）时
  本次写请求仍成功，但实际使能延后到保存结束；切模式、REBOOT、Factory Reset、
  OTA、Bus Watchdog 会取消这个延后使能请求
- 每次页擦除和每个 Flash 字编程前都会再次检查 Torque Enable，异常时强制关断输出
- 上电扫描所有槽位，取 `magic` 和校验都通过且 `seq` 最大的记录
- 不兼容旧版 `1DLX` 格式；升级到本格式后第一次启动保持默认配置

> 单页方案在“20 槽写满后的整页擦除”期间仍存在掉电丢失配置的风险；
> 追加写入过程中掉电只会丢失正在写的那一次，上一条有效记录仍可恢复。

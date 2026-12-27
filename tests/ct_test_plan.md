# MG996PRO 控制表测试计划（Release 固件）

目标：在当前 `release` 固件上，对代码已实现的控制表项和通信功能逐项测试。
**保护动作类本轮按要求跳过**；保护阈值的寄存器读写仍做基础核对，但不触发停机。

测试脚本：[`ct_test.py`](ct_test.py)

本机最终回归：**400 PASS / 0 FAIL / 7 SKIP**。唯一额外跳过项为 Y3（当时母线
7.4 V，不在 6.0~7.0 V 测试窗口）；Y3 执行时对应 **405 PASS / 0 FAIL / 6 SKIP**。
统计含 B2 备份、U9 重启回归、U10 Limit 严格校验及 U11 安全默认目标。

> 说明（2026-12-27）：上述 400 PASS 是出厂校准扩展指令（0x60）加入前的全量
> 基线。该功能加入后已用独立的
> [factory_cal_test.py](factory_cal_test.py) 做回归（**19 PASS / 0 FAIL /
> 0 SKIP**），未在本轮重跑本页的全量控制表测试：本页 B2 会创建用户备份并把
> `Backup Ready` 置 1，而本轮需要保持无用户备份状态以验证校准记录不依赖它。
> 校准测试范围、结果及后续运行方式见
> [factory_cal_test_plan.md](factory_cal_test_plan.md)。

## 1. 环境与前提

- 固件：`release`（Bootloader 安装在 0x0000，App 在 0x2100；本测试只通过 DXL 验证 App）
- 设备：ID=1，总线 4 Mbps，CH343 串口（用 `MG996PRO_PORT` 指定，默认 `/dev/ttyUSB0`）
- 上位机（MG996Pro调试）关闭，不占用串口；Dynamixel Wizard 不连接
- 电机修复后轴可自由转动；供电在 6~8.5 V 范围内
- 测试脚本运行前为默认 EEPROM/RAM 状态；结束时执行 `FACTORY_RESET`（自动重启）恢复默认

运行：

```bash
MG996PRO_PORT=/dev/ttyUSB0 python3 tests/ct_test.py
```

脚本当前使用 Linux `termios`，不修改固件；发现异常只记录。

## 2. 通用约定

1. 写帧格式：`[addr_lo, addr_hi] + data`；多字节值小端。
2. 读帧校验：0x55 头、`LEN == 4 + n`、CRC，全部通过才解析。
3. 有符号寄存器（位置/速度/Goal Position/Goal Velocity 等）按 int32/int16 解析。
4. 每个运动测试先明确 Torque Enable；写 EEPROM 时 Torque 必须为 0。
5. EEPROM 写入后 200 ms 去抖，且仅在 Torque=0 时启动 Flash 保存；Torque 打开时保留 dirty 等待关闭。保存期间 Torque Enable=1 延后到保存结束；读/写重试窗口需覆盖约 100 ms 的 CPU 停顿。
6. 运动测试只使用小电流/小角度，避免触发保护；保护动作类单独跳过。
7. 任一项 FAIL 不中断测试，继续跑完并在末尾汇总。
8. 测试结束后恢复默认：位置模式、Torque=0、Profile=0、ID=1、4 Mbps。

## 3. 测试分组

| 组 | 内容 | 判据 |
|---|---|---|
| A | 识别与协议入口：Model Number/Model Info/Firmware/Protocol、广播 PING、错误 ID | 读值正确；错误 ID 不应答 |
| B | EEPROM + RAM 默认值（全部实现项） | 与当前固件约定默认值一致 |
| B2 | Control Table Backup(0x20)、Backup Ready(147)、Startup Configuration(60) bit0/bit1、上电 RAM Restore、Restore EEPROM、Factory Reset 保留备份 | 备份/恢复内容正确；bit0/bit1 语义与 XL330 一致；Factory Reset 后备份仍可用 |
| C | ROM Lock：Torque=1 写 EEPROM | 返回 err=7；RAM 可写 |
| D | RAM 项逐项写→读→恢复（增益、FF、Profile、Goal 等） | 读回等于写入 |
| E | 位置模式基本运动 | Goal Position 到位，状态正确 |
| F | Present 量程：位置/速度/电流/电压/温度/Backup | 在合理范围 |
| G | Realtime Tick(120) | 1 ms 单位、与墙钟一致 |
| H | Moving(122) 静止/运动状态 | 静止=0；运动时按阈值置 1 |
| I | 速度模式（OpMode=1） | Goal Velocity 生效，Present Velocity 有响应 |
| J | 电流模式（OpMode=0） | Torque=0 时不误报 OL；Goal Current 生效，Present Current 有响应，300mA 持续 1s 不误报 OL |
| K | PWM 模式（OpMode=16） | Goal PWM 正/负输出正确 |
| L | REG_WRITE + ACTION + Registered Instruction(69) | 登记时不执行，ACTION 后到位；69 在登记前/后/ACTION 后为 0/1/0 |
| M | Sync Write/Read、Bulk Write/Read | 写入生效；读取数据与直接读一致 |
| N | Indirect Address/Data 1..28 | 官方默认 224..251/0、自映射数据区可作 RAM、目标范围 64~251、28 组映射全部成功 |
| O | EEPROM 持久化 + REBOOT | PWMSlope 写 50 → 重启后仍为 50；Torque RAM 清零 |
| P | FACTORY_RESET | 0xFF/0x01/0x02 语义；广播+0xFF 不执行；Status 应答；自动重启与启动 LED 4 次闪灯 |
| Q | Status Return Level(68)=0/1/2 | 0: PING 回；1: PING/READ 回、WRITE 不回；2: 全回 |
| R | Bus Watchdog(98) | 超时后 Torque 掉电、Goal 写入返回 DATA_RANGE，写 0 清除 |
| T | 常规可写 EEPROM 项逐项写→读→恢复（ID/Baud/Secondary/Startup/OpMode 由 S/U 单独测；含保护阈值寄存器，不触发保护） | 读回等于写入；不触发保护 |
| U | 高级功能：位置限位、HomingOffset、Profile/轨迹、MovingThreshold、Velocity Limit（位置环 + 速度模式钳位）、OpMode 4/5（各跨两圈 +8192）、DriveMode bit0 方向反转（原始编码器）、DriveMode bit3（电流/速度/PWM Goal 自动使能及重启保持）、Goal PWM/Current 严格 Limit、Current/PWM 模式安全默认目标、LED、StartupConfig | 各项实际行为符合代码语义 |
  | S | ID/Secondary ID/Baud Rate | ID 修改/恢复；副 ID 不回状态包、不能写 EEPROM、253~255 关闭、主 ID 优先；1 Mbps↔4 Mbps 恢复通信 |
  | W | 配置保存/重启保持 | 连续修改 MovingThreshold 并读回；保存期间 PING 不被阻塞；REBOOT 后保留最新配置 |
| X | 自定义 RAM 参数 | 148~155 字节参数、156~161 电流环 16 位参数默认值/写读回/夹紧；165~166 只读角度；167 OTA 地址只读 0；旧诊断区不可用 |
| Y | 多字节写入事务 / OTA 边界 | WRITE/SYNC/BULK/ACTION/间接写入失败不留半值；跨 167 但整帧失败的写不触发 OTA |
| Y3 | 上电电压保护不误报 | 6.0~7.0V 供电、上限 7.0V，REBOOT 后无扭矩也不应出现 VOLT(bit0) |
  | Z | 最终清理 | FACTORY_RESET 自动重启后 ID/模式/扭矩/默认值正确 |
| V | 保护动作类 | **本轮跳过**（见第 5 节） |

## 4. 控制表逐项覆盖

> M 组 `ct_test.py` 当前按单 ID 执行；双机 Sync/Bulk Read、Bulk Write、广播
> PING 等组合覆盖见 [multi_device_test_plan.md](multi_device_test_plan.md)。

> 只有固件 `dxl.c` 实际实现的标准控制表项列入；自定义寄存器 148~167 不属于 XL330
> 控制表，由 X 组验证 RAM 参数/范围校验，U8 使用 165~166 的原始编码器角度验证方向。

| 地址 | 名称 | 测试组 | 说明 |
|---:|---|---|---|
| 0 | Model Number | A/B | 1200 |
| 2 | Model Information | A | 996 (项目标识) |
  | 6 | Firmware Version | A | `firmware/fw_version.h` 编译常量（当前 2），与源码精确一致 |
| 7 | ID | B/S | 改为 2 后旧 ID 不应答，再恢复 1 |
| 8 | Baud Rate | B/S | 3(1 Mbps) 与 6(4 Mbps) 实际切换并恢复 |
| 9 | Return Delay Time | B/T | 寄存器读写；响应时延未单独计时 |
| 10 | Drive Mode | B/T/U | bit0: 0/1 相同显示目标 +512 时原始编码器位移方向相反；bit3 在电流/速度/PWM 模式写 Goal 自动使能实测，且 bit3 配置重启后仍生效 |
| 11 | Operating Mode | B/E/I/J/K/U | 0/1/3/4/5/16 六种模式均测 |
| 12 | Secondary ID | B/S | 0~252 启用，253~255 关闭；副 ID 不回状态包；副 ID 不能写 EEPROM；主 ID 优先 |
| 13 | Protocol Type | A/T | 仅 Protocol 2.0；写入值读写通过 |
| 20 | Homing Offset | B/T/U | 偏差写入后 PresentPosition 偏移；恢复 |
| 24 | Moving Threshold | B/T/U | 13 与 1023 两档对 Moving 的影响 |
| 31 | Temperature Limit | B/T | 仅寄存器读写；保护动作跳过 |
| 32/33 | Max Voltage Limit | B/T | 2 字节写 86 读回、恢复 85；写入正常 |
| 34/35 | Min Voltage Limit | B/T | 2 字节写 61 读回、恢复 60；写入正常 |
| 36/37 | PWM Limit | B/T/U10 | 作为 Goal PWM 上限并立即重新限幅；保护动作跳过 |
| 38/39 | Current Limit | B/T/U10 | 作为 Goal Current 上限并立即重新限幅；保护动作跳过 |
| 44–47 | Velocity Limit | B/T/U | 位置环速度上限（U6）；速度模式 Goal Velocity 有效值钳位（U7） |
| 48–51 | Max Position Limit | B/T/U | 单圈目标高于上限被钳位 |
| 52–55 | Min Position Limit | B/T/U | 单圈目标低于下限被钳位 |
| 60 | Startup Configuration | B/U/B2 | bit0 控制上电使能、bit1 控制上电 RAM Restore；测试 0/1/2/3 四种组合 |
| 62 | PWM Slope | B/T/O | 写入/持久化；斜坡对输出的影响未通过控制表观测 |
| 63 | Shutdown | B/T | 仅寄存器读写；掩码停机动作跳过 |
| 64 | Torque Enable | B/E/F/Q/R/U | 使能、关闭、DriveMode bit3 写 Goal 自动使能 |
| 65 | LED | B/U | 写 1/0 读回正确 |
| 68 | Status Return Level | B/Q | 0/1/2 三种语义 |
| 69 | Registered Instruction | B/L | 登记前 0，REG_WRITE 后 1，ACTION 后 0 |
| 70 | Hardware Error Status | B | 仅默认只读；保护触发/Alert 跳过 |
| 76/77 | Velocity I Gain | B/D | 写 700 读回，恢复 600 |
| 78/79 | Velocity P Gain | B/D | 写 3100 读回，恢复 3000 |
| 80/81 | Position D Gain | B/D | 写 60 读回，恢复 50 |
| 82/83 | Position I Gain | B/D | 写 210 读回，恢复 200 |
| 84/85 | Position P Gain | B/D | 写 810 读回，恢复 800 |
| 88/89 | Feedforward 2nd | B/D | 写 10 读回，恢复 0 |
| 90/91 | Feedforward 1st | B/D | 写 20 读回，恢复 0 |
| 98 | Bus Watchdog | B/R | 超时停扭矩、写 0 清除 |
| 100/101 | Goal PWM | B/D/K/U/U10/U11 | 写 300/读回；PWM 模式正负输出；bit3 自动使能；超过 PWM Limit 返回 Data Limit；切入 PWM 模式默认 0 |
| 102/103 | Goal Current | B/D/J/U/U10/U11 | 电流模式给定；模式 5 作电流限幅；bit3 自动使能；超过 Current Limit 返回 Data Limit；切入 Current 模式默认 0 |
| 104–107 | Goal Velocity | B/D/I/U | 速度模式给定；bit3 自动使能 |
| 108–111 | Profile Acceleration | B/D/U | 写入后轨迹运动 |
| 112–115 | Profile Velocity | B/D/U | 写入后轨迹运动 |
| 116–119 | Goal Position | E/L/M/N/U | 位置运动、注册写、同步/批量写、间接映射 |
| 120/121 | Realtime Tick | B/G | 1 ms 单位，与墙钟一致 |
| 122 | Moving | B/H/U | 速度阈值判定；Profile 运动与高阈值测试 |
| 123 | Moving Status | U | 运动中 bit0/bit2 |
| 124/125 | Present PWM | K | 正/负 Goal PWM 输出 |
| 126/127 | Present Current | F/J | 模式 0 电流反馈 |
| 128–131 | Present Velocity | F/I/U | 速度模式与位置限速 |
| 132–135 | Present Position | E/F/U | 运动、Homing、限位 |
| 136–139 | Velocity Trajectory | U | Profile 运动中非 0 |
| 140–143 | Position Trajectory | U | Profile 运动中读到多个中间值 |
| 144/145 | Present Input Voltage | F | 30~100 (0.1 V) |
| 146 | Present Temperature | F | 0~100 ℃ |
| 147 | Backup Ready | F/B2 | 无有效备份=0；备份后=1；Factory Reset/OTA 后仍为 1 |
| 168–222 | Indirect Address 1..28 | B/N | 官方默认 224..251；目标范围 64~251；28 组逐组写到 LED(65) |
  | 224–251 | Indirect Data 1..28 | B/N | 默认 0；自映射时可作普通 RAM；通过各 Indirect Data 写/读 LED |

### U9 Drive Mode bit3：各模式 Goal 自动使能

XL330 e-Manual 的 Drive Mode(10) bit3 描述为“收到给定命令时，若 Torque Enable=0
则切换为 1 并执行命令”，没有把范围限定成 Goal Position；手册在 Bus Watchdog
章节也把 Goal PWM(100)、Goal Current(102)、Goal Velocity(104)、Goal Position(116)
统称为 Goal Value。`ct_test.py` 的 U9 覆盖：

- 电流模式(0)：DriveMode bit3=0 写 Goal Current(102) 不使能；bit3=1 自动使能；
- 速度模式(1)：写 Goal Velocity(104) 同上；
- PWM 模式(16)：写 Goal PWM(100) 同上；
- 位置模式(3)：U5 已有的 Goal Position(116) 自动使能检查保留；
- 把 PWM 模式 + DriveMode bit3=8 保存后 REBOOT，确认寄存器读回 8、上电
  Torque=0，并且重启后写 Goal PWM 仍会自动使能（防止只恢复读回值、未恢复
  内部 `s_drive_mode`）；
- 每次切换模式/bit3 后等待配置落盘，排除 Flash 保存期间自动使能被延后导致的误判；
- U9 结束恢复到位置模式、DriveMode=0、Torque=0。

### U10 Goal PWM/Current 严格 Limit

按 XL330 控制表范围，`Goal PWM(100)` 不得超过 `PWM Limit(36)`，
`Goal Current(102)` 不得超过 `Current Limit(38)`。`ct_test.py` 的 U10 覆盖：

- `PWM Limit=300` 时写 `Goal PWM=301` 返回 `DATA_LIMIT(6)`，原值不变；
- 同帧写入 `Goal PWM=301` + 合法的 `Goal Current=600`，整帧失败且两者都不变；
- PWM Limit 从 885 降到 300 后，已有 `Goal PWM=800` 的寄存器读回仍为 800，
  但 `Present PWM` 被限制到约 300（实际输出已收窄）；
- 降 Limit 后再写 `Goal PWM=801` 返回 `DATA_LIMIT`；
- `Current Limit=500` 时写 `Goal Current=600/501` 返回 `DATA_LIMIT`，不改变原值；
- 每个 Limit 写入后恢复默认值，测试结束保持 Torque=0。

mode 0/5 的内部控制量由 `tests/limit_internal_test.py` 另外验证：

- mode 0：`Goal Current=1500`、`Current Limit` 从 2200 降到 500 后，
  `s_ref_ma` 立即从 1500 收窄到 500；抬回 2200 后回到 1500；
- mode 5：`Goal Current=600`、`Current Limit` 从 1000 降到 400 时，
  `s_vimax` 从 600 收到 400；抬回 1000 后回到 600；
- PWM 模式：Limit 885/300 时内部 `s_limit` / `s_goal_duty` 分别为 903/338。

### U11 Current/PWM 直接输出模式安全默认目标

为避免切到直接输出模式后尚未给目标就满输出，本工程有意偏离 XL330
“Goal PWM/Current 复位到 Limit”的行为：

- Current Control(0)：切入后 `Goal Current=0`，使能扭矩后 `Present Current`
  接近 0；以 Current 模式重启后仍为 0；
- PWM Control(16)：切入后 `Goal PWM=0`，使能扭矩后 `Present PWM=0`；
  以 PWM 模式重启后仍为 0；
- 其他模式中的 Goal Current/Goal PWM 仍是限幅基准，保持 Limit；
- U11 结束时恢复位置模式、DriveMode=0、Torque=0。

### U12 Profile 轨迹切换 / 多圈重基准边界

这组不是常规控制表读写，重点是位置参考坐标的一致性：

- Profile 轨迹正在运行时，写 `Profile Velocity=0` 并写新的 `Goal Position`，
  旧轨迹必须被取消，直接目标立即生效；不能继续跑旧 `s_gl`。
- `Position Control Mode(3)` 下 Torque=0 时，让转轴跨过编码器 `0/4096`
  边界（例如手动跨圈），然后设置 Profile Velocity/Goal 再使能 Torque：
  重基准后的轨迹当前位置和目标必须一起平移，不能因目标留在旧多圈坐标而
  产生整圈错误差。
- 该跨圈项需要机械可自由转动、Torque=0 且低速/限幅安全测试；当前不在
  `ct_test.py` 自动脚本内。直接目标取消已实测，完整跨圈组合及未复现说明
  见 [multi_device_test_plan.md](multi_device_test_plan.md) 的
  “Profile 轨迹 / 多圈重基准修复”一节。

### W 配置追加日志测试

- 旧配置诊断寄存器已回收，不再依赖内部槽位/序号观察日志
- 写入 MovingThreshold 并等待保存，确认读回一致
- 配置保存期间持续发送 PING，确认最大响应 < 40 ms
- 连续修改 MovingThreshold 多次（覆盖追加日志的多槽/换页路径）
- REBOOT 后确认最新配置保留，并恢复原值
- EEPROM 修改后立即 Torque Enable=1：保存应推迟到 Torque=0；关闭扭矩后保存成功
- 配置保存进行期间 Torque Enable=1：写请求成功但暂时保持关闭，保存结束后才使能
- 保存期间切模式/REBOOT/Factory Reset/OTA/Bus Watchdog 应取消延后使能

### B2 控制表备份 / RAM Restore

`ct_test.py` 在最终清理前执行 B2 组：

- 写入一组非默认 RAM 值（Velocity/Position 增益、Feedforward、Profile、
  Indirect Address、自定义 148~161 中的字段），先发错误固定值确认
  `0x20` 返回 DATA_RANGE，再发 `P1=0x01 + "CTRL"` 备份，确认应答成功且
  `Backup Ready(147)=1`；
- 修改这组 RAM 值，然后分别测试 `Startup Configuration(60)`：
  - `2`：重启恢复备份 RAM，不上电使能；
  - `3`：重启恢复备份 RAM，并使能；
  - `1`：不恢复备份 RAM（回到默认值），只使能；
  - `0`：既不恢复也不使能；
- 恢复后 DXL 读回 78/84/90/108/168/149/156/158/160，覆盖增益、FF、Profile、
  Indirect Address 和自定义参数；
- 修改 TempLimit 和 StartupConfig 后发送 `0x20` `P1=0x02 + "CTRL"`，
  确认自动重启并恢复 EEPROM 快照；
- Factory Reset 后确认 `Backup Ready=1`，再用备份恢复 EEPROM。

不在本自动脚本中执行、需单独验证的项目：

- 备份页跨 TTL OTA 保持不变（已手工验证：OTA 前后 `Backup Ready=1`）；
- 备份进行中掉电、单槽 CRC 损坏后的回退；当前实现为双槽交错 + seq/CRC；
- 整片 Flash 擦除会清除备份页（配置日志页同理），整片烧录前需另行保存配置和备份。

### Y 多字节写入事务 / OTA 边界

- WRITE 地址 32 数据 `[150,1]`：高字节越界返回 DATA_LIMIT，低字节不得写入
- SYNC_WRITE、BULK_WRITE、REG_WRITE+ACTION 用同样的半合法多字节数据，验证全部回滚
- Indirect Data 一次写两个映射目标，第二个非法时第一个目标也不能生效
- 写入地址 165/166 覆盖 167 的帧返回错误，设备仍停留在 App，不进入 Bootloader
- SYNC/BULK 覆盖 167 但含非法字节时同样不触发 OTA
- 167 字节在前、后续字节非法时同样不触发 OTA（WRITE/SYNC/BULK）

### Y2 自定义参数内部控制层实际值（需 WCH-Link）

在仅跑 `tests/ct_test.py` 之外，另用脚本验证 149~152 以及 156~161 确实进入控制层：

```bash
MG996PRO_PORT=/dev/ttyUSB0 python3 tests/ctrl_custom_internal_test.py
```

- 149~152：分别向 149(PDB)/150(PHOLD)/151(PDIG)/152(PDIH) 写入 0/127/128/200/255，
  通过 OpenOCD 读取 `s_pdb`/`s_hold_ma`/`s_db_igate`/`s_db_ighyst`，要求与写入值一致；
- 156~161：写 Kp/Ki/LPF 的常规值、上限值和越界值，读取 RAM 中的
  `s_kp`/`s_ki`/`s_lp` 浮点值，确认缩放、夹紧以及 DXL 读回都正确；
- 脚本先校验运行镜像的 App 描述页 size/CRC 与 Release ELF/bin 一致；
- 测试关闭 Torque 并保持关闭，结束后恢复 149~152 / 156~161 原值。
- 本机实测：32 PASS / 0 FAIL。

### U10 Goal PWM/Current Limit 内部控制层测试（需 WCH-Link）

```bash
MG996PRO_PORT=/dev/ttyUSB0 python3 tests/limit_internal_test.py
```

- PWM 模式：Limit 885 时写 GoalPWM=800，`s_limit`/`s_goal_duty` 为 903；
  Limit 降到 300 后立即变为 338，寄存器读回仍为 800；
- mode 0：CurrentLimit 2200 时 GoalCurrent=1500，`s_ref_ma=1500`；
  CurrentLimit 降到 500 后 `s_ref_ma` 和 `s_vimax` 都收窄到 500，恢复 2200 后
  `s_ref_ma` 回到 1500；
- mode 5：GoalCurrent=600、CurrentLimit=1000 时 `s_vimax=600`；Limit 降到 400
  后为 400，恢复 1000 后回到 600；
- 结束时恢复 Operating Mode、Drive Mode、PWM Limit、Current Limit，Torque 保持 0。
- 本机实测：13 PASS / 0 FAIL。

### Y3 上电电压保护不误报（需实际母线在 6.0~7.0V）

`ct_test.py` 在最终清理前增加此回归，验证母线电压滤波初值不会在
第一次真实 ADC 采样前触发过压锁存：

- 确认 `StartupConfig(60)=0`，Torque=0；
- 当前 `Present Input Voltage(144)` 必须在 6.0~7.0V，否则 SKIP；
- 写 `Max Voltage Limit(32)=70`、`Min Voltage Limit(34)=60`，临时确保
  `Shutdown(63)` 的 bit0 打开，等待配置落盘；
- 发送 `REBOOT(0x08)`，等待 Bootloader 窗口和 App 启动；保持 Torque=0；
- 读 `Hardware Error Status(70)`：bit0 必须为 0，且 Present Input Voltage
  仍在 6.0~7.0V；
- 结束后恢复原限值和 Shutdown 掩码。

## 5. 本轮跳过的保护动作测试

以下按用户要求 **SKIP**，不触发保护动作：

- 过流/过载保护（Hardware Error bit5，1 s 去抖）
- 过温保护（bit2，200 ms）
- 过压/欠压保护（bit0，50 ms）
- Shutdown(63) 掩码选择停机行为
- Hardware Error / Alert(bit7) 状态与状态包错误位
- 保护类温度/电压/电流阈值的保护触发

阈值寄存器本身的默认值、读写和恢复在 B/T 组覆盖。

速度模式钳位依据：ROBOTIS XL330-M288 e-Manual 的 Goal Velocity(104) 标注
`Value Range = -Velocity Limit(44) ~ Velocity Limit(44)`，并明确
“Goal Velocity(104) can not exceed Velocity Limit(44)”。
本工程在 `dxl_apply_goal_velocity()` 中对速度模式有效给定做钳位。

## 6. 已知未实现/本轮未自动测试的项

1. **Drive Mode** 只实现 bit0（方向）和 bit3（写任意 Goal Value 自动使能）；其余位仅保存。bit0 的 0/1 方向相反已用原始编码器自动验证，但绝对 CW/CCW 仍需机械基准或人工观察。
2. **PWM Slope** 斜坡对实际输出的影响无法通过控制表读数直接观测；只验证寄存器读写和持久化。
3. **Return Delay Time** 只验证寄存器读写；响应时延未单独统计。
4. **Protocol Type** 仅支持 2.0；写入寄存器值可读回，但协议栈不切换。
  5. **自定义 RAM 参数** 148~155 只验证默认值、读写和范围校验，不逐个验证其对控制环的最终效果；156~161 另由内部脚本验证实际浮点值；死区开关只验证写入/读回；165~166 原始编码器角度仅用于 U8 方向验证。
6. ID/Baud 的掉电持久化未单独重启验证；EEPROM 持久化用 PWMSlope(62) 代表项验证。
7. 控制器协议错误帧（CRC 错、未知指令、非法长度等）未作为控制表项测试。
  8. 旧配置日志诊断已移除；W 组只从外部验证多次保存、PING 响应和重启后保留最新配置，不再检查内部槽位/序号或页擦除次数；半条记录/擦除瞬间掉电恢复仍不作自动注入测试。

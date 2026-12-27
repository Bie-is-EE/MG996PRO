# 多机总线测试计划与实测结果

适用范围：两台 MG996Pro 接在同一条 TTL 总线上。本文记录协议级多机测试，
以及 ID1 校准完成后的双机位置同步运动测试。

## 实测环境

- 日期：2026-12-27
- 串口：`/dev/ttyACM0`（CH343，4 Mbps）
- 设备：ID1、ID2（ID 唯一）
- 固件：当前 Release `43,480 B`，CRC32 `0x8A9AFDBB`，Bootloader `0x0105`
- PING/Model：Model Number `1200`，Firmware Version `2`
- 协议测试时状态（当时 ID1 尚未校准）：
  - ID1：Operating Mode `3`，Torque `0`，校准无效，Backup Ready `0`，Present Position `826`
  - ID2：Operating Mode `0`，Torque `0`，校准有效且 `invert=1`，Backup Ready `0`，Present Position `289`
  - 两台 LED `0`、Indirect Address 1 原始值 `224`
- 运动测试时校准：ID1 校准有效、`invert=0`（低电流方向测试确认方向正常）；
  ID2 校准有效、`invert=1`
- 当前（轨迹修复和回归后）状态：ID1 mode `3` / Torque `0` / Goal `2895` /
  Position `2933`；ID2 mode `3` / Torque `0` / Goal `2559` / Position `2560`；
  两台校准有效、Backup Ready `0`

## 自动测试

```bash
MG996PRO_PORT=/dev/ttyACM0 python3 tests/multi_device_test.py
```

不传 `--ids` 时脚本先逐 ID 扫描当前波特率，要求恰好发现两台设备；也可以
显式指定：

```bash
MG996PRO_PORT=/dev/ttyACM0 python3 tests/multi_device_test.py --ids 1,2
```

两种运行方式本机均为 **18 PASS / 0 FAIL**，位置轨迹修复后复测仍为 18 PASS。
脚本只写 RAM 的 LED(65) 和
Indirect Address 1(168) 并在结束时恢复；不写 Torque Enable，不改模式、
波特率、EEPROM 或出厂校准。

## 用例

| 编号 | 场景 | 预期 | 结果 |
|---|---|---|---|
| MD1 | 逐 ID 扫描发现两台 | ID 唯一且都能读信息 | PASS |
| MD2 | Sync Write 同地址/长度、两个 ID 不同值 | 各自生效；广播无应答 | PASS |
| MD3 | Sync Read 两个 ID，正序 | 只收到两个状态包，顺序同输入列表 | PASS |
| MD4 | Sync Read 两个 ID，反序 | 顺序同输入列表 | PASS |
| MD5 | Bulk Write 两个 ID、不同地址/长度 | 各自生效；广播无应答 | PASS |
| MD6 | Bulk Read 两个 ID、不同地址/长度，两种顺序 | 两个状态包均完整，顺序同输入列表 | PASS |
| MD7 | Broadcast WRITE | 两台都执行；无状态应答 | PASS |
| MD8 | REG_WRITE 各 ID + Broadcast ACTION | ACTION 前不生效，ACTION 后两台同时生效；无应答 | PASS |
| MD9 | Broadcast PING | 两台都用自己 ID 应答，Model/FW 正确 | PASS |

### 标准 DynamixelSDK 复核

另用 DynamixelSDK `4.1.0` 对同一双机总线复核，结果均为 COMM_SUCCESS：

- `broadcastPing`：发现 ID `[1, 2]`，耗时约 `781 ms`（4 Mbps 下 SDK 自身
  按 3 ms/ID 分配窗口）
- `GroupSyncRead`：`[1, 2]` 和 `[2, 1]` 两种 ID 顺序均读到两个位置
- `GroupBulkRead`：ID2(146,1) + ID1(65,1) 不同地址/长度均正确

## 修复记录

本次双机测试发现并修复了三个多机总线缺陷（均在 `firmware/dxl.c`）：

1. **Sync Read / Bulk Read 错峰时间戳方向错误**
   - 旧实现把额外延时加到 16 位 TIM4 时间戳上。对 `now - ts < RDT`
     而言，未来时间戳会变成巨大的无符号差值，导致后一个 ID 反而立即发送。
   - 改成独立的 32 位 20 kHz 截止 tick；额外等待在返回延时之后生效。
   - 4 Mbps 下原公式只有几十微秒，而 DXL 指令在主循环处理，两台设备的
     处理起跑时间差可达数百微秒，仍会出现相邻 ID 包破碎/丢失。
   - 最终每个列表序号至少间隔 1 ms，并已用正序/反序重复压力测试。
2. **Bulk Read 跳过后续 ID**
   - 遍历条目时错误地按 `5 + len` 前进；Bulk Read 每项实际只有 5 字节条目头，
     没有 data。结果除第一台外其余 ID 无法匹配。
   - 改为按 5 字节前进后，两台、不同地址/长度和两种顺序均通过。
3. **Broadcast PING 多机同时应答**
   - 所有设备收到广播 PING 后在同一个 Return Delay 时刻回包，总线上直接冲突。
   - 现在按本机 ID 分配 `ID × (3 ms + PING 状态包传输时间)` 的发送时隙，
     与 DynamixelSDK 的 3 ms/ID 等待窗口预算一致。
   - 两台设备的广播 PING 应答顺序稳定，标准 SDK 可发现两台。

## 双机位置同步运动（ID1 校准后，修复前固件 43,376 B）

### 方向与安全预检

- ID1 在 Current Mode、Torque 关闭时，用 `+50 mA` 正向电流做低电流测试：
  原始角度 `165/166` 从 `3286` 降到 `3236`（原始角度递减），符合“正常磁铁
  方向”。因此 `invert=0` 是正确的，不需要重做方向校准。
- 第一次位置保持预检中，在 Torque 关闭时先写 Profile Velocity/Acceleration
  再写 Goal Position、随后直接使能，ID1 出现 16 counts 漂移并触发中止。
  由于低电流测试已确认方向正确，这一现象不是方向标志错误；进行
  `Current(0) -> Position(3)` 模式切换（取消残留轨迹并把多圈连续位置重基准）
  后，同一台设备的位置保持和点动均正常。
- 因此正式运动测试前，两台先统一执行 `0 -> 3` 模式清理；然后用
  `Profile Velocity=0` 把 Goal 直接设到当前位置，使能 Torque，确认保持后
  在 Torque 已经开启的状态下再写 `Profile Velocity=20`（约 4.58 rpm）、
  `Profile Acceleration=20`。
- 测试期间两台 Bus Watchdog 临时设为 `50`（约 1 s），持续用 Sync Read
  喂狗；结束立即关 Torque 并写回原配置。两台校准记录未修改。

> 说明：第一次预检的异常路径后续已按“残留轨迹”和“多圈重基准”两个代码
> 边界处理，见下一节。下面的参数记录保留为当时的复现与规避过程。

### 实测结果

测试配置：Profile Velocity=`20`、Profile Acceleration=`20`、位移 `+100 counts`
（约 8.8°），Goal 更新用一次 Broadcast Sync Write，位置用 Broadcast Sync Read
回读；同步采样周期约 `2.06~2.09 ms`。

| 项目 | ID1 | ID2 | 备注 |
|---|---:|---:|---|
| 起点 | 808 | 255 | 保持阶段稳定后 |
| 去程目标 | 908 | 355 | 一次 Sync Write 写入 |
| 去程终点 | 903 | 344 | 均在位置死区容差内 |
| 去程开始检测差 |  |  | 35.09 ms |
| 去程到位检测差 |  |  | 27.34 ms |
| 回程目标 | 808 | 255 | 一次 Sync Write 写入 |
| 回程终点 | 811 | 266 | 均在位置死区容差内 |
| 回程开始检测差 |  |  | 0.00 ms |
| 回程到位检测差 |  |  | 35.36 ms |

- Torque 开启后的位置保持（直接目标与 Profile 开启后）最大偏差均为 `8 counts`
  （约 0.7°，与默认位置死区半宽一致），没有持续漂移。
- 去程/回程分别约 `0.37~0.38 s`；两台由同一帧 Sync Write 更新目标，均到达
  目标死区范围内并返回。表中的“开始检测差/到位检测差”是 3 counts 运动
  阈值与 12 counts 到位阈值下的采样检测值，受齿轮背隙、死区和采样周期
  （约 2 ms）影响，不等同于通信指令发送时间差。
- 结束后两台恢复 ID1 mode `3`、ID2 mode `0`、Torque `0`、Goal `826/0`、
  Profile 全为 `0`；可见位置约 `810/249`（自由轴、Torque 已关闭）。

## Profile 轨迹 / 多圈重基准修复（2026-12-27）

### 代码改动

- `traj_shift(d_deg)`：在位置坐标重基准时同步平移轨迹规划器自己的
  `s_pos` 和 `s_gl`，避免活动轨迹的目标仍留在旧多圈坐标。
- `ctrl_pos_shift_ref()`：位置环 `s_pref`、数值微分基准 `s_pref_last` 和
  轨迹器状态一起平移，并在临界区内完成。
- `ctrl_pos_set_ref()`：直接设置位置参考前取消活动轨迹；因此
  `Profile Velocity=0` 后写 Goal Position 会立即采用直接目标，不会继续
  跑旧 Profile 的 `s_gl`。

### 回归结果

- 两台经 TTL OTA 升级到 `43,480 B` / CRC32 `0x8A9AFDBB`；OTA 后 ID/Baud/
  Operating Mode/出厂校准记录保留。目标 ID1 与 ID2 分别升级，另一台保持
  App 在线。
- 双机协议脚本再次运行：**18 PASS / 0 FAIL**。
- 修复后的双机位置同步复测通过：
  - 起点 `2894/2565`，去程目标 `2994/2665`，去程终点 `2984/2653`，
    开始检测差 `5.95 ms`、到位检测差 `3.97 ms`；
  - 回程目标 `2894/2565`，回程终点 `2902/2576`，开始检测差 `0.00 ms`、
    到位检测差 `10.62 ms`；
  - Torque 保持阶段最大偏差 `9 counts`，均在默认死区量级内。
- Profile 直接目标取消回归通过：ID1 在 Profile 惯性运动到 `2907` 时写
  `Profile Velocity=0` + `Goal=2932`，位置在 `2933` 稳定并保持 0.6 s，
  没有继续朝旧目标 `3092` 运行。
- 跨过编码器 0/4096 边界且同时存在活动轨迹的极端组合，本次没有用实物手动
  跨圈重新制造；相关两条代码路径已修复，常规 Profile/双机同步和直接目标
  取消均已回归测试。
- OTA 会清掉 RAM Goal；测试后已按 OTA 前的值恢复两台 Goal 为 `2895/2559`，
  两台保持 Torque=0（安全起见未自动重新使能）。

## 多机单台 OTA

沿用 `tests/ota_test_plan.md` 的“多机总线（单台升级）”场景，本机实测通过：

- 目标 ID1 OTA 时 ID2 保持 App；ID2 的 mode/torque/position/current/Backup
  状态前后不变
- 目标 ID2 OTA 时 ID1 保持 App；ID1 的 mode/torque/position/current/Backup
  状态前后不变
- 两台最终都运行同一 Release 镜像；ID2 的出厂校准记录在 OTA 后仍有效
- 升级前确认两台 Bus Watchdog 为 `0`，OTA 期间没有向另一台发送 DXL 指令

## 未覆盖 / 后续可补

- 跨编码器 0/4096 边界 + 活动 Profile 轨迹 + Torque 使能的极端组合尚未在
  实物上手动跨圈复现；本次已针对两条坐标/轨迹路径修复，并用直接目标取消、
  双机 Profile 同步和协议回归验证相关状态机。
- 只在无机械负载、低速 Profile 下做了一组往返；不同负载、安装方向、
  Profile Velocity 和更多往返次数的同步误差统计未做。
- Bus Watchdog 在多机下的重置范围（另一台 ID 的通信是否应喂狗）未测；
  现有实现只在本机被寻址或收到广播时重置。
- Secondary ID 与其它设备主 ID 重叠、广播 OTA 触发(167)、广播 Factory Reset
  等破坏性边界未在双机上执行。
- 大量设备（接近 253 ID）或低波特率下的 Sync/Bulk Read 时序未做压力测试。

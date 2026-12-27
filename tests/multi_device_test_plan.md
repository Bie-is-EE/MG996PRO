# 多机总线测试计划与实测结果

适用范围：两台 MG996Pro 接在同一条 TTL 总线上。本文只覆盖协议级多机行为；
双机闭环运动需要先确认两台设备的磁铁方向和电流零点校准。

## 实测环境

- 日期：2026-12-27
- 串口：`/dev/ttyACM0`（CH343，4 Mbps）
- 设备：ID1、ID2（ID 唯一）
- 固件：Release `43,376 B`，CRC32 `0xCF97DC71`，Bootloader `0x0105`
- PING/Model：Model Number `1200`，Firmware Version `2`
- 初始/结束状态：
  - ID1：Operating Mode `3`，Torque `0`，校准无效，Backup Ready `0`，Present Position `826`
  - ID2：Operating Mode `0`，Torque `0`，校准有效且 `invert=1`，Backup Ready `0`，Present Position `289`
  - 两台 LED `0`、Indirect Address 1 原始值 `224`

## 自动测试

```bash
MG996PRO_PORT=/dev/ttyACM0 python3 tests/multi_device_test.py
```

不传 `--ids` 时脚本先逐 ID 扫描当前波特率，要求恰好发现两台设备；也可以
显式指定：

```bash
MG996PRO_PORT=/dev/ttyACM0 python3 tests/multi_device_test.py --ids 1,2
```

两种运行方式本机均为 **18 PASS / 0 FAIL**。脚本只写 RAM 的 LED(65) 和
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

## 多机单台 OTA

沿用 `tests/ota_test_plan.md` 的“多机总线（单台升级）”场景，本机实测通过：

- 目标 ID1 OTA 时 ID2 保持 App；ID2 的 mode/torque/position/current/Backup
  状态前后不变
- 目标 ID2 OTA 时 ID1 保持 App；ID1 的 mode/torque/position/current/Backup
  状态前后不变
- 两台最终都运行同一 Release 镜像；ID2 的出厂校准记录在 OTA 后仍有效
- 升级前确认两台 Bus Watchdog 为 `0`，OTA 期间没有向另一台发送 DXL 指令

## 未覆盖 / 后续可补

- 两台闭环同步运动：ID1 当前校准无效（磁铁方向未知），在确认/校准 ID1
  前不启用位置、速度闭环扭矩。
- Bus Watchdog 在多机下的重置范围（另一台 ID 的通信是否应喂狗）未测；
  现有实现只在本机被寻址或收到广播时重置。
- Secondary ID 与其它设备主 ID 重叠、广播 OTA 触发(167)、广播 Factory Reset
  等破坏性边界未在双机上执行。
- 大量设备（接近 253 ID）或低波特率下的 Sync/Bulk Read 时序未做压力测试。

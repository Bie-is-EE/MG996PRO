# MG996Pro 出厂校准（DXL 扩展指令 0x60）

MG996Pro 的磁铁翻面会导致编码器方向反转，电流采样链也有零电流偏置。
出厂校准只保存两类硬件属性：

1. **编码器方向是否反转**（磁铁翻面）
2. **电流零点**（ADC 中点和零电流整流底噪）

角度零位偏移不保存、也不参与校准。校准记录不使用控制表寄存器，而是通过
厂商扩展指令 `0x60` 读取、执行和清除；指令格式见下一节。

## Flash 记录

校准记录与用户 Control Table Backup 共用 `0xE000~0xEFFF` 备份页，但使用
**互相独立的两个槽位**：

| 地址范围 | 用途 |
|---|---|
| `0x0000E000~0x0000E1FF` | 用户备份的两个 256 B 交错槽 |
| `0x0000E200~0x0000EDFF` | 预留 |
| `0x0000EE00~0x0000EFFF` | 出厂校准的两个 256 B 交错槽 |

校准槽使用独立 magic `MCAL`、格式版本 `1`、序号、flags 和 CRC32；写入时
擦除较旧槽、写入新槽并校验，另一槽保留上一份有效记录。上电选择序号最大
且 CRC 正确的记录；`CLEAR` 写入一条序号更大的无效记录，避免清除过程中
掉电后回到旧校准。

备份区扫描仍只检查前两个用户备份槽。校准记录：

- **不会**让 `Backup Ready(147)` 变成 1；
- **不会**被用户 `Control Table Backup` 或 `Restore EEPROM` 带走/覆盖；
- 在用户从未备份过的设备上也能正常保存。

`mg_cal_init()` 在启动控制环和电流 ISR 之前无条件加载记录，不依赖
`Startup Configuration(60)` bit1。

### 持久性

| 操作 | 校准记录 |
|---|---|
| 正常重启 / `REBOOT(0x08)` | 保留 |
| TTL OTA（Bootloader `0x0105` 及以上） | 保留 |
| `FACTORY_RESET(0x06)` | 保留 |
| 用户 `Control Table Backup(0x20)` / `Restore EEPROM` | 保留，且不包含在备份内容中 |
| `WCH-LinkUtility` 整片擦除、整片烧录、Debug 镜像覆盖高地址区 | 清除，需重新校准 |
| Bootloader `0x0104` 的旧 OTA（会擦到 `0xEFFF`） | 会清除 |

整片擦除会同时清除用户备份和配置日志；正式版正常 TTL OTA 不会。物理校准属于
单台硬件，刻意不放进可跨设备恢复的 EEPROM 备份 payload。

## 扩展指令 0x60

指令为单播指令；广播不执行，Secondary ID 不写 Flash。错误码使用 DXL
Protocol 2.0 的 `DATA_LENGTH(5)`、`DATA_RANGE(4)`、`ACCESS(7)`、
`RESULT_FAIL(1)`；硬件错误可能按协议叠加 Alert bit `0x80`。

ID=1 的指令帧示例（帧尾 CRC 已含在十六进制中）：

```text
GET_STATUS          FF FF FD 00 01 04 00 60 01 A4 32
CALIBRATE invert=1  FF FF FD 00 01 05 00 60 02 01 D1 2E
CALIBRATE invert=0  FF FF FD 00 01 05 00 60 02 00 D4 AE
CLEAR               FF FF FD 00 01 04 00 60 03 AB B2
```

### 读取状态：`GET_STATUS`

参数 1 字节：

| 偏移 | 值 | 含义 |
|---:|---:|---|
| 0 | `0x01` | GET_STATUS |

成功时状态包参数固定 6 字节：

| 偏移 | 宽度 | 含义 |
|---:|---:|---|
| 0 | 1 | bit0=校准有效，bit1=编码器方向反转 |
| 1 | 1 | 保留，0 |
| 2 | 2 | 电流中点 `cur_zero_q4`，小端 |
| 4 | 2 | 零电流整流底噪 `cur_zero_mag_q4`，小端 |

两个电流值均为 Q4（实际 ADC 码 = 值 / 16）。无有效记录时返回
`flags=0`、默认值 `0x8000`（2048）和 `0x0000`。

### 执行校准：`CALIBRATE`

参数 2 字节：

| 偏移 | 值 | 含义 |
|---:|---:|---|
| 0 | `0x02` | CALIBRATE |
| 1 | flags | bit0=是否把编码器方向反转；其他位必须为 0 |

执行要求：

- `Torque Enable(64) = 0`，电机静止，外部没有电流流入电机；
- 没有待落盘的配置、OTA/Factory Reset/Restore 重启请求；
- 不是广播，不是 Secondary ID。

固件先等待约 10 ms 让输出级稳定，然后采样 1024 点原始 ADC 求中点，再采样
1024 点求相对该中点的平均绝对偏差（零电流整流底噪）。中点必须在
1536~2560 ADC 码之间，底噪不得超过 64 ADC 码，否则返回 `RESULT_FAIL`，
不写入记录。

成功后：

1. 把方向标志和两个电流值写入校准槽；
2. 状态包以 6 字节校准数据应答；
3. **自动重启**，由启动流程加载新校准。

校准命令需要等待采样和 Flash 写入，主机超时应不小于 1 s；脚本使用 2 s。
由于最终会重启，主机应以重启后的 `GET_STATUS` 复核。

### 清除：`CLEAR`

参数 1 字节 `[0x03]`。要求与 CALIBRATE 相同。成功后写入无效记录、应答
`err=0`，并自动重启。重启后 `GET_STATUS` 返回 `valid=0`、方向正常、
电流零点恢复默认值。

## 电流零点的含义

电流链为 25 mΩ 低边采样、INA181A1 增益 20、REF=1.65 V。固件按
`|ADC - 中点|` 的平均值计算电流幅值，因此“零电流”同时包含：

- ADC/参考链的中点偏移；
- 零电流时由噪声整流产生的平均绝对偏差。

校准时采样的是 **Torque=0、输出级关闭、电机静止** 的状态。运行时：

```text
幅值(Q4) = mean(|ADC*16 - cur_zero_q4|) - cur_zero_mag_q4
```

结果小于 0 时钳位到 0。电流反馈和 `Present Current(126)` 的零点换算另外减掉
固定的 2048 Q4 基线，因此零电流校准后 Torque=0 时 `Present Current` 为 0
（不再残留旧公式的 2 mA 换算偏置）。

本校准只校准**零点**，不校准电流增益；也不修改过流/过载阈值。

## 编码器方向

`flags bit0=1` 时，编码器 ISR 在原始 14 位角度之后、Drive Mode bit0 之前
执行：

```c
th14 = (16384u - th14) & 0x3FFFu;
```

因此：

- 原始角度诊断寄存器 `165/166` 仍保留未经校准的原始值；
- PLL、速度、多圈累计和位置反馈都使用校准后的角度；
- `Drive Mode(10)` bit0 的电气方向反转语义保持不变，作用于校准之后；
- 不保存、不叠加角度零位偏移。

方向标志由主机/产线夹具在 CALIBRATE 时显式给出。本指令不自动转电机判定磁铁
方向；磁铁翻面的单元传 `flags=0x01`，正常方向传 `0x00`。

判定参考：本固件按“正常磁铁方向下，正向驱动时 14 位原始角度递减”设计。
在 Drive Mode bit0=0 的台架上，可用低电流正方向驱动观察 `165/166`：
原始角度递减即方向正常，递增则磁铁翻面。自动判定会带来额外的整机运动，
因此当前版本不在校准指令里自动执行。

## 上位机工具

仓库提供 [`scripts/factory_cal.py`](../scripts/factory_cal.py)：

```bash
# 只读核对校准状态、电流零点和 Backup Ready
python3 scripts/factory_cal.py --port /dev/ttyACM0 --id 1 --baud 4000000 status

# 采电流零点、保存校准并重启；磁铁翻面的单元加 --invert
python3 scripts/factory_cal.py --port /dev/ttyACM0 --id 1 --baud 4000000 \
    calibrate --invert

# 清除校准并重启
python3 scripts/factory_cal.py --port /dev/ttyACM0 --id 1 --baud 4000000 clear
```

工具会自动写 `Torque Enable(64)=0` 并回读确认，但**不能判断转轴是否被外力
转动或机械卡住**；产线夹具必须保证校准期间电机静止。每次 CALIBRATE 成功后
设备自动重启，工具会等待重新上线并再次读取状态。

## 测试

独立回归脚本 [`tests/factory_cal_test.py`](../tests/factory_cal_test.py)
覆盖状态读取、错误参数、Torque 互锁、CLEAR、重新校准、方向映射、零电流显示
和 Factory Reset 持久性。测试计划与实测结果见
[`tests/factory_cal_test_plan.md`](../tests/factory_cal_test_plan.md)。

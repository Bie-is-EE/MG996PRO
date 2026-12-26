# 控制表备份与 RAM Restore

MG996Pro 实现了 XL330 系列的 Control Table Backup 指令、Backup Ready 指示和
Startup Configuration 的 RAM Restore。可以用 Dynamixel Wizard 2.0 的
`Tool > Control Table > Backup / Restore EEPROM`，也可以用自定义脚本直接
发送 `0x20` 指令。

官方语义参考：

- [XL330 Startup Configuration(60)](https://docs.robotis.com/docs/dxl/model_reference/x_series/xl_series/xl330-m288/#startup-configuration60)
- [DYNAMIXEL Wizard Backup and Restore](https://docs.robotis.com/docs/software/dynamixel_wizard_2_0/advanced_features/#backup-and-restore)
- [Protocol 2.0 Control Table Backup(0x20)](https://docs.robotis.com/docs/dxl/protocol/protocol2/#control-table-backup-0x20)

出厂校准记录也存放在备份页的高地址保留槽，但使用独立 magic、CRC 和槽位，
不算作用户备份；格式与指令见
[FACTORY_CALIBRATION.md](FACTORY_CALIBRATION.md)。
只有校准记录、没有用户备份时，`Backup Ready(147)` 仍为 0。

## Flash 布局

| 地址 | 大小 | 用途 |
|---|---:|---|
| `0x00002100–0x0000DFFF` | 48,896 B | App 最大区域 |
| `0x0000E000–0x0000EFFF` | 4 KB | 控制表备份页，见下 |
| `0x0000F000–0x0000FFFF` | 4 KB | 配置追加日志 |

备份页内部分区：

| 地址范围 | 大小 | 用途 |
|---|---:|---|
| `0x0000E000–0x0000E1FF` | 512 B | 用户备份的两个 256 B 交错槽 |
| `0x0000E200–0x0000EDFF` | 3,072 B | 预留 |
| `0x0000EE00–0x0000EFFF` | 512 B | 出厂校准的两个 256 B 交错槽 |

备份页与配置日志分开，因此配置日志换页擦除、`FACTORY_RESET` 和 TTL OTA
都不会破坏用户备份或出厂校准记录。备份页不在 OTA 擦除范围内
（Bootloader 版本 `0x0105` 起：OTA 擦除到 `0xDFFF` 为止）。旧 Bootloader
（`0x0104`）会擦到 `0xEFFF`，因此启用备份/校准前必须先把 Bootloader 升级到
`0x0105`。

用户备份使用两个 256 B 交错槽，记录包含 magic、格式版本、序号、CRC32、固定
payload 和 84 B 保留区，总长 256 B。写入时擦除较旧槽、写入新记录并校验；
另一槽保留上一份有效备份。上电选择序号最大且 CRC 正确的记录。该扫描只针对
前两个用户备份槽，不看高地址的出厂校准槽。

> 整片 Flash 擦除（例如 WCH-Link 的整片擦除）仍可能清除备份区；正常 TTL OTA
> 以及 `FACTORY_RESET` 不会。校准记录同样会被整片擦除清除。

## 备份内容

官方备份项：

- 全部 EEPROM 区 `0~63`
- Velocity P.I Gains：`76~79`
- Position P.I.D Gains：`80~85`
- Feedforward 1st/2nd：`88~91`
- Profile Acceleration：`108~111`
- Profile Velocity：`112~115`
- Indirect Addresses 1..28：`168~223`

MG996Pro 额外把自定义 RAM 参数 `148~161` 一并写入备份，包括死区/预紧/积分限幅
以及电流环 `CUR_KP`、`CUR_KI`、`CUR_LPF`。`162~164` 保留、`165~166` 实时
编码器角度、`167` OTA 触发不备份。

不备份、不恢复：

- Goal PWM/Current/Velocity/Position
- Torque Enable(64)
- Present 值、Realtime Tick、Moving 等运行时状态
- Status Return Level(68)、Bus Watchdog(98)
- Indirect Data(224~251)（只备份 Indirect Address 映射本身）
- 出厂校准记录（方向标志、电流零点/底噪）——这是单台硬件属性，不能随
  EEPROM 备份恢复到另一台设备

不恢复 Goal 和 Torque Enable 是安全设计，避免上电后按旧目标突然动作。

## 指令

### 备份

参数为 5 字节：`P1=0x01` + 固定值 `0x43 0x54 0x52 0x4C`（ASCII `"CTRL"`）。

示例（ID=1）：

```text
FF FF FD 00 01 08 00 20 01 43 54 52 4C 16 F5
```

成功后 `Backup Ready(147)=1`。`Torque Enable(64)` 必须为 0，否则返回
`Result Fail(1)`，不会改动原有备份。

### 恢复 EEPROM

参数为 `P1=0x02` + 同样的 `"CTRL"` 固定值。成功后设备先回状态包，再把恢复后的
EEPROM 写入配置日志，随后自动重启。备份中的 ID、Baud Rate、Operating Mode、
Startup Configuration 等会随 EEPROM 一起恢复；若 ID/Baud 改变，主机需要重新扫描。
与官方 Secondary ID 规则一致，用 Secondary ID 发送 EEPROM 恢复会返回 Access Error。

### 上电恢复 RAM

`Startup Configuration(60)`：

| bit | 名称 | 作用 |
|---:|---|---|
| bit0 | Startup Torque On | 上电使能扭矩 |
| bit1 | RAM Restore | 上电恢复备份中的 RAM 项 |
| bit2~7 | 保留 | 必须为 0 |

因此：

| 值 | 恢复 RAM | 上电使能 |
|---:|---|---|
| 0 | 否 | 否 |
| 1 | 否 | 是 |
| 2 | 是 | 否 |
| 3 | 是 | 是 |

RAM 恢复在模式初始化、默认增益/Profile 复位之后、上电扭矩之前执行；恢复后重新
下发增益、前馈、Profile 和自定义参数到控制层。与 XL330 一致，RAM 恢复只在启动
时执行，运行中切换 Operating Mode 仍会按模式进行默认复位（其中 Current Control(0)
的 Goal Current、PWM Control(16) 的 Goal PWM 按安全默认归零，见控制表说明）。

只要 bit1 为 1 且备份有效，每次上电都会恢复备份值。修改 RAM 后若没有重新执行
备份，重启会回到旧备份；如需停止恢复，把 bit1 清 0。

备份无效或不存在时，bit1=1 会被忽略，设备按当前 EEPROM 默认流程启动。

## Factory Reset

`FACTORY_RESET` 只复位活动 EEPROM/RAM 和配置日志，不擦除备份区；
`Backup Ready(147)` 仍为 1。复位后的 `Startup Configuration` 为 0，所以不会自动
恢复 RAM；需要时可通过 `Restore EEPROM` 指令取回备份设置，或重新设置 bit1。

校准记录独立于 EEPROM/RAM，也不受 Control Table Backup 和 Factory Reset
影响；设备启动时始终加载。只有整片擦除或会覆盖 `0xE000~0xEFFF` 的烧录才会
清除它。详见 [FACTORY_CALIBRATION.md](FACTORY_CALIBRATION.md)。

FACTORY_RESET 的三种参数：

| 参数 | EEPROM 复位范围 |
|---:|---|
| `0xFF` | 全部 EEPROM，包括 ID 和 Baud Rate |
| `0x01` | 除 ID 外全部 EEPROM（Baud Rate 也复位） |
| `0x02` | 除 ID 和 Baud Rate 外全部 EEPROM |

注意：Dynamixel Wizard 2.0 的 `Factory Reset` 按钮按官方协议发送 `0x02`
（**保留 ID 和 Baud Rate**），因此按钮执行后这两项仍保持当前值，其他 EEPROM 项恢复默认；
这不是固件没有执行复位。需要使用完整复位（包括 ID/Baud Rate）时，应发送
`FACTORY_RESET 0xFF`。本工程的默认 ID 为 1、Baud Rate 为 4 Mbps；XL330 官方
出厂的 57600 bps 不是本工程默认值。

该行为与 [Dynamixel Wizard 2.0 手册](https://docs.robotis.com/docs/software/dynamixel/dynamixel_wizard2/)
中“Factory Reset ... (ID and Baudrate will not be reset)”的说明一致。

## 与自定义 RAM 参数的关系

148~161 平时仍是 RAM-only，写入立即生效、重启恢复默认，不进入配置日志。它们的
唯一持久化途径是显式执行 `Control Table Backup`，并在需要时通过 Startup
Configuration bit1 在启动时恢复。电流环参数缩放保持原有定义：

- `CUR_KP`：raw × 0.001，默认 2000
- `CUR_KI`：raw × 0.1，默认 6000
- `CUR_LPF`：raw × 0.0001，默认 400

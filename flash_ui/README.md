# MG996Pro 烧录上位机

独立的浏览器式 TTL 总线工具，Python 标准库 HTTP 服务 + pyserial。
用于 Release 固件的扫描、基本信息查看、MG996Pro 自定义寄存器读取、
出厂校准、原始地址读写和单台 TTL OTA 升级。

默认页签顺序：**固件升级 → 自定义寄存器 → 出厂校准 → 原始地址**。

它**不调用 WCH-Link / OpenOCD**；WCH-Link 一次性烧录合并 HEX 仍使用
`scripts/debug.sh` 或 WCH-LinkUtility。

## 1. 运行

需要 Python 3.9+ 和 `pyserial`：

```bash
python3 -m pip install -r flash_ui/requirements.txt

# 前台运行（默认 8082）
python3 flash_ui/flash_server.py --port 8082

# 或后台运行
bash flash_ui/start.sh 8082
```

浏览器打开 `http://127.0.0.1:8082`。服务只监听 `127.0.0.1`。

Windows 上安装 Python 和 pyserial 后，可直接运行 `flash_ui\start.bat`
（或 `python flash_ui\flash_server.py --port 8082`）；启动后会自动打开浏览器。
当前未提供打包好的 exe。

更新 `flash_ui` 代码后必须重启后端进程（`bash flash_ui/start.sh 8082` 会先结束旧实例）；
只刷新浏览器不会让 Python 进程加载新代码。页面会通过 `/api/health` 检查后台版本，
发现页面/后台不匹配时会显示重启提示。

Linux 串口权限见仓库根目录 `README.md` 的 udev 规则部分。
运行本工具或 Dynamixel Wizard 时，不要同时打开同一个串口。

## 2. 功能

### 2.1 扫描与基本信息

- 选择 TTL 串口，勾选一个或多个波特率，设置 ID 范围后扫描。
- 逐 ID 发送 DXL Protocol 2.0 READ（地址 0，长度 9）；
  不会写入 EEPROM 或触发动作。默认只勾选 4 Mbps，可手动勾选其它波特率。
- 列表显示：ID、波特率、型号、Model Info、**Firmware Version**。
- 基本信息区显示：型号、Model Number、Model Information、ID、波特率、
  波特率索引和醒目的 **Firmware Version**。
  - `Firmware Version(6)` 直接来自 App 编译常量
    `firmware/fw_version.h` 的 `MG_FW_VERSION`。

### 2.2 自定义寄存器

一次读取地址 148–167 共 20 字节；页面地址使用十进制显示，同时提供 148–161 参数的写入表单：

| 地址 | 名称 |
|---:|---|
| 148 | 死区开关（0/1，默认 1） |
| 149 | PDB 死区半宽（原始值 ×0.01°，默认 70） |
| 150 | PHOLD 预紧电流幅值（mA，默认 3；HDIR 固定为 3） |
| 151 | PDIG 电流门限（mA，默认 10；0=不限制） |
| 152 | PDIH 门限迟滞（mA，默认 5） |
| 153 | PILIM 位置积分限幅（%，默认 50） |
| 154 | VILIM 速度积分限幅（%，默认 50） |
| 155 | CILIM 电流积分限幅（%，默认 100） |
| 156–157 | CUR_KP 电流环 Kp（raw×0.001，默认 2000=2.000，范围 0~10000） |
| 158–159 | CUR_KI 电流环 Ki（raw×0.1，默认 6000=600.0，范围 0~30000） |
| 160–161 | CUR_LPF 电流反馈低通 α（raw×0.0001，默认 400=0.04，范围 100~10000） |
| 162–164 | 保留 |
| 165–166 | DriveMode 反转前原始编码器角度（只读，小端） |
| 167 | OTA 触发（读 0；写 1 进入 Bootloader） |

148–161 是普通 RAM 参数，写入立即生效，重启后恢复默认；不进入配置日志。
电流环参数超出范围时由控制层夹紧，DXL 读回与控制层实际值一致。
设置标准控制表请使用“原始地址”页。

### 2.3 出厂校准

第三个页签操作 MG996Pro 的出厂校准扩展指令 `0x60`，不占用控制表寄存器：

- 先选择设备并点击“读取校准状态”，显示：校准记录是否有效、编码器方向、
  电流零点（ADC/Q4）、零电流整流底噪、Torque Enable(64)、Backup Ready(147)。
- 方向复选框会按当前记录初始化；磁铁翻面的设备勾选“编码器方向反转”。
- 点击“采集电流零点并保存”时，工具会先关闭 Torque，要求操作者确认电机静止，
  然后采集当前 ADC 中点和零电流整流底噪，保存记录并自动重启设备。页面会等待
  重启后再次读取状态。
- 工具**不会主动转电机**，也不会自动判断磁铁是否翻面；需要由操作者/夹具确认方向。
  不保存角度零位偏移；只校准电流零点，不校准增益。
- “清除校准”会先要求确认，随后清除记录、自动重启；清除后方向恢复“正常”，
  磁铁翻面的设备必须重新校准。
- 校准记录位于备份页高地址独立槽，不影响 `Backup Ready`；OTA 和 Factory Reset
  保留。完整协议与记录格式见
  [../docs/FACTORY_CALIBRATION.md](../docs/FACTORY_CALIBRATION.md)。

### 2.4 原始地址读写

- 地址 0–255，长度 1/2/4 字节，支持十进制和 `0x` 十六进制输入。
- 写 EEPROM 区（地址 < 64）前，工具会读取 Torque Enable(64)；
  扭矩未关闭时拒绝写入。
  - 任何覆盖地址 167 的写区间都被禁止（例如 166/2 字节），必须从“固件升级”页触发，避免误入 Bootloader。
  - 普通写入超时后工具会临时切到 1 Mbps 探测 Bootloader HELLO；若发现设备已进入升级模式，
    会提示并停止重试普通 DXL 写。
- 修改 ID/波特率后设备地址会变化，需要重新扫描。

### 2.5 固件升级

选择 Release `.bin`；工具不提供版本输入框，也不读取或写入镜像版本。
App 版本由固件编译常量决定，烧入工具不能修改。烧入前会检查 `0x2100` 入口指令和
向量表布局，Bootloader、Debug、普通数据等明显错误的文件会在触发前被拒绝。流程：

1. App 运行中默认先用 DXL 写地址 167=1 触发 Bootloader；
2. Bootloader 固定 1 Mbps；后台显示擦除、发送、校验、重启进度和日志；
3. 升级成功后重新读取设备信息，界面立即显示新的 Firmware Version。

如果 App 已损坏或上一次升级中断，勾选“直接连接 Bootloader”跳过 DXL 触发。
工具会等待 8 秒寻找 Bootloader；如果 App 仍在运行但需要救援，先开始升级，再在
等待期间复位/上电设备，Bootloader 会在每次正常复位后的 500 ms 救援窗口内响应。
入口无效的 App 会直接停在 Bootloader，不再需要抢这个窗口。

**多机总线注意：** Bootloader 无 ID 寻址，只允许目标舵机进入 Bootloader；
其它设备可以留在总线上继续运行 App，但应关闭它们的 Bus Watchdog、暂停其它 DXL
主站，并保证没有第二台设备停在 Bootloader。Bootloader 自身仍只能用 WCH-Link 更新。

## 3. 页面/文件

- `flash_server.py`：HTTP API、任务锁、扫描/OTA 后台线程
- `flash_core.py`：DXL 扫描、寄存器读写、OTA 调用
- `page.html`：内嵌 CSS/JS 的离线页面
- `scripts/ota.py`：OTA Bootloader 协议（命令行和本工具共用）

主要 API：

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/ports` | 枚举串口 |
| GET | `/api/health` | 页面前后端版本握手 |
| POST | `/api/scan` | 开始扫描 |
| GET | `/api/scan` | 扫描状态/结果 |
| POST | `/api/scan/cancel` | 取消扫描 |
| POST | `/api/info` | 读取基本信息 |
| POST | `/api/custom/read` | 读取 148–167 |
| POST | `/api/calibration/read` | 读取出厂校准状态与电流零点 |
| POST | `/api/calibration/calibrate` | 关闭 Torque、采电流零点、保存并自动重启 |
| POST | `/api/calibration/clear` | 清除校准、自动重启 |
| POST | `/api/raw/read` | 原始地址读取 |
| POST | `/api/raw/write` | 原始地址写入 |
| POST | `/api/ota` | 开始单台 OTA |
| GET | `/api/ota` | OTA 状态/进度/日志 |

## 4. 说明

- 只支持 Protocol 2.0 设备；扫描不写控制表。
- 页面默认使用 4 Mbps；扫描所有波特率/完整 ID 范围时耗时较长，可取消。
- 没有 A/B 自动回退；OTA 失败后用“直接连接 Bootloader”重发。入口/向量表无效的
  App 会停在 Bootloader，可直接重连修复。
- 版本号由 `firmware/fw_version.h` 的 `MG_FW_VERSION` 定义，范围 1–255，
  直接作为 DXL Firmware Version(6)；OTA 协议不携带版本，烧入工具不能修改。
- Bootloader 固定 1 Mbps；旧 4 Mbps Bootloader 不兼容，需要先用 WCH-Link
  重烧 Bootloader，合并 HEX 已包含。

测试步骤见 [`../tests/flash_ui_test_plan.md`](../tests/flash_ui_test_plan.md)。

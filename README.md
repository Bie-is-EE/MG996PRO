# MG996PRO

MG996PRO 是一套基于 MG996R 改装而来的超低成本 Dynamixel 协议 TTL 总线舵机项目。

- MCU：CH32V203F8U6（RISC-V RV32IMAC，64 KB Flash / 20 KB SRAM，当前固件运行于 144 MHz HSI）
- 电机驱动：AT8236，20 kHz 中心对齐 PWM
- 感知：MT6701 磁编码器、INA181 + 25 mΩ 低边电流采样、NTC 温度、母线电压
- 总线：USART1 半双工 TTL（PA9 + PB11 方向控制），最高 4 Mbps
- 工具链：xPack riscv-none-elf-gcc 12.2.0-1 + WCH 官方 SDK

> 当前硬件版本：**V1.0**（2026-12-17，见 [`hardware/V1.0/README.md`](hardware/V1.0/README.md)）。
> 固件提供调试版（遥测/整定）与正式版（Dynamixel 2.0 从站）两种构建。
> 控制表、协议和硬件测试说明见 [docs/](docs/) 与 [tests/](tests/)。

---

## 介绍视频

[【28块钱！手搓穷鬼总线电机——MG996Pro】](https://www.bilibili.com/video/BV16MC6z3E95/)

## 主要特性

- **四类控制模式**（`#MD=0..3`）：直接占空比、电流闭环、速度闭环、位置闭环
- **三环串级控制**：10 kHz 电流环 → 速度环 → 位置环，带位置积分死区、死区保持、增益归一化和力矩关闭/故障时高阻滑行
- **完整的测量链**：ADC 连续采样 + DMA 窗口平均、NTC 温度、母线电压、14 位磁编码器和二阶 PLL 测速
- **Dynamixel Protocol 2.0 从站**（正式版）：按 XL330-M288 控制表实现常用寄存器（含 Profile 轨迹、Homing、限位、Sync/Bulk、Factory Reset 等），Model Number = 1200
- **TTL 在线升级（正式版）**：8 KB 常驻 Bootloader + 单 App 槽；App 内通过 DXL 触发，Bootloader 用 1 Mbps 轻量裸协议和 WCH 快速页编程写入；烧入前检查 App 入口/向量表，每次正常复位留 500 ms 救援窗口；固件版本由编译常量定义
- **MG996Pro调试**（`host_ui/`）：Python 标准库 HTTP 服务 + pyserial + 内嵌浏览器页面；支持 Linux / Windows，可打包成 Windows exe；支持实时曲线、参数整定、阶跃测试、带宽扫频、突发采集示波器、总线压测
- **烧录/DXL 上位机**（`flash_ui/`）：多舵机扫描与固件版本显示、MG996Pro 自定义寄存器读取、出厂校准、原始地址读写、单台 TTL OTA
- **调试遥测**（调试版）：14 字节主帧约 4.6 kHz（遥测节拍 20 kHz），USB 串口 4 Mbps，可同时观察滤波后电流与原始采样
- **保护**：默认电流限幅 2200 mA、温度保护 70 °C、过流/过温保护；力矩关闭时高阻滑行
- **出厂校准**：烧录上位机第 3 页通过 DXL 扩展指令 `0x60` 读取/采集/清除磁铁方向反转
  和电流零点/零电流整流底噪；记录独立于控制表 EEPROM，OTA 与 `FACTORY_RESET` 保留，
  不改变 `Backup Ready`
- **开发脚本**：工具链/SDK/OpenOCD 安装、烧写、串口抓包、总线回环、控制表测试

---

## 仓库结构

| 路径 | 内容 |
|---|---|
| [`firmware/`](firmware/) | 固件工程、`Makefile`、应用层与控制层源码 |
| [`hardware/V1.0/`](hardware/V1.0/) | 当前版本硬件说明、原理图 PDF、结构件 STEP 与开源平台链接 |
| [`host_ui/`](host_ui/) | MG996Pro调试及使用说明 |
| [`flash_ui/`](flash_ui/) | 烧录/DXL 浏览器上位机：扫描、自定义寄存器、出厂校准、OTA |
| [`scripts/`](scripts/) | 环境安装、烧写、调试、总线工具脚本 |
| [`tools/`](tools/) | WCH-LinkE / CH343 的 udev 权限规则 |
| [`docs/`](docs/) | 设计说明、MG996Pro 控制表、调试协议与中断优化记录 |
| [`tests/`](tests/) | 控制表测试计划与自动测试脚本 |

以下依赖**不随仓库提交**，由脚本下载或生成：

- `sdk/ch32v20x/`：WCH 官方 SDK/EVT（`scripts/install-sdk.sh`）
- `tools/xpack-riscv-none-elf-gcc-12.2.0-1/`：工具链（`scripts/install-toolchain.sh`）
- `tools/wch-openocd/`、`tools/openocd-wch/`：OpenOCD 源码与产物（`scripts/build-openocd.sh`）
- `firmware/build/`：编译产物

---

## 快速开始

### 1. 获取代码与依赖

在 Ubuntu 24.04 上开发与测试。建议先安装基础构建依赖：

```bash
sudo apt install -y build-essential git make curl tar python3 \
    autoconf automake libtool libtool-bin pkg-config texinfo libusb-1.0-0-dev
```

克隆仓库后：

```bash
git clone https://github.com/Bie-is-EE/MG996PRO.git MG996PRO
cd MG996PRO

# 如需代理，下载脚本支持 PROXY 环境变量
# export PROXY=http://127.0.0.1:7890

scripts/install-toolchain.sh   # xPack riscv-none-elf-gcc 12.2.0-1
scripts/install-sdk.sh         # WCH ch32v20x SDK
scripts/build-openocd.sh       # 可选：Linux 下烧写/调试所需的 OpenOCD
source scripts/env.sh
```

### 2. 编译

```bash
source scripts/env.sh

# 调试版（默认，带遥测和 MG996Pro调试支持）
make -C firmware

# 正式版（Dynamixel 2.0 从站）
make -C firmware MODE=release

# 构建后检查：工具链属性、HPE 关闭、naked/WCH 残留、每个 IRQHandler 的序言与 mret
scripts/check-interrupt-attr.sh

# 查看体积
make -C firmware size
```

> xPack GCC 不支持 `WCH-Interrupt-fast`；本项目采用“关闭 HPE（INTSYSCR=0x1）+
> 标准 `interrupt()`”的方案。检查脚本会实际反汇编构建产物中的每个
> `*_IRQHandler`，确认有寄存器保存序言和 `mret`，并检查工程内没有 `naked`、
> `WCH-Interrupt-fast` 或 HPE 残留；检查不通过时以非 0 退出。

| 构建 | 命令 | 产物 | USART1 用途 |
|---|---|---|---|
| 调试版 | `make -C firmware` | `firmware/build/firmware_debug.{elf,hex,bin}` | 遥测数据流 + `#` 文本命令 |
| 正式版 | `make -C firmware MODE=release` | `firmware/build/release/firmware_release.{elf,hex,bin}` | Dynamixel 2.0 从站总线 |
| Bootloader | 随上述构建一起生成 | `firmware/build/bootloader/bootloader.{elf,hex,bin}` | App 升级时临时占用 USART1 |
| 合并 HEX | `make -C firmware MODE=release` | `firmware/build/release/bootloader_plus_release.hex` | 首次一次性烧 Bootloader+描述页+Release App |

`firmware/startup_ch32v20x_D6.S` 是 App 的启动文件（工程内副本，已关闭 HPE、INTSYSCR=0x1），**不要改回引用 SDK 里的版本**。修改中断处理函数后，务必运行 `scripts/check-interrupt-attr.sh` 确认保存序言和 `mret`；不要使用 `naked` 或 `WCH-Interrupt-fast` 属性。Bootloader 使用单独的 `firmware/boot_startup_ch32v20x_D6.S`，把主程序保持在 Machine 模式以便直接跳转到 App；两份启动文件不要合并。

### 3. 烧写与调试

USB 权限规则：

```bash
sudo cp tools/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

重新插拔调试器后，使用 WCH-LinkE/兼容适配器 + OpenOCD：

```bash
source scripts/env.sh
export OPENOCD_BIN=$MG_ROOT/tools/openocd-wch/bin/openocd

scripts/debug.sh flash firmware/build/firmware_debug.elf          # 调试版
scripts/debug.sh gdb   firmware/build/firmware_debug.elf
```

正式版不是直接烧到 0 地址运行的：需要先烧 Bootloader，再通过 TTL OTA 写入 `firmware_release.bin`。详见[第 6 节](#6-ttl-ota-升级)和 [docs/OTA.md](docs/OTA.md)。

接线（CH32V20x）：

| 调试器 | 目标板 |
|---|---|
| 3V3 | VDD（3.3 V） |
| GND | GND |
| SWDIO | PA13 |
| SWCLK | PA14 |
| 5V | 悬空，**不要接 VDD** |

### 4. 启动 MG996Pro调试

MG996Pro调试**只支持调试版固件**，支持 Linux / Windows，串口层使用 `pyserial`：

```bash
# Linux：安装依赖后启动
python3 -m pip install -r host_ui/requirements.txt
bash host_ui/start.sh 8081
# 浏览器打开 http://127.0.0.1:8081

# Windows：运行打包的 MG996Pro调试.exe，或在 Windows 上构建
# host_ui\build_exe.bat -> host_ui\dist\MG996Pro调试.exe
```

页面顶部选择遥测口与命令口，点击连接即可查看电流/角度/占空比/温度曲线、调节参数、做阶跃测试和扫频。串口权限不足时，可安装 `tools/*.rules`，或把用户加入 `dialout` 组。

遥测口是 CH343 USB 串口（默认 4 Mbps），命令口是 WCH-Link 虚拟串口（115200）。详见 [host_ui/README.md](host_ui/README.md) 和 [docs/host_ui.md](docs/host_ui.md)。

### 5. Dynamixel 总线模式

正式版固件把 USART1 作为 Dynamixel Protocol 2.0 从站总线（4 Mbps、半双工）。当前实现采用 XL330-M288 控制表的地址布局，Model Number 为 1200；与 XL330 的差异和未实现项见：

- [docs/MG996Pro_control_table.md](docs/MG996Pro_control_table.md)
- [docs/DYNAMIXEL_PLAN.md](docs/DYNAMIXEL_PLAN.md)
- [docs/CONTROL_TABLE_BACKUP.md](docs/CONTROL_TABLE_BACKUP.md)

只读 Ping / 总线扫描可使用 Dynamixel Wizard 2.0；完整控制表回归测试见
[tests/ct_test.py](tests/ct_test.py)（需要烧录 release 固件，并通过环境变量
`MG996PRO_PORT` 指定实际串口，默认 `/dev/ttyUSB0`）。

### 6. TTL OTA 升级

正式版采用 8 KB 常驻 Bootloader + 单 App 槽，App 从 `0x2100` 开始；OTA 不动
`0x0800E000` 的控制表备份页（含出厂校准槽）和 `0x0800F000` 的配置追加日志。
备份/RAM Restore
见 [docs/CONTROL_TABLE_BACKUP.md](docs/CONTROL_TABLE_BACKUP.md)。App 通过 DXL
写 RAM 地址 `167=1` 触发升级，
Bootloader 固定使用 1 Mbps 轻量裸帧协议；版本号由 `firmware/fw_version.h`
的编译常量定义，OTA 协议不传输 App 版本，烧入工具也不能修改版本号。
Release App 当前版本为 2。烧入前会检查 App 入口指令和向量表布局；
Bootloader 每次正常复位会留 500 ms 救援窗口，窗口内收到合法 HELLO 就留在
OTA，因此误选明显错误镜像之外、运行后卡死的 App 也能通过 TTL 恢复。
Bootloader 跳转前会关闭 USART1/DMA1_Channel5/TIM2，App 启动早期再防御性复位，
避免 Bootloader 的循环 RX DMA 在 App 初始化期间写入已复用的 RAM。

```bash
# 首次安装：一次性烧 Bootloader + 合法描述页 + Release App
scripts/debug.sh flash firmware/build/release/bootloader_plus_release.hex

# 日常升级：App 运行中，工具先用 DXL 地址 167 触发复位
python3 scripts/ota.py --port /dev/ttyACM0 \
    --image firmware/build/release/firmware_release.bin

# 救援：先启动命令，再复位/上电设备，等待 Bootloader 的救援窗口
python3 scripts/ota.py --port /dev/ttyACM0 --no-trigger \
    --image firmware/build/release/firmware_release.bin
```

限制：

- 单槽、无 A/B；更新中断后需要上位机重新发送，不会自动回退旧 App
- 仅 Release 支持 OTA；Debug 仍直接烧 `0x00000000`，会覆盖 Bootloader
- Bootloader 无 ID 寻址；单台升级时其它设备可留在总线上运行 App，但必须保证只有目标处于 Bootloader、关闭其它设备的 Bus Watchdog、暂停其它 DXL 主站
- 无签名/加密，不防降级；入口检查也不能证明运行期不会跑飞
- Bootloader 自身更新仍需 WCH-Link
- 首次安装或部分 OpenOCD 烧写流程可能擦除配置页，正常 OTA 不会

完整布局、描述页格式、协议、恢复流程和限制见 [docs/OTA.md](docs/OTA.md)。

### 7. 烧录/DXL 上位机

独立的浏览器式工具位于 [`flash_ui/`](flash_ui/README.md)：
支持多波特率/多 ID 扫描，显示 ID、型号、Model Info 和固件版本，读取
MG996Pro 自定义寄存器（148–167，含死区/RAM 参数）、原始地址读写，以及单台 TTL OTA。
默认第一页是固件升级；工具不设置也不推断镜像版本，升级后通过 DXL 寄存器 6
读取设备固件版本。当前 Release 固件版本为 2。

```bash
python3 -m pip install -r flash_ui/requirements.txt
bash flash_ui/start.sh 8082
# 浏览器打开 http://127.0.0.1:8082
```

当前 Bootloader 无 ID 寻址，只允许目标设备进入 Bootloader；其它设备可保持 App，
但需关闭其 Bus Watchdog 并暂停其它 DXL 主站。该工具不集成 WCH-Link/OpenOCD 烧写。

---

## 硬件

当前版本 V1.0（2026-12-17）：

- [主板原理图 SCH_Schematic1_2026-12-17.pdf](hardware/V1.0/SCH_Schematic1_2026-12-17.pdf)
- [驱动子板原理图 SCH_Schematic2_2026-12-17.pdf](hardware/V1.0/SCH_Schematic2_2026-12-17.pdf)
- [硬件说明与结构件 STEP 文件](hardware/V1.0/README.md)
- [立创开源平台：MG996Pro V1.0 硬件工程](https://oshwhub.com/bie_bw/project_atoyfmsj)
- [MakerWorld：MG996Pro 结构件模型](https://makerworld.com.cn/zh/models/3505558-qiong-gui-zong-xian-duo-ji-mg996pro#profileId-4169420)

主要器件：

| 功能 | 器件 |
|---|---|
| 主控 | CH32V203F8U6 |
| 位置反馈 | MT6701 |
| 电机驱动 | AT8236 |
| 电流采样 | INA181 + 25 mΩ 低边分流 |
| 总线收发 | SN74LVC1T45 |
| 电源 | SL7550-3 |

主要引脚（以当前固件为准）：

| 功能 | 引脚 |
|---|---|
| 心跳 LED | PA8 |
| 电流采样 | PA0 / ADC0 |
| 母线电压 | PA1 / ADC1 |
| NTC 温度 | PA7 / ADC7 |
| MT6701 | SPI1：PA4 CS、PA5 SCK、PA6 MISO |
| 电机 PWM | PB0 / PB1（TIM3_CH3/CH4） |
| TTL 总线 | PA9（USART1）+ PB11（方向） |
| 调试串口 | USART2（115200，经 WCH-Link CDC） |
| SWD | PA13 / PA14 |

V1.0 之前的原理图不在当前公开仓库中。

---

## 测试与诊断

- [tests/ct_test_plan.md](tests/ct_test_plan.md)：控制表逐项测试计划（保护动作类本轮跳过）
- [tests/ct_test.py](tests/ct_test.py)：自动测试脚本（需要连接实机，用 `MG996PRO_PORT` 指定串口）
- [tests/factory_cal_test_plan.md](tests/factory_cal_test_plan.md)：出厂校准测试计划与实测结果
- [tests/factory_cal_test.py](tests/factory_cal_test.py)：出厂校准回归脚本（无需用户备份槽）
- [tests/multi_device_test_plan.md](tests/multi_device_test_plan.md)：双机总线测试计划与实测结果
- [tests/multi_device_test.py](tests/multi_device_test.py)：双机 Sync/Bulk/广播回归脚本（只写 RAM 并恢复）
- [tests/limit_internal_test.py](tests/limit_internal_test.py)：Limit 内部控制量验证（需要 WCH-Link/OpenOCD）
- [tests/ctrl_custom_internal_test.py](tests/ctrl_custom_internal_test.py)：自定义 RAM 参数下发验证（需要 WCH-Link/OpenOCD）
- [tests/ota_test_plan.md](tests/ota_test_plan.md)：Bootloader/TTL OTA 测试计划
- [tests/flash_ui_test_plan.md](tests/flash_ui_test_plan.md)：烧录/DXL 浏览器上位机测试计划
- [scripts/bus-echo-test.py](scripts/bus-echo-test.py)：TTL 总线回环测试
- [scripts/sniff-bus.py](scripts/sniff-bus.py)：双串口同时在总线上抓包
- [scripts/read-serial.py](scripts/read-serial.py)：读取 WCH-Link 虚拟串口日志

调试版和正式版的 USART1 用途不同，烧写前请确认当前固件版本。

---

## 已知限制

- 仓库内提供 V1.0 原理图 PDF 和结构件 STEP 文件；完整硬件工程（工程文件、BOM、Gerber 等，具体以平台页面为准）见立创开源平台：[MG996Pro V1.0 硬件工程](https://oshwhub.com/bie_bw/project_atoyfmsj)，3D 打印模型见 MakerWorld：[MG996Pro 结构件模型](https://makerworld.com.cn/zh/models/3505558-qiong-gui-zong-xian-duo-ji-mg996pro#profileId-4169420)
- 只有一个输出轴编码器，背隙位于控制环内，性能存在硬上限
- 默认不启用轨迹插值（Profile Velocity=0）：目标直接生效，运动中大幅修改目标位置可能过冲；需要平滑运动时设置 Profile Velocity/Acceleration
- 外力将电机拧出保持死区时，可能产生短暂振荡
- 调试版功能较多，已接近 64 KB Flash 上限
- 正式版 OTA 为单 App 槽，没有 A/B 自动回退；Bootloader 只能通过 WCH-Link 更新
- 正式版 OTA 的 Bootloader 固定为 1 Mbps、无 ID 寻址；Debug 不参与 OTA
- 调试版串口遥测看不到 20 kHz PWM 纹波；需要波形细节时使用突发采集
- Dynamixel 从站实现了 XL330-M288 控制表的寄存器地址，但部分功能语义简化或未实现（如 Drive Mode bit2、Fast Sync/Bulk Read、电气冲击检测等），不等同于官方完整固件；详见 [MG996Pro 控制表](docs/MG996Pro_control_table.md) 的“未实现 / 简化功能”
- MG996Pro调试支持 Linux / Windows（Windows 可打包成 exe），但只支持调试版固件；正式版固件不提供其所需的遥测
- 自动化测试依赖实机和人工接线，没有完整的硬件在环 CI

---

## 文档

| 文档 | 内容 |
|---|---|
| [docs/host_ui.md](docs/host_ui.md) | MG996Pro调试串口时序、遥测帧格式与 HTTP 接口 |
| [host_ui/README.md](host_ui/README.md) | MG996Pro调试功能与使用说明 |
| [docs/MG996Pro_control_table.md](docs/MG996Pro_control_table.md) | MG996Pro 控制表、与 XL330-M288 的差异及未实现功能 |
| [docs/CONTROL_TABLE_BACKUP.md](docs/CONTROL_TABLE_BACKUP.md) | 控制表备份、RAM 恢复、Factory Reset 与 Bootloader 兼容说明 |
| [docs/FACTORY_CALIBRATION.md](docs/FACTORY_CALIBRATION.md) | 出厂校准扩展指令 0x60、电流零点与 Flash 记录 |
| [docs/DYNAMIXEL_PLAN.md](docs/DYNAMIXEL_PLAN.md) | Dynamixel 2.0 从站实现状态与分步计划 |
| [docs/OTA.md](docs/OTA.md) | Bootloader 布局、App 描述页、TTL OTA 协议与恢复流程 |
| [flash_ui/README.md](flash_ui/README.md) | 烧录/DXL 浏览器上位机功能与使用说明 |
| [docs/ISR_OPTIMIZATION.md](docs/ISR_OPTIMIZATION.md) | 中断负载优化记录 |
| [docs/DRIVE_MODE_DEBUG.md](docs/DRIVE_MODE_DEBUG.md) | Drive Mode 抖动问题排查与修复记录 |

---

## 安全声明

本项目会驱动电机，涉及机械运动和大电流，使用不当可能造成设备损坏、人身伤害或火灾风险。

- 接线、上电和调试前请确认供电电压、极性、电流限幅和散热条件
- 移动部件运行时请保持距离，避免夹伤
- 建议使用带限流或熔断保护的电源，并先验证保护功能
- 结构和散热设计需要自行评估，项目和贡献者不对使用后果承担责任

硬件与固件均按现状提供，不含任何担保。

---

## 许可证

本项目采用 **MIT License**，版权署名为 **Bie-is-EE**，详见 [LICENSE](LICENSE)。

## 第三方声明

仓库中的 WCH CH32V20x SDK 文件、ROBOTIS XL330-M288 参考资料等第三方内容
不在 MIT 许可证覆盖范围内，保留各自的原始版权和条款，详见
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。

WCH SDK、xPack GCC、OpenOCD、pyserial、PyInstaller 等第三方软件不随本仓库分发，
由脚本安装或使用时需遵守各自的许可证。

项目名称仅用于标识本工程，不代表任何舵机厂商的官方产品或关联产品。

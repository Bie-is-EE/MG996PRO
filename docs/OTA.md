# MG996Pro TTL OTA 升级

本文档描述当前实现的 Bootloader + Release App 单槽 OTA。方案确认范围：

- Bootloader 常驻，App 单槽，不做 A/B 自动回退
- 只支持 Release 构建通过 TTL OTA；Debug 仍用 WCH-Link 直连烧录
- Bootloader 固定 1 Mbps，无 ID 寻址；不支持旧 4 Mbps Bootloader
- App 通过 DXL 写触发器进入 Bootloader；App 损坏时 Bootloader 自动停留
- App 入口/向量表布局检查；每次正常复位有 500 ms OTA 救援窗口
- 支持 CRC32、型号（HW ID）、大小校验；不做签名/加密
- 固件版本由编译常量决定；OTA 描述页/BEGIN 协议不携带 App 版本
- 更新期间不改控制表备份页（`0x0800E000`）和配置追加日志（`0x0800F000`）

## 1. Flash 布局

代码使用 WCH 的 `0x0000xxxx` 零等待别名，物理擦写地址加 `0x08000000`：

| 代码地址 | 物理 Flash | 大小 | 用途 |
|---|---|---:|---|
| `0x00000000–0x00001FFF` | `0x08000000` | 8 KB | Bootloader |
| `0x00002000–0x000020FF` | `0x08002000` | 256 B | App 描述页（提交标记） |
| `0x00002100–0x0000DFFF` | `0x08002100` | 48,896 B | App 代码 |
| `0x0000E000–0x0000EFFF` | `0x0800E000` | 4 KB | 用户备份页和出厂校准记录，OTA 不动 |
| `0x0000F000–0x0000FFFF` | `0x0800F000` | 4 KB | 配置追加日志，OTA 不动 |

当前 Release App 占 43,376 B，App 区余量 5,520 B。Debug App 占 62,616 B，**放不进带 Bootloader 的布局**，所以 Debug 不参与 OTA。

Bootloader 与 App 使用不同的 startup：

- `firmware/boot_startup_ch32v20x_D6.S`：主程序保持 Machine 模式（`mstatus=0x1888`）
- `firmware/startup_ch32v20x_D6.S`：App 仍使用原本的 `0x88`

原因：Bootloader 直接跳转到 App 时不会复位内核，App 启动文件需要再次写 WCH 自定义 CSR（`0xbc0`/`0x804`），此时必须处于 Machine 模式；Bootloader 跳过这段后，App 仍按原模式运行。不要把 App 的 `mstatus` 也改成 `0x1888`，否则控制中断下会出现不稳定。

## 2. 描述页与校验

描述页固定 256 字节，位于 `0x08002000`，当前 `header_version=2`：

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | u32 | magic：`0x544F474D`（“MGOT”） |
| 4 | u32 | header_version：`2` |
| 8 | u32 | hw_id：`996`（与 DXL Model Information 对应） |
| 12 | u32 | app_size（字节） |
| 16 | u32 | app_crc32（标准 CRC-32） |
| 20 | u32 | header_crc32（整个描述页、CRC 字段置 0 后计算） |
| 24 | u32 | flags |
| 28 | 228 B | 保留，填充 `0xFF` |

说明：

- App CRC32 覆盖 `0x00002100` 起的 `app_size` 字节
- 传输协议里的 CRC 同样使用标准 CRC-32（IEEE，Python `zlib.crc32`）
- 描述页 **最后写入**；写成功后 Bootloader 才认为 App 可启动
- 上电时 Bootloader 校验描述页 magic/格式/型号/大小/header CRC/app CRC，
  并检查 App 入口布局
- 入口检查绑定当前 startup/linker 约定：`0x2100` 为跳入镜像的 RISC-V JAL，
  `0x2104` 向量表首项为 `0x00002100`；修改启动布局时必须同步更新
  `scripts/ota.py` 和 Bootloader 的检查逻辑
- 描述页不保存 App 版本；App 版本由固件代码里的编译常量决定
- 没有数字签名；CRC 只保证传输/Flash 完整性，不能防恶意固件。入口检查也只能
  拦住明显错误镜像，不能证明镜像启动后不会跑飞，因此另设启动救援窗口

### 2.1 固件版本

- 版本源是 `firmware/fw_version.h` 的 `MG_FW_VERSION`（当前为 `2`，范围 1..255）
- 构建时编译进 App；DXL `Firmware Version(6)` 和 PING 状态包直接使用该常量
- OTA 工具不接收、不传输 App 版本，烧入工具不能修改寄存器 6
- 修改版本必须修改 `fw_version.h` 后重新编译；不需要给 `.bin` 追加任何尾部数据
- 上位机在升级完成后通过 DXL 寄存器 6 读取并显示新版本；升级前不推断镜像版本

## 3. 启动流程

1. 上电从 `0x00000000` 运行 Bootloader
2. 读取 App 描述页并校验；App 入口必须是 `0x2100` 处跳入本镜像的 RISC-V JAL，
   且 `0x2104` 向量表首项必须回到 `0x2100`
3. App 有效且没有升级请求：Bootloader 先开 500 ms 救援窗口
   - Bootloader 跳转前关闭 USART1、DMA1_Channel5 和 TIM2，清除 NVIC/DMA/USART
     挂起；App 的 main 早期还会再防御性复位一次，避免循环 RX DMA 写已复用的 RAM
   - 窗口内收到完整、CRC 正确的 HELLO：留在 OTA，上位机可直接升级
   - 窗口内没有 HELLO：跳转到 `0x00002100`
4. App 无效：进入 OTA，持续等待上位机连接
5. App 通过 DXL 写触发地址：设置备份寄存器标志并复位，Bootloader 检测到标志后
   跳过救援窗口直接进入 OTA

正常复位/上电启动因此固定增加 500 ms；进入 OTA 或触发升级不等待这个窗口。

Bootloader 进入 OTA 时会读取并清除备份寄存器 `BKP_DR3/BKP_DR4` 的 magic（`0x4F54`/`0x4154`）。`BKP_DR1/DR2` 留给 FACTORY_RESET 的闪灯标志，互不冲突。

## 4. App 侧触发

App 新增一个非标准 RAM 地址：

- 地址：`167`（`0xA7`）
- 写入值：`1`
- 其他值返回 `Data Limit`
- 只有整帧 DXL 写入成功且确实写到地址 167=1 时才真正触发；如果同一帧里还有
  165/166 等非法字节，整帧失败，扭矩和 Bootloader 请求都不会变化
- 上位机工具的普通写入接口拒绝任何覆盖 167 的写区间；如果写入超时且探测到
  Bootloader HELLO，会提示可能已进入升级模式，而不是继续重试普通 DXL 写

App 收到后：

1. 关闭扭矩
2. 发送本次 DXL 状态包
3. 等待配置日志落盘（如有）
4. 写 `BKP_DR3/BKP_DR4`
5. `NVIC_SystemReset()` 复位

正常 App 随时可以通过 DXL 写 167 触发。Bootloader 不提供 DXL 协议；进入后上位机切换为下面的裸帧协议。

## 5. Bootloader 协议

串口：USART1 半双工 TTL，固定 **1 Mbps**，协议版本 `2`，Bootloader 版本 `0x0105`，无 ID。
Bootloader 不复用旧 4 Mbps 协议；工具只按 1 Mbps 连接。

### 5.1 帧格式

```
A5 5A | cmd | seq | len_lo | len_hi | payload[len] | crc32_le
```

- `crc32_le` 覆盖 `cmd..payload`，标准 CRC-32
- 响应 `cmd = 请求 cmd | 0x80`，`seq` 与请求相同
- 响应 payload 第 0 字节是状态码
- 数据帧 payload 最大 260 字节

### 5.2 命令

| 命令 | 值 | 请求 payload | 说明 |
|---|---:|---|---|
| HELLO | `0x01` | 空 | 读取协议/硬件/App 状态 |
| BEGIN | `0x02` | 16 B（见下） | 校验并擦除描述页 + App 区 |
| DATA | `0x03` | 4 B offset + 256 B | 写一页（offset 必须 256 对齐，最后一页补 `0xFF`） |
| END | `0x04` | 空 | 校验 App CRC、写描述页、重启 |
| ABORT | `0x05` | 空 | 中止并重启 |
| REBOOT | `0x06` | 空 | 重启；描述页有效则进 App，否则回 OTA |

BEGIN payload（16 字节，小端）：

```
u32 hw_id
u32 app_size
u32 app_crc32
u32 flags
```

协议不包含 App 版本字段，烧入工具无法提交版本号。

HELLO 响应 payload（16 字节）：

```
u8  status
u8  protocol_version (2)
u8  bootloader_version_hi
u8  bootloader_version_lo
u32 hw_id
u32 max_app_size
u8  app_valid
u8  reserved[3]
```

状态码：

| 值 | 含义 |
|---:|---|
| 0 | OK |
| 1 | BAD_CMD |
| 2 | BAD_FRAME |
| 3 | BAD_STATE |
| 4 | BAD_SIZE |
| 5 | BAD_HW |
| 6 | BAD_OFFSET |
| 7 | FLASH_ERR |
| 8 | CRC_ERR |
| 9 | BAD_IMAGE（入口/向量表布局不符合 App 要求） |

### 5.3 更新流程

1. 上位机写 DXL 地址 167=1，App 复位
2. Bootloader 进入 OTA
3. 上位机发 HELLO 确认协议/硬件
4. 发 BEGIN，Bootloader 擦除 `0x08002000–0x0800DFFF` 共 192 个 256 B 页
5. 逐页发 DATA，Bootloader 用 WCH 快速页编程写入并回读确认
6. 发 END，Bootloader 计算 Flash 内 App CRC 并与 BEGIN 中的值比较，同时检查
   App 入口/向量表布局；不符则返回 `BAD_IMAGE`，不写有效描述页
7. 校验通过后写描述页（不带 App 版本），再回 OK，延时 20 ms 后复位
8. 新 App 启动；备份页和配置页保持不变

DATA 重复发送（例如 ACK 丢失）时，如果 offset 小于已推进的写指针，Bootloader 直接回 OK，不重复写 Flash。ACK 丢失后上位机重发最后一页是安全的。

## 6. 擦写性能与实现

- Bootloader 使用 WCH 快速页擦除/页编程；页大小 256 B
- 不采用普通 32 位字编程：Release 约 36 KB，普通字编程需要 40 秒量级
- 512 B DMA 环形缓冲接收；1 Mbps 连接下长帧接收稳定
- App 描述页和 App 区在 BEGIN 时一次性擦除，END 时最后写描述页
- Bootloader 本体不会被 OTA 擦除；更新 Bootloader 仍需 WCH-Link

实测（Release 43,376 B）：

- 1 Mbps Bootloader OTA：约 3.5 s（含触发与连接）
- 掉电/中途断开后：复位重新进入 Bootloader，重发可完成
- 错误 App CRC32：END 返回 `CRC_ERR`，描述页仍无效
- OTA 前后 `MovingThreshold`、ID、模式等配置页值、`Backup Ready` 和
  出厂校准记录保持

## 7. 编译、首次安装和日常升级

编译：

```bash
source scripts/env.sh
make -C firmware MODE=release
```

产物：

- `firmware/build/bootloader/bootloader.{elf,hex,bin}`
- `firmware/build/release/firmware_release.{elf,hex,bin}`（链接地址 `0x2100`，普通 App 二进制）
- `firmware/build/release/bootloader_plus_release.hex`：Bootloader + 合法描述页 + Release App 的合并 HEX，一次性首次烧录用

合并 HEX 默认使用代码 Flash 的 0-based 地址（0x0000/0x2000/0x2100），
与 WCH 工具链和 OpenOCD 的 flash bank 一致；WCH-LinkUtility 的 Program Address
设为 `0x08000000`。生成的 HEX 是**单一连续地址段**（Bootloader 与描述页之间的
空洞按 CH32V20x 擦除态 `0xE339E339` 填充），并使用 **CRLF 行尾**。
WCH-LinkUtility 对 LF-only HEX 可能提前停止解析，出现 Verify 通过但实际只烧录
了部分地址的情况；因此不要手工把行尾改成 LF。需要旧的两段稀疏格式时可用
`mk_combined_hex.py --sparse`。
OpenOCD 按标准 Intel HEX 解析 CRLF；该行尾修改和空洞填充不影响
`scripts/debug.sh` 的烧录命令与结果。
版本号在 `firmware/fw_version.h` 中修改后重新编译；
描述页和合并 HEX 不保存、也不需要覆盖版本号。

首次安装（会擦除部分或全部 Flash，备份页/配置页可能丢失）：

```bash
# 一次性烧 Bootloader + 描述页 + Release App
scripts/debug.sh flash firmware/build/release/bootloader_plus_release.hex
```

也可以分两步：先烧 `bootloader/bootloader.elf`，再用
`scripts/ota.py --no-trigger` 写入 App；合并 HEX 只是把这两步预打包，
不包含 `0x0800E000` 的备份页和 `0x0800F000` 的配置页。

日常升级（App 正在运行）：

```bash
python3 scripts/ota.py \
    --port /dev/ttyACM0 \
    --image firmware/build/release/firmware_release.bin
```

脚本默认先发 DXL 167=1 触发 App 复位，然后以固定 1 Mbps 连接 Bootloader。参数：

- `--id`：App 当前 DXL ID（默认 1）
- `--app-baud`：App 当前 DXL 波特率（默认 4000000）
- `--no-trigger`：设备已经停在 Bootloader 时使用（例如首次烧完 Bootloader、App 损坏或断电恢复）；
  工具会等待 8 秒寻找 Bootloader。如果 App 仍在运行但需要救援，先启动命令，再在等待期间复位/上电设备
- 需要 Python `pyserial`

> 如果 App 运行在自定义 ID/波特率，触发阶段必须给出对应的 `--id`/`--app-baud`；
> Bootloader 固定为 1 Mbps、无 ID。正常复位后的救援窗口只有 500 ms，但进入
> Bootloader 后没有超时，可以慢慢完成升级。
> 也可以用 [`flash_ui/`](../flash_ui/README.md) 的浏览器界面完成扫描、寄存器读写和单台 OTA。

## 8. 限制

- 单 App 槽，更新失败不会自动回退到旧 App；需要上位机重新发送
- Bootloader 自身不能通过 TTL 升级，只能 WCH-Link；升级 Bootloader 可能影响备份页/配置页
- 只有 Release 支持 OTA；Debug 直接烧录到 `0x00000000`，**会覆盖 Bootloader**
- 单台升级、无 ID 寻址；多台设备可在同一总线，但只允许目标进入 Bootloader、需关闭其它设备 Bus Watchdog 并暂停其它 DXL 主站
- 无签名/加密；不防降级
- 入口/向量表检查是防止选错文件的静态检查，不保证运行期行为；运行期可靠性依靠
  每次复位的 500 ms 救援窗口。救援窗口需要上位机在复位/上电期间发送 HELLO；
  若 Bootloader 本身损坏，则仍需 WCH-Link
- 首次安装/某些 OpenOCD 烧写流程可能整片擦除备份页/配置页；正常 OTA 不会

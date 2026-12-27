# Bootloader / TTL OTA 测试计划

适用范围：Release App + 8 KB Bootloader，`scripts/ota.py`，串口 `MG996PRO_PORT`。
Bootloader 固定 1 Mbps、协议版本 2、版本 `0x0105`；旧 4 Mbps Bootloader 不再兼容。Debug 不参与 OTA。

## 前提

- 已执行 `make -C firmware MODE=release`
- 已通过 WCH-Link 烧录 `firmware/build/release/bootloader_plus_release.hex`，
  或已烧录当前 Bootloader 并用 `--no-trigger` 写入当前 App
- 设备当前运行 Release App（或停在 Bootloader）
- TTL 串口空闲，无 Wizard / 上位机占用

## 自动回归

```bash
export MG996PRO_PORT=/dev/serial/by-id/...
python3 tests/ct_test.py
```

要求 405 PASS / 0 FAIL / 6 SKIP（保护动作类仍跳过；若母线不在 6.0~7.0 V，
Y3 会跳过，对应 400 PASS / 7 SKIP），证明 App 重定位到
`0x2100` 后全部控制、DXL、配置日志和重启流程正常。

说明：`Firmware Version(6)` 直接来自 `firmware/fw_version.h` 的编译常量；
A 组把它与源码中的 `MG_FW_VERSION` 精确比较，并检查广播 PING 状态包中的版本字节一致。
当前版本为 2。

## Bootloader 握手

1. App 正常运行，执行 DXL 写地址 167=1；或先烧 Bootloader、App 无效时直接上电。
   - 另测 `WRITE addr=165,data=[0,0,1]` 和 `addr=166,size=2,value=0x0100`：必须返回错误且不进入 Bootloader；只有整帧成功的 167=1 才触发。
2. 以固定 1 Mbps 发送 HELLO。
3. 检查返回：protocol=2、bootloader_version=`0x0105`、hw_id=996、
   max_app_size=48896、app_valid=1。
4. 工具连接日志应显示 `proto=2`、`ver=0x0105`、1 Mbps。

## 合并 HEX 首次烧录

```bash
make -C firmware MODE=release
scripts/debug.sh flash firmware/build/release/bootloader_plus_release.hex
```

检查：

- 一次烧录后可正常进入 Release App，DXL PING/READ 正常
- 文件包含 0x0000 的 Bootloader、0x2000 的描述页和 0x2100 的 App
- 文件为单段连续地址段，行尾 CRLF（与 objcopy/WCH 工具链产物一致）
- 描述页 `header_version=2`，不包含 `app_version` 字段
- 描述页的 app CRC32 与 `firmware_release.bin` 一致
- 描述页 header CRC32 校验通过
- 不包含 0x0800E000 备份页、0x0800F000 配置页；整片烧录后配置和备份可能丢失

WCH-LinkUtility 烧录时：Program Address 填 `0x08000000`，勾选
`Erase All + Program + Verify + Reset and Run`。必须使用构建生成的 CRLF 行尾
HEX；LF-only 文件可能被打断解析，虽然 Verify 显示通过，但只烧录了部分地址。

本机 OpenOCD 实测通过。

## 正常 OTA

```bash
python3 scripts/ota.py \
    --port "$MG996PRO_PORT" \
    --image firmware/build/release/firmware_release.bin
```

检查：

- App 应答 DXL 触发 err=0
- 工具固定以 1 Mbps 连接，不再尝试 4 Mbps
- Bootloader HELLO protocol=2、版本 `0x0105`、app_valid=1（App 有效、由触发进入）
- 镜像为普通 Release .bin（当前 43,480 B，无尾部元数据）
- 发送 170 页完成
- 设备自动重启，DXL PING/READ 正常，Torque=0
- DXL `Firmware Version(6)` 等于 `MG_FW_VERSION`（当前为 2；PING 里的固件字节一致）
- OTA 前后 `Backup Ready(147)` 保持为 1，控制表备份页未被擦除；
  出厂校准记录也保持不变（若已校准）
- OTA 日志不显示镜像版本，也不传输 App 版本
- 约 3.5 s（1 Mbps，本机实测）
- 触发、收发、CRC、描述页提交全流程无超时

## 版本写入检查

- BEGIN payload 固定 16 字节：hw_id、app_size、app_crc32、flags，没有 version 字段
- 描述页没有 app_version 字段
- 修改 `firmware/fw_version.h` 的 `MG_FW_VERSION` 后重新编译并 OTA，
  设备寄存器 6 和 PING 返回的版本应同步改变；烧入工具不能单独指定版本

## CRC 错误拒绝

- 让 App 触发进入 Bootloader
- BEGIN 使用错误的 app_crc32（正确值 xor 1）
- 发送完整 170 页，END 必须返回 `CRC_ERR (8)`
- 描述页不得变为有效；随后用正确镜像重新 OTA 成功

本机实测：END 返回状态 8；重刷正确镜像后 App 正常启动。

## 镜像入口/向量表拒绝

- 直接把 `firmware/build/bootloader/bootloader.bin` 或 `firmware/build/firmware_debug.bin`
  传给 `scripts/ota.py`：应在发送 DXL 触发前报“镜像检查失败”，App 继续运行，不擦除。
- 绕过主机校验，用低层 BEGIN/DATA/END 发送 `bootloader.bin`（App CRC 自洽）：
  END 必须返回 `BAD_IMAGE (9)`，描述页不得变为有效，设备保持 Bootloader。
- 随后用 `--no-trigger` 重刷 Release 成功，App 正常启动。
- 入口检查条件：`0x2100` 为跳入镜像的 RISC-V JAL，`0x2104` 向量表首项为 `0x00002100`。

## Bootloader 布局升级

- `0x0104` 的 OTA 擦除终点为 `0x0800F000`，会覆盖新增的 `0xE000` 备份页；
  启用控制表备份前必须先通过 WCH-Link 升级到 `0x0105`。
- `0x0105` 把 App 最大大小降到 `0xBF00`，OTA 只擦除到 `0x0800DFFF`；
  备份页/配置页保持不变。

本机实测：主机在触发前拒绝 Bootloader/Debug 镜像；低层 END 返回状态 9，随后重刷成功。

## 每次复位的救援窗口

- 正常复位/上电，没有上位机发送 HELLO：等待 500 ms 后 App 正常启动，DXL 可用。
- 先执行 `scripts/ota.py --no-trigger`，再在上位机等待的 8 秒内复位/上电设备：
  工具应收到 Bootloader HELLO 并进入 OTA；日志显示 `ver=0x0105`。
- 救援窗口内只有完整且 CRC 正确的 HELLO 才接管；窗口不会因普通总线噪声延长。
- App 描述页/入口无效时 Bootloader 不跳转，持续等待，不需要抢窗口。
- 由 DXL 167 触发进入 Bootloader 时跳过救援窗口。

本机实测：启动 no-trigger 命令后 OpenOCD 复位，工具在窗口内接管并完成 OTA。

## Bootloader → App 外设交接

- 跳转 App 前必须关闭 USART1 RX DMA 请求、DMA1_Channel5、USART1 和 TIM2，
  清除 DMA/USART/NVIC 挂起，并把 PB11 置回接收态。
- App 的 `bus_init` 在配置 USART1/DMA 前先把 PB11 输出锁存置低再使能为输出，
  上电后默认接收态；只有发送函数在真正发送期间临时切 TX。
- App 的 `main` 最早阶段再次防御性复位 USART1/DMA1_Channel5/TIM2，避免任何
  异常交接状态让循环 RX DMA 继续写 App 的 `.data/.bss`。
- 正常复位进入 App 后全量控制回归必须全部通过，DXL 4 Mbps 收帧正常。
- 反汇编确认 Bootloader 跳到 0x2100 前调用 `USART_DeInit`/`DMA_DeInit`/`TIM_DeInit`
  并清 NVIC；App `main` 开头包含同一组复位调用。

本机实测：全量回归 400 PASS / 0 FAIL / 7 SKIP（Y3 因母线 7.4 V 跳过）；
Bootloader/App 反汇编路径确认包含上述清理。

## 中断/掉电恢复

模拟方法：

```bash
timeout -s KILL 1.2 python3 scripts/ota.py \
    --port "$MG996PRO_PORT" \
    --image firmware/build/release/firmware_release.bin
scripts/debug.sh reset
```

检查：

- 中断后 App 描述页无效
- 复位后 Bootloader 仍在线，HELLO app_valid=0
- `--no-trigger` 从头重刷可完成
- 设备重启后 App 正常运行

本机实测通过。

## 自定义 App 波特率触发

1. App 运行时写 `Baud Rate(8)=3`，切到 1 Mbps。
2. 执行 `scripts/ota.py --app-baud 1000000 ...`。
3. App 应在 1 Mbps 收到触发并复位；Bootloader 固定 1 Mbps 接收。
4. 升级完成后 App 应继续按配置页恢复到 1 Mbps；测试结束恢复 4 Mbps。

本机实测通过。

## 多机总线（单台升级）

1. 总线上连接两台以上 MG996Pro，ID 唯一；只有目标设备进入 Bootloader。
2. 关闭其它设备的 Bus Watchdog，暂停其它 DXL 主站通信。
3. 对目标 ID 执行单台 OTA，完成前不要给其它设备发送 DXL 指令。
4. 升级后目标设备恢复 App，其它设备仍应保持 App 状态和原配置。

本机已用两台 MG996Pro（ID1/ID2，同一 4 Mbps 总线）完成验证：

- 目标 ID1 升级时，ID2 保持 App，mode/torque/position/current/Backup Ready
  前后不变；
- 目标 ID2 升级时，ID1 保持 App，mode/torque/position/current/Backup Ready
  前后不变；
- 两台最终均为当前 Release 镜像，ID2 的出厂校准记录在 OTA 后仍有效。

详细记录见 [multi_device_test_plan.md](multi_device_test_plan.md)。

## 配置页保持

1. Torque=0，写 `MovingThreshold(24)=321`，等落盘完成。
2. 执行一次 App 触发的 OTA。
3. 重启后读 `MovingThreshold(24)` 仍为 321；ID/模式保持。
4. 测试结束后恢复默认 13。

本机实测通过。

## 保护边界（后续可补自动化）

- 错误 hw_id 的 BEGIN：返回 `BAD_HW (5)`，不擦 Flash
- app_size 超过 48,896：返回 `BAD_SIZE (4)`
- DATA offset 非 256 对齐：返回 `BAD_OFFSET (6)`
- 重发上一页 DATA：返回 OK，不重复编程 Flash
- 描述页 app CRC 不符时上电：Bootloader 不跳 App，停留 OTA

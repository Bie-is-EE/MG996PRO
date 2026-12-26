# MG996Pro 烧录/DXL 上位机测试计划

适用范围：`flash_ui/` 浏览器服务、Release 固件、固定 1 Mbps 的协议 2 Bootloader（版本 `0x0105`）。

## 前提

- Release App 正常运行，TTL 串口空闲
- `python3 -m pip install -r flash_ui/requirements.txt`
- 服务启动：`bash flash_ui/start.sh 8082`（或 `python3 flash_ui/flash_server.py`）
- 浏览器打开 `http://127.0.0.1:8082`

## 0. 页签与版本处理

1. 首次打开默认显示“固件升级”页签。
2. 第二个页签是“自定义寄存器”，第三个是“原始地址”。
3. 固件升级页没有版本输入框，也不显示或读取镜像版本。
4. 选择任意 Release `.bin` 后只显示文件名和大小；普通构建产物即可直接使用。
5. 如果后台仍是旧进程，页面应显示“后台服务与页面版本不一致或尚未启动”，
   并禁用操作按钮；重启 `flash_ui/start.sh` 后刷新页面应恢复正常。

## 1. 扫描与基本信息

1. 选择 CH343 TTL 串口，默认只勾选 4 Mbps，ID 范围 0–252。
2. 点击“扫描设备”。
3. 检查列表中的 ID、波特率、型号、Model Info 和第 6 号寄存器的
   **Firmware Version**。
4. 选择设备，确认右侧基本信息与列表一致，版本号大字号显示。
5. 把 App 改成 1 Mbps 后同时勾选 4 Mbps + 1 Mbps，扫描应只能找到 1 Mbps 项。
6. 全部勾选并全 ID 范围扫描，点击“取消”应立即停止并释放总线。

本机实测通过；默认 4 Mbps 全 ID 扫描约 2 秒。

## 2. 自定义寄存器

  1. 选中设备，点击“读取”。
  2. 检查地址 148–167 共 20 字节都被读取，列表显示 148–161 参数、165–166
     原始角度和 167 OTA 触发；地址列和写入下拉使用十进制（148、149…），不使用 `0x`。
  3. 检查默认值：148=1、149=70、150=3、151=10、152=5、153=50、154=50、155=100；
     电流环 156=2000、158=6000、160=400（均为 16 位小端）。
  4. 通过页面写入各参数并读取确认：开关只接受 0/1，153–155 只接受 0–100；
     156–161 按各自范围校验（Kp 0–10000、Ki 0–30000、LPF 100–10000），越界应报错；
     写入 2 字节参数时页面保持整个 16 位值。
  5. 确认写入后立即生效，但重启设备后恢复默认（RAM 参数，不落盘）。

本机实测通过。

## 3. 原始地址

1. 读地址 6、长度 1，值应等于当前 Firmware Version。
2. 写 RAM 地址 65(LED) = 1，再读回 1；再写 0。不得改变配置页。
3. 打开 Torque Enable(64)，尝试写地址 24(MovingThreshold) 应被拒绝；
   关闭扭矩后允许写入。
  4. 写地址 167 或任何覆盖 167 的区间（如地址 166、长度 2）应被工具拒绝，必须走“固件升级”页。
     - 设备已进入 Bootloader 时，普通写入超时后工具应探测到 Bootloader HELLO 并报错，不再继续重试普通 DXL 写。
5. 修改 Baud Rate(8) 后重新扫描，设备应出现在新波特率下。

本机实测通过。

## 4. OTA 与版本显示

1. 选 Release `.bin`，确认页面不提供版本输入，也不显示镜像版本。
2. 选择 `firmware/build/bootloader/bootloader.bin`、`firmware/build/firmware_debug.bin`
   或任意非 App 文件后点击升级：应在 DXL 触发前报“镜像检查失败”，设备继续运行 App，
   不进入擦除；开始升级按钮恢复可点击，状态显示“失败/升级未开始”，不能停在“升级中”。
3. 选回 Release `.bin`。
4. 当前固件版本 2，点击“开始升级”。
5. 观察日志：DXL 触发、1 Mbps Bootloader、`proto=2`、`ver=0x0105`、
   擦除、163 页发送、校验、重启。
6. 升级成功后页面自动重读设备，Firmware Version 应为 2（来自 DXL 寄存器 6）。
7. 将 `firmware/fw_version.h` 改为 3 并重新编译；页面仍不显示镜像版本，
   升级完成后设备寄存器 6 应为 3（验证版本来自固件编译常量）。
8. 再执行一次 OTA，配置（如 MovingThreshold）和备份状态（Backup Ready=1，
   备份页不被擦除）应保持不变。
9. 烧 Bootloader only 使 App 无效，勾选“直接连接 Bootloader”，
   用 `--no-trigger` 等价路径完成升级并重新显示版本。
10. 救援窗口：勾选“直接连接 Bootloader”开始升级，再在 8 秒等待期内复位/上电设备；
    Bootloader 应在 500 ms 窗口内应答并完成升级，日志显示 `ver=0x0105`。
    App 入口/向量表无效时会直接停在 Bootloader，无需抢窗口。
11. 入口/向量表检查拒绝明显错误文件；Bootloader END 对自洽 CRC 的错误镜像返回
    `BAD_IMAGE (9)`，设备保持 Bootloader，可重新升级修复。

本机实测通过；1 Mbps Bootloader 的 OTA 约 3.5 秒，不包含手动选文件时间。

## 5. 回归

```bash
export MG996PRO_PORT=/dev/serial/by-id/...
python3 tests/ct_test.py
```

测试要求 **405 PASS / 0 FAIL / 6 SKIP**（母线不在 6.0~7.0 V 时 Y3 跳过，
对应 400 PASS / 7 SKIP）；组 A 的 Firmware Version 检查应与
`firmware/fw_version.h` 的编译常量一致，广播 PING 里的固件字节也应一致。

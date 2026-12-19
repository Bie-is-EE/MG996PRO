#!/usr/bin/env python3
"""TTL 总线回环测试。

MCU 固件里每 250ms 有约 20ms 的接收窗口,收到什么就原样回发。
本脚本反复发送同一个字节序列,直到收到完全一致的回显 —— 即证明
RX(总线→MCU)和 TX(MCU→总线)双向都正常。

用法: scripts/bus-echo-test.py [端口] [波特率] [秒数]
默认: /dev/ttyACM0 1000000 20

权限不足时: sg dialout -c "..."
"""
import os
import select
import sys
import termios
import time

BAUD = {
    57600: termios.B57600, 115200: termios.B115200,
    500000: termios.B500000, 1000000: termios.B1000000,
    2000000: termios.B2000000,
}

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 1000000
secs = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0

PATTERN = bytes([0x55, 0xAA, 0x5A, 0xA5, 0x11, 0x22, 0x33, 0x44])

try:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
except OSError as e:
    sys.exit(f"打开 {port} 失败: {e}\n请用: sg dialout -c \"...\"")

a = termios.tcgetattr(fd)
a[0] = 0
a[1] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[3] = 0
sp = BAUD.get(baud)
if sp is None:
    sys.exit(f"不支持的波特率 {baud}, 可用: {sorted(BAUD)}")
a[4] = a[5] = sp
a[6][termios.VMIN] = 0
a[6][termios.VTIME] = 0
termios.tcsetattr(fd, termios.TCSANOW, a)

print(f"端口 {port} @ {baud}")
print(f"发送 {PATTERN.hex(' ')} , 等待回显 ...")
print("-" * 60)

t0 = time.time()
end = t0 + secs
sent = 0
ok = False

try:
    while time.time() < end:
        os.write(fd, PATTERN)
        sent += 1

        # 收集回显
        got = b""
        deadline = time.time() + 0.05
        while time.time() < deadline:
            r, _, _ = select.select([fd], [], [], 0.01)
            if not r:
                continue
            try:
                got += os.read(fd, 256)
            except OSError:
                pass
            if PATTERN in got:
                ok = True
                break
        if ok:
            break

        time.sleep(0.06)
finally:
    os.close(fd)

print("-" * 60)
if ok:
    print(f"✅ 回环成功! 发了 {sent} 次, 收到: {PATTERN.hex(' ')}")
    print("   => TTL 总线 RX + TX 双向均正常")
    sys.exit(0)
else:
    print(f"❌ 未收到回显(发了 {sent} 次)")
    print("   检查: MCU 是否已烧入含回环测试的固件 / 波特率是否一致 /")
    print("         总线 TX-RX 是否接反 / 两侧是否共地")
    sys.exit(1)

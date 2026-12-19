#!/usr/bin/env python3
"""读取 WCH-Link 虚拟串口输出。

注意: 这台机器上 pyserial 读该 CDC 设备会抛
      "device reports readiness to read but returned no data",
      所以这里改用 os.open + select 的原始读法, 稳定得多。

用法: scripts/read-serial.py [端口] [秒数] [波特率]
默认: /dev/ttyACM0 8 115200

权限不足时: sg dialout -c "python3 scripts/read-serial.py"
"""
import fcntl
import os
import select
import sys
import struct
import termios
import time

BAUD = {
    9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
    57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
    460800: termios.B460800, 921600: termios.B921600,
}

port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 8.0
baud = int(sys.argv[3]) if len(sys.argv) > 3 else 115200

try:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
except OSError as e:
    sys.exit(f"打开 {port} 失败: {e}\n权限不足请用: sg dialout -c \"...\"")

try:
    a = termios.tcgetattr(fd)
    a[0] = 0                                              # iflag: raw
    a[1] = 0                                              # oflag: raw
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL    # cflag
    a[3] = 0                                              # lflag: no echo, no canon
    speed = BAUD.get(baud, termios.B115200)
    a[4] = speed
    a[5] = speed
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
except termios.error as e:
    sys.exit(f"配置串口失败: {e}")

# CDC 通常需要主机拉起 DTR/RTS 才开始送数据
try:
    bits = struct.pack("i", termios.TIOCM_DTR | termios.TIOCM_RTS)
    fcntl.ioctl(fd, termios.TIOCMBIS, bits)
except Exception:
    pass

print(f"已打开 {port} @ {baud}-8-N-1,读取 {secs:.0f} 秒 ...")
print("-" * 60)

end, total = time.time() + secs, 0
try:
    while time.time() < end:
        r, _, _ = select.select([fd], [], [], 0.2)
        if not r:
            continue
        try:
            chunk = os.read(fd, 512)
        except OSError:
            continue
        if chunk:
            total += len(chunk)
            sys.stdout.write(chunk.decode("utf-8", "replace"))
            sys.stdout.flush()
finally:
    os.close(fd)

print("-" * 60)
print(f"共收到 {total} 字节")
sys.exit(0 if total else 1)

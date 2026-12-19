#!/usr/bin/env python3
"""双口同时抓包: 一个看主板调试串口, 一个嗅探 TTL 总线。

用法:
    scripts/sniff-bus.py <console_port> <bus_port> [console_baud] [bus_baud] [seconds]

例如:
    scripts/sniff-bus.py /dev/ttyACM0 /dev/ttyUSB0 115200 1000000 20

输出: 控制台行原样打印; 总线字节以 hex + 时间戳打印, 便于和 [bus] 标记对齐。

权限不足时用: sg dialout -c "..."
"""
import os
import select
import sys
import termios
import time

BAUD = {
    9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
    57600: termios.B57600, 115200: termios.B115200, 230400: termios.B230400,
    460800: termios.B460800, 500000: termios.B500000, 921600: termios.B921600,
    1000000: termios.B1000000, 2000000: termios.B2000000,
}


def open_port(path, baud):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = 0
    a[1] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0
    sp = BAUD.get(baud)
    if sp is None:
        raise SystemExit(f"不支持的波特率 {baud}, 可用: {sorted(BAUD)}")
    a[4] = a[5] = sp
    a[6][termios.VMIN] = 0
    a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


if len(sys.argv) < 3:
    sys.exit(__doc__)

console_path, bus_path = sys.argv[1], sys.argv[2]
console_baud = int(sys.argv[3]) if len(sys.argv) > 3 else 115200
bus_baud = int(sys.argv[4]) if len(sys.argv) > 4 else 1000000
secs = float(sys.argv[5]) if len(sys.argv) > 5 else 20.0

try:
    cfd = open_port(console_path, console_baud)
    bfd = open_port(bus_path, bus_baud)
except OSError as e:
    sys.exit(f"打开失败: {e}\n权限不足请用: sg dialout -c \"...\"")

print(f"console {console_path}@{console_baud}   bus {bus_path}@{bus_baud}")
print("=" * 62)

t0 = time.time()
end = t0 + secs
c_line, b_total = b"", 0

try:
    while time.time() < end:
        r, _, _ = select.select([cfd, bfd], [], [], 0.05)
        now = time.time() - t0

        if cfd in r:
            try:
                d = os.read(cfd, 512)
            except OSError:
                d = b""
            if d:
                sys.stdout.write(d.decode("utf-8", "replace"))
                sys.stdout.flush()

        if bfd in r:
            try:
                d = os.read(bfd, 512)
            except OSError:
                d = b""
            if d:
                b_total += len(d)
                hexs = " ".join(f"{x:02x}" for x in d)
                print(f"\n  >>> [BUS +{now:6.2f}s] {len(d):3d}B: {hexs}\n")
finally:
    os.close(cfd)
    os.close(bfd)

print("=" * 62)
print(f"总线共收到 {b_total} 字节")
sys.exit(0 if b_total else 1)

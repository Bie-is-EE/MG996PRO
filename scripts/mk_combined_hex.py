#!/usr/bin/env python3
"""生成 bootloader + 合法 App 描述页 + Release App 的合并 Intel HEX。

默认使用代码 Flash 的 0-based 地址（0x0000 / 0x2000 / 0x2100），与
WCH 工具链和工程内 OpenOCD flash bank 一致；WCH-LinkUtility 的
Program Address 再设置到 0x08000000。也可用 --base 0x08000000 生成物理地址版本。
"""
import argparse
import struct
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import app_meta  # noqa: E402

FLASH_BASE = 0x00000000
BOOT_MAX = 0x2000
HEADER_OFFSET = 0x2000
HEADER_SIZE = 256
APP_OFFSET = 0x2100
APP_MAX = 0xCF00
MAGIC = 0x544F474D  # "MGOT"
HEADER_VERSION = 1
HW_ID = 996


def make_header(app, meta):
    version = meta["version"]
    if len(app) == 0 or len(app) > APP_MAX:
        raise ValueError("App 大小 %d 超出范围 1..%d" % (len(app), APP_MAX))
    h = bytearray(b"\xFF" * HEADER_SIZE)
    crc = zlib.crc32(app) & 0xFFFFFFFF
    struct.pack_into("<8I", h, 0, MAGIC, HEADER_VERSION, HW_ID, version,
                     len(app), crc, 0, 0)
    hcrc = zlib.crc32(h) & 0xFFFFFFFF
    struct.pack_into("<I", h, 24, hcrc)
    return bytes(h), crc


def ihex_record(addr, rtype, data=b""):
    n = len(data)
    raw = bytes([n, (addr >> 8) & 0xFF, addr & 0xFF, rtype]) + data
    csum = (-sum(raw)) & 0xFF
    return ":" + "".join("%02X" % b for b in raw) + "%02X" % csum


def write_ihex(path, segments):
    lines = []
    upper = 0
    # 各段先按地址排序；段内按 16 字节切分。
    for base, data in sorted(segments, key=lambda x: x[0]):
        pos = 0
        while pos < len(data):
            addr = base + pos
            hi = (addr >> 16) & 0xFFFF
            if hi != upper:
                lines.append(ihex_record(0, 4, bytes([hi >> 8, hi & 0xFF])))
                upper = hi
            n = min(16, len(data) - pos)
            lines.append(ihex_record(addr & 0xFFFF, 0, data[pos:pos + n]))
            pos += n
    lines.append(":00000001FF")
    with open(path, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description="MG996Pro Bootloader+App 合并 HEX")
    ap.add_argument("--bootloader", required=True)
    ap.add_argument("--app", required=True)
    ap.add_argument("--output", required=True)
    ap.add_argument("--base", type=lambda x: int(x, 0), default=FLASH_BASE,
                    help="代码 Flash 基地址；默认 0(OpenOCD/flash bank)。物理地址版本用 0x08000000")
    args = ap.parse_args()

    with open(args.bootloader, "rb") as f:
        boot = f.read()
    with open(args.app, "rb") as f:
        app = f.read()
    if len(boot) > BOOT_MAX:
        raise ValueError("Bootloader %d 字节超过 %d 字节" % (len(boot), BOOT_MAX))
    meta = app_meta.parse(app)

    header, app_crc = make_header(app, meta)
    segments = [
        (args.base, boot),
        (args.base + HEADER_OFFSET, header),
        (args.base + APP_OFFSET, app),
    ]
    write_ihex(args.output, segments)
    print("合并 HEX: %s" % args.output)
    print("  Bootloader: %5d B @ 0x%08X" % (len(boot), args.base))
    print("  描述页    : %5d B @ 0x%08X" % (len(header), args.base + HEADER_OFFSET))
    print("  ReleaseApp: %5d B @ 0x%08X  CRC32=0x%08X  version=%d" %
          (len(app), args.base + APP_OFFSET, app_crc, meta["version"]))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as e:
        print("错误：%s" % e, file=sys.stderr)
        raise SystemExit(1)

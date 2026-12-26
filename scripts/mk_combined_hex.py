#!/usr/bin/env python3
"""生成 bootloader + 合法 App 描述页 + Release App 的合并 Intel HEX。

默认使用代码 Flash 的 0-based 地址（0x0000 / 0x2000 / 0x2100），与
WCH 工具链和工程内 OpenOCD flash bank 一致；WCH-LinkUtility 的
Program Address 再设置到 0x08000000。也可用 --base 0x08000000 生成物理地址版本。

默认输出单一连续地址段：Bootloader 与描述页之间的空洞按 CH32V20x 擦除后的
字值 0xE339E339 填充，避免依赖工具的地址断段处理。
输出行尾强制使用 CRLF，与 WCH 工具链/objcopy 生成的 HEX 保持一致。实测
WCH-LinkUtility 会把 LF-only HEX 提前截断，出现 Verify 通过但只烧录部分地址。
需要旧的稀疏两段格式时加 --sparse；工具仍要求 CRLF 行尾。
"""
import argparse
import struct
import sys
import zlib

FLASH_BASE = 0x00000000
BOOT_MAX = 0x2000
HEADER_OFFSET = 0x2000
HEADER_SIZE = 256
APP_OFFSET = 0x2100
# 0xE000~0xEFFF 为控制表备份页，0xF000~0xFFFF 为配置日志页，均不参与 App 区。
APP_MAX = 0xBF00
MAGIC = 0x544F474D  # "MGOT"
HEADER_VERSION = 2
HW_ID = 996
ERASED_WORD = bytes([0x39, 0xE3, 0x39, 0xE3])  # 0xE339E339


def make_header(app):
    if len(app) == 0 or len(app) > APP_MAX:
        raise ValueError("App 大小 %d 超出范围 1..%d" % (len(app), APP_MAX))
    h = bytearray(b"\xFF" * HEADER_SIZE)
    crc = zlib.crc32(app) & 0xFFFFFFFF
    struct.pack_into("<7I", h, 0, MAGIC, HEADER_VERSION, HW_ID,
                     len(app), crc, 0, 0)
    hcrc = zlib.crc32(h) & 0xFFFFFFFF
    struct.pack_into("<I", h, 20, hcrc)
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
    # WCH-LinkUtility 是 Windows 工具；WCH 工具链生成的 HEX 使用 CRLF。
    # LF-only 文件在部分版本中会被提前截断（Verify 仍可能通过但只烧了前一段）。
    with open(path, "w", encoding="ascii", newline="") as f:
        f.write("\r\n".join(lines) + "\r\n")


def main():
    ap = argparse.ArgumentParser(description="MG996Pro Bootloader+App 合并 HEX")
    ap.add_argument("--bootloader", required=True)
    ap.add_argument("--app", required=True)
    ap.add_argument("--output", required=True)
    ap.add_argument("--base", type=lambda x: int(x, 0), default=FLASH_BASE,
                    help="代码 Flash 基地址；默认 0(OpenOCD/flash bank)。物理地址版本用 0x08000000")
    ap.add_argument("--sparse", action="store_true",
                    help="保留旧的不连续两段 HEX 格式（不填充 Bootloader 与描述页之间的空洞）")
    args = ap.parse_args()

    with open(args.bootloader, "rb") as f:
        boot = f.read()
    with open(args.app, "rb") as f:
        app = f.read()
    if len(boot) > BOOT_MAX:
        raise ValueError("Bootloader %d 字节超过 %d 字节" % (len(boot), BOOT_MAX))
    header, app_crc = make_header(app)
    if args.sparse:
        segments = [
            (args.base, boot),
            (args.base + HEADER_OFFSET, header),
            (args.base + APP_OFFSET, app),
        ]
        note = "保留不连续地址段"
    else:
        # 单一连续地址段：把 Bootloader 与描述页之间、以及描述页与 App 之间
        # 的空洞填成硬件擦除态，避免 WCH-LinkUtility 误判多段 HEX。
        end = APP_OFFSET + len(app)
        img = bytearray(ERASED_WORD * ((end + 3) // 4))
        img = img[:end]
        img[0:len(boot)] = boot
        img[HEADER_OFFSET:HEADER_OFFSET + HEADER_SIZE] = header
        img[APP_OFFSET:APP_OFFSET + len(app)] = app
        segments = [(args.base, bytes(img))]
        note = "连续地址段，空洞填充 0xE339E339"
    write_ihex(args.output, segments)
    print("合并 HEX: %s" % args.output)
    print("  格式      : %s" % note)
    print("  行尾      : CRLF")
    print("  Bootloader: %5d B @ 0x%08X" % (len(boot), args.base))
    print("  描述页    : %5d B @ 0x%08X" % (len(header), args.base + HEADER_OFFSET))
    print("  ReleaseApp: %5d B @ 0x%08X  CRC32=0x%08X" %
          (len(app), args.base + APP_OFFSET, app_crc))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as e:
        print("错误：%s" % e, file=sys.stderr)
        raise SystemExit(1)

#!/usr/bin/env python3
"""OTA App 镜像末尾的固件元数据（版本/HW ID）编解码。"""
import re
import struct
from pathlib import Path

APP_META_MAGIC = 0x5641474D          # 内存字节 "MGAV"
APP_META_SIZE = 32
APP_META_HW_ID = 996
APP_META_FORMAT = "<8I"              # magic, version, hw_id, flags, 4 reserved words
APP_MAX_SIZE = 0xCF00


def build(version, hw_id=APP_META_HW_ID, flags=0):
    version = int(version)
    if not (1 <= version <= 255):
        raise ValueError("固件版本必须是 1..255")
    return struct.pack(APP_META_FORMAT, APP_META_MAGIC, version, int(hw_id),
                       int(flags), 0, 0, 0, 0)


def parse(image):
    image = bytes(image)
    if len(image) < APP_META_SIZE:
        raise ValueError("镜像太短，没有固件元数据尾部")
    vals = struct.unpack(APP_META_FORMAT, image[-APP_META_SIZE:])
    magic, version, hw_id, flags = vals[:4]
    if magic != APP_META_MAGIC:
        raise ValueError("镜像缺少 MGAV 固件元数据尾部")
    if hw_id != APP_META_HW_ID:
        raise ValueError("镜像 HW ID=%d，与 MG996Pro 的 %d 不匹配" %
                         (hw_id, APP_META_HW_ID))
    if not (1 <= version <= 255):
        raise ValueError("镜像内嵌固件版本 %d 超出 1..255" % version)
    return {"version": version, "hw_id": hw_id, "flags": flags}


def read_version_header(path):
    text = Path(path).read_text(encoding="utf-8")
    m = re.search(r"^\s*#define\s+MG_FW_VERSION\s+([0-9]+)[uUlL]*\b",
                  text, re.M)
    if not m:
        raise ValueError("找不到 MG_FW_VERSION: %s" % path)
    version = int(m.group(1), 10)
    if not (1 <= version <= 255):
        raise ValueError("MG_FW_VERSION 必须是 1..255")
    return version

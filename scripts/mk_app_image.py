#!/usr/bin/env python3
"""把编译出的 App 代码 .bin 加上 32 字节固件元数据尾部，生成 OTA 镜像。

版本号只从 firmware/fw_version.h 读取，不提供命令行覆盖参数。
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import app_meta  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description="生成带固件元数据的 OTA App .bin")
    ap.add_argument("--input", required=True, help="objcopy 生成的纯代码 .bin")
    ap.add_argument("--output", required=True, help="输出 OTA .bin")
    ap.add_argument("--version-header", required=True,
                    help="定义 MG_FW_VERSION 的头文件")
    args = ap.parse_args()

    version = app_meta.read_version_header(args.version_header)
    code = Path(args.input).read_bytes()
    meta = app_meta.build(version)
    image = code + meta
    if len(image) > app_meta.APP_MAX_SIZE:
        raise ValueError("App 镜像 %d 字节超过区上限 %d 字节" %
                         (len(image), app_meta.APP_MAX_SIZE))
    Path(args.output).write_bytes(image)
    print("OTA App: %d B (代码 %d B + 元数据 %d B), Firmware Version=%d" %
          (len(image), len(code), len(meta), version))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as e:
        print("错误：%s" % e, file=sys.stderr)
        raise SystemExit(1)

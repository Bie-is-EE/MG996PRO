#!/usr/bin/env python3
"""通过 OpenOCD 读取控制层真实变量，验证 149~152 / 156~161 自定义参数。

DXL 对 149~155 的读回优先返回写入覆盖层，因此只做 READ 无法发现内部被
符号扩展成负数的问题。本测试写入边界值后，直接读 RAM 中的
s_pdb / s_hold_ma / s_db_igate / s_db_ighyst，并用 DXL 读回作对照。
电流环 Kp/Ki/α（156~161）另外直接读取 s_kp / s_ki / s_lp 的 float 值，
验证缩放、夹紧和 DXL 读回。

需要 WCH-Link + OpenOCD，且当前运行的 Release App 必须与 --elf/--bin 匹配。
测试期间会关闭 Torque（结束后保持关闭），并在结束时恢复 149~152 / 156~161 原值。

用法:
  MG996PRO_PORT=/dev/ttyUSB0 python3 tests/ctrl_custom_internal_test.py
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import time
import zlib
from pathlib import Path

import serial
import struct

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import ota  # noqa: E402

APP_HEADER_ADDR = 0x08002000
APP_HEADER_MAGIC = 0x544F474D

FIELDS = (
    ("PDB", 149, "s_pdb"),
    ("PHOLD", 150, "s_hold_ma"),
    ("PDIG", 151, "s_db_igate"),
    ("PDIH", 152, "s_db_ighyst"),
)
BOUNDARIES = (0, 127, 128, 200, 255)
FLOAT_FIELDS = (
    ("CUR_KP", 156, "s_kp", 1000.0),
    ("CUR_KI", 158, "s_ki", 10.0),
    ("CUR_LPF", 160, "s_lp", 10000.0),
)
CUR_CASES = (
    ("常规值", {156:1500, 158:3000, 160:800}, {156:1500, 158:3000, 160:800}),
    ("上限值", {156:10000, 158:30000, 160:10000}, {156:10000, 158:30000, 160:10000}),
    ("越界夹紧", {156:20000, 158:40000, 160:50}, {156:10000, 158:30000, 160:100}),
    ("零/最小", {156:0, 158:0, 160:100}, {156:0, 158:0, 160:100}),
)


def _first_existing(*candidates):
    for c in candidates:
        if not c:
            continue
        if Path(c).is_file():
            return str(c)
    return None


def resolve_tools(args):
    nm = args.nm or _first_existing(
        os.environ.get("NM_BIN"),
        shutil.which("riscv-none-elf-nm"),
        ROOT / "tools/xpack-riscv-none-elf-gcc-12.2.0-1/bin/riscv-none-elf-nm")
    openocd = args.openocd or _first_existing(
        os.environ.get("OPENOCD_BIN"),
        ROOT / "tools/openocd-wch/bin/openocd",
        shutil.which("openocd"))
    target = args.target or _first_existing(
        os.environ.get("TARGET_CFG"),
        ROOT / "tools/openocd-wch/share/openocd/scripts/target/wch-riscv.cfg")
    if not nm:
        raise RuntimeError("找不到 riscv-none-elf-nm，可用 --nm 指定")
    if not openocd:
        raise RuntimeError("找不到 OpenOCD，可用 --openocd / OPENOCD_BIN 指定")
    if not target:
        raise RuntimeError("找不到 wch-riscv.cfg，可用 --target / TARGET_CFG 指定")
    return nm, openocd, target


def read_symbols(nm, elf, names):
    out = subprocess.check_output([nm, "-n", "--defined-only", str(elf)],
                                  text=True, timeout=10)
    found = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) >= 3 and p[2] in names:
            found[p[2]] = int(p[0], 16)
    missing = [n for n in names if n not in found]
    if missing:
        raise RuntimeError("ELF 中缺少符号: %s（需要未 strip 的 Release ELF）" %
                           ", ".join(missing))
    return found


def run_ocd(openocd, target, commands):
    argv = [openocd, "-f", target]
    for c in commands:
        argv += ["-c", c]
    p = subprocess.run(argv, capture_output=True, text=True, timeout=20)
    if p.returncode != 0:
        raise RuntimeError("OpenOCD 失败 (rc=%d):\n%s%s" %
                           (p.returncode, p.stdout, p.stderr))
    return p.stdout + p.stderr


def parse_ocd_subwords(out, addr, width, count):
    pat = re.compile(r"0x%08x:\s+((?:[0-9a-fA-F]{%d}\s*){%d})" %
                     (addr, width, count), re.I)
    m = pat.search(out)
    if not m:
        raise RuntimeError("OpenOCD 输出中没有地址 0x%08X 的 %d 个 %d 位值" %
                           (addr, count, width * 4))
    tags = m.group(1).split()
    return [int(x, 16) for x in tags]


def verify_running_image(openocd, target, bin_path):
    data = Path(bin_path).read_bytes()
    expect_crc = zlib.crc32(data) & 0xFFFFFFFF
    out = run_ocd(openocd, target, ["init", "mdw 0x%08x 5" % APP_HEADER_ADDR,
                                    "exit"])
    words = parse_ocd_subwords(out, APP_HEADER_ADDR, 8, 5)
    magic, header_ver, hw_id, app_size, app_crc = words
    if magic != APP_HEADER_MAGIC:
        raise RuntimeError("App 描述页 magic=0x%08X，设备可能不在正常 App" % magic)
    if header_ver != 2 or hw_id != 996:
        raise RuntimeError("App 描述页不匹配: version=%d hw_id=%d" %
                           (header_ver, hw_id))
    if app_size != len(data) or app_crc != expect_crc:
        raise RuntimeError(
            "运行中的 App 与测试镜像不一致（设备 size=%d crc=0x%08X，"
            "本地 size=%d crc=0x%08X）；请先烧入对应 Release 镜像" %
            (app_size, app_crc, len(data), expect_crc))


def read_ram_halfwords(openocd, target, syms):
    names = [f[2] for f in FIELDS]
    cmds = ["init"] + ["mdh 0x%08x" % syms[n] for n in names] + ["exit"]
    out = run_ocd(openocd, target, cmds)
    values = {}
    for line in out.splitlines():
        m = re.search(r"0x([0-9a-fA-F]+):\s+([0-9a-fA-F]{4})\s*$", line)
        if m:
            values[int(m.group(1), 16)] = int(m.group(2), 16)
    result = {}
    for n in names:
        a = syms[n]
        if a not in values:
            raise RuntimeError("OpenOCD 未返回符号 %s 的值" % n)
        result[n] = values[a]
    return result


def read_ram_floats(openocd, target, syms):
    names = [f[2] for f in FLOAT_FIELDS]
    cmds = ["init"] + ["mdw 0x%08x 1" % syms[n] for n in names] + ["exit"]
    out = run_ocd(openocd, target, cmds)
    values = {}
    for line in out.splitlines():
        m = re.search(r"0x([0-9a-fA-F]+):\s+([0-9a-fA-F]{8})\s*$", line)
        if m:
            values[int(m.group(1), 16)] = int(m.group(2), 16)
    result = {}
    for n in names:
        a = syms[n]
        if a not in values:
            raise RuntimeError("OpenOCD 未返回符号 %s 的值" % n)
        result[n] = struct.unpack("<f", struct.pack("<I", values[a]))[0]
    return result


def dxl_xfer(ser, dxl_id, inst, param, timeout=0.4):
    ser.reset_input_buffer()
    ser.write(ota.dxl_frame(dxl_id, inst, param))
    ser.flush()
    return ota.read_dxl_status(ser, timeout)


def write_bytes(ser, dxl_id, addr, data):
    pkt = dxl_xfer(ser, dxl_id, 0x03, bytes([addr & 0xFF, addr >> 8]) + bytes(data))
    if pkt is None:
        raise RuntimeError("写地址 %d 无应答" % addr)
    if pkt[8] != 0:
        raise RuntimeError("写地址 %d 返回 err=0x%02X" % (addr, pkt[8]))


def read_bytes(ser, dxl_id, addr, n):
    pkt = dxl_xfer(ser, dxl_id, 0x02,
                   bytes([addr & 0xFF, addr >> 8, n & 0xFF, n >> 8]))
    if pkt is None:
        raise RuntimeError("读地址 %d 无应答" % addr)
    if pkt[8] != 0:
        raise RuntimeError("读地址 %d 返回 err=0x%02X" % (addr, pkt[8]))
    data = list(pkt[9:-2])
    if len(data) != n:
        raise RuntimeError("读地址 %d 长度异常: %d != %d" % (addr, len(data), n))
    return data


def main():
    ap = argparse.ArgumentParser(description="检查 149~152 / 156~161 内部控制层值（OpenOCD）")
    ap.add_argument("--port", default=os.environ.get("MG996PRO_PORT", "/dev/ttyUSB0"))
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--baud", type=int, default=4000000)
    ap.add_argument("--elf", default=str(ROOT / "firmware/build/release/firmware_release.elf"))
    ap.add_argument("--bin", default=None,
                    help="与 ELF 对应的 Release .bin（默认同目录同名）")
    ap.add_argument("--openocd", default=None)
    ap.add_argument("--target", default=None)
    ap.add_argument("--nm", default=None)
    args = ap.parse_args()

    elf = Path(args.elf)
    bin_path = Path(args.bin) if args.bin else elf.with_suffix(".bin")
    if not elf.is_file():
        print("找不到 ELF: %s" % elf, file=sys.stderr)
        return 2
    if not bin_path.is_file():
        print("找不到 bin: %s" % bin_path, file=sys.stderr)
        return 2

    passed = 0
    failed = 0

    def check(label, ok, detail=""):
        nonlocal passed, failed
        print("  [%s] %-34s %s" % ("PASS" if ok else "FAIL", label, detail))
        if ok:
            passed += 1
        else:
            failed += 1

    try:
        nm, openocd, target = resolve_tools(args)
        verify_running_image(openocd, target, bin_path)
        syms = read_symbols(nm, elf,
                            [f[2] for f in FIELDS] +
                            [f[2] for f in FLOAT_FIELDS])
    except Exception as e:
        print("准备失败：%s" % e, file=sys.stderr)
        return 2

    print("=== 自定义参数内部控制层边界测试 ===")
    print("  运行镜像匹配: size=%d crc=0x%08X" %
          (bin_path.stat().st_size, zlib.crc32(bin_path.read_bytes()) & 0xFFFFFFFF))
    print("  边界值: %s" % ", ".join(str(v) for v in BOUNDARIES))
    print("  内部变量: %s" % ", ".join("%s@0x%08X" % (f[2], syms[f[2]]) for f in FIELDS))

    ser = None
    original = None
    original_cur = None
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
        time.sleep(0.05)
        write_bytes(ser, args.id, 64, [0])
        original = read_bytes(ser, args.id, 149, 4)
        original_cur = read_bytes(ser, args.id, 156, 6)

        for v in BOUNDARIES:
            for _, addr, _ in FIELDS:
                write_bytes(ser, args.id, addr, [v])
            time.sleep(0.01)

            readback = read_bytes(ser, args.id, 149, 4)
            internal = read_ram_halfwords(openocd, target, syms)
            for i, (name, addr, sym) in enumerate(FIELDS):
                got_i = internal[sym]
                got_r = readback[i]
                check("地址 %d %s=%d" % (addr, name, v),
                      got_i == v and got_r == v,
                      "内部=%d(0x%04X) 读回=%d" % (got_i, got_i, got_r))

        for label, raw, expected in CUR_CASES:
            for _, addr, _, _ in FLOAT_FIELDS:
                n = 2
                write_bytes(ser, args.id, addr,
                            (raw[addr] & 0xFFFF).to_bytes(n, "little"))
            time.sleep(0.01)
            readback = read_bytes(ser, args.id, 156, 6)
            internal = read_ram_floats(openocd, target, syms)
            for name, addr, sym, scale in FLOAT_FIELDS:
                got_i = internal[sym]
                want_i = expected[addr] / scale
                idx = addr - 156
                got_r = readback[idx] | (readback[idx + 1] << 8)
                check("%s 地址%d %s" % (label, addr, name),
                      abs(got_i - want_i) < 0.001 and got_r == expected[addr],
                      "内部=%.6f(期望%.6f) 读回=%d(期望%d)" %
                      (got_i, want_i, got_r, expected[addr]))
    except Exception as e:
        print("测试失败：%s" % e, file=sys.stderr)
        failed += 1
    finally:
        if ser is not None:
            try:
                if original is not None:
                    write_bytes(ser, args.id, 149, original)
                    print("  恢复 149~152 原值: %s" % original)
                if original_cur is not None:
                    write_bytes(ser, args.id, 156, original_cur)
                    print("  恢复 156~161 原值: %s" % original_cur)
            except Exception as e:
                print("恢复 149~152 失败：%s" % e, file=sys.stderr)
                failed += 1
            try:
                ser.close()
            except Exception:
                pass

    print("\n内部边界测试结果: %d PASS / %d FAIL" % (passed, failed))
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())

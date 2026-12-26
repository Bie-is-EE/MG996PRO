#!/usr/bin/env python3
"""通过 OpenOCD 读取内部控制量，验证 Goal PWM/Current 的 Limit 约束。

覆盖：
  - Goal PWM 有效限幅 = min(|Goal PWM|, PWM Limit)，并同步到 PWM 直接输出；
  - 降低 PWM Limit 后，已有的超限 Goal PWM 立即收窄；
  - mode 0 的 Goal Current 被 Current Limit 钳位；
  - mode 5 的电流上限为 min(|Goal Current|, Current Limit)；
  - 降低 Limit 后重新抬高 Limit，未改写的 Goal 原值按新 Limit 重新生效。

需要 WCH-Link + OpenOCD，且当前运行的 Release App 必须与 --elf/--bin 匹配。
测试期间会关闭 Torque，并临时改 Operating Mode/Drive Mode/Limit；退出时恢复
Operating Mode、Drive Mode、PWM Limit、Current Limit，Torque 保持关闭。

用法:
  MG996PRO_PORT=/dev/ttyUSB0 python3 tests/limit_internal_test.py
"""
import argparse
import os
import re
import sys
import time
from pathlib import Path

import serial

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))
from ctrl_custom_internal_test import (  # noqa: E402
    read_bytes,
    read_symbols,
    resolve_tools,
    run_ocd,
    verify_running_image,
    write_bytes,
)

SYMBOLS = ("s_limit", "s_goal_duty", "s_ref_ma", "s_vimax")


def read_i16(openocd, target, syms, names):
    cmds = ["init"] + ["mdh 0x%08x" % syms[n] for n in names] + ["exit"]
    out = run_ocd(openocd, target, cmds)
    values = {}
    for line in out.splitlines():
        m = re.search(r"0x([0-9a-fA-F]+):\s+([0-9a-fA-F]{4})\s*$", line)
        if m:
            values[int(m.group(1), 16)] = int(m.group(2), 16)
    result = {}
    for n in names:
        if syms[n] not in values:
            raise RuntimeError("OpenOCD 未返回符号 %s 的值" % n)
        v = values[syms[n]]
        result[n] = v - 0x10000 if (v & 0x8000) else v
    return result


def main():
    ap = argparse.ArgumentParser(description="验证 Goal PWM/Current 的 Limit 内部控制值")
    ap.add_argument("--port", default=os.environ.get("MG996PRO_PORT", "/dev/ttyUSB0"))
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--baud", type=int, default=4000000)
    ap.add_argument("--elf", default=str(ROOT / "firmware/build/release/firmware_release.elf"))
    ap.add_argument("--bin", default=None)
    ap.add_argument("--openocd", default=None)
    ap.add_argument("--target", default=None)
    ap.add_argument("--nm", default=None)
    args = ap.parse_args()

    elf = Path(args.elf)
    bin_path = Path(args.bin) if args.bin else elf.with_suffix(".bin")
    if not elf.is_file() or not bin_path.is_file():
        print("找不到 Release ELF/bin", file=sys.stderr)
        return 2

    passed = 0
    failed = 0
    def check(label, ok, detail=""):
        nonlocal passed, failed
        print("  [%s] %-52s %s" % ("PASS" if ok else "FAIL", label, detail))
        if ok:
            passed += 1
        else:
            failed += 1

    nm, openocd, target = resolve_tools(args)
    verify_running_image(openocd, target, bin_path)
    syms = read_symbols(nm, elf, set(SYMBOLS))

    def internal():
        return read_i16(openocd, target, syms, SYMBOLS)

    def read_u16(addr):
        return int.from_bytes(bytes(read_bytes(ser, args.id, addr, 2)), "little")

    def write_u16(addr, value):
        write_bytes(ser, args.id, addr, value.to_bytes(2, "little"))

    def settle():
        time.sleep(0.7)

    ser = None
    orig = None
    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.05)
        time.sleep(0.05)
        write_bytes(ser, args.id, 64, [0])
        orig = {
            "mode": read_bytes(ser, args.id, 11, 1)[0],
            "drive": read_bytes(ser, args.id, 10, 1)[0],
            "plim": read_u16(36),
            "clim": read_u16(38),
        }
        write_bytes(ser, args.id, 10, [0])  # 避免 bit3 自动使能
        settle()

        # ---- PWM: GoalPWM 800 在 Limit 885 下生效；Limit 降到 300 后收窄 ----
        write_bytes(ser, args.id, 11, [16])
        settle()
        write_u16(36, 885)
        settle()
        write_bytes(ser, args.id, 100, (800).to_bytes(2, "little"))
        time.sleep(0.05)
        v = internal()
        check("PWM: Limit885 GoalPWM800 -> s_limit≈903",
              v["s_limit"] == 903, "s_limit=%d" % v["s_limit"])
        check("PWM: Limit885 GoalPWM800 -> s_goal_duty≈903",
              v["s_goal_duty"] == 903, "s_goal_duty=%d" % v["s_goal_duty"])
        write_u16(36, 300)
        settle()
        v = internal()
        check("PWM: Limit降到300 -> 已有GoalPWM收窄到s_limit≈338",
              v["s_limit"] == 338, "s_limit=%d" % v["s_limit"])
        check("PWM: Limit降到300 -> s_goal_duty≈338",
              v["s_goal_duty"] == 338, "s_goal_duty=%d" % v["s_goal_duty"])
        check("PWM: GoalPWM寄存器保留原值800",
              read_u16(100) == 800, "GoalPWM=%d" % read_u16(100))
        write_u16(36, 885)
        settle()
        v = internal()
        check("PWM: Limit恢复885后s_limit回到≈903",
              v["s_limit"] == 903, "s_limit=%d" % v["s_limit"])

        # ---- mode 0: GoalCurrent 由 Current Limit 钳位 ----
        write_bytes(ser, args.id, 11, [0])
        settle()
        write_u16(38, 2200)
        settle()
        write_u16(102, 1500)
        time.sleep(0.05)
        v = internal()
        check("mode0: CurrentLimit2200 GoalCurrent1500 -> s_ref≈1500",
              v["s_ref_ma"] == 1500, "s_ref_ma=%d" % v["s_ref_ma"])
        write_u16(38, 500)
        settle()
        v = internal()
        check("mode0: CurrentLimit降到500 -> s_ref收窄到500",
              v["s_ref_ma"] == 500, "s_ref_ma=%d" % v["s_ref_ma"])
        check("mode0: CurrentLimit降到500 -> s_vimax=500",
              v["s_vimax"] == 500, "s_vimax=%d" % v["s_vimax"])
        write_u16(38, 2200)
        settle()
        v = internal()
        check("mode0: CurrentLimit恢复2200后s_ref回到1500",
              v["s_ref_ma"] == 1500, "s_ref_ma=%d" % v["s_ref_ma"])

        # ---- mode 5: s_vimax = min(GoalCurrent, CurrentLimit) ----
        write_bytes(ser, args.id, 11, [5])
        settle()
        write_u16(38, 1000)
        settle()
        write_u16(102, 600)
        time.sleep(0.05)
        v = internal()
        check("mode5: GoalCurrent600 CurrentLimit1000 -> s_vimax=600",
              v["s_vimax"] == 600, "s_vimax=%d" % v["s_vimax"])
        write_u16(38, 400)
        settle()
        v = internal()
        check("mode5: CurrentLimit降到400 -> s_vimax=400",
              v["s_vimax"] == 400, "s_vimax=%d" % v["s_vimax"])
        write_u16(38, 1000)
        settle()
        v = internal()
        check("mode5: CurrentLimit恢复1000后s_vimax回到600",
              v["s_vimax"] == 600, "s_vimax=%d" % v["s_vimax"])
    except Exception as e:
        print("测试失败：%s" % e, file=sys.stderr)
        failed += 1
    finally:
        if ser is not None:
            try:
                write_bytes(ser, args.id, 64, [0])
                if orig is not None:
                    write_u16(36, orig["plim"])
                    write_u16(38, orig["clim"])
                    write_bytes(ser, args.id, 10, [orig["drive"]])
                    write_bytes(ser, args.id, 11, [orig["mode"]])
                    time.sleep(0.7)
                    write_bytes(ser, args.id, 64, [0])
                    print("  已恢复 Mode=%d Drive=%d PWMLimit=%d CurrentLimit=%d" %
                          (orig["mode"], orig["drive"], orig["plim"], orig["clim"]))
            except Exception as e:
                print("恢复失败：%s" % e, file=sys.stderr)
                failed += 1
            try:
                ser.close()
            except Exception:
                pass

    print("\nLimit 内部测试结果: %d PASS / %d FAIL" % (passed, failed))
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())

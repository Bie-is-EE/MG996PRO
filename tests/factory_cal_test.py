#!/usr/bin/env python3
"""MG996Pro 出厂校准扩展指令（0x60）独立回归测试。

测试对象是 flash_ui 的出厂校准后端（flash_core.py），与 ct_test.py 分开，
避免 Control Table Backup 测试把 Backup Ready 置 1。

本脚本会：
  1. 测试 GET/错误参数应答和 Torque 互锁；
  2. CLEAR 校准记录并验证重启后的默认值；
  3. 用指定方向标志重新采电流零点并保存，验证重启后生效；
  4. 用原始编码器角度和 Present Position 核对方向反转映射；
  5. 检查 Torque=0 时 Present Current 回到 0 附近；
  6. 可选执行 FACTORY_RESET(0x02)，确认校准不被清除，并恢复原 Operating Mode。

校准要求电机静止；脚本会关闭 Torque，但不会判断转轴是否静止。
若测试前没有有效校准且磁铁是翻面的，必须显式传 --invert。

用法：
  MG996PRO_PORT=/dev/ttyUSB0 python3 tests/factory_cal_test.py --invert 1
  MG996PRO_PORT=/dev/ttyUSB0 python3 tests/factory_cal_test.py --invert 1 --factory-reset
"""
import argparse
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "flash_ui"))

import flash_core as core

FAILS = []
SKIPS = []
PASSES = 0
ERR_MASK = 0x7F


def check(name, ok, detail=""):
    global PASSES
    print("  [%s] CAL  %-48s %s" % ("PASS" if ok else "FAIL", name, detail))
    if ok:
        PASSES += 1
    else:
        FAILS.append((name, detail))


def skip(name, detail=""):
    print("  [SKIP] CAL  %-48s %s" % (name, detail))
    SKIPS.append((name, detail))


def low_cal_cmd(path, dxl_id, baud, param, timeout=1.0):
    """绕过 flash_core 的高级封装，检查原始 0x60 响应/错误码。"""
    with core.open_serial(path, baud) as ser:
        pkt = core._xfer(
            ser, core.dxl_frame(dxl_id, core.INST_MG_FACTORY_CAL, param),
            dxl_id, timeout)
        if pkt is None:
            return None
        return pkt[8], bytes(pkt[9:-2])


def raw_instruction(path, dxl_id, baud, inst, param, timeout=1.0):
    with core.open_serial(path, baud) as ser:
        pkt = core._xfer(
            ser, core.dxl_frame(dxl_id, inst, param), dxl_id, timeout)
        return None if pkt is None else pkt[8]


def wait_online(path, dxl_id, baud, wait=2.0, timeout=6.0):
    time.sleep(wait)
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            return core.read_calibration(path, dxl_id, baud, retries=1)
        except Exception as e:
            last = e
            time.sleep(0.25)
    raise RuntimeError("设备重启后未重新响应：%s" % last)


def set_torque_off(path, dxl_id, baud):
    data = core.read_register(path, dxl_id, baud, 64, 1)
    if data[0] != 0:
        core.write_register(path, dxl_id, baud, 64, 1, 0)
        data = core.read_register(path, dxl_id, baud, 64, 1)
    return data[0] == 0


def same_cal(a, b):
    return (a["valid"] == b["valid"] and a["invert"] == b["invert"] and
            a["zero_q4"] == b["zero_q4"] and a["mag_q4"] == b["mag_q4"])


def main():
    ap = argparse.ArgumentParser(description="MG996Pro 出厂校准回归测试")
    ap.add_argument("--port",
                    default=os.environ.get("MG996PRO_PORT", "/dev/ttyUSB0"))
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--baud", type=int, choices=core.BAUD_RATES,
                    default=4000000)
    ap.add_argument("--invert", type=int, choices=(0, 1), default=None,
                    help="重校准后的编码器方向；缺省沿用当前有效校准的方向")
    ap.add_argument("--factory-reset", action="store_true",
                    help="额外验证 FACTORY_RESET(0x02) 保留校准（会恢复出厂 EEPROM，"
                         "除 ID/Baud 外的自定义设置将丢失；脚本恢复原 Operating Mode）")
    args = ap.parse_args()

    try:
        initial = core.read_calibration(args.port, args.id, args.baud)
        backup0 = initial["backup_ready"]
        info = core.read_info(args.port, args.id, args.baud)
        fw = info["firmware_version"]
        mode0 = core.read_register(args.port, args.id, args.baud, 11, 1)[0]
        print("初始状态：fw=%s valid=%s invert=%s backup=%s mode=%s" %
              (fw, initial["valid"], initial["invert"], backup0, mode0))

        check("GET 状态响应 6 字节、可解析",
              isinstance(initial, dict) and
              set(initial) >= {"valid", "invert", "zero_q4", "mag_q4",
                               "zero_adc", "mag_adc"},
              str(initial))
        check("Backup Ready(147) 可读", backup0 is not None,
              "值=%s" % backup0)

        # 非破坏性的协议错误码检查。
        parsed = low_cal_cmd(args.port, args.id, args.baud, bytes([0x7F]), 0.8)
        err = None if parsed is None else parsed[0] & ERR_MASK
        check("未知校准子命令返回 DATA_RANGE(4)", err == 4,
              "err=%s" % (None if parsed is None else hex(parsed[0])))
        parsed = low_cal_cmd(args.port, args.id, args.baud,
                             bytes([core.MGCAL_GET, 0]), 0.8)
        err = None if parsed is None else parsed[0] & ERR_MASK
        check("GET 多余参数返回 DATA_LENGTH(5)", err == 5,
              "err=%s" % (None if parsed is None else hex(parsed[0])))
        parsed = low_cal_cmd(args.port, args.id, args.baud,
                             bytes([core.MGCAL_RUN, 0x80]), 0.8)
        err = None if parsed is None else parsed[0] & ERR_MASK
        check("CAL 非法 flags 返回 DATA_RANGE(4)", err == 4,
              "err=%s" % (None if parsed is None else hex(parsed[0])))

        check("测试前 Torque 已关闭", set_torque_off(
            args.port, args.id, args.baud), "")
        time.sleep(0.3)

        # Torque 互锁：仅在 Current 模式且 Goal Current=0 时执行，
        # 这样使能后没有输出，不会运动。
        mode_now = core.read_register(args.port, args.id, args.baud, 11, 1)[0]
        goal_cur = int.from_bytes(
            core.read_register(args.port, args.id, args.baud, 102, 2),
            "little", signed=True)
        before_interlock = core.read_calibration(
            args.port, args.id, args.baud)
        if mode_now == 0 and goal_cur == 0:
            core.write_register(args.port, args.id, args.baud, 64, 1, 1)
            time.sleep(0.25)
            tq = core.read_register(args.port, args.id, args.baud, 64, 1)[0]
            if tq == 1:
                parsed = low_cal_cmd(
                    args.port, args.id, args.baud,
                    bytes([core.MGCAL_RUN, core.MGCAL_FLAG_INVERT]), 1.0)
                err = None if parsed is None else parsed[0] & ERR_MASK
                check("Torque=1 时 CAL 返回 ACCESS(7)", err == 7,
                      "err=%s" % (None if parsed is None else hex(parsed[0])))
                set_torque_off(args.port, args.id, args.baud)
                time.sleep(0.2)
                after = core.read_calibration(
                    args.port, args.id, args.baud)
                check("被拒绝的 CAL 不改变校准记录",
                      same_cal(before_interlock, after), str(after))
            else:
                skip("Torque 互锁", "使能扭矩失败")
        else:
            skip("Torque 互锁", "当前不是 Current/GoalCurrent=0 安全状态")

        # 先清掉旧记录，再重新校准；高级封装包含关闭 Torque、自动重启和复核。
        st_clear = core.clear_calibration(args.port, args.id, args.baud)
        check("CLEAR 重启后校准无效、方向正常、零点回默认",
              (not st_clear["valid"]) and (not st_clear["invert"]) and
              st_clear["zero_q4"] == 0x8000 and st_clear["mag_q4"] == 0,
              str(st_clear))
        check("CLEAR 不改变 Backup Ready",
              st_clear["backup_ready"] == backup0,
              "%s -> %s" % (backup0, st_clear["backup_ready"]))

        invert = args.invert
        if invert is None:
            invert = 1 if initial["valid"] and initial["invert"] else 0

        st_cal = core.calibrate(args.port, args.id, args.baud,
                                invert=bool(invert))
        check("CAL 重启后记录有效、方向标志与请求一致",
              st_cal["valid"] and (st_cal["invert"] == bool(invert)),
              str(st_cal))
        check("电流零点/底噪在固件接受范围内",
              0x6000 <= st_cal["zero_q4"] <= 0xA000 and
              st_cal["mag_q4"] <= 0x0400,
              "zero_q4=0x%04X mag_q4=0x%04X" %
              (st_cal["zero_q4"], st_cal["mag_q4"]))
        check("CAL 不改变 Backup Ready",
              st_cal["backup_ready"] == backup0,
              "%s -> %s" % (backup0, st_cal["backup_ready"]))

        set_torque_off(args.port, args.id, args.baud)
        time.sleep(0.25)
        raw = int.from_bytes(
            core.read_register(args.port, args.id, args.baud, 165, 2),
            "little")
        pos = int.from_bytes(
            core.read_register(args.port, args.id, args.baud, 132, 4),
            "little", signed=True)
        drive = core.read_register(args.port, args.id, args.baud, 10, 1)[0]
        homing = int.from_bytes(
            core.read_register(args.port, args.id, args.baud, 20, 4),
            "little", signed=True)
        mode_now = core.read_register(args.port, args.id, args.baud, 11, 1)[0]
        if mode_now in (4, 5):
            skip("原始角度与 Present Position 方向映射",
                 "Extended/Current-based Position 使用多圈累计")
        else:
            a = raw
            if st_cal["invert"]:
                a = (16384 - a) & 0x3FFF
            if drive & 1:
                a = (16384 - a) & 0x3FFF
            expect = (a // 4 - homing) % 4096
            check("原始角度与 Present Position 方向映射",
                  pos == expect,
                  "raw=%d drive=%d homing=%d pos=%s expect=%s" %
                  (raw, drive, homing, pos, expect))

        # 等 Torque 关闭后的电流稳定，再检查零电流显示。
        time.sleep(0.4)
        cur = int.from_bytes(
            core.read_register(args.port, args.id, args.baud, 126, 2),
            "little", signed=True)
        check("Torque=0 时 Present Current 接近 0",
              abs(cur) <= 20, "PresentCurrent=%s mA" % cur)

        if args.factory_reset:
            set_torque_off(args.port, args.id, args.baud)
            err = raw_instruction(args.port, args.id, args.baud, 0x06, b"\x02")
            check("FACTORY_RESET(0x02) 指令成功",
                  err is not None and (err & ERR_MASK) == 0,
                  "err=%s" % (None if err is None else hex(err)))
            st_rst = wait_online(args.port, args.id, args.baud)
            check("FACTORY_RESET 后校准记录保持",
                  same_cal(st_cal, st_rst), str(st_rst))
            check("FACTORY_RESET 不改变 Backup Ready",
                  st_rst["backup_ready"] == backup0,
                  "%s -> %s" % (backup0, st_rst["backup_ready"]))

            # 恢复原 Operating Mode（其余 EEPROM 项已按 FACTORY_RESET 复位）。
            core.write_register(args.port, args.id, args.baud, 11, 1, mode0)
            time.sleep(0.9)
            mode_after = core.read_register(
                args.port, args.id, args.baud, 11, 1)[0]
            check("恢复测试前 Operating Mode", mode_after == mode0,
                  "mode=%s" % mode_after)

        # 若测试前本来没有校准记录，测试结束时恢复“无校准”状态。
        if not initial["valid"]:
            st_end = core.clear_calibration(args.port, args.id, args.baud)
            check("测试后恢复无校准状态且 Backup Ready 不变",
                  (not st_end["valid"]) and
                  st_end["backup_ready"] == backup0,
                  str(st_end))

        print("\n结果：%d PASS / %d FAIL / %d SKIP" %
              (PASSES, len(FAILS), len(SKIPS)))
        for n, d in FAILS:
            print("  FAIL %s %s" % (n, d))
        return 0 if not FAILS else 2
    except Exception as e:
        print("测试异常：%s" % e, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

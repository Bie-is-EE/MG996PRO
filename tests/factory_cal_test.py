#!/usr/bin/env python3
"""MG996Pro 出厂校准扩展指令（0x60）独立回归测试。

与 ct_test.py 分开，避免 Control Table Backup 测试把 Backup Ready 置 1。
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
sys.path.insert(0, os.path.join(ROOT, "scripts"))

import ota
import factory_cal as fc

FAILS = []
SKIPS = []
PASSES = 0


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


def custom_cmd(port, dxl_id, param, timeout=2.0):
    port.reset_input_buffer()
    port.write(ota.dxl_frame(dxl_id, fc.INST_MG_FACTORY_CAL, param))
    return fc.status_payload(ota.read_dxl_status(port, timeout))


def quick_status(port, dxl_id):
    return fc.get_status(port, dxl_id)


def wait_online(port_name, baud, dxl_id, timeout=8.0):
    """等待设备重启后 GET 成功，返回 (status, backup_ready, fw_version)。"""
    time.sleep(2.0)                # 先让命令触发的自动重启发生
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        time.sleep(0.25)
        try:
            with ota.open_port(port_name, baud) as p:
                st = fc.get_status(p, dxl_id)
                backup = fc.read_backup_ready(p, dxl_id)
                fw = fc.read_version(p, dxl_id)
                return st, backup, fw
        except Exception as e:
            last = e
    raise RuntimeError("设备重启后未重新响应：%s" % last)


def set_torque_off(port, dxl_id):
    fc.write_u8(port, dxl_id, fc.ADDR_TORQUE_ENABLE, 0)
    data, _ = fc.read_u16(port, dxl_id, fc.ADDR_TORQUE_ENABLE, 1)
    return bool(data and data[0] == 0)


def same_cal(a, b):
    return (a["valid"] == b["valid"] and a["invert"] == b["invert"] and
            a["zero_q4"] == b["zero_q4"] and a["mag_q4"] == b["mag_q4"])


def main():
    ap = argparse.ArgumentParser(description="MG996Pro 出厂校准回归测试")
    ap.add_argument("--port",
                    default=os.environ.get("MG996PRO_PORT", "/dev/ttyUSB0"))
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--baud", type=int, choices=fc.BAUD_CHOICES,
                    default=4000000)
    ap.add_argument("--invert", type=int, choices=(0, 1), default=None,
                    help="重校准后的编码器方向；缺省沿用当前有效校准的方向")
    ap.add_argument("--factory-reset", action="store_true",
                    help="额外验证 FACTORY_RESET(0x02) 保留校准（会恢复出厂 EEPROM，"
                         "除 ID/Baud 外的自定义设置将丢失；脚本恢复原 Operating Mode）")
    args = ap.parse_args()

    try:
        with ota.open_port(args.port, args.baud) as p:
            initial = quick_status(p, args.id)
            backup0 = fc.read_backup_ready(p, args.id)
            fw = fc.read_version(p, args.id)
            mode0 = fc.read_u16(p, args.id, 11, 1)[0][0]
            print("初始状态：fw=%s valid=%s invert=%s backup=%s mode=%s" %
                  (fw, initial["valid"], initial["invert"], backup0, mode0))

            check("GET 状态响应 6 字节、可解析",
                  isinstance(initial, dict) and
                  set(initial) >= {"valid", "invert", "zero_q4", "mag_q4"},
                  str(initial))
            check("Backup Ready(147) 可读", backup0 is not None,
                  "值=%s" % backup0)

            # 非破坏性的协议错误码检查。
            parsed = custom_cmd(p, args.id, bytes([0x7F]), 0.8)
            err = None if parsed is None else parsed[0] & fc.ERR_MASK
            check("未知校准子命令返回 DATA_RANGE(4)", err == 4,
                  "err=%s" % (None if parsed is None else hex(parsed[0])))
            parsed = custom_cmd(p, args.id, bytes([fc.SUB_GET_STATUS, 0]), 0.8)
            err = None if parsed is None else parsed[0] & fc.ERR_MASK
            check("GET 多余参数返回 DATA_LENGTH(5)", err == 5,
                  "err=%s" % (None if parsed is None else hex(parsed[0])))
            parsed = custom_cmd(p, args.id, bytes([fc.SUB_CALIBRATE, 0x80]), 0.8)
            err = None if parsed is None else parsed[0] & fc.ERR_MASK
            check("CAL 非法 flags 返回 DATA_RANGE(4)", err == 4,
                  "err=%s" % (None if parsed is None else hex(parsed[0])))

            check("测试前 Torque 已关闭", set_torque_off(p, args.id), "")
            time.sleep(0.3)

            # Torque 互锁：仅在 Current 模式且 Goal Current=0 时执行，
            # 这样使能后没有输出，不会运动。
            mode_now = fc.read_u16(p, args.id, 11, 1)[0][0]
            goal_cur = fc.read_u16(p, args.id, 102, 2)[0]
            goal_cur = int.from_bytes(goal_cur, "little", signed=True)
            before_interlock = quick_status(p, args.id)
            if mode_now == 0 and goal_cur == 0:
                fc.write_u8(p, args.id, 64, 1)
                time.sleep(0.25)
                tq = fc.read_u16(p, args.id, 64, 1)[0][0]
                if tq == 1:
                    parsed = custom_cmd(p, args.id,
                                        bytes([fc.SUB_CALIBRATE, 0x01]), 1.0)
                    err = None if parsed is None else parsed[0] & fc.ERR_MASK
                    check("Torque=1 时 CAL 返回 ACCESS(7)", err == 7,
                          "err=%s" % (None if parsed is None else hex(parsed[0])))
                    set_torque_off(p, args.id)
                    time.sleep(0.2)
                    after = quick_status(p, args.id)
                    check("被拒绝的 CAL 不改变校准记录",
                          same_cal(before_interlock, after), str(after))
                else:
                    skip("Torque 互锁", "使能扭矩失败")
            else:
                skip("Torque 互锁", "当前不是 Current/GoalCurrent=0 安全状态")

            # 先清掉旧记录，再重新校准；两条指令都会自动重启。
            fc.write_u8(p, args.id, 64, 0)
            time.sleep(0.5)
            p.reset_input_buffer()
            p.write(ota.dxl_frame(args.id, fc.INST_MG_FACTORY_CAL,
                                  bytes([fc.SUB_CLEAR])))
            parsed = fc.status_payload(ota.read_dxl_status(p, 2.0))
            err = None if parsed is None else parsed[0] & fc.ERR_MASK
            check("CLEAR 指令成功", err == 0,
                  "err=%s" % (None if parsed is None else hex(parsed[0])))

        st_clear, backup_clear, _ = wait_online(args.port, args.baud, args.id)
        check("CLEAR 重启后校准无效、方向正常、零点回默认",
              (not st_clear["valid"]) and (not st_clear["invert"]) and
              st_clear["zero_q4"] == 0x8000 and st_clear["mag_q4"] == 0,
              str(st_clear))
        check("CLEAR 不改变 Backup Ready", backup_clear == backup0,
              "%s -> %s" % (backup0, backup_clear))

        invert = args.invert
        if invert is None:
            invert = 1 if initial["valid"] and initial["invert"] else 0

        with ota.open_port(args.port, args.baud) as p:
            set_torque_off(p, args.id)
            time.sleep(0.3)
            p.reset_input_buffer()
            p.write(ota.dxl_frame(args.id, fc.INST_MG_FACTORY_CAL,
                                  bytes([fc.SUB_CALIBRATE, invert])))
            parsed = fc.status_payload(ota.read_dxl_status(p, 2.0))
            err = None if parsed is None else parsed[0] & fc.ERR_MASK
            data = b"" if parsed is None else parsed[1]
            vals_ok = (len(data) == 6 and
                       (data[0] & 1) == 1 and
                       bool(data[0] & 2) == bool(invert) and
                       24576 <= (data[2] | (data[3] << 8)) <= 40960 and
                       (data[4] | (data[5] << 8)) <= 1024)
            check("CAL 成功并返回 6 字节合理校准值",
                  err == 0 and vals_ok,
                  "err=%s data=%s" % (None if err is None else str(err),
                                      data.hex()))

        st_cal, backup_cal, _ = wait_online(args.port, args.baud, args.id)
        check("CAL 重启后记录有效、方向标志与请求一致",
              st_cal["valid"] and (st_cal["invert"] == bool(invert)),
              str(st_cal))
        check("电流零点/底噪在固件接受范围内",
              0x6000 <= st_cal["zero_q4"] <= 0xA000 and
              st_cal["mag_q4"] <= 0x0400,
              "zero_q4=0x%04X mag_q4=0x%04X" %
              (st_cal["zero_q4"], st_cal["mag_q4"]))
        check("CAL 不改变 Backup Ready", backup_cal == backup0,
              "%s -> %s" % (backup0, backup_cal))

        with ota.open_port(args.port, args.baud) as p:
            set_torque_off(p, args.id)
            time.sleep(0.25)
            raw = int.from_bytes(fc.read_u16(p, args.id, 165, 2)[0], "little")
            pos = int.from_bytes(fc.read_u16(p, args.id, 132, 4)[0],
                                 "little", signed=True)
            drive = fc.read_u16(p, args.id, 10, 1)[0][0]
            homing = int.from_bytes(fc.read_u16(p, args.id, 20, 4)[0],
                                    "little", signed=True)
            mode_now = fc.read_u16(p, args.id, 11, 1)[0][0]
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
            cur = int.from_bytes(fc.read_u16(p, args.id, 126, 2)[0],
                                 "little", signed=True)
            check("Torque=0 时 Present Current 接近 0",
                  abs(cur) <= 20, "PresentCurrent=%s mA" % cur)

        if args.factory_reset:
            with ota.open_port(args.port, args.baud) as p:
                set_torque_off(p, args.id)
                p.reset_input_buffer()
                p.write(ota.dxl_frame(args.id, 0x06, b"\x02"))
                parsed = fc.status_payload(ota.read_dxl_status(p, 2.0))
                err = None if parsed is None else parsed[0] & fc.ERR_MASK
                check("FACTORY_RESET(0x02) 指令成功", err == 0,
                      "err=%s" % (None if err is None else hex(parsed[0])))
            st_rst, backup_rst, _ = wait_online(args.port, args.baud, args.id)
            check("FACTORY_RESET 后校准记录保持",
                  same_cal(st_cal, st_rst), str(st_rst))
            check("FACTORY_RESET 不改变 Backup Ready",
                  backup_rst == backup0, "%s -> %s" % (backup0, backup_rst))

            # 恢复原 Operating Mode（其余 EEPROM 项已按 FACTORY_RESET 复位）。
            with ota.open_port(args.port, args.baud) as p:
                fc.write_u8(p, args.id, 11, mode0)
                time.sleep(0.9)
                mode_after = fc.read_u16(p, args.id, 11, 1)[0][0]
                check("恢复测试前 Operating Mode", mode_after == mode0,
                      "mode=%s" % mode_after)

        # 若测试前本来没有校准记录，测试结束时恢复“无校准”状态。
        if not initial["valid"]:
            with ota.open_port(args.port, args.baud) as p:
                set_torque_off(p, args.id)
                time.sleep(0.3)
                p.reset_input_buffer()
                p.write(ota.dxl_frame(args.id, fc.INST_MG_FACTORY_CAL,
                                      bytes([fc.SUB_CLEAR])))
                parsed = fc.status_payload(ota.read_dxl_status(p, 2.0))
                err = None if parsed is None else parsed[0] & fc.ERR_MASK
                check("测试后恢复无校准状态", err == 0,
                      "err=%s" % (None if err is None else str(err)))
            st_end, backup_end, _ = wait_online(args.port, args.baud, args.id)
            check("恢复无校准后 Backup Ready 不变",
                  (not st_end["valid"]) and backup_end == backup0,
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

#!/usr/bin/env python3
"""MG996Pro 双机多设备回归测试。

覆盖当前双机总线上最容易产生差异的协议路径：
  - Sync Write 同地址、不同 ID 值
  - Sync Read 按输入 ID 顺序返回（含正序/反序）
  - Bulk Write 不同地址、不同长度
  - Bulk Read 不同地址、不同长度
  - Broadcast WRITE
  - REG_WRITE + Broadcast ACTION
  - Broadcast PING 多机错峰应答

安全边界：
  - 只写 RAM 寄存器 LED(65) 和 Indirect Address 1(168)，并在 finally 中恢复
  - 不写 Torque Enable(64)，不启用输出，不改 Operating Mode/Baud/校准记录
  - 测试前若发现任何一台 Torque=1，直接中止，避免在未知工况下动作

用法：
  MG996PRO_PORT=/dev/ttyACM0 python3 tests/multi_device_test.py
  MG996PRO_PORT=/dev/ttyACM0 python3 tests/multi_device_test.py --ids 1,2

不传 --ids 时会先逐 ID 扫描当前波特率，要求恰好发现两台设备。
"""
import argparse
import os
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "flash_ui"))

import flash_core as core

INST_SYNC_WRITE = 0x83
INST_SYNC_READ = 0x82
INST_BULK_WRITE = 0x93
INST_BULK_READ = 0x92
INST_REG_WRITE = 0x04
INST_ACTION = 0x05

PASSES = 0
FAILS = []


def check(name, ok, detail=""):
    global PASSES
    print("  [%s] MULTI %-46s %s" %
          ("PASS" if ok else "FAIL", name, detail))
    if ok:
        PASSES += 1
    else:
        FAILS.append((name, detail))


def parse_packet(buf):
    """从缓冲区开头解析一个合法 Status Packet，返回 (pkt, 消耗字节)。"""
    k = buf.find(core.SYNC)
    if k < 0:
        return None, 0
    if k:
        del buf[:k]
    if len(buf) < 7:
        return None, 0
    ln = buf[5] | (buf[6] << 8)
    total = 7 + ln
    if ln < 4 or total > 1024:
        return None, 1
    if len(buf) < total:
        return None, 0
    pkt = bytes(buf[:total])
    if (pkt[7] == core.STATUS_INST and
            core.crc16_dxl(pkt[:-2]) == (pkt[-2] | (pkt[-1] << 8))):
        return pkt, total
    return None, 1


def collect_packets(ser, timeout, count=None):
    """等待一个完整时间窗口，收集所有 CRC 正确的 Status Packet。"""
    deadline = time.monotonic() + timeout
    buf = bytearray()
    pkts = []
    while time.monotonic() < deadline:
        n = ser.in_waiting
        if n:
            buf.extend(ser.read(n))
        while True:
            pkt, used = parse_packet(buf)
            if used == 0:
                break
            del buf[:used]
            if pkt is not None:
                pkts.append(pkt)
                if count is not None and len(pkts) >= count:
                    # 继续读到窗口结束，以发现多余/碰撞后的帧
                    pass
        if count is not None and len(pkts) >= count:
            # 给可能的多余帧留一点收尾时间，但不吃掉整个 0.8s 窗口
            deadline = min(deadline, time.monotonic() + 0.02)
        time.sleep(0.0002)
    return pkts


def send_broadcast(ser, inst, param, timeout, count=None):
    ser.reset_input_buffer()
    ser.write(core.dxl_frame(0xFE, inst, param))
    return collect_packets(ser, timeout, count)


def read_reg(ser, dxl_id, addr, size):
    return core._read_once(ser, dxl_id, addr, size)


def write_reg(ser, dxl_id, addr, data):
    core._write_once(ser, dxl_id, addr, data)


def reg_write(ser, dxl_id, addr, data):
    pkt = core._xfer(
        ser,
        core.dxl_frame(dxl_id, INST_REG_WRITE,
                       bytes([addr & 0xFF, (addr >> 8) & 0xFF]) + bytes(data)),
        dxl_id, 0.2)
    if pkt is None:
        raise core.DxlTimeout("REG_WRITE 超时")
    if pkt[8]:
        raise core.DxlError("REG_WRITE 返回错误 0x%02X" % pkt[8])
    return pkt


def discover(port, baud, ids_arg):
    if ids_arg:
        try:
            ids = [int(x.strip()) for x in ids_arg.split(",") if x.strip()]
        except ValueError:
            raise SystemExit("--ids 必须是逗号分隔的整数")
        if len(ids) != 2 or len(set(ids)) != 2:
            raise SystemExit("当前测试需要恰好两个不同的 ID")
        if any(i < core.SCAN_MIN_ID or i > core.SCAN_MAX_ID for i in ids):
            raise SystemExit("ID 必须在 0..252 之间")
        infos = [core.read_info(port, i, baud) for i in ids]
        return infos

    events = threading.Event()
    infos = core.scan_devices(
        port, [baud], core.SCAN_MIN_ID, core.SCAN_MAX_ID,
        lambda *args: None, events)
    infos.sort(key=lambda x: x["id"])
    if len(infos) != 2:
        raise SystemExit(
            "当前测试需要恰好两台设备，实际发现 %d 台：%s" %
            (len(infos), [x["id"] for x in infos]))
    return infos


def restore_registers(ser, ids, saved_led, saved_ind):
    errors = []
    for did in ids:
        try:
            write_reg(ser, did, 65, saved_led[did])
            write_reg(ser, did, 168, saved_ind[did])
        except Exception as e:
            errors.append("ID%d: %s" % (did, e))
    return errors


def main():
    ap = argparse.ArgumentParser(description="MG996Pro 双机多设备回归测试")
    ap.add_argument("--port",
                    default=os.environ.get("MG996PRO_PORT", "/dev/ttyUSB0"))
    ap.add_argument("--baud", type=int, choices=core.BAUD_RATES,
                    default=4000000)
    ap.add_argument("--ids", default="",
                    help="两个 ID，如 1,2；缺省逐 ID 扫描发现")
    args = ap.parse_args()

    infos = discover(args.port, args.baud, args.ids)
    info_by_id = {x["id"]: x for x in infos}
    ids = sorted(info_by_id)
    a, b = ids
    print("发现设备：ID %d (fw=%d) / ID %d (fw=%d)，波特率 %d" %
          (a, info_by_id[a]["firmware_version"],
           b, info_by_id[b]["firmware_version"], args.baud))

    ser = core.open_serial(args.port, args.baud)
    saved_led = {}
    saved_ind = {}
    saved = False
    try:
        # 前置状态检查与保存；发现 Torque=1 时不进行任何写入。
        for did in ids:
            saved_led[did] = read_reg(ser, did, 65, 1)
            saved_ind[did] = read_reg(ser, did, 168, 2)
            torque = read_reg(ser, did, 64, 1)[0]
            mode = read_reg(ser, did, 11, 1)[0]
            print("  ID%d: mode=%d torque=%d led=%s ind1=%s" %
                  (did, mode, torque, saved_led[did].hex(),
                   saved_ind[did].hex()))
            if torque != 0:
                raise RuntimeError(
                    "ID%d Torque=1，为防止动作，测试中止；"
                    "请先确认转轴安全并关闭扭矩" % did)
        saved = True

        # 给 Action/广播写使用确定的初始 LED 状态。
        for did in ids:
            write_reg(ser, did, 65, b"\x00")

        # ---- Sync Write：同地址/长度、不同 ID 值 ----
        param = (bytes([168, 0, 2, 0, a, 100, 0,
                        b, 200, 0]))
        pkts = send_broadcast(ser, INST_SYNC_WRITE, param, 0.15)
        check("Sync Write 广播无状态应答", len(pkts) == 0, "收到 %d 帧" % len(pkts))
        check("Sync Write 按 ID 写入不同值",
              (read_reg(ser, a, 168, 2) == b"\x64\x00" and
               read_reg(ser, b, 168, 2) == b"\xc8\x00"),
              "ID%d=%s ID%d=%s" %
              (a, read_reg(ser, a, 168, 2).hex(),
               b, read_reg(ser, b, 168, 2).hex()))

        restore_params = bytes([168, 0, 2, 0, a]) + saved_ind[a] + \
            bytes([b]) + saved_ind[b]
        send_broadcast(ser, INST_SYNC_WRITE, restore_params, 0.15)
        check("Sync Write 恢复原始 Indirect Address 1",
              read_reg(ser, a, 168, 2) == saved_ind[a] and
              read_reg(ser, b, 168, 2) == saved_ind[b])

        # ---- Sync Read：两个 ID，正序和反序 ----
        for order in (ids, ids[::-1]):
            pkts = send_broadcast(
                ser, INST_SYNC_READ,
                bytes([132, 0, 4, 0]) + bytes(order), 0.25)
            got_ids = [p[4] for p in pkts]
            errors = [p[8] for p in pkts]
            check("Sync Read 顺序 %s" % order,
                  got_ids == order and errors == [0, 0] and
                  all(len(p) == 15 for p in pkts),
                  "收到 ID=%s err=%s" % (got_ids, errors))

        # ---- Bulk Write：不同地址、不同长度 ----
        # ID a: LED 1 byte = 1；ID b: Indirect Address 1 2 bytes = 205。
        bulk_wr = (bytes([a, 65, 0, 1, 0, 1]) +
                   bytes([b, 168, 0, 2, 0, 205, 0]))
        pkts = send_broadcast(ser, INST_BULK_WRITE, bulk_wr, 0.15)
        check("Bulk Write 广播无状态应答", len(pkts) == 0, "收到 %d 帧" % len(pkts))
        check("Bulk Write 不同地址/长度生效",
              read_reg(ser, a, 65, 1) == b"\x01" and
              read_reg(ser, b, 168, 2) == b"\xcd\x00")

        write_reg(ser, a, 65, b"\x00")
        write_reg(ser, b, 168, saved_ind[b])
        check("Bulk Write 恢复",
              read_reg(ser, a, 65, 1) == b"\x00" and
              read_reg(ser, b, 168, 2) == saved_ind[b])

        # ---- Bulk Read：不同地址、不同长度，两个顺序 ----
        led_a = read_reg(ser, a, 65, 1)
        ind_b = read_reg(ser, b, 168, 2)
        for entries in (
                [(b, 168, 2), (a, 65, 1)],
                [(a, 65, 1), (b, 168, 2)]):
            param = b"".join(
                bytes([did, addr & 0xFF, addr >> 8, ln & 0xFF, ln >> 8])
                for did, addr, ln in entries)
            pkts = send_broadcast(ser, INST_BULK_READ, param, 0.25)
            got_ids = [p[4] for p in pkts]
            good = got_ids == [e[0] for e in entries] and len(pkts) == 2
            if good:
                for pkt, (did, addr, ln) in zip(pkts, entries):
                    expect = led_a if (did == a and addr == 65) else ind_b
                    good = good and pkt[8] == 0 and pkt[9:-2] == expect
            check("Bulk Read 顺序 %s" % [e[0] for e in entries],
                  good, "收到 ID=%s" % got_ids)

        # ---- Broadcast WRITE ----
        pkts = send_broadcast(ser, core.INST_WRITE, bytes([65, 0, 1]), 0.15)
        check("Broadcast WRITE 无状态应答", len(pkts) == 0, "收到 %d 帧" % len(pkts))
        check("Broadcast WRITE 两台都生效",
              read_reg(ser, a, 65, 1) == b"\x01" and
              read_reg(ser, b, 65, 1) == b"\x01")
        pkts = send_broadcast(ser, core.INST_WRITE, bytes([65, 0, 0]), 0.15)
        check("Broadcast WRITE 关闭 LED",
              len(pkts) == 0 and
              read_reg(ser, a, 65, 1) == b"\x00" and
              read_reg(ser, b, 65, 1) == b"\x00")

        # ---- REG_WRITE 各 ID，随后 Broadcast ACTION ----
        for did in ids:
            reg_write(ser, did, 65, b"\x01")
        check("REG_WRITE 尚未执行前两台 LED 均不变",
              read_reg(ser, a, 65, 1) == b"\x00" and
              read_reg(ser, b, 65, 1) == b"\x00")
        pkts = send_broadcast(ser, INST_ACTION, b"", 0.15)
        check("Broadcast ACTION 无状态应答", len(pkts) == 0, "收到 %d 帧" % len(pkts))
        check("Broadcast ACTION 两台同时生效",
              read_reg(ser, a, 65, 1) == b"\x01" and
              read_reg(ser, b, 65, 1) == b"\x01")

        # ---- Broadcast PING ----
        # 窗口覆盖服务端 ID 错峰（3ms/ID + 一个状态包）以及 USB 延迟。
        window = 0.05 + max(ids) * (0.003 + 14.0 * 10.0 / args.baud)
        pkts = send_broadcast(ser, core.INST_PING, b"", window)
        got_ids = sorted(p[4] for p in pkts)
        model_fw_ok = True
        for pkt in pkts:
            did = pkt[4]
            info = info_by_id.get(did)
            if info is None:
                model_fw_ok = False
                continue
            data = pkt[9:-2]
            model_fw_ok = model_fw_ok and (
                len(data) == 3 and
                data[0] == (info["model_number"] & 0xFF) and
                data[1] == (info["model_number"] >> 8) and
                data[2] == info["firmware_version"])
        check("Broadcast PING 两台均应答且 Model/FW 正确",
              got_ids == ids and model_fw_ok,
              "收到 ID=%s，预期 %s" % (got_ids, ids))

        # ---- 清理并验证 Torque 仍为 0 ----
        for did in ids:
            write_reg(ser, did, 65, b"\x00")
            write_reg(ser, did, 168, saved_ind[did])
        check("测试结束两台 Torque 仍为 0",
              all(read_reg(ser, did, 64, 1)[0] == 0 for did in ids))
    except Exception as e:
        check("测试过程未抛异常", False, str(e))
    finally:
        if saved:
            errs = restore_registers(ser, ids, saved_led, saved_ind)
            if errs:
                print("  [WARN] 恢复寄存器失败: %s" % "; ".join(errs))
        ser.close()

    print("\n%d PASS / %d FAIL" % (PASSES, len(FAILS)))
    if FAILS:
        for name, detail in FAILS:
            print("  FAIL %s %s" % (name, detail))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

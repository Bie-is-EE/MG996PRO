#!/usr/bin/env python3
"""MG996Pro 出厂校准工具（DXL 扩展指令 0x60）。

功能：
  - status   : 读取校准状态、电流零点、Backup Ready
  - calibrate: 电机静止且 Torque=0 时，采样电流零点并保存；同时设置
               编码器方向是否反转（磁铁翻面时用 --invert）
  - clear    : 清除出厂校准记录（恢复默认方向/电流零点）

校准指令成功后设备会自动 REBOOT，脚本会等待并重新连接复核。
电流零点校准要求电机静止、没有外部电流；脚本会先关闭 Torque，但
不会自动判断转子是否静止，产线夹具必须保证这一点。

用法：
  python3 scripts/factory_cal.py --port /dev/ttyACM0 --id 1 --baud 1000000 status
  python3 scripts/factory_cal.py --port /dev/ttyACM0 --id 1 --baud 1000000 calibrate --invert
  python3 scripts/factory_cal.py --port /dev/ttyACM0 --id 1 --baud 1000000 calibrate
  python3 scripts/factory_cal.py --port /dev/ttyACM0 --id 1 --baud 1000000 clear
"""
import argparse
import sys
import time

try:
    from ota import dxl_frame, open_port, read_dxl_status
except ImportError as e:
    print("无法导入 scripts/ota.py 的 DXL 辅助函数：%s" % e, file=sys.stderr)
    sys.exit(2)


INST_MG_FACTORY_CAL = 0x60
SUB_GET_STATUS = 0x01
SUB_CALIBRATE = 0x02
SUB_CLEAR = 0x03
FLAG_ENCODER_INVERT = 0x01

ADDR_FIRMWARE = 6
ADDR_TORQUE_ENABLE = 64
ADDR_BACKUP_READY = 147

ERR_MASK = 0x7F
ERR_TEXT = {
    0x01: "RESULT_FAIL",
    0x02: "INSTRUCTION",
    0x03: "CRC",
    0x04: "DATA_RANGE",
    0x05: "DATA_LENGTH",
    0x06: "DATA_LIMIT",
    0x07: "ACCESS",
}

BAUD_CHOICES = [9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000]


def status_payload(pkt):
    """取状态包 ERROR 后面的参数；返回 (err_raw, payload) 或 None。"""
    if pkt is None or len(pkt) < 11:
        return None
    err = pkt[8]
    return err, bytes(pkt[9:-2])


def describe_err(err):
    code = err & ERR_MASK
    s = ERR_TEXT.get(code, "UNKNOWN(0x%02X)" % code)
    if code == 0 and (err & 0x80):
        s = "OK（但设备带 Alert 位，存在过压/欠压/过温/过载等）"
    elif err & 0x80:
        s += " + Alert"
    return s


def xfer(port, dxl_id, inst, param=b"", timeout=0.6, retries=2):
    for _ in range(retries + 1):
        port.reset_input_buffer()
        port.write(dxl_frame(dxl_id, inst, param))
        pkt = read_dxl_status(port, timeout)
        parsed = status_payload(pkt)
        if parsed is not None:
            return parsed
        time.sleep(0.05)
    return None


def read_u16(port, dxl_id, addr, length=1):
    p = bytes([addr & 0xFF, (addr >> 8) & 0xFF, length & 0xFF,
               (length >> 8) & 0xFF])
    parsed = xfer(port, dxl_id, 0x02, p)
    if parsed is None:
        raise RuntimeError("读取地址 %d 超时" % addr)
    err, data = parsed
    if (err & ERR_MASK) != 0:
        raise RuntimeError("读取地址 %d 失败：err=0x%02X（%s）" %
                           (addr, err, describe_err(err)))
    return data, err


def write_u8(port, dxl_id, addr, value):
    p = bytes([addr & 0xFF, (addr >> 8) & 0xFF, value & 0xFF])
    parsed = xfer(port, dxl_id, 0x03, p)
    if parsed is None:
        raise RuntimeError("写地址 %d 超时" % addr)
    err, _ = parsed
    if (err & ERR_MASK) != 0:
        raise RuntimeError("写地址 %d 失败：err=0x%02X（%s）" %
                           (addr, err, describe_err(err)))


def read_version(port, dxl_id):
    try:
        data, _ = read_u16(port, dxl_id, ADDR_FIRMWARE, 1)
        return data[0] if data else None
    except Exception:
        return None


def read_backup_ready(port, dxl_id):
    try:
        data, _ = read_u16(port, dxl_id, ADDR_BACKUP_READY, 1)
        return data[0] if data else None
    except Exception:
        return None


def get_status(port, dxl_id):
    parsed = xfer(port, dxl_id, INST_MG_FACTORY_CAL, bytes([SUB_GET_STATUS]))
    if parsed is None:
        raise RuntimeError("读取校准状态超时")
    err, data = parsed
    if (err & ERR_MASK) != 0:
        raise RuntimeError("读取校准状态失败：err=0x%02X（%s）" %
                           (err, describe_err(err)))
    if len(data) != 6:
        raise RuntimeError("校准状态长度异常：%d（期望 6）" % len(data))
    return {
        "valid": bool(data[0] & 1),
        "invert": bool(data[0] & 2),
        "zero_q4": data[2] | (data[3] << 8),
        "mag_q4": data[4] | (data[5] << 8),
        "alert": bool(err & 0x80),
    }


def print_status(port, dxl_id, title="校准状态"):
    st = get_status(port, dxl_id)
    backup = read_backup_ready(port, dxl_id)
    fw = read_version(port, dxl_id)
    print("%s：" % title)
    print("  Firmware Version : %s" % ("?" if fw is None else fw))
    print("  校准有效         : %s" % ("是" if st["valid"] else "否"))
    print("  编码器方向       : %s" %
          ("反转（磁铁翻面）" if st["invert"] else "正常"))
    print("  电流零点 ADC     : %.3f（Q4=0x%04X；理想 2048）" %
          (st["zero_q4"] / 16.0, st["zero_q4"]))
    print("  零电流整流底噪   : %.3f ADC码（Q4=0x%04X）" %
          (st["mag_q4"] / 16.0, st["mag_q4"]))
    print("  Backup Ready(147): %s" % ("?" if backup is None else backup))
    if st["alert"]:
        print("  注意             : 状态包带 Alert 位")
    return st


def disable_torque(port, dxl_id, settle=0.3):
    """校准要求 Torque=0；先写 0 并回读确认。"""
    write_u8(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    data, _ = read_u16(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
    if not data or data[0] != 0:
        raise RuntimeError("无法确认 Torque Enable=0")
    print("已关闭 Torque，等待 %.1fs 让电流稳定…" % settle)
    time.sleep(settle)


def show_cal_response(parsed, label):
    if parsed is None:
        raise RuntimeError("%s 无响应" % label)
    err, data = parsed
    if (err & ERR_MASK) != 0:
        raise RuntimeError("%s 失败：err=0x%02X（%s）" %
                           (label, err, describe_err(err)))
    print("%s 成功（err=0x%02X）" % (label, err))
    if len(data) == 6:
        print("  返回：valid=%d invert=%d zero_q4=0x%04X mag_q4=0x%04X" %
              (data[0] & 1, (data[0] >> 1) & 1,
               data[2] | (data[3] << 8), data[4] | (data[5] << 8)))
    elif data:
        print("  返回：%s" % data.hex())
    return data


def open_and_verify(port_name, baud, dxl_id, wait=2.0, tries=20):
    """校准指令后设备会自动重启，等待重新上线并读取状态。"""
    time.sleep(wait)
    last = None
    for _ in range(tries):
        try:
            with open_port(port_name, baud) as p:
                return print_status(p, dxl_id, "重启后的校准状态")
        except Exception as e:
            last = e
            time.sleep(0.3)
    raise RuntimeError("重启后读取状态失败：%s" % last)


def main():
    ap = argparse.ArgumentParser(
        description="MG996Pro 出厂校准工具（DXL 扩展指令 0x60）")
    ap.add_argument("--port", required=True, help="串口设备，例如 /dev/ttyACM0")
    ap.add_argument("--id", type=int, default=1, help="DXL ID（默认 1）")
    ap.add_argument("--baud", type=int, choices=BAUD_CHOICES,
                    default=4000000, help="DXL 波特率（默认 4000000）")
    sub = ap.add_subparsers(dest="command", required=True)

    p_status = sub.add_parser("status", help="读取校准状态")
    p_status.set_defaults(func="status")

    p_cal = sub.add_parser("calibrate", help="采电流零点并保存校准")
    p_cal.add_argument(
        "--invert", action="store_true",
        help="编码器方向反转（磁铁翻面时使用）")
    p_cal.set_defaults(func="calibrate")

    p_clear = sub.add_parser("clear", help="清除校准记录")
    p_clear.set_defaults(func="clear")

    args = ap.parse_args()
    dxl_id = args.id
    if not (0 <= dxl_id <= 253):
        print("ID 必须在 0..253", file=sys.stderr)
        return 2

    try:
        with open_port(args.port, args.baud) as p:
            if args.func == "status":
                print_status(p, dxl_id)
                return 0

            if args.func == "calibrate":
                print("注意：校准前必须保证电机静止，且外部不会对轴施力。")
                disable_torque(p, dxl_id)
                flags = FLAG_ENCODER_INVERT if args.invert else 0
                p.reset_input_buffer()
                p.write(dxl_frame(dxl_id, INST_MG_FACTORY_CAL,
                                  bytes([SUB_CALIBRATE, flags])))
                parsed = status_payload(read_dxl_status(p, 2.0))
                data = show_cal_response(parsed, "电流零点校准")
                if len(data) != 6:
                    raise RuntimeError("校准指令未返回完整校准数据")
                expect_invert = bool(args.invert)
                if bool(data[0] & 2) != expect_invert:
                    raise RuntimeError("校准返回的方向标志与请求不一致")
                print("设备将自动重启；等待重新上线…")
                p.close()                 # 释放串口后再等待重连
                st = open_and_verify(args.port, args.baud, dxl_id)
                if not st["valid"] or st["invert"] != expect_invert:
                    raise RuntimeError("校准后复核失败：记录未生效")
                return 0

            if args.func == "clear":
                disable_torque(p, dxl_id)
                p.reset_input_buffer()
                p.write(dxl_frame(dxl_id, INST_MG_FACTORY_CAL,
                                  bytes([SUB_CLEAR])))
                parsed = status_payload(read_dxl_status(p, 2.0))
                show_cal_response(parsed, "清除校准")
                print("设备将自动重启；等待重新上线…")
                p.close()                 # 释放串口后再等待重连
                st = open_and_verify(args.port, args.baud, dxl_id)
                if st["valid"]:
                    raise RuntimeError("清除后复核失败：记录仍有效")
                return 0
    except Exception as e:
        print("错误：%s" % e, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

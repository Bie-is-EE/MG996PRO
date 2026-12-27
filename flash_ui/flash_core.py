#!/usr/bin/env python3
"""MG996Pro 烧录/DXL 上位机的串口核心。

只使用 DYNAMIXEL Protocol 2.0；扫描只读 Model/Firmware/ID/Baud，不做写入。
OTA 复用 scripts/ota.py 的已测协议实现。
"""
import glob
import os
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports as _list_ports

_REPO = Path(__file__).resolve().parent.parent
_SCRIPTS = _REPO / "scripts"
if str(_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS))
import ota as ota_lib

# 与 MG996Pro 控制表 / scripts/ota.py 对齐
BAUD_RATES = [9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000]
BAUD_LABELS = {
    9600: "9,600",
    57600: "57,600",
    115200: "115,200",
    1000000: "1 Mbps",
    2000000: "2 Mbps",
    3000000: "3 Mbps",
    4000000: "4 Mbps",
}
# 逐 ID 扫描时，不同波特率下等待完整收发的超时。
SCAN_TIMEOUTS = {
    9600: 0.080,
    57600: 0.030,
    115200: 0.022,
    1000000: 0.012,
    2000000: 0.009,
    3000000: 0.008,
    4000000: 0.007,
}
SCAN_MIN_ID = 0
SCAN_MAX_ID = 252
MAX_ADDRESS = 255
DXL_TIMEOUT = 0.20
SYNC = b"\xFF\xFF\xFD\x00"
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_MG_FACTORY_CAL = 0x60
STATUS_INST = 0x55

MGCAL_GET = 0x01
MGCAL_RUN = 0x02
MGCAL_CLEAR = 0x03
MGCAL_FLAG_INVERT = 0x01
MGCAL_TIMEOUT = 2.0


class DxlError(RuntimeError):
    pass


class DxlTimeout(DxlError):
    pass


def crc16_dxl(data):
    c = 0
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x8005) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c & 0xFFFF


def dxl_frame(dxl_id, inst, param=b""):
    body = SYNC + bytes([dxl_id]) + bytes([len(param) + 3, 0, inst]) + param
    c = crc16_dxl(body)
    return body + bytes([c & 0xFF, c >> 8])


def _info_from_data(data, dxl_id, baud):
    if len(data) < 9:
        return None
    model_number = data[0] | (data[1] << 8)
    model_info = int.from_bytes(data[2:6], "little")
    firmware = data[6]
    baud_index = data[8]
    if model_info == 996:
        display = "MG996Pro"
    elif model_number == 1200:
        display = "XL330-M288 兼容"
    else:
        display = "DXL 型号 %d" % model_number
    return {
        "id": int(dxl_id),
        "baud": int(baud),
        "baud_label": BAUD_LABELS.get(int(baud), str(baud)),
        "model_number": model_number,
        "model_info": model_info,
        "model_name": display,
        "firmware_version": int(firmware),
        "id_read": int(data[7]),
        "baud_index": int(baud_index),
    }


def list_ports():
    """枚举串口。Linux 优先 /dev/serial/by-id，Windows 用 COMx + 描述。"""
    if os.name == "nt":
        out = []
        try:
            infos = list(_list_ports.comports())
        except Exception:
            infos = []
        infos.sort(key=lambda p: (len(getattr(p, "device", "") or ""),
                                  getattr(p, "device", "") or ""))
        for p in infos:
            dev = getattr(p, "device", "") or ""
            if not dev:
                continue
            desc = (getattr(p, "description", "") or
                    getattr(p, "product", "") or "")
            sn = getattr(p, "serial_number", "") or ""
            label = desc if desc and desc != dev else ""
            if sn:
                label = (label + " [" + sn + "]") if label else ("[" + sn + "]")
            out.append({"id": dev, "name": (dev + "  " + label) if label else dev})
        return out

    out = []
    seen = set()
    base = "/dev/serial/by-id"
    try:
        names = sorted(os.listdir(base))
    except OSError:
        names = []
    for name in names:
        path = os.path.join(base, name)
        real = os.path.realpath(path)
        out.append({"id": path, "name": name})
        seen.add(real)
        seen.add(path)
    for pat in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        try:
            paths = sorted(glob.glob(pat))
        except OSError:
            paths = []
        for path in paths:
            try:
                real = os.path.realpath(path)
            except OSError:
                continue
            if real in seen:
                continue
            seen.add(real)
            seen.add(path)
            out.append({"id": path, "name": os.path.basename(path)})
    if not sys.platform.startswith("linux"):
        try:
            for p in _list_ports.comports():
                dev = getattr(p, "device", "") or ""
                if not dev or dev in seen:
                    continue
                desc = getattr(p, "description", "") or ""
                out.append({"id": dev, "name": (dev + "  " + desc) if desc else dev})
        except Exception:
            pass
    return out


def open_serial(path, baud, timeout=0.0):
    if int(baud) not in BAUD_RATES:
        raise DxlError("不支持的波特率：%s" % baud)
    p = serial.Serial()
    p.port = path
    p.baudrate = int(baud)
    p.bytesize = serial.EIGHTBITS
    p.parity = serial.PARITY_NONE
    p.stopbits = serial.STOPBITS_ONE
    p.timeout = timeout
    p.write_timeout = 1.0
    p.open()
    p.reset_input_buffer()
    time.sleep(0.02)
    return p


def _xfer(ser, packet, expect_id, timeout):
    """发送请求，返回一个 CRC 正确、ID 匹配的 Status Packet。"""
    ser.reset_input_buffer()
    ser.write(packet)
    deadline = time.monotonic() + timeout
    buf = bytearray()
    while time.monotonic() < deadline:
        n = ser.in_waiting
        if n:
            buf.extend(ser.read(n))
        else:
            time.sleep(0.0005)
        while True:
            k = buf.find(SYNC)
            if k < 0:
                if len(buf) > 3:
                    del buf[:-3]
                break
            if k:
                del buf[:k]
            if len(buf) < 7:
                break
            ln = buf[5] | (buf[6] << 8)
            if ln > 300:
                del buf[:1]
                continue
            total = 7 + ln
            if len(buf) < total:
                break
            pkt = bytes(buf[:total])
            if (pkt[4] == expect_id and pkt[7] == STATUS_INST and
                    crc16_dxl(pkt[:-2]) == (pkt[-2] | (pkt[-1] << 8))):
                return pkt
            del buf[:1]
    return None


def _read_once(ser, dxl_id, addr, n, timeout=DXL_TIMEOUT):
    pkt = _xfer(ser, dxl_frame(dxl_id, INST_READ,
                               bytes([addr & 0xFF, (addr >> 8) & 0xFF,
                                      n & 0xFF, (n >> 8) & 0xFF])),
                dxl_id, timeout)
    if pkt is None:
        raise DxlError("DXL READ 超时")
    err = pkt[8]
    if err:
        raise DxlError("DXL READ 返回错误 0x%02X" % err)
    data = pkt[9:-2]
    if len(data) != n:
        raise DxlError("DXL READ 数据长度异常（期望 %d，收到 %d）" % (n, len(data)))
    return data


def _write_once(ser, dxl_id, addr, data, timeout=DXL_TIMEOUT):
    pkt = _xfer(ser, dxl_frame(dxl_id, INST_WRITE,
                               bytes([addr & 0xFF, (addr >> 8) & 0xFF]) + data),
                dxl_id, timeout)
    if pkt is None:
        raise DxlTimeout("DXL WRITE 超时")
    err = pkt[8]
    if err:
        raise DxlError("DXL WRITE 返回错误 0x%02X" % err)


def _read_info_ser(ser, dxl_id, timeout=DXL_TIMEOUT):
    data = _read_once(ser, dxl_id, 0, 9, timeout)
    info = _info_from_data(data, dxl_id, ser.baudrate)
    if info is None:
        raise DxlError("设备基本信息不完整")
    return info


def scan_devices(path, bauds, id_start, id_end, progress, cancel_event):
    """逐波特率、逐 ID 扫描。progress(done,total,baud,id) / cancel_event.set()。"""
    bauds = [int(b) for b in bauds]
    id_start = int(id_start)
    id_end = int(id_end)
    if not bauds:
        raise DxlError("至少选择一个波特率")
    if any(b not in BAUD_RATES for b in bauds):
        raise DxlError("包含不支持的波特率")
    if id_start < SCAN_MIN_ID or id_end > SCAN_MAX_ID or id_start > id_end:
        raise DxlError("ID 范围必须在 0..252 之间")

    devices = []
    total = len(bauds) * (id_end - id_start + 1)
    done = 0
    for baud in bauds:
        try:
            ser = open_serial(path, baud)
        except Exception as e:
            raise DxlError("打开串口失败：%s" % e)
        try:
            tmo = SCAN_TIMEOUTS.get(baud, 0.02)
            for dxl_id in range(id_start, id_end + 1):
                if cancel_event.is_set():
                    return devices
                pkt = _xfer(ser, dxl_frame(dxl_id, INST_READ,
                                           bytes([0, 0, 9, 0])),
                            dxl_id, tmo)
                if pkt is not None and pkt[8] == 0:
                    data = pkt[9:-2]
                    if len(data) == 9:
                        info = _info_from_data(data, dxl_id, baud)
                        if info is not None:
                            devices.append(info)
                done += 1
                progress(done, total, baud, dxl_id)
        finally:
            try:
                ser.close()
            except Exception:
                pass
    return devices


def read_info(path, dxl_id, baud, timeout=DXL_TIMEOUT, retries=3):
    last = None
    try:
        with open_serial(path, baud) as ser:
            for _ in range(max(1, retries)):
                try:
                    return _read_info_ser(ser, dxl_id, timeout)
                except Exception as e:
                    last = e
                    ser.reset_input_buffer()
                    time.sleep(0.03)
    except Exception as e:
        raise DxlError("打开串口失败：%s" % e)
    raise DxlError(str(last) if last else "读取设备信息失败")


def read_custom(path, dxl_id, baud, retries=3):
    """地址 148..167 共 20 字节的自定义寄存器/参数区。"""
    last = None
    try:
        with open_serial(path, baud) as ser:
            for _ in range(max(1, retries)):
                try:
                    return _read_once(ser, dxl_id, 148, 20)
                except Exception as e:
                    last = e
                    ser.reset_input_buffer()
                    time.sleep(0.03)
    except Exception as e:
        raise DxlError("打开串口失败：%s" % e)
    raise DxlError(str(last) if last else "读取自定义寄存器失败")


def read_register(path, dxl_id, baud, addr, size, retries=3):
    if not (0 <= int(addr) <= MAX_ADDRESS):
        raise DxlError("地址必须在 0..%d" % MAX_ADDRESS)
    if int(size) not in (1, 2, 4):
        raise DxlError("读取长度只能是 1/2/4 字节")
    last = None
    try:
        with open_serial(path, baud) as ser:
            for _ in range(max(1, retries)):
                try:
                    return _read_once(ser, dxl_id, int(addr), int(size))
                except Exception as e:
                    last = e
                    ser.reset_input_buffer()
                    time.sleep(0.03)
    except Exception as e:
        raise DxlError("打开串口失败：%s" % e)
    raise DxlError(str(last) if last else "读取寄存器失败")


def _mgcal_error_text(code, action, reading=False):
    if code == 1:
        if action == "CLEAR":
            return "清除校准失败：Flash 写入失败或设备正忙"
        return ("电流零点校准失败：电流采样无效、电机未静止/存在外部电流、"
                "配置正在保存或 Flash 写入失败")
    if code == 4:
        return "出厂校准指令参数范围错误（DATA_RANGE）"
    if code == 5:
        return "出厂校准指令数据长度错误（DATA_LENGTH）"
    if code == 7:
        if reading:
            return ("读取校准状态失败：设备可能不支持出厂校准扩展指令 0x60，"
                    "或拒绝访问（ACCESS）")
        return ("校准指令被拒绝（ACCESS）：请确认 Torque 已关闭、使用主 ID、"
                "配置落盘已完成且固件支持 0x60")
    return "出厂校准指令返回错误 0x%02X" % code


def _mgcal_send(ser, dxl_id, param, timeout):
    pkt = _xfer(ser, dxl_frame(dxl_id, INST_MG_FACTORY_CAL, param),
                dxl_id, timeout)
    if pkt is None:
        raise DxlTimeout("DXL 0x60 指令超时")
    return pkt[8], bytes(pkt[9:-2])


def _cal_read_loose(ser, dxl_id, addr, n, timeout=DXL_TIMEOUT):
    pkt = _xfer(ser, dxl_frame(dxl_id, INST_READ,
                              bytes([addr & 0xFF, (addr >> 8) & 0xFF,
                                     n & 0xFF, (n >> 8) & 0xFF])),
                dxl_id, timeout)
    if pkt is None:
        raise DxlTimeout("DXL READ 超时")
    data = bytes(pkt[9:-2])
    if len(data) != n:
        raise DxlError("DXL READ 数据长度异常（期望 %d，收到 %d）" %
                       (n, len(data)))
    return pkt[8] & 0x7F, data, bool(pkt[8] & 0x80)


def _cal_write_torque_off(ser, dxl_id, timeout=DXL_TIMEOUT):
    pkt = _xfer(ser, dxl_frame(dxl_id, INST_WRITE, bytes([64, 0, 0])),
                dxl_id, timeout)
    if pkt is None:
        raise DxlTimeout("关闭 Torque 超时")
    return pkt[8] & 0x7F, bool(pkt[8] & 0x80)


def _cal_read_optional_byte(ser, dxl_id, addr):
    try:
        code, data, alert = _cal_read_loose(ser, dxl_id, addr, 1)
        if code != 0:
            return None, False
        return int(data[0]), alert
    except Exception:
        return None, False


def _parse_cal_status(data):
    if len(data) != 6:
        raise DxlError("校准状态长度异常（期望 6，收到 %d）" % len(data))
    zero_q4 = data[2] | (data[3] << 8)
    mag_q4 = data[4] | (data[5] << 8)
    return {
        "valid": bool(data[0] & 0x01),
        "invert": bool(data[0] & 0x02),
        "zero_q4": zero_q4,
        "mag_q4": mag_q4,
        "zero_adc": round(zero_q4 / 16.0, 3),
        "mag_adc": round(mag_q4 / 16.0, 3),
    }


def read_calibration(path, dxl_id, baud, retries=3):
    """读取出厂校准状态，以及 Torque Enable(64) / Backup Ready(147)。"""
    last = None
    try:
        with open_serial(path, baud) as ser:
            for _ in range(max(1, retries)):
                try:
                    err, data = _mgcal_send(ser, dxl_id, bytes([MGCAL_GET]), 0.5)
                    code = err & 0x7F
                    if code:
                        raise DxlError(_mgcal_error_text(
                            code, "READ", reading=True))
                    st = _parse_cal_status(data)
                    st["alert"] = bool(err & 0x80)
                    torque, tq_alert = _cal_read_optional_byte(ser, dxl_id, 64)
                    backup, bk_alert = _cal_read_optional_byte(ser, dxl_id, 147)
                    st["torque_enable"] = torque
                    st["backup_ready"] = backup
                    st["alert"] = st["alert"] or tq_alert or bk_alert
                    return st
                except Exception as e:
                    last = e
                    ser.reset_input_buffer()
                    time.sleep(0.03)
    except DxlError:
        raise
    except Exception as e:
        raise DxlError("打开串口失败：%s" % e)
    raise DxlError(str(last) if last else "读取校准状态失败")


def _force_torque_off(ser, dxl_id, settle=0.3):
    code, data, _alert = _cal_read_loose(ser, dxl_id, 64, 1)
    if code != 0:
        raise DxlError("读取 Torque Enable(64) 失败：DXL 错误 0x%02X" % code)
    if data[0] != 0:
        code, _alert = _cal_write_torque_off(ser, dxl_id)
        if code != 0:
            raise DxlError("关闭 Torque 失败：DXL 错误 0x%02X" % code)
        code, data, _alert = _cal_read_loose(ser, dxl_id, 64, 1)
        if code != 0 or data[0] != 0:
            raise DxlError("无法确认 Torque Enable(64) 已关闭")
    time.sleep(settle)


def _wait_calibration_online(path, dxl_id, baud, timeout=8.0):
    time.sleep(1.2)
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            return read_calibration(path, dxl_id, baud, retries=1)
        except Exception as e:
            last = e
            time.sleep(0.25)
    raise DxlError("校准指令已执行，但设备重启后未重新上线：%s" %
                   (last or "超时"))


def calibrate(path, dxl_id, baud, invert=False, reboot_timeout=8.0):
    """关闭 Torque，采集电流零点并保存；包含自动重启后的状态复核。"""
    try:
        with open_serial(path, baud) as ser:
            _force_torque_off(ser, dxl_id)
            flags = MGCAL_FLAG_INVERT if invert else 0
            err, data = _mgcal_send(
                ser, dxl_id, bytes([MGCAL_RUN, flags]), MGCAL_TIMEOUT)
            code = err & 0x7F
            if code:
                raise DxlError(_mgcal_error_text(code, "CALIBRATE"))
            response = _parse_cal_status(data)
            if not response["valid"] or bool(response["invert"]) != bool(invert):
                raise DxlError("校准指令应答中的方向/有效标志异常")
    except DxlError:
        raise
    except Exception as e:
        raise DxlError("电流零点校准失败：%s" % e)
    st = _wait_calibration_online(path, dxl_id, baud, reboot_timeout)
    if (not st["valid"]) or bool(st["invert"]) != bool(invert):
        raise DxlError("校准已执行，但重启后复核记录不一致")
    return st


def clear_calibration(path, dxl_id, baud, reboot_timeout=8.0):
    """清除出厂校准记录；包含关闭 Torque 和自动重启后的状态复核。"""
    try:
        with open_serial(path, baud) as ser:
            _force_torque_off(ser, dxl_id)
            err, _data = _mgcal_send(
                ser, dxl_id, bytes([MGCAL_CLEAR]), MGCAL_TIMEOUT)
            code = err & 0x7F
            if code:
                raise DxlError(_mgcal_error_text(code, "CLEAR"))
    except DxlError:
        raise
    except Exception as e:
        raise DxlError("清除校准失败：%s" % e)
    st = _wait_calibration_online(path, dxl_id, baud, reboot_timeout)
    if st["valid"]:
        raise DxlError("清除已执行，但重启后记录仍有效")
    return st


def _bootloader_alive(ser):
    """在不关闭端口的情况下临时切到 Bootloader 波特率探测 HELLO。"""
    old_baud = ser.baudrate
    old_timeout = ser.timeout
    try:
        ser.baudrate = ota_lib.OTA_BOOT_BAUD
        ser.timeout = 0.02
        ser.reset_input_buffer()
        raw = ota_lib.OtaRaw(ser)
        raw.drain()
        raw.request(ota_lib.OTA_CMD_HELLO, timeout=0.18, retries=1)
        return True
    except Exception:
        return False
    finally:
        try:
            ser.baudrate = old_baud
            ser.timeout = old_timeout
            ser.reset_input_buffer()
        except Exception:
            pass


def write_register(path, dxl_id, baud, addr, size, value, retries=3):
    addr = int(addr)
    size = int(size)
    value = int(value)
    if not (0 <= addr <= MAX_ADDRESS):
        raise DxlError("地址必须在 0..%d" % MAX_ADDRESS)
    if size not in (1, 2, 4):
        raise DxlError("写入长度只能是 1/2/4 字节")
    if value < 0 or value >= (1 << (8 * size)):
        raise DxlError("数值超出 %d 字节范围" % size)
    try:
        ota_lib.check_dxl_write_range(addr, size)
    except ValueError as e:
        raise DxlError(str(e))
    data = value.to_bytes(size, "little")
    last = None
    try:
        with open_serial(path, baud) as ser:
            # EEPROM 区写入前必须 Torque Enable = 0。
            if addr < 64:
                try:
                    torque = _read_once(ser, dxl_id, 64, 1)
                    if torque[0] != 0:
                        raise DxlError("Torque Enable 不是 0，不能写 EEPROM（地址 < 64）")
                except DxlError:
                    raise
                except Exception as e:
                    raise DxlError("检查 Torque Enable 失败：%s" % e)
            attempts = max(1, retries)
            for attempt in range(attempts):
                try:
                    _write_once(ser, dxl_id, addr, data)
                    if addr in (7, 8):
                        # ID/Baud 修改后设备状态会变化，稍等配置保存。
                        time.sleep(0.25)
                    return
                except DxlTimeout as e:
                    # 旧版固件上，覆盖 167 的普通写可能在报错前误触发 OTA。
                    # 重试前先确认真机是否已经进入 Bootloader，避免继续对着
                    # 1 Mbps 的 Bootloader 重复发送 DXL WRITE。
                    if attempt + 1 < attempts and _bootloader_alive(ser):
                        raise DxlError(
                            "DXL WRITE 超时且检测到 Bootloader：设备可能已误进"
                            "固件升级模式，请到“固件升级”页或重新上电/复位后恢复")
                    last = e
                except Exception as e:
                    last = e
                ser.reset_input_buffer()
                time.sleep(0.03)
    except DxlError:
        raise
    except Exception as e:
        raise DxlError("打开串口失败：%s" % e)
    raise DxlError(str(last) if last else "写入寄存器失败")


def run_ota(path, image, dxl_id, app_baud, no_trigger, log, progress):
    """执行单台 OTA；返回升级后读到的设备信息（可能为 None）。"""
    if not isinstance(image, (bytes, bytearray)) or not image:
        raise ValueError("镜像为空")
    image = bytes(image)
    if len(image) > ota_lib.OTA_APP_MAX_SIZE:
        raise ValueError("镜像 %d 字节超过 App 区上限 %d 字节" %
                         (len(image), ota_lib.OTA_APP_MAX_SIZE))
    ota_lib.validate_app_image(image)
    pages = (len(image) + ota_lib.OTA_PAGE_SIZE - 1) // ota_lib.OTA_PAGE_SIZE

    if not no_trigger:
        if progress:
            progress("trigger", 0, pages)
        log("发送 DXL OTA 触发：id=%d addr=%d baud=%s" %
            (int(dxl_id), ota_lib.OTA_TRIGGER_ADDR, BAUD_LABELS.get(int(app_baud), app_baud)))
        try:
            with ota_lib.open_port(path, int(app_baud)) as p:
                ok = ota_lib.send_ota_trigger(p, int(dxl_id), int(app_baud), verbose=False)
            log("App DXL 触发应答：%s" % ("OK" if ok else "无应答/错误"))
        except Exception as e:
            log("DXL 触发失败：%s" % e)
        time.sleep(0.25)
    else:
        log("跳过 DXL 触发，直接连接 Bootloader；如果 App 仍在运行，请立即复位设备")

    if progress:
        progress("wait", 0, pages)
    p, raw, hello, boot_baud = ota_lib.open_bootloader(
        path, log=log, timeout=8.0 if no_trigger else 2.0)
    try:
        log("Bootloader 已连接 @ %d bps" % boot_baud)
        ota_lib.parse_hello(hello, log=log)
        ota_lib.ota_update(raw, image, log=log, progress=progress)
    finally:
        try:
            p.close()
        except Exception:
            pass

    if progress:
        progress("reboot", pages, pages)
    log("等待 App 重启 ...")
    time.sleep(0.8)
    info = None
    for _ in range(10):
        try:
            info = read_info(path, int(dxl_id), int(app_baud), timeout=0.25, retries=1)
            if info:
                log("App 已重新上线：Firmware Version=%d" % info["firmware_version"])
                if progress:
                    progress("done", 1, 1)
                return info
        except Exception:
            pass
        time.sleep(0.2)
    log("升级完成，但暂未读到 App；可稍后重新扫描")
    return None

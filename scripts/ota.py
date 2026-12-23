#!/usr/bin/env python3
"""MG996Pro TTL OTA 上位机工具。

流程：
    1. 默认先用 DXL 写 RAM 地址 167=1，触发 App 关扭矩并复位进入 Bootloader；
     设备已经停在 Bootloader（App 无效）时也可用 --no-trigger 直接连接。
    2. Bootloader 固定 1Mbps。
    3. App 版本由固件编译常量决定，OTA 协议不传输 App 版本。
    4. 烧入前会检查 App 入口/向量表；明显错误的 .bin 不会被发送。
    5. Bootloader 每次正常复位留 500ms 救援窗口；--no-trigger 会等待 8 秒，
     可在命令等待期间复位/上电设备进入该窗口。

用法：
    python3 scripts/ota.py --port /dev/ttyACM0 \
        --image firmware/build/release/firmware_release.bin

  # 设备已处于 Bootloader（例如首次刷完 Bootloader、App 无效）
  python3 scripts/ota.py --port /dev/ttyACM0 --no-trigger \
      --image firmware/build/release/firmware_release.bin
"""
import argparse
import os
import struct
import sys
import time
import zlib

try:
    import serial
except ImportError:
    print("需要 pyserial：python3 -m pip install pyserial", file=sys.stderr)
    sys.exit(2)

# 与 firmware/ota.h 保持一致
OTA_SYNC0 = 0xA5
OTA_SYNC1 = 0x5A
OTA_HW_ID = 996
OTA_APP_ADDR = 0x00002100
OTA_APP_MAX_SIZE = 0xCF00
OTA_PAGE_SIZE = 256
OTA_BOOT_BAUD = 1000000
OTA_PROTO_VERSION = 2

OTA_CMD_HELLO = 0x01
OTA_CMD_BEGIN = 0x02
OTA_CMD_DATA = 0x03
OTA_CMD_END = 0x04
OTA_CMD_ABORT = 0x05
OTA_CMD_REBOOT = 0x06
OTA_RESP_FLAG = 0x80
OTA_TRIGGER_ADDR = 167

STATUS = {
    0: "OK",
    1: "BAD_CMD",
    2: "BAD_FRAME",
    3: "BAD_STATE",
    4: "BAD_SIZE",
    5: "BAD_HW",
    6: "BAD_OFFSET",
    7: "FLASH_ERR",
    8: "CRC_ERR",
    9: "BAD_IMAGE",
}


def check_dxl_write_range(addr, size, allow_ota=False):
    """普通 DXL 写入不能覆盖 OTA 触发地址；升级流程内部才允许显式触发。"""
    addr = int(addr)
    size = int(size)
    if size <= 0:
        raise ValueError("写入长度必须大于 0")
    if (not allow_ota) and addr <= OTA_TRIGGER_ADDR < addr + size:
        raise ValueError(
            "写入区间 %d..%d 覆盖 OTA 触发地址 %d；不能通过普通写入触发升级" %
            (addr, addr + size - 1, OTA_TRIGGER_ADDR))


def crc16_dxl(data):
    c = 0
    for b in data:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x8005) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c & 0xFFFF


def dxl_frame(dxl_id, inst, param=b""):
    body = b"\xFF\xFF\xFD\x00" + bytes([dxl_id, len(param) + 3, 0, inst]) + param
    c = crc16_dxl(body)
    return body + bytes([c & 0xFF, c >> 8])


def validate_app_image(image):
    """拒绝明显不是 Release App 的镜像。

    当前 App 链接在 0x2100，_start 必须是一条跳入本镜像的 RISC-V JAL。
    CRC 自洽只能证明传输完整，不能证明入口代码会被正确执行；这里仅做
    入口布局检查，最后的运行可靠性由 Bootloader 的复位救援窗口兜底。
    """
    if len(image) < 8:
        raise ValueError("镜像过短：不足 App 入口/向量表")
    insn = struct.unpack_from("<I", image, 0)[0]
    if (insn & 0x7F) != 0x6F or ((insn >> 7) & 0x1F) != 0:
        raise ValueError(
            "不是 MG996Pro App 镜像：0x2100 入口不是 RISC-V JAL 跳转指令")
    if struct.unpack_from("<I", image, 4)[0] != OTA_APP_ADDR:
        raise ValueError(
            "不是 MG996Pro App 镜像：向量表首项不是 0x%08X（链接地址不符）" %
            OTA_APP_ADDR)
    imm = (((insn >> 31) & 0x1) << 20) | \
          (((insn >> 12) & 0xFF) << 12) | \
          (((insn >> 20) & 0x1) << 11) | \
          (((insn >> 21) & 0x3FF) << 1)
    if imm & (1 << 20):
        imm -= (1 << 21)
    target = OTA_APP_ADDR + imm
    end = OTA_APP_ADDR + len(image)
    if target < OTA_APP_ADDR + 4 or target >= end or (target & 1):
        raise ValueError(
            "不是 MG996Pro App 镜像：入口跳转目标 0x%08X 不在有效镜像范围"
            " [0x%08X, 0x%08X)" % (target, OTA_APP_ADDR + 4, end))


def open_port(port, baud, timeout=0.05):
    s = serial.Serial(port, baudrate=baud, timeout=timeout, write_timeout=1.0)
    s.reset_input_buffer()
    return s


def read_dxl_status(port, timeout=0.3):
    deadline = time.monotonic() + timeout
    buf = bytearray()
    while time.monotonic() < deadline:
        n = port.in_waiting
        chunk = port.read(n if n else 1)
        if chunk:
            buf.extend(chunk)
        k = buf.find(b"\xFF\xFF\xFD\x00")
        if k < 0:
            continue
        if k > 0:
            del buf[:k]
        if len(buf) < 9:
            continue
        ln = buf[5] | (buf[6] << 8)
        total = 7 + ln
        if len(buf) < total:
            continue
        pkt = bytes(buf[:total])
        if crc16_dxl(pkt[:-2]) != (pkt[-2] | (pkt[-1] << 8)):
            del buf[:1]
            continue
        return pkt
    return None


def send_ota_trigger(port, dxl_id, app_baud, verbose=True):
    """写 DXL 地址 167=1。App 不在线/波特率不对时返回 False，不视为致命错误。"""
    check_dxl_write_range(OTA_TRIGGER_ADDR, 1, allow_ota=True)
    if verbose:
        print("发送 DXL OTA 触发：id=%d addr=%d baud=%d" % (dxl_id, OTA_TRIGGER_ADDR, app_baud))
    port.reset_input_buffer()
    port.write(dxl_frame(dxl_id, 0x03, bytes([OTA_TRIGGER_ADDR & 0xFF,
                                                (OTA_TRIGGER_ADDR >> 8) & 0xFF, 1])))
    pkt = read_dxl_status(port, 0.35)
    if pkt is None:
        return False
    # status: header(7) + inst(1) + err(1) + ...
    err = pkt[8] if len(pkt) > 8 else 0xFF
    if verbose:
        print("  App 应答 err=0x%02X" % err)
    return err == 0


class OtaRaw:
    def __init__(self, port):
        self.port = port
        self.seq = 0

    def drain(self):
        try:
            self.port.reset_input_buffer()
        except Exception:
            pass

    def send(self, cmd, seq, payload=b""):
        body = bytes([cmd, seq, len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
        crc = zlib.crc32(body) & 0xFFFFFFFF
        frame = bytes([OTA_SYNC0, OTA_SYNC1]) + body + struct.pack("<I", crc)
        self.port.write(frame)
        self.port.flush()

    def recv(self, timeout):
        deadline = time.monotonic() + timeout
        buf = bytearray()
        while time.monotonic() < deadline:
            n = self.port.in_waiting
            chunk = self.port.read(n if n else 1)
            if chunk:
                buf.extend(chunk)
            k = buf.find(bytes([OTA_SYNC0, OTA_SYNC1]))
            if k < 0:
                if len(buf) > 1:
                    del buf[:-1]
                continue
            if k > 0:
                del buf[:k]
            if len(buf) < 6:
                continue
            ln = buf[4] | (buf[5] << 8)
            if ln > 260:
                del buf[:1]
                continue
            total = 6 + ln + 4
            if len(buf) < total:
                continue
            frm = bytes(buf[:total])
            cmd = frm[2]
            seq = frm[3]
            payload = frm[6:6 + ln]
            got = struct.unpack("<I", frm[6 + ln:total])[0]
            calc = zlib.crc32(frm[2:6 + ln]) & 0xFFFFFFFF
            if got != calc:
                del buf[:1]
                continue
            return cmd, seq, payload
        return None

    def request(self, cmd, payload=b"", timeout=1.0, retries=5):
        last = None
        for attempt in range(retries):
            seq = self.seq & 0xFF
            self.seq = (self.seq + 1) & 0xFF
            self.send(cmd, seq, payload)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                r = self.recv(max(0.01, deadline - time.monotonic()))
                if r is None:
                    break
                rcmd, rseq, rpayload = r
                if rcmd != (cmd | OTA_RESP_FLAG) or rseq != seq:
                    last = (rcmd, rseq, rpayload)
                    continue
                if not rpayload:
                    raise RuntimeError("OTA 应答没有状态字节")
                status = rpayload[0]
                if status != 0:
                    raise RuntimeError("OTA 命令 0x%02X 失败：%s (%d)" %
                                       (cmd, STATUS.get(status, "UNKNOWN"), status))
                return rpayload
            if attempt + 1 < retries:
                time.sleep(0.05)
        raise TimeoutError("等待 OTA 命令 0x%02X 应答超时%s" %
                           (cmd, "" if last is None else "，最后收到 %r" % (last,)))


def wait_bootloader(raw, timeout=8.0):
    deadline = time.monotonic() + timeout
    last_err = None
    while time.monotonic() < deadline:
        try:
            p = raw.request(OTA_CMD_HELLO, timeout=0.25, retries=1)
            return p
        except Exception as e:
            last_err = e
            time.sleep(0.1)
    raise TimeoutError("未收到 Bootloader HELLO 应答：%s" % last_err)


def open_bootloader(port, log=print, timeout=2.0):
    """连接固定 1Mbps Bootloader。返回 (串口, OtaRaw, HELLO, bps)。"""
    log("查找 Bootloader @ %d bps ..." % OTA_BOOT_BAUD)
    p = open_port(port, OTA_BOOT_BAUD, timeout=0.05)
    try:
        raw = OtaRaw(p)
        raw.drain()
        hello = wait_bootloader(raw, timeout)
        return p, raw, hello, OTA_BOOT_BAUD
    except Exception:
        try:
            p.close()
        except Exception:
            pass
        raise


def parse_hello(payload, log=print):
    if len(payload) < 13:
        raise RuntimeError("HELLO 应答长度异常：%d" % len(payload))
    proto = payload[1]
    boot_ver = (payload[2] << 8) | payload[3]
    hw_id = struct.unpack("<I", payload[4:8])[0]
    max_size = struct.unpack("<I", payload[8:12])[0]
    app_valid = payload[12]
    log("Bootloader: proto=%d ver=0x%04X hw_id=%d max_app=%d app_valid=%d" %
        (proto, boot_ver, hw_id, max_size, app_valid))
    if proto != OTA_PROTO_VERSION:
        raise RuntimeError("协议版本不匹配：设备 %d，工具 %d" % (proto, OTA_PROTO_VERSION))
    if hw_id != OTA_HW_ID:
        raise RuntimeError("硬件 ID 不匹配：设备 %d，工具 %d" % (hw_id, OTA_HW_ID))
    return max_size


def ota_update(raw, image, log=None, progress=None):
    if log is None:
        log = print
    if len(image) == 0:
        raise ValueError("镜像文件为空")
    if len(image) > OTA_APP_MAX_SIZE:
        raise ValueError("镜像 %d 字节超过 App 区上限 %d 字节" % (len(image), OTA_APP_MAX_SIZE))
    validate_app_image(image)
    crc = zlib.crc32(image) & 0xFFFFFFFF
    log("镜像 %d 字节，CRC32=0x%08X" % (len(image), crc))

    begin = struct.pack("<IIII", OTA_HW_ID, len(image), crc, 0)
    pages = (len(image) + OTA_PAGE_SIZE - 1) // OTA_PAGE_SIZE
    if progress:
        progress("erase", 0, pages)
    raw.request(OTA_CMD_BEGIN, begin, timeout=8.0, retries=3)
    log("擦除完成，开始发送")

    if progress:
        progress("send", 0, pages)
    for i in range(pages):
        off = i * OTA_PAGE_SIZE
        chunk = image[off:off + OTA_PAGE_SIZE]
        if len(chunk) < OTA_PAGE_SIZE:
            chunk += b"\xFF" * (OTA_PAGE_SIZE - len(chunk))
        payload = struct.pack("<I", off) + chunk
        raw.request(OTA_CMD_DATA, payload, timeout=2.0, retries=6)
        if progress:
            progress("send", i + 1, pages)
        elif (i + 1) % 16 == 0 or i + 1 == pages:
            print("\r发送 %d/%d 页 (%d%%)" % (i + 1, pages, 100 * (i + 1) // pages), end="")
    if progress is None:
        print()

    if progress:
        progress("verify", pages, pages)
    raw.request(OTA_CMD_END, timeout=8.0, retries=3)
    log("CRC 校验通过，App 描述页已提交，设备正在重启")
    if progress:
        progress("end", pages, pages)
    time.sleep(0.4)


def main():
    ap = argparse.ArgumentParser(description="MG996Pro TTL OTA 上位机")
    ap.add_argument("--port", default=os.environ.get("MG996PRO_PORT", "/dev/ttyUSB0"),
                    help="TTL 串口（默认 $MG996PRO_PORT 或 /dev/ttyUSB0）")
    ap.add_argument("--image", default="firmware/build/release/firmware_release.bin",
                    help="Release App 的 .bin（链接地址 0x2100）")
    ap.add_argument("--id", type=int, default=1, help="App 当前 DXL ID（默认 1）")
    ap.add_argument("--app-baud", type=int, default=4000000,
                    choices=[9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000],
                    help="App 当前 DXL 波特率（默认 4Mbps）")
    ap.add_argument("--no-trigger", action="store_true",
                    help="不发触发帧；连接已处于 Bootloader 的设备，或等待 App 复位/上电")
    args = ap.parse_args()

    try:
        with open(args.image, "rb") as f:
            image = f.read()
    except OSError as e:
        print("读取镜像失败：%s" % e, file=sys.stderr)
        return 2

    try:
        validate_app_image(image)
    except ValueError as e:
        print("镜像检查失败：%s" % e, file=sys.stderr)
        return 2

    try:
        if not args.no_trigger:
            # App 可能以自定义波特率运行；先按该波特率触发，再切换 Bootloader。
            with open_port(args.port, args.app_baud) as p:
                send_ota_trigger(p, args.id, args.app_baud)
            time.sleep(0.25)
        else:
            print("直接等待 Bootloader；如果 App 仍在运行，请在等待期间复位设备。")
        p, raw, hello, boot_baud = open_bootloader(
            args.port, timeout=8.0 if args.no_trigger else 2.0)
        try:
            print("连接 Bootloader @ %d bps" % boot_baud)
            parse_hello(hello)
            ota_update(raw, image)
        finally:
            try:
                p.close()
            except Exception:
                pass
        print("OTA 完成")
        return 0
    except Exception as e:
        print("\nOTA 失败：%s" % e, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

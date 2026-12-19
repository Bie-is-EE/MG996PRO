#!/usr/bin/env python3
"""MG996Pro调试 —— 实时曲线(浏览器绘图, pyserial 跨平台)

数据通路(debug 固件):
    遥测  : USART1 (CH343 USB-TTL) @4Mbps   <- A5 5A 主帧 / 5E 速度 / 5F 目标 / 60 参数
    命令  : USART2 (WCH-Link 虚拟串口) @115200 -> ASCII 命令 (#MD=1 等)

用法:
    host_ui/plot_server.py [遥测口] [命令口] [HTTP端口] [--port N] [--no-browser]
默认: 不自动连接串口 —— 打开页面后在顶部下拉框里手动选择端口,
      点『连接』/『断开』; 也可用『刷新』重新枚举(Linux 优先 /dev/serial/by-id,
      Windows 用 COMx + 设备描述)
命令行若显式传入遥测口/命令口, 则启动时自动连接这两个口。
然后浏览器打开 http://127.0.0.1:8080

Linux 权限不足时: 安装 tools/*.rules 到 /etc/udev/rules.d/ 并重载 udev,
或者把用户加入 dialout 组后用 sg dialout -c "python3 host_ui/plot_server.py ..."
Windows: 需要先安装 CH343 与 WCH-Link 的 USB 串口驱动；
串口层使用 pyserial，打包 exe 见 host_ui/README.md。
"""
import argparse
import glob
import json
import os
import struct
import sys
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

try:
    import serial
    from serial.tools import list_ports as _serial_list_ports
except ImportError as _e:
    print("缺少 pyserial。请先执行: python -m pip install -r host_ui/requirements.txt",
          file=sys.stderr)
    raise

SERIAL_ERRORS = (serial.SerialException, OSError, TypeError, ValueError, AttributeError)
BAUDRATES = {9600, 57600, 115200, 460800, 921600, 1000000,
             1500000, 2000000, 2500000, 3000000, 4000000}

TELE_BAUD = int(os.environ.get("TELE_BAUD", "4000000"))   # 遥测串口波特率(可用环境变量覆盖)
CMD_BAUD = 115200                                        # 命令口波特率

# 串口由页面手动选择。启动时默认【不连接】任何串口, 也就不会因为
# 端口被其它程序(如 Dynamixel Wizard)占用而导致服务起不来。
# 若命令行显式给了端口, 则启动时尝试直接连接(便于脚本化/兼容旧用法)。
_ap = argparse.ArgumentParser(
    description="MG996Pro调试 (Linux/Windows)")
_ap.add_argument("tele", nargs="?", default=None,
                 help="遥测串口 (如 COM5 或 /dev/serial/by-id/...)；空=启动后页面选择")
_ap.add_argument("cmd", nargs="?", default=None,
                 help="命令串口 (如 COM6 或 /dev/serial/by-id/...)；空=页面选择")
_ap.add_argument("http_port", nargs="?", type=int, default=None,
                 help="HTTP 端口 (也可以使用 --port)")
_ap.add_argument("--port", dest="http_port_opt", type=int, default=None,
                 help="HTTP 端口 (覆盖位置参数；默认 8080，或环境变量 HOST_UI_PORT)")
_ap.add_argument("--no-browser", action="store_true",
                 help="不要自动打开浏览器")
_args = _ap.parse_args()
TELE_PORT = _args.tele or None
CMD_PORT  = _args.cmd or None
HTTP_PORT = (_args.http_port_opt
             if _args.http_port_opt is not None else
             (_args.http_port if _args.http_port is not None else
              int(os.environ.get("HOST_UI_PORT", "8080"))))
NO_BROWSER = bool(_args.no_browser)

# 连接状态: open=当前是否有串口已连接; tele/cmd=当前选择(或上次连接)的端口
port_state = {"tele": None, "cmd": None, "open": False,
              "tele_baud": TELE_BAUD, "cmd_baud": CMD_BAUD}
tfd = None
cfd = None

MAXLEN = 40000
samples = deque(maxlen=MAXLEN)     # (idx, cur_a, ang_deg, duty, temp_c, adc)
bus_test = {                      # TTL 总线压测状态
    "running": False, "total": 0, "sent": 0, "ok": 0, "bad": 0,
    "timeout": 0, "rtt": [], "pending": {}, "tmo": 0.1,
}
bus_test_lock = threading.Lock()
rd_clr_flag = threading.Event()
cur_baud = [TELE_BAUD]      # 主机串口当前波特率, 换过就更新
import collections as _dbgcol
_DBG_MAX = 256
bus_rd_dbg = {"bytes": 0,
              "seql":   _dbgcol.deque(maxlen=_DBG_MAX),
              "chunks": _dbgcol.deque(maxlen=_DBG_MAX),
              "sends":  _dbgcol.deque(maxlen=_DBG_MAX)}
sweep_pts = {}                     # 扫频点 idx -> (f, gain, ph)
sweep_fscale = 1.0                 # 频率缩放(位置扫频用 x10 编码)
sweep_need = 10                    # 期望点数(按模式在 /sweep 里设置)
sweep_wait = 30.0                  # 等待上限(秒)
burst_buf = [0] * 1024             # 突发波形
burst_gen = [0]                    # 完成次数(用列表方便在闭包里自增)
vel_samples = deque(maxlen=8000)   # (idx, pll_rpm, diff_rpm, theta, err)
lock = threading.Lock()
next_idx = 0
target_vals = {"pref": 0.0, "vref": 0.0}
_PF_N = [0]   # 0x60 参数帧计数
DBG60 = {"seen":0, "incomplete":0, "crcfail":0}
RAW60 = [0, 0]   # [收到字节总数, 原始 A5 60 出现次数]
PARAM_N = 42   # 与固件 stream.h 的 STREAM_PARAM_N 对齐
PARAM_KEYS = [
    'pdb','phold','hdir','pkp','pki','pkd','pvmax','pilim',
    'vkp','vki','vimax','pdbv','pdig','pdih',
    'rxb','cmdok','tpv','tpa','tpmv','encbad','pfsent',
    'pkv','pka','vilim','cilim',
    'kp','ki','lp','lim','cref','duty',
    'mode','en','fault',
    'pll','vfc','vref',
    'rxdrop','rxore','cmdbad','loopmax','pref',
]
mcu_params = {}            # 参数回传帧(0x60)解析结果   # 目标值帧(0x5F)解析结果
stats = {"frames": 0, "bad": 0, "rate": 0.0}


def _port_kind(text):
    """仅用于界面提示的常见接线判断; 用户仍可任意选择端口。"""
    t = (text or "").lower()
    if ("ch343" in t or "single_serial" in t or "single serial" in t
            or "usb-enhanced-serial" in t):
        return "tele"
    if ("wch-link" in t or "wchlink" in t or "wch link" in t
            or "wch.cn" in t):
        return "cmd"
    return ""


def _same_port(a, b):
    if not a or not b:
        return False
    if os.name == "nt":
        return str(a).strip().casefold() == str(b).strip().casefold()
    try:
        return os.path.realpath(a) == os.path.realpath(b)
    except (OSError, TypeError, ValueError):
        return str(a) == str(b)


def open_port(path, baud):
    """打开一个 pyserial 端口(Linux/Windows 同一实现)。

    timeout 取 0.05 s: 读线程在没有数据时最多阻塞 50 ms, 有数据时立即返回;
    write_timeout 防止 USB CDC 缓冲满时永久阻塞命令线程。
    """
    if baud not in BAUDRATES:
        raise ValueError("unsupported baud: %s" % (baud,))
    p = serial.Serial()
    p.port = path
    p.baudrate = int(baud)
    p.bytesize = serial.EIGHTBITS
    p.parity = serial.PARITY_NONE
    p.stopbits = serial.STOPBITS_ONE
    p.timeout = 0.05
    p.write_timeout = 0.5
    p.xonxoff = False
    p.rtscts = False
    p.dsrdtr = False
    p.open()
    try:
        p.reset_input_buffer()
    except SERIAL_ERRORS:
        pass
    return p


def _port_ok(port):
    return port is not None and bool(getattr(port, "is_open", True))


def _write_full(port, data, timeout=0.5):
    """完整写出一段数据, 返回实际写出字节数。"""
    if not _port_ok(port):
        return 0
    off = 0
    t_end = time.time() + timeout
    while off < len(data) and time.time() < t_end:
        try:
            w = port.write(data[off:])
        except serial.SerialTimeoutException:
            time.sleep(0.001)
            continue
        if w:
            off += w
        else:
            time.sleep(0.001)
    return off


def list_ports():
    """枚举可用串口。

    Linux: 优先 /dev/serial/by-id(名字稳定), 再补 /dev/ttyACM* /dev/ttyUSB*。
    Windows: 使用 pyserial 的 COM 口枚举, 界面显示 COMx + 设备描述。
    返回 [{id, dev, name, kind}]:
      id   = 打开时用的设备路径/COM 名
      dev  = 实际设备路径/COM 名
      name = 界面显示名
      kind = "tele"/"cmd" 仅为常见接法的提示, 用户可任意选择
    """
    if os.name == "nt":
        try:
            infos = list(_serial_list_ports.comports())
        except Exception:
            infos = []
        # COM2 排在 COM10 前面
        infos.sort(key=lambda p: (len(getattr(p, "device", "") or ""),
                                  getattr(p, "device", "") or ""))
        out = []
        for p in infos:
            dev = getattr(p, "device", "") or ""
            if not dev:
                continue
            desc = (getattr(p, "description", "") or
                    getattr(p, "product", "") or
                    getattr(p, "manufacturer", "") or "")
            label = desc if desc and desc != dev else ""
            sn = getattr(p, "serial_number", "") or ""
            if sn:
                label = (label + " [" + sn + "]") if label else ("[" + sn + "]")
            name = (dev + "  " + label) if label else dev
            text = " ".join(str(x) for x in (
                dev, desc, getattr(p, "product", ""),
                getattr(p, "manufacturer", ""), sn) if x)
            out.append({"id": dev, "dev": dev, "name": name,
                        "kind": _port_kind(text)})
        return out

    out = []
    seen = set()
    base = "/dev/serial/by-id"
    try:
        names = sorted(os.listdir(base))
    except (OSError, TypeError, ValueError):
        names = []
    for name in names:
        path = os.path.join(base, name)
        real = os.path.realpath(path)
        out.append({"id": path, "dev": real, "name": name,
                    "kind": _port_kind(name)})
        seen.add(real)
        seen.add(path)
    for pat in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        try:
            paths = sorted(glob.glob(pat))
        except (OSError, TypeError, ValueError):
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
            out.append({"id": path, "dev": real, "name": os.path.basename(path),
                        "kind": _port_kind(path)})
    # 其它平台(如 macOS): 用 pyserial 补全。Linux 不再补 /dev/ttyS*，
    # 否则页面端口列表会被几十个板载串口刷屏。
    if not sys.platform.startswith("linux"):
        try:
            for p in _serial_list_ports.comports():
                dev = getattr(p, "device", "") or ""
                if not dev or dev in seen:
                    continue
                seen.add(dev)
                desc = getattr(p, "description", "") or ""
                name = (dev + "  " + desc) if desc and desc != dev else dev
                out.append({"id": dev, "dev": dev, "name": name,
                            "kind": _port_kind(name)})
        except Exception:
            pass
    return out


def close_ports():
    global tfd, cfd
    for port_name in ("tfd", "cfd"):
        port = globals().get(port_name)
        if port is not None:
            try:
                port.close()
            except SERIAL_ERRORS:
                pass
            globals()[port_name] = None


def reopen_ports(tele, cmd):
    """关闭旧端口并打开新选择的端口, 返回 (ok, msg)

    tele/cmd 可为 None/空 —— 允许只连接其中一个口。
    任何一个口打开失败都回滚, 不留下半连接状态。
    """
    global tfd, cfd
    if tele and cmd and _same_port(tele, cmd):
        return False, "遥测口和命令口不能是同一个串口"
    close_ports()
    tfd = None
    cfd = None
    if not tele and not cmd:
        port_state["tele"] = None
        port_state["cmd"] = None
        port_state["open"] = False
        return False, "请至少选择一个串口"
    errs = []
    nt = nc = None
    if tele:
        try:
            nt = open_port(tele, TELE_BAUD)
        except SERIAL_ERRORS as e:
            errs.append("遥测口打不开(%s): %s" % (tele, e))
    if cmd:
        try:
            nc = open_port(cmd, CMD_BAUD)
        except SERIAL_ERRORS as e:
            errs.append("命令口打不开(%s): %s" % (cmd, e))
    if errs:
        for port in (nt, nc):
            if port is not None:
                try:
                    port.close()
                except SERIAL_ERRORS:
                    pass
        port_state["tele"] = tele or port_state.get("tele")
        port_state["cmd"] = cmd or port_state.get("cmd")
        port_state["open"] = False
        return False, "; ".join(errs)
    tfd, cfd = nt, nc
    port_state["tele"] = tele or None
    port_state["cmd"] = cmd or None
    port_state["open"] = True
    rd_clr_flag.set()          # 丢弃旧缓冲, 避免上一串口的半帧残留
    return True, "已连接"


def set_baud(port, baud):
    """在已打开的串口上直接改波特率(不用关端口/重启读线程)"""
    if baud not in BAUDRATES:
        raise ValueError("unsupported baud: %d" % baud)
    port.baudrate = int(baud)


# 启动时默认不打开串口(由页面手动选择); 命令行显式指定时才尝试连接
if TELE_PORT or CMD_PORT:
    _ok, _msg = reopen_ports(TELE_PORT, CMD_PORT)
    if not _ok:
        print("启动时连接端口失败:", _msg)



def _crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def _build_bus_frame(seq):
    """Dynamixel 2.0 风格 130 字节压测帧"""
    body = bytearray(b"\xFF\xFF\xFD\x00")
    body += bytes([0xFE])
    payload = bytes([0x01]) + struct.pack('<I', seq) + bytes(4) + bytes(112)
    body += struct.pack('<H', 2 + len(payload))
    body += payload
    body += struct.pack('<H', _crc16(bytes(body[4:])))
    return bytes(body)

def bus_test_worker(tfd, cfd):
    """按设定间隔发帧; 回环由读线程匹配"""
    try:
        _bus_test_worker(tfd, cfd)
    except Exception:
        import traceback; traceback.print_exc()


def _bus_test_worker(tfd, cfd):
    # 预热帧: 用非测试 ID(0xFD)让总线方向/接收先就绪, 不回发、不计数
    warm = _build_bus_frame(0)
    warm = warm[:4] + b"\xFD" + warm[5:]
    try:
        _write_full(tfd, warm)
        time.sleep(0.05)
    except SERIAL_ERRORS:
        pass
    while True:
        with bus_test_lock:
            if not bus_test["running"] or bus_test["sent"] >= bus_test["total"]:
                break
            seq = bus_test["sent"]
            tmo = bus_test.get("tmo", 0.1) or 0.1
        fr = _build_bus_frame(seq)
        with bus_test_lock:
            bus_test["pending"][seq] = (time.time(), fr)   # 存期望帧用于回环比对
            bus_rd_dbg["sends"].append((seq, round(time.time()*1000)))
        try:
            _write_full(tfd, fr)
        except SERIAL_ERRORS:
            pass
        with bus_test_lock:
            bus_test["sent"] += 1

        # 同步: 等这一帧的回环, 超过 tmo 判定超时, 立刻发下一帧
        deadline = time.time() + tmo
        while time.time() < deadline:
            with bus_test_lock:
                if not bus_test["running"]:
                    break
                if seq not in bus_test["pending"]:
                    break
            time.sleep(0.0002)
        with bus_test_lock:
            if seq in bus_test["pending"]:
                bus_test["pending"].pop(seq, None)
                # 偶发链路中断(实测约每 3000 帧一次、持续约 1 秒)会让一帧完全收不到回显。
                # 总线允许重发, 所以先重发同一帧, 最多 2 次; 仍失败才计入 timeout。
                tries = bus_test.setdefault("_tries", {}).get(seq, 0)
                if tries < 2:
                    bus_test["_tries"][seq] = tries + 1
                    bus_test["retry"] = bus_test.get("retry", 0) + 1
                    bus_test["sent"] -= 1        # 不推进序号, 重发同一帧
                else:
                    bus_test["_tries"].pop(seq, None)
                    bus_test["timeout"] += 1
                    bus_test["tmo_seqs"] = (bus_test.get("tmo_seqs") or []) + [seq]
    # 同步模式下每帧都有确定结果, timeout 已实时累加, 这里只收尾
    with bus_test_lock:
        bus_test["pending"].clear()
        bus_test["running"] = False
    try:
        tty_write(b"#BUST=0\n")
        time.sleep(0.05)
        tty_write(b"S")
    except (OSError, TypeError, ValueError):
        pass

def reader():
    """解析 12 字节帧: A5 5A seq adc(2) ang(2) duty(2) temp(2) xor"""
    global next_idx, bus_rd_dbg
    buf = b""
    t_last = time.time()
    n_last = 0
    bus_rd_dbg = {"bytes": 0,
                  "seql":   _dbgcol.deque(maxlen=_DBG_MAX),
                  "chunks": _dbgcol.deque(maxlen=_DBG_MAX),
                  "sends":  _dbgcol.deque(maxlen=_DBG_MAX)}

    while True:
        port = tfd
        if not _port_ok(port):
            time.sleep(0.2)
            continue
        if rd_clr_flag.is_set():
            buf = b""
            rd_clr_flag.clear()
        try:
            nwait = port.in_waiting
            chunk = port.read(min(nwait if nwait > 0 else 1, 4096))
            if not chunk:
                continue
            bus_rd_dbg["bytes"] += len(chunk)
            if bus_test["running"]:
                bus_rd_dbg["chunks"].append((round(time.time()*1000), len(chunk)))
            RAW60[0] += len(chunk)
            RAW60[1] += chunk.count(b"\xA5\x60")
            buf += chunk
        except SERIAL_ERRORS:
            # 端口被关闭/重连时, pyserial 可能抛 SerialException。
            # 不能让 reader 线程死亡, 否则重连后没有线程读数据。
            time.sleep(0.05)
            continue
        # 20 kHz 遥测下解析量很大, 主动让出 GIL, 否则 HTTP 线程会被饿死
        time.sleep(0.0008)

        while True:
            # ---- TTL 总线压测帧: FF FF FD 00 ----
            if buf[:4] == b"\xFF\xFF\xFD\x00":
                if len(buf) < 7:
                    break
                ln = buf[5] | (buf[6] << 8)
                total = 7 + ln
                if len(buf) < total:
                    break
                fr = buf[:total]
                buf = buf[total:]
                if len(fr) >= 10:
                    seq = int.from_bytes(fr[8:12], 'little') if len(fr) >= 12 else -1
                    with bus_test_lock:
                        bus_rd_dbg["seql"].append(seq)
                        ent = bus_test["pending"].pop(seq, None)
                        if ent is None:
                            # 未知 seq: 重复帧或上次残留
                            bus_test["bad"] += 1
                            bus_test["bad_seqs"] = bus_test.get("bad_seqs", []) + [seq]
                        else:
                            t0, exp = ent
                            # 逐字节比对: 任何位错(含 CRC)都算数据错误
                            if fr != exp:
                                bus_test["bad"] += 1
                                bus_test["bad_seqs"] = bus_test.get("bad_seqs", []) + [seq]
                            else:
                                bus_test["ok"] += 1
                                _r = (time.time() - t0) * 1e6
                                bus_test["rtt_n"]   = bus_test.get("rtt_n", 0) + 1
                                bus_test["rtt_sum"] = bus_test.get("rtt_sum", 0.0) + _r
                                if bus_test.get("rtt_n", 0) == 1 or _r < bus_test.get("rtt_min", _r):
                                    bus_test["rtt_min"] = _r
                                if _r > bus_test.get("rtt_max", 0.0):
                                    bus_test["rtt_max"] = _r
                continue

            i = buf.find(b"\xA5")
            if i < 0 or len(buf) - i < 12:
                # 没有完整遥测帧: 若后面还有总线帧头, 丢掉前面的垃圾对齐
                j = buf.find(b"\xFF\xFF\xFD\x00")
                if j > 0:
                    buf = buf[j:]
                    continue
                break
            if buf[i + 1] not in (0x5A, 0x5B, 0x5C, 0x5D, 0x5E, 0x5F, 0x60):
                buf = buf[i + 1:]
                continue
            _is_main = (buf[i + 1] == 0x5A)
            if buf[i + 1] == 0x5F:
                _flen = 7                       # 目标值帧
            elif buf[i + 1] == 0x60:
                DBG60["seen"] += 1
                _flen = 2 + PARAM_N * 2 + 1     # 参数回传帧: 头2 + PARAM_N 个int16 + crc1
            else:
                _flen = 14 if _is_main else 12  # 主遥测帧加了原始电流(2字节)
            if len(buf) - i < _flen:
                if buf[i + 1] == 0x60: DBG60["incomplete"] += 1
                break
            f = buf[i:i + _flen]
            chk = 0
            for b in f[:_flen - 1]:
                chk ^= b
            if chk != f[_flen - 1]:
                if f[1] == 0x60: DBG60["crcfail"] += 1
                stats["bad"] += 1
                buf = buf[i + 1:]
                continue

            # ---- 非遥测帧: 扫频点 / 突发波形 ----
            if f[1] == 0x5B:
                idx = f[2]
                fq  = f[3] | (f[4] << 8)
                gn  = f[5] | (f[6] << 8)
                ph  = f[7] | (f[8] << 8)
                if gn & 0x8000: gn -= 0x10000
                if ph & 0x8000: ph -= 0x10000
                with lock:
                    stats["sw"] = stats.get("sw", 0) + 1
                    sweep_pts[idx] = (fq * sweep_fscale, gn / 1000.0, ph)
                buf = buf[i + 12:]
                continue
            if f[1] == 0x5E:
                def s16(v):
                    return v - 0x10000 if v & 0x8000 else v
                pll = s16(f[2] | (f[3] << 8))
                dif = s16(f[4] | (f[5] << 8))
                th  = f[6] | (f[7] << 8)
                er  = s16(f[8] | (f[9] << 8))
                with lock:
                    vel_samples.append((next_idx, pll / 10.0, dif / 10.0, th, er / 100.0,
                                        time.time()))
                buf = buf[i + 12:]
                continue
            if f[1] == 0x5F:
                def s16b(v):
                    return v - 0x10000 if v & 0x8000 else v
                pf = (f[2] | (f[3] << 8)) / 100.0
                vf = s16b(f[4] | (f[5] << 8)) / 10.0
                with lock:
                    target_vals["pref"] = pf
                    target_vals["vref"] = vf
                buf = buf[i + 7:]
                continue
            if f[1] == 0x60:
                _PF_N[0] += 1
                def s16p(v):
                    return v - 0x10000 if v & 0x8000 else v
                with lock:
                    for k in range(PARAM_N):
                        mcu_params[PARAM_KEYS[k]] = s16p(f[2+k*2] | (f[3+k*2] << 8))
                buf = buf[i + _flen:]
                continue
            if f[1] == 0x5D:
                mv = f[2] | (f[3] << 8) | (f[4] << 16) | (f[5] << 24)
                kf = f[6] | (f[7] << 8)
                with lock:
                    stats["vbus_mv"] = mv
                    stats["kff"] = kf / 1000.0
                buf = buf[i + 12:]
                continue
            if f[1] == 0x5C:
                idx = f[2] | (f[3] << 8)
                adc = f[4] | (f[5] << 8)
                if idx < len(burst_buf):
                    with lock:
                        burst_buf[idx] = adc
                        if idx == len(burst_buf) - 1:
                            burst_gen[0] += 1
                buf = buf[i + 12:]
                continue

            adc     = f[3] | (f[4] << 8)     # 滤波后电流(ADC 码)
            adc_raw = f[5] | (f[6] << 8)     # 原始瞬时采样
            ang     = f[7] | (f[8] << 8)
            duty    = f[9] | (f[10] << 8)
            if duty & 0x8000:
                duty -= 0x10000
            temp    = f[11] | (f[12] << 8)
            if temp & 0x8000:
                temp -= 0x10000

            stats["fault"] = 1 if (f[2] & 0x80) else 0
            # 检流: R2=25mΩ, INA181 增益20 -> 0.5 V/A (500 mV/A)
            cur     = (adc     * 3300.0 / 4095.0 - 1650.0) / 500.0   # A
            cur_raw = (adc_raw * 3300.0 / 4095.0 - 1650.0) / 500.0
            deg = ang * 360.0 / 16384.0

            with lock:
                samples.append((next_idx, cur, deg, duty, temp / 10.0, adc, cur_raw,
                                time.time()))
                next_idx += 1
            stats["frames"] += 1
            buf = buf[i + 14:]

        # 速率统计
        now = time.time()
        if now - t_last >= 1.0:
            stats["rate"] = (stats["frames"] - n_last) / (now - t_last)
            n_last = stats["frames"]
            t_last = now


threading.Thread(target=reader, daemon=True).start()

# ---------------------------------------------------------------- 突发采集
burst_lock = threading.Lock()
streaming_state = {"on": False}


# 命令串口写锁: ThreadingHTTPServer 每个请求一个线程, 滑动条 50Hz 加其他命令
# pyserial 的多次 write 调用不是原子的 -> 不加锁会交错成乱码
cmd_lock = threading.Lock()

def tty_write(data):
    """完整写出一整条命令。

    pyserial 在 USB CDC 发送缓冲满/写超时的情况下可能只写入部分字节,
    如果不处理返回值, 命令会被截断成 "#PRE" 这种残片, 板子解析失败。
    这里循环写到全部写完; write_timeout 在上层 open_port 中设置。"""
    global cfd
    with cmd_lock:
        # 【端口掉了自动重开】
        # 断电/USB 重枚举后 cfd 会变成 None 或已关闭, 这时每条命令都会失败,
        # 并且永远不会自己恢复 ——
        # 表现为"断开再打开串口也连不上"。这里在写入前尝试重开一次。
        if (not _port_ok(cfd) and port_state.get("open")
                and port_state.get("cmd")):
            try:
                cfd = open_port(port_state["cmd"], CMD_BAUD)
                print("cmd port reopened:", port_state["cmd"], file=sys.stderr)
            except SERIAL_ERRORS as e:
                print("cmd port reopen failed:", e, file=sys.stderr)
                return
        port = cfd
        if not _port_ok(port):
            return      # 未连接(或用户已断开): 直接丢弃这条命令
        try:
            off = _write_full(port, data, 0.5)
        except SERIAL_ERRORS:
            return
        n = len(data)
        if off < n:
            print("tty_write: 只写出 %d/%d 字节" % (off, n))

# ---------------------------------------------------------------- 命令队列
# ThreadingHTTPServer 每个请求一个线程, 直接调 tty_write 虽然加了锁不会交错,
# 但线程调度顺序不保证 -> 两条命令可能反序到达, 表现为"最后停在第一条的目标上"。
# 这里用队列 + 单个写线程, 严格保持命令的到达顺序。
import collections as _collections
cmd_queue = _collections.deque()
cmd_cv = threading.Condition()
CMD_QUEUE_MAX = 256

def _cmd_writer():
    """单线程顺序写出。必须永不退出:
    一旦这个线程死掉, 之后所有命令都只进队列、永远发不出去,
    而且没有任何报错 —— 表现为"指令丢失/不响应"。"""
    while True:
        with cmd_cv:
            while not cmd_queue:
                cmd_cv.wait()
            data = cmd_queue.popleft()
        try:
            tty_write(data)
        except (OSError, ValueError) as e:
            # 串口被关闭/CDC 出错: 丢弃这一条, 继续服务后续命令
            print("cmd write failed (dropped):", e, file=sys.stderr)
            time.sleep(0.05)
        except Exception as e:
            print("cmd writer unexpected error:", e, file=sys.stderr)
            time.sleep(0.05)

def enqueue_cmd(data):
    """按到达顺序排队, 由单线程顺序写出"""
    with cmd_cv:
        if len(cmd_queue) >= CMD_QUEUE_MAX:
            cmd_queue.popleft()
        cmd_queue.append(data)
        cmd_cv.notify()

threading.Thread(target=_cmd_writer, daemon=True).start()


def drain_cmd(t=0.3):
    last = time.time()
    while time.time() - last < t:
        port = cfd
        if not _port_ok(port):
            return
        try:
            nwait = port.in_waiting
            data = port.read(min(nwait if nwait > 0 else 1, 8192))
        except SERIAL_ERRORS:
            break          # 端口被关了 -> 直接退出, 别让异常杀死线程
        if data:
            last = time.time()


def capture_burst(timeout=5.0):
    """让 MCU 抓一段 462 kHz 的波形并经调试串口回传"""
    with burst_lock:
        resume = streaming_state["on"]
        if resume:                       # 流模式下先停流, 抓完再恢复
            try:
                tty_write(b"X")
            except (OSError, TypeError, ValueError):
                pass
            time.sleep(0.35)
        drain_cmd(0.35)
        try:
            tty_write(b"B")
        except (OSError, TypeError, ValueError):
            return None

        buf = b""
        t0 = time.time()
        while time.time() - t0 < timeout:
            port = cfd
            if not _port_ok(port):
                time.sleep(0.05)
                continue
            try:
                nwait = port.in_waiting
                chunk = port.read(min(nwait if nwait > 0 else 1, 8192))
                if not chunk:
                    continue
                buf += chunk
            except SERIAL_ERRORS:
                time.sleep(0.05)
                continue
            i = buf.find(b"\xA5\x5B")
            if i >= 0 and len(buf) - i >= 4:
                n = buf[i + 2] | (buf[i + 3] << 8)
                rest = buf[i + 4:]
                if len(rest) >= n * 2 + 1:
                    payload = rest[:n * 2]
                    sm = [payload[k] | (payload[k + 1] << 8)
                          for k in range(0, len(payload), 2)]
                    # 剔除偶发的传输位错误(>4095), 用邻点插值
                    for k in range(len(sm)):
                        if sm[k] > 4095:
                            lo, hi = k - 1, k + 1
                            while lo >= 0 and sm[lo] > 4095:
                                lo -= 1
                            while hi < len(sm) and sm[hi] > 4095:
                                hi += 1
                            if lo >= 0 and hi < len(sm):
                                sm[k] = (sm[lo] + sm[hi]) // 2
                            else:
                                sm[k] = 2048
                    if resume:
                        time.sleep(0.15)
                        try:
                            tty_write(b"S")
                            time.sleep(0.05)
                            tty_write(b"S")     # 发两次, 防止单次丢失
                        except (OSError, TypeError, ValueError):
                            pass
                    return sm
        if resume:
            time.sleep(0.15)
            try:
                tty_write(b"S")
                time.sleep(0.05)
                tty_write(b"S")
            except (OSError, TypeError, ValueError):
                pass
        return None


PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>MG996Pro调试</title>
<style>
*{box-sizing:border-box}
.dd{position:relative;min-width:0}
.dd>button{width:100%;text-align:left;padding:4px 8px;background:#232830;color:#c8ccd4;border:1px solid #39404d;border-radius:4px;font-size:12px;cursor:pointer;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}
.dd>ul{display:none;position:absolute;left:0;right:0;top:100%;margin:2px 0 0;padding:0;list-style:none;background:#1e2228;border:1px solid #39404d;border-radius:4px;box-shadow:0 6px 18px rgba(0,0,0,.6);z-index:9999;max-height:240px;overflow:auto}
.dd.open>ul{display:block}
.dd li{padding:5px 8px;font-size:12px;color:#c8ccd4;cursor:pointer;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.dd li:hover{background:#2a3038}
.dd li.sel{color:#5ad27a}
body{background:#14161a;color:#c8ccd4;font:13px/1.5 system-ui,sans-serif;margin:0;padding:10px}
h3{font-size:13px;margin:0 0 8px;font-weight:600;color:#e6e9ef}
canvas{display:block;width:100%;background:#0d0f12;border:1px solid #2a2f38;border-radius:4px;margin-bottom:6px}
#scope{height:42vh!important}
#charts{display:flex;flex-direction:column;height:calc(100vh - 265px)}
#charts canvas{flex:1 1 0;min-height:60px;height:auto!important}
#stats{position:sticky;bottom:0;background:#0a0c0f;padding-top:4px}
#top{display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-bottom:10px;
     padding:8px;background:#1a1d22;border-radius:4px}
button{background:#232830;color:#c8ccd4;border:1px solid #39404d;border-radius:4px;padding:6px 12px;
       font-size:12px;cursor:pointer}
button:hover{background:#2d343f}
button.on{background:#1f4d2e;border-color:#2f7a48;color:#8fe0a8}
button.warn{background:#4d2a1f;border-color:#7a3f2f;color:#e0a88f}
button.warn.on{background:#7a2f1f;border-color:#b04a30;color:#ffd0b0}
input{background:#0d0f12;color:#e6e9ef;border:1px solid #39404d;border-radius:3px;
      padding:4px 6px;width:80px;font-family:ui-monospace,monospace;font-size:12px}
#stat{color:#7a8290;font-size:11px;margin-left:auto;font-family:ui-monospace,monospace}
#tval{background:#0d0f12;border:1px solid #39404d;border-radius:4px;padding:3px 10px;
      font-family:ui-monospace,monospace;font-size:13px;color:#e06c75}
#wrap{display:flex;gap:10px;align-items:flex-start}
#left{flex:1;min-width:0}
#right{width:330px;flex:none;background:#1a1d22;border-radius:4px;padding:10px}
#stats{background:#1a1d22;border-radius:4px;padding:10px;font-family:ui-monospace,monospace;
       font-size:11.5px;line-height:1.55;color:#9aa3ae;white-space:normal}
.sthead{display:flex;justify-content:space-between;gap:10px;align-items:baseline;color:#7a8290;
        font-size:11px;margin-bottom:5px;padding-bottom:4px;border-bottom:1px solid #232830}
.stmode{color:#5ad27a;font-weight:600;font-size:11.5px}
.sttab{width:100%;border-collapse:collapse;font-size:11.5px}
.sttab th{color:#6b7280;font-weight:400;text-align:right;padding:2px 6px;border-bottom:1px solid #232830}
.sttab th:first-child{text-align:left}
.sttab td{padding:2px 6px;text-align:right;color:#a7afba;white-space:nowrap}
.sttab td.nm{text-align:left;color:#c8ccd4}
.sttab td.ex{text-align:right;color:#7a8290;font-size:11px;white-space:normal}
.row{display:flex;align-items:center;gap:8px;margin-bottom:8px}
.row label{width:78px;color:#9aa3ae;font-size:12px}
.sec{border-top:1px solid #2a2f38;margin:10px 0;padding-top:10px}
.grp{background:#161a1f;border:1px solid #2a2f38;border-radius:5px;padding:8px 10px;margin-bottom:10px;
     transition:opacity .15s}
.grp.off{opacity:.42}
.grp.on{border-color:#4a7a9a;box-shadow:0 0 0 1px #2f5a72 inset}
.gh{display:flex;align-items:center;gap:7px;font-size:12.5px;font-weight:600;color:#e6e9ef;
    margin-bottom:8px;padding-bottom:6px;border-bottom:1px solid #232830}
.badge{background:#232830;color:#7a8290;border-radius:3px;padding:1px 6px;font-size:11px}
.grp.on .badge{background:#2f5a72;color:#a8dcff}
.unit{color:#6b7280;font-size:11px}
button.mode{font-size:12.5px;padding:6px 14px}
button.mode.on{background:#1f3a4d;border-color:#2f6f8a;color:#a8dcff;font-weight:600}
#info{color:#9aa3ae;font-size:11.5px;margin:6px 0;font-family:ui-monospace,monospace;white-space:pre-wrap}
/* ---- 总线压测面板 ---- */
.bh{font-size:12.5px;font-weight:600;color:#e6e9ef;margin-bottom:9px}
.bhs{font-weight:400;color:#6b7280;font-size:11px;margin-left:8px}
.bfields{display:flex;flex-wrap:wrap;gap:9px 20px;margin-bottom:11px}
.bf{display:flex;align-items:center;gap:6px}
.bf label{color:#9aa3ae;font-size:12px;white-space:nowrap;min-width:44px;text-align:right}
.bf input{width:74px;background:#0d0f12;color:#e6e9ef;border:1px solid #39404d;
  border-radius:3px;padding:4px 6px;font-family:ui-monospace,monospace;font-size:12px}
.bf select{width:118px;background:#0d0f12;color:#e6e9ef;border:1px solid #39404d;
  border-radius:3px;padding:4px 6px;font-family:ui-monospace,monospace;font-size:12px}
.bf .u{color:#6b7280;font-size:11px;width:14px;flex:none}
.bbtn{display:flex;align-items:center;gap:8px;margin-bottom:10px}
.bmsg{font-size:11.5px;color:#8fe0a8}
.bres{background:#0d0f12;border:1px solid #232830;border-radius:4px;padding:8px 10px;
  color:#9aa3ae;font-size:11.5px;font-family:ui-monospace,monospace;
  line-height:1.65;white-space:pre-wrap}
  </style></head><body>
  <div id="portPanel" style="position:relative;z-index:9990;display:flex;flex-wrap:wrap;gap:6px 10px;align-items:center;padding:8px 10px;margin-bottom:10px;background:#1a1d22;border-radius:4px;font-size:12px;color:#9aa3ae">
    <span style="flex:none;font-weight:700;font-size:14px;color:#e6e9ef">MG996Pro调试</span>
    <span style="flex:none;width:1px;height:18px;background:#39404d"></span>
    <span style="flex:none;color:#6b7280">遥测口</span>
  <div id="ddTele" class="dd" style="flex:1 1 240px;max-width:340px"><button type="button" onclick="toggleDD('ddTele', event)">-- 请选择 --</button><ul></ul></div>
  <span style="flex:none;color:#6b7280">命令口</span>
  <div id="ddCmd" class="dd" style="flex:1 1 240px;max-width:340px"><button type="button" onclick="toggleDD('ddCmd', event)">-- 请选择 --</button><ul></ul></div>
  <button onclick="refreshPorts()" style="flex:none;padding:4px 14px" title="重新枚举串口">刷新</button>
  <button onclick="doConnect()" style="flex:none;padding:4px 14px">连接</button>
  <button onclick="doDisconnect()" style="flex:none;padding:4px 14px">断开</button>
  <span id="portMsg" style="flex:none;color:#e0a050"></span>
</div>


<div id="top">
 <button onclick="cmd('S')">▶ 开始采集</button>
 <button onclick="cmd('X')">■ 停止</button>
 <button id="frz" onclick="toggleFreeze()">❚❚ 冻结</button>
 <select id="win" onchange="applyWin()" style="background:#232830;color:#c8ccd4;border:1px solid #39404d;border-radius:4px;padding:5px 8px">
   <option value="0.1">0.1s</option>
   <option value="0.5" selected>0.5s</option>
   <option value="2">2s</option>
   <option value="5">5s</option>
 </select>
 <span style="width:1px;height:22px;background:#39404d;margin:0 4px"></span>
 <button id="modeDuty" class="mode on" onclick="setMode(0)">① PWM 直接</button>
 <button id="modeCur"  class="mode"    onclick="setMode(1)">② 电流闭环</button>
 <button id="modeVel"  class="mode"    onclick="setMode(2)">③ 速度闭环</button>
 <button id="modePos"  class="mode"    onclick="setMode(3)">④ 位置闭环</button>
 <span style="width:1px;height:22px;background:#39404d;margin:0 4px"></span>
 <span id="tval">温度 --</span>
 <span id="vbus" style="background:#0d0f12;border:1px solid #39404d;border-radius:4px;
       padding:3px 10px;font-family:ui-monospace,monospace;font-size:13px;color:#5ad27a">母线 --</span>
 <button id="clrBtn" style="display:none;background:#7a2f1f;border-color:#b04a30;color:#ffd0b0"
         onclick="clearFault()">⚠ 过载保护已触发 · 点此清除</button>
 <span id="bad" style="background:#0d0f12;border:1px solid #39404d;border-radius:4px;
       padding:3px 10px;font-family:ui-monospace,monospace;font-size:12px;color:#7a8290">坏帧 --</span>
 <span id="stat"></span>
</div>

<div id="wrap">
 <div id="left">
  <div id="charts">
   <canvas id="c_cur" height="150"></canvas>
   <canvas id="c_out" height="90"></canvas>
   <canvas id="c_ang" height="95"></canvas>
   <canvas id="c_vel" height="105"></canvas>
  </div>
  <div id="stats">等待数据...</div>
<h3 style="margin-top:6px;margin-bottom:6px">示波器(突发采集 @462 kHz,真实波形)</h3>
<div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap;margin-bottom:8px">
 <button onclick="grab()">⚡ 抓取波形</button>
 <button onclick="fullView()">全览</button>
 <button onclick="zoomAt(0.5,0.5)">放大</button>
 <button onclick="zoomAt(0.5,2.0)">缩小</button>
 <button onclick="calcFFT()">∿ 频谱</button>
 <span style="color:#7a8290;font-size:11.5px">滚轮=缩放 · 拖动=平移 · 悬停=读数</span>
</div>
<canvas id="scope" height="280"></canvas>
<div id="info">点『抓取波形』获取 1024 点 @462 kHz 的真实电流波形。</div>
<h3 style="margin-top:12px;margin-bottom:6px">TTL 总线压力测试 (Dynamixel 2.0 帧, 130 字节)</h3>
<div class="sec" id="secBus">
 <div class="bh">总线压测<span class="bhs">DMA + IDLE 中断 · 130 字节帧</span></div>
 <div class="bfields">
   <div class="bf"><label>帧数</label>
     <input autocomplete="off" id="busN" value="200"><span class="u">帧</span></div>
   <div class="bf"><label>超时</label>
     <input autocomplete="off" id="busTmo" value="200"><span class="u">ms</span></div>
   <div class="bf"><label>波特率</label>
     <select id="busBaud" onchange="busSetBaud()">
       <option value="4000000" selected>4 Mbps</option>
       <option value="3500000">3.5 Mbps</option>
       <option value="3000000">3 Mbps</option>
       <option value="2500000">2.5 Mbps</option>
       <option value="2000000">2 Mbps</option>
       <option value="1500000">1.5 Mbps</option>
       <option value="1000000">1 Mbps</option>
       <option value="921600">921600</option>
       <option value="460800">460800</option>
       <option value="230400">230400</option>
       <option value="115200">115200</option>
       <option value="57600">57600</option>
     </select></div>
 </div>
 <div class="bbtn">
   <button onclick="busStart()">▶ 开始压测</button>
   <button onclick="busStop()" class="warn">■ 停止</button>
   <span id="busMsg" class="bmsg"></span>
 </div>
 <div id="busRes" class="bres">就绪</div>
</div>
<script>
var busTimer=null;
function pad(s,w){ s=''+s; while(s.length<w) s+=' '; return s; }
function padl(s,w){ s=''+s; while(s.length<w) s=' '+s; return s; }
function busStart(){
  var n=parseInt(document.getElementById('busN').value)||200;
  var tmo=parseFloat(document.getElementById('busTmo').value)||200;
  document.getElementById('busMsg').textContent='';
  fetch('/bust/start?n='+n+'&tmo='+tmo);
  if(busTimer) clearInterval(busTimer);
  busTimer=setInterval(busPoll, 300);
}
function busStop(){ fetch('/bust/stop'); if(busTimer){clearInterval(busTimer); busTimer=null;} }
async function busSetBaud(){
  var b=document.getElementById('busBaud').value;
  var m=document.getElementById('busMsg');
  m.style.color='#9aa3ae'; m.textContent='切换中…';
  try{
    var r=await (await fetch('/bust/baud?rate='+b)).json();
    if(r.ok){ m.style.color='#8fe0a8'; m.textContent='已切到 '+r.rate+' bps'; }
    else    { m.style.color='#e06c75'; m.textContent='切换失败: '+(r.err||'?'); }
  }catch(e){ m.style.color='#e06c75'; m.textContent='切换失败'; }
}
async function busPoll(){
  try{
    var j=await (await fetch('/bust/stats')).json();
    var st = j.running ? '运行中' : (j.sent>=j.total ? '已结束' : '待机');
    var done = j.done || 0;
    var fail = (j.bad||0) + (j.timeout||0);
    var pct  = done ? (100.0*j.ok/done) : 0;
    document.getElementById('busRes').textContent =
      pad('进度',9)+padl(j.sent,6)+' / '+pad(j.total,6)+st+NL+
      pad('已完成',9)+padl(done,6)+NL+
      pad('成功',9)+padl(j.ok,6)+'    '+pct.toFixed(1)+'%'+NL+
      pad('失败合计',9)+padl(fail,6)+'    (数据错误 '+j.bad+' + 超时 '+j.timeout+')'+NL+
      pad('RTT(µs)',9)+'最小 '+padl(j.rtt_min.toFixed(0),6)+
                     '  平均 '+padl(j.rtt_avg.toFixed(0),6)+
                     '  最大 '+padl(j.rtt_max.toFixed(0),6);
    if(!j.running && j.sent>=j.total && busTimer){ clearInterval(busTimer); busTimer=null; }
  }catch(e){}
}
</script>

 </div>

 <div id="right">
  <div class="grp off" id="grpPos">
   <div class="gh"><span class="badge">④</span> 位置闭环模式</div>
   <div class="row"><label>目标角度</label>
     <input autocomplete="off" id="pref" value="0" onchange="applyPref()"><span class="unit">deg</span></div>
   <div class="row"><label>位置滑动</label>
     <input type="range" id="prefSlider" min="0" max="360" step="0.5" value="0"
            style="width:100%;accent-color:#5ad27a" oninput="onSlider()"
            onpointerdown="sliderStart()" onpointerup="sliderEnd()"></div>
   <div style="color:#6b7280;font-size:11px;margin:-2px 0 6px 0">
     拖动时以 50 Hz 下发目标角度
   </div>
   <div class="row"><label>Kp</label>
     <input autocomplete="off" id="pkp" value="8" onchange="applyPkp()"><span class="unit">rpm/deg</span></div>
   <div class="row"><label>Ki</label>
     <input autocomplete="off" id="pki" value="2" onchange="applyPki()"><span class="unit">rpm/(deg·s)</span></div>
   <div class="row"><label>Kd</label>
     <input autocomplete="off" id="pkd" value="0.5" onchange="applyPkd()"><span class="unit">rpm/(deg/s)</span></div>
   <div class="row"><label>积分死区</label>
     <input autocomplete="off" id="pdb" value="0.7" onchange="applyPdb()"><span class="unit">±deg</span></div>
   <div class="row"><label>预紧电流</label>
     <input autocomplete="off" id="phold" value="3" onchange="applyPhold()"><span class="unit">mA</span>
     <select id="hdir" onchange="applyHdir()" style="width:92px"><option value="3">与误差反向</option><option value="1">固定正</option><option value="2">固定负</option><option value="0">跟随误差</option></select></div>
   <div class="row"><label>转速门限</label>
     <input autocomplete="off" id="pdbv" value="3" onchange="applyPdbv2()"><span class="unit">rpm</span></div>
   <div class="row"><label>轨迹速度</label>
     <input autocomplete="off" id="tpv" value="0" onchange="applyTpv()"><span class="unit">rpm（0=关闭轨迹）</span></div>
   <div class="row"><label>轨迹加速度</label>
     <input autocomplete="off" id="tpa" value="0" onchange="applyTpa()"><span class="unit">rpm/s（0=矩形轮廓）</span></div>
   <div class="row"><span id="tpmv" style="color:#7a8290">轨迹: 待命</span></div>
   <div class="row"><label>电流门限</label>
     <input autocomplete="off" id="pdig" value="10" onchange="applyPdig()"><span class="unit">mA（0=不限，低于此值才进死区）</span></div>
   <div class="row"><label>门限迟滞</label>
     <input autocomplete="off" id="pdih" value="5" onchange="applyPdih()"><span class="unit">mA</span></div>
   <div class="row"><label>速度前馈</label>
     <input autocomplete="off" id="pkv" value="0" onchange="applyPkv()"><span class="unit">-</span></div>
   <div class="row"><label>加速度前馈</label>
     <input autocomplete="off" id="pka" value="0" onchange="applyPka()"><span class="unit">-</span></div>
   <div class="row"><label>速度限幅</label>
     <input autocomplete="off" id="pvmax" value="55" onchange="applyPvmax()"><span class="unit">rpm</span></div>
   <div class="row"><label>位置积分限幅</label>
     <input autocomplete="off" id="pilim" value="0.5" onchange="applyPilim()"><span class="unit">×PVMAX</span></div>
     <div class="row"><label>速度积分限幅</label>
     <input autocomplete="off" id="vilim" value="0.5" onchange="applyVilim()"><span class="unit">×VIMAX</span></div>
     <div class="row"><label>电流积分限幅</label>
     <input autocomplete="off" id="cilim" value="1.0" onchange="applyCilim()"><span class="unit">×LIMIT</span></div>
   <div style="color:#6b7280;font-size:11px;margin-top:6px;line-height:1.5">
     内层速度环用 ③ 组, 电流环用 ② 组
   </div>
  </div>

  <div class="grp off" id="grpVel">
   <div class="gh"><span class="badge">③</span> 速度闭环模式</div>
   <div class="row"><label>参考转速</label>
     <input autocomplete="off" id="vref" value="0" onchange="applyVref()"><span class="unit">rpm</span></div>
   <div class="row"><label>Kp</label>
     <input autocomplete="off" id="vkp" value="30" onchange="applyVkp()"><span class="unit">mA/rpm</span></div>
   <div class="row"><label>Ki</label>
     <input autocomplete="off" id="vki" value="6" onchange="applyVki()"><span class="unit">mA/(rpm·s)</span></div>
   <div class="row"><label>电流限幅</label>
     <input autocomplete="off" id="vimax" value="2200" onchange="applyVimax()"><span class="unit" title="死区内完全开环, 只输出这个预紧电流">mA(开环)</span></div>
     <div class="row"><label>PLL</label>
       <input autocomplete="off" id="pll" value="150" onchange="applyPll()"><span class="unit">Hz 速度环带宽</span></div>
   <div style="color:#6b7280;font-size:11px;margin-top:6px;line-height:1.5">
     内层电流环参数用 ② 组（Kp/Ki/低通/限幅）
   </div>
  </div>

  <div class="grp off" id="grpCur">
   <div class="gh"><span class="badge">②</span> 电流闭环模式</div>
   <div class="row"><label>参考电流</label>
     <input autocomplete="off" id="ref" value="0" onchange="applyRef()"><span class="unit" title="死区内完全开环, 只输出这个预紧电流">mA(开环)</span></div>
   <div class="row"><label>Kp</label>
     <input autocomplete="off" id="kp" value="2" onchange="applyKp()"><span class="unit">占空比/mA</span></div>
   <div class="row"><label>Ki</label>
     <input autocomplete="off" id="ki" value="600" onchange="applyKi()"><span class="unit">/mA·s</span></div>
   <div class="row"><label>低通 α</label>
     <input autocomplete="off" id="lp" value="0.04" onchange="applyLp()"><span class="unit">1=不滤</span></div>
   <div class="row"><label>输出限幅</label>
     <input autocomplete="off" id="lim" value="1000" onchange="applyLim()"><span class="unit">duty</span></div>
  </div>

  <div class="grp" id="grpDuty">
   <div class="gh"><span class="badge">①</span> PWM 直接模式</div>
   <div class="row"><label>占空比</label>
     <input autocomplete="off" id="duty" value="0" onchange="applyDuty()"><span class="unit">-1000~1000</span></div>
  </div>

  <div class="sec" id="secStep">
   <h3 id="stepTitle">阶跃测试</h3>
   <div class="row"><label>阶跃值</label>
     <input id="stepAmp" value="200"><span id="stepUnit" class="unit">mA</span></div>
   <div class="row"><button onclick="runStep()">执行阶跃并分析</button></div>
   <div id="stepRes" style="font-family:ui-monospace,monospace;font-size:11.5px;color:#9aa3ae;white-space:pre-wrap"></div>
  </div>

  <div class="sec" id="secSweep">
   <h3>带宽扫频</h3>
   <div class="row"><button onclick="runSweep()">▶ 扫频测带宽</button></div>
   <div id="bwRes" style="font-family:ui-monospace,monospace;font-size:11.5px;color:#9aa3ae;white-space:pre-wrap">点『扫频测带宽』(需电流闭环已使能)</div>
  </div>

  <div class="sec">
   <h3>参数预设</h3>
   <div class="row">
     <button onclick="savePreset()">保存</button>
     <button onclick="loadPreset()">加载</button>
     <button onclick="resetPreset()">默认</button>
   </div>
  </div>
 </div>
</div>



<script>
var NL = String.fromCharCode(10);
var lastIdx=-1, frozen=false, winSec=0.5, winSize=1000, lastTotal=0, stall=0;
var hist={t:[],cur:[],curRaw:[],deg:[],duty:[],temp:[],ref:[],err:[],pref:[],vref:[]};
var mode=0, enabled=0, curRate=2000;
var burst=null, view={a:0,b:1024}, hoverX=null;

/* 【命令必须串行发送, 不能并发 fetch】
 * 服务端用 ThreadingHTTPServer, 每个 HTTP 请求一个线程; 浏览器并发的
 * 多个 fetch 到达顺序不保证, 于是 "#PKP=1" 与 "#PKP=2" 可能反序执行,
 * 最后生效的反而是旧值 —— 实测并发发 20 条不同值时最终值变成了中间值,
 * 看起来就像"丢指令/改了没生效"。
 * 用 Promise 链把发送严格串行化: 上一条请求返回后才发下一条。 */
let CMD_CHAIN = Promise.resolve();
function cmd(c, tries){
  tries = tries || 0;
  CMD_CHAIN = CMD_CHAIN.then(function(){
    return fetch('/cmd?c='+encodeURIComponent(c)).catch(function(e){
      if(tries < 2){
        return new Promise(function(r){ setTimeout(r, 40); }).then(function(){
          return fetch('/cmd?c='+encodeURIComponent(c));
        });
      }
      console.warn('cmd failed:', c, e);
    });
  }).catch(function(e){ console.warn('cmd chain error:', e); });
  return CMD_CHAIN;
}
function clearFault(){
  cmd('#CLR=1'+NL);
  document.getElementById('clrBtn').style.display='none';
  enabled=0;
}
function applyWin(){ winSec=+document.getElementById('win').value; winSize=Math.round(winSec*curRate); }
function toggleFreeze(){ frozen=!frozen; document.getElementById('frz').className=frozen?'on':''; }
function sleep(ms){ return new Promise(function(r){setTimeout(r,ms);}); }
function setMode(m){
  mode=m;
  document.getElementById('modeDuty').className='mode'+((m===0)?' on':'');
  document.getElementById('modeCur').className ='mode'+((m===1)?' on':'');
  document.getElementById('modeVel').className ='mode'+((m===2)?' on':'');
  document.getElementById('modePos').className ='mode'+((m===3)?' on':'');
  document.getElementById('grpDuty').className='grp'+((m===0)?' on':' off');
  document.getElementById('grpCur').className ='grp'+((m===1)?' on':' off');
  document.getElementById('grpVel').className ='grp'+((m===2)?' on':' off');
  document.getElementById('grpPos').className ='grp'+((m===3)?' on':' off');
  cmd('#MD='+m+NL);
  updateTestUI(m);
  /* 【所有模式都必须使能扭矩】
   * 原来 PWM 直控模式走 setEnable(0), 而固件的 DUTY 输出条件是
   *     if(s_mode == CTRL_MODE_DUTY && s_enabled) { d = s_goal_duty; }
   * -> 扭矩关着时输出恒为 0, 表现就是"PWM 直控不工作"。
   * Dynamixel 也是同样的语义: 任何模式要输出都必须先使能扭矩。 */
  setEnable(1);
}
function setEnable(e){
  enabled=e?1:0;
  cmd('#EN='+enabled+NL);
}
function toggleEnable(){ setEnable(!enabled); }
function applyKp(){ cmd('#KP='+(parseFloat(document.getElementById('kp').value)||0)+NL); }
function applyKi(){ cmd('#KI='+(parseFloat(document.getElementById('ki').value)||0)+NL); }
function applyRef(){ cmd('#REF='+Math.round(parseFloat(document.getElementById('ref').value)||0)+NL); }
function applyLim(){ cmd('#LIM='+Math.round(parseFloat(document.getElementById('lim').value)||0)+NL); }
function applyLp(){ var v=parseFloat(document.getElementById('lp').value); if(!isFinite(v)) v=0.04; cmd('#LP='+v+NL); }
function applyDuty(){ cmd('#DUTY='+Math.round(parseFloat(document.getElementById('duty').value)||0)+NL); }
function applyVref(){ cmd('#VREF='+(parseFloat(document.getElementById('vref').value)||0)+NL); }
function applyVkp(){ cmd('#VKP='+(parseFloat(document.getElementById('vkp').value)||0)+NL); }
function applyVki(){ cmd('#VKI='+(parseFloat(document.getElementById('vki').value)||0)+NL); }
function applyPll(){ var v=parseFloat(document.getElementById('pll').value); if(!isFinite(v)) v=150; cmd('#PLL='+v+NL); }
function applyVimax(){ cmd('#VIMAX='+Math.round(parseFloat(document.getElementById('vimax').value)||0)+NL); }
function applyPref(){ cmd('#TPREF='+(parseFloat(document.getElementById('pref').value)||0)+NL); }

/* 位置滑动条: 拖动期间按 50 Hz 下发目标角度 */
var sldTimer=null, sldStop=null;
function sliderStart(){
  if(sldTimer) return;
  sldTimer=setInterval(function(){
    var v=parseFloat(document.getElementById('prefSlider').value)||0;
    cmd('#PREF='+v+NL);
  }, 20);                       /* 50 Hz */
}
function sliderEnd(){
  clearTimeout(sldStop);
  sldStop=setTimeout(function(){
    if(sldTimer){ clearInterval(sldTimer); sldTimer=null; }
  }, 300);
}
function onSlider(){
  var v=parseFloat(document.getElementById('prefSlider').value)||0;
  document.getElementById('pref').value=v.toFixed(1);
  if(!sldTimer) sliderStart();
  clearTimeout(sldStop);
  sldStop=setTimeout(function(){
    if(sldTimer){ clearInterval(sldTimer); sldTimer=null; }
  }, 300);
}
function applyPkp(){ cmd('#PKP='+(parseFloat(document.getElementById('pkp').value)||0)+NL); }
function applyPki(){ cmd('#PKI='+(parseFloat(document.getElementById('pki').value)||0)+NL); }
function applyPkd(){ cmd('#PKD='+(parseFloat(document.getElementById('pkd').value)||0)+NL); }

let PORTS = [];
const PORTS_DATA = __PORTS_JSON__;
let SEL = {tele: "", cmd: ""};
let PORT_OPEN = false;

function ddRender(el, kind){
  if(!el) return;
  const cur = PORTS.find(p => p.id === SEL[kind]);
  let btn = el.querySelector('button');
  if(!btn){ btn = document.createElement('button'); btn.type='button'; el.appendChild(btn); }
  btn.textContent = cur ? (cur.name + '  (' + cur.dev + ')') : '-- 请选择 --';
  btn.onclick = (e) => toggleDD(el.id, e);
  let ul = el.querySelector('ul');
  if(!ul){ ul = document.createElement('ul'); el.appendChild(ul); }
  ul.innerHTML = '';
  if(!PORTS.length){
    const li = document.createElement('li');
    li.textContent = '未发现串口 (点"刷新"重试)';
    li.style.color = '#6b7280'; li.style.cursor = 'default';
    ul.appendChild(li);
  }else{
    const none = document.createElement('li');
    none.textContent = '— 不使用 —';
    none.style.color = '#7a8290';
    if(!SEL[kind]) none.className = 'sel';
    none.onclick = (e) => {
      e.stopPropagation();
      SEL[kind] = '';
      el.classList.remove('open');
      ddRender(el, kind);
    };
    ul.appendChild(none);
  }
  PORTS.forEach(p => {
    const li = document.createElement('li');
    const hint = (p.kind === 'tele') ? ' [遥测]' : (p.kind === 'cmd' ? ' [命令]' : '');
    li.textContent = p.name + hint + '  (' + p.dev + ')';
    li.title = p.id;
    if(p.id === SEL[kind]) li.className = 'sel';
    li.onclick = (e) => {
      e.stopPropagation();
      SEL[kind] = p.id;
      el.classList.remove('open');
      ddRender(el, kind);
    };
    ul.appendChild(li);
  });
}

function toggleDD(id, ev){
  if(ev) ev.stopPropagation();
  const el = document.getElementById(id);
  if(!el) return;
  const willOpen = !el.classList.contains('open');
  closeAllDD(null);
  if(willOpen) el.classList.add('open');
}

function closeAllDD(except){
  document.querySelectorAll('.dd').forEach(d => { if(d !== except) d.classList.remove('open'); });
}
document.addEventListener('click', (e) => { if(!e.target.closest('.dd')) closeAllDD(null); });

function applyPortsData(j){
  PORTS = (j && j.ports) || [];
  const st = (j && j.state) || {};
  /* 本地还没选过时, 沿用服务端上次连接的端口(方便断开后重连) */
  if(!SEL.tele && st.tele) SEL.tele = st.tele;
  if(!SEL.cmd  && st.cmd)  SEL.cmd  = st.cmd;
  /* 之前选的设备已经不在了 -> 清掉 */
  if(SEL.tele && !PORTS.some(p => p.id === SEL.tele)) SEL.tele = '';
  if(SEL.cmd  && !PORTS.some(p => p.id === SEL.cmd))  SEL.cmd  = '';
  PORT_OPEN = !!st.open;
  ddRender(document.getElementById('ddTele'), 'tele');
  ddRender(document.getElementById('ddCmd'),  'cmd');
  const msg = document.getElementById('portMsg');
  if(msg){
    if(PORT_OPEN){ msg.textContent = '已连接'; msg.style.color = '#5ad27a'; }
    else{ msg.textContent = '未连接: 请选择串口后点"连接"'; msg.style.color = '#e0a050'; }
  }
}

async function refreshPorts(){
  try{
    const r = await fetch('/ports');
    const j = await r.json();
    applyPortsData(j);
  }catch(e){
    const msg = document.getElementById('portMsg');
    if(msg){ msg.textContent = '枚举失败: ' + e; msg.style.color = '#e06c75'; }
  }
}

async function loadPorts(){
  applyPortsData(PORTS_DATA);   /* 先用服务端注入的列表立即渲染 */
  await refreshPorts();         /* 再拉一次实时列表(补全 /dev/ttyACM* 等) */
}

async function doConnect(){
  const msg = document.getElementById('portMsg');
  if(!SEL.tele && !SEL.cmd){
    msg.textContent = '请至少选择一个串口';
    msg.style.color = '#e06c75';
    return;
  }
  const pt = PORTS.find(p => p.id === SEL.tele);
  const pc = PORTS.find(p => p.id === SEL.cmd);
  if(pt && pc && pt.dev === pc.dev){
    msg.textContent = '遥测口和命令口不能是同一个串口';
    msg.style.color = '#e06c75';
    return;
  }
  msg.textContent = '连接中...'; msg.style.color = '#9aa3ae';
  let ok = false, text = '';
  try{
    const r = await fetch('/connect?tele='+encodeURIComponent(SEL.tele)+'&cmd='+encodeURIComponent(SEL.cmd));
    const j = await r.json();
    ok = !!j.ok; text = j.ok ? '已连接' : ('失败: '+j.msg);
  }catch(e){ text = '失败: '+e; }
  await refreshPorts();
  const m = document.getElementById('portMsg');
  if(m){ m.textContent = text; m.style.color = ok ? '#5ad27a' : '#e06c75'; }
}

async function doDisconnect(){
  try{
    await fetch('/disconnect');
  }catch(e){ /* ignore */ }
  await refreshPorts();
  const msg = document.getElementById('portMsg');
  if(msg){ msg.textContent = '已断开 (选择端口后可重新连接)'; msg.style.color = '#e06c75'; }
}
function applyTpv(){ var v=parseFloat(document.getElementById('tpv').value); if(!isFinite(v)) v=20; cmd('#TPV='+v+NL); }   /* 0 = 关闭轨迹 */
function applyTpa(){ var v=parseFloat(document.getElementById('tpa').value); if(!isFinite(v)) v=100; cmd('#TPA='+v+NL); }   /* 0 是有效值(关闭轨迹), 不能用 || 兜底 */
function applyPdb(){ cmd('#PDB='+Math.round((parseFloat(document.getElementById('pdb').value)||0)*100)+NL); }
function applyPdbv2(){ cmd('#PDBV='+(parseInt(document.getElementById('pdbv').value)||0)+NL); }
function applyPdig(){ cmd('#PDIG='+(parseInt(document.getElementById('pdig').value)||0)+NL); }
function applyPdih(){ cmd('#PDIH='+(parseInt(document.getElementById('pdih').value)||0)+NL); }
function applyPilim(){ cmd('#PILIM='+(parseFloat(document.getElementById('pilim').value)||0)+NL); }
  function applyVilim(){ cmd('#VILIM='+(parseFloat(document.getElementById('vilim').value)||0)+NL); }
  function applyCilim(){ cmd('#CILIM='+(parseFloat(document.getElementById('cilim').value)||0)+NL); }

/* 参数回读校验: 对比输入框与 MCU 实际值, 不一致时输入框边框变红 */
var PARAM_MAP = [
  ['pdb',   'pdb',   0.01, '死区'],
  ['phold', 'phold', 1,    '预紧电流'],
  ['hdir',  'hdir',  1,    '偏置方向'],
  ['pkp',   'pkp',   0.1,  'Kp'],
  ['pki',   'pki',   0.1,  'Ki'],
  ['pkd',   'pkd',   0.01, 'Kd'],
  ['pvmax', 'pvmax', 1,    'PVMAX'],
  ['pilim', 'pilim', 0.01, '位置积分限幅'],
  ['vilim', 'vilim', 0.01, '速度积分限幅'],
  ['cilim', 'cilim', 0.01, '电流积分限幅'],
  ['pdbv',  'pdbv',  1,    '转速门限'],
  ['vkp',   'vkp',   1,    '速度Kp'],
  ['vki',   'vki',   1,    '速度Ki'],
  ['vimax', 'vimax', 1,    '电流限幅'],
    ['pdig',  'pdig',  1,    '电流门限'],
    ['pdih',  'pdih',  1,    '门限迟滞'],
  ['tpv',   'tpv',   0.1,  '轨迹速度'],
  ['tpa',   'tpa',   0.1,  '轨迹加速度'],
  ['pkv',   'pkv',   0.0001, '速度前馈'],
  ['pka',   'pka',   0.0001, '加速度前馈'],
  ['kp',    'kp',    0.001, '电流Kp'],
  ['ki',    'ki',    0.1,   '电流Ki'],
  ['lp',    'lp',    0.0001,'电流低通'],
  ['lim',   'lim',   1,     '电流输出限幅'],
  ['pll',   'pll',   0.1,   '速度估计PLL带宽']
];
/* 记录每个输入框最近一次被用户修改的时间 */
document.addEventListener('input', function(e){
  if(e.target && e.target.id) { e.target.dataset.touched = Date.now(); }
}, true);
document.addEventListener('change', function(e){
  if(e.target && e.target.id) { e.target.dataset.touched = Date.now(); }
}, true);

function checkParams(prm){
  if(!prm || !Object.keys(prm).length) return;
  PARAM_MAP.forEach(function(m){
    var el = document.getElementById(m[0]);
    if(!el) return;
    var ui = parseFloat(el.value);
    var mcu = prm[m[1]] * m[2];
    if(!isFinite(ui) || !isFinite(mcu)) return;
    var ok = Math.abs(ui - mcu) < Math.max(0.0005, Math.abs(mcu)*0.002);
    /* 只在"用户不在编辑这个框"且"距上次修改超过1.5秒"时才把 MCU 值写回,
     * 否则会把用户刚输入、还没下发完的值又覆盖掉, 表现为"怎么改都改不了" */
    var idle = Date.now() - (parseInt(el.dataset.touched || '0', 10)) > 1500;
    if(!ok && document.activeElement !== el && idle){
      el.value = parseFloat(mcu.toFixed(6));   /* 精度按需, 不再固定 3 位(0.16667 会被截成 0.167) */
  var mv0 = document.getElementById('tpmv');
  if(mv0){
    var m1 = (prm.tpmv === 1);
    mv0.textContent = '轨迹: ' + (m1 ? '运动中' : '待命');
    mv0.style.color = m1 ? '#ffb454' : '#7a8290';
  }
    }
    el.style.borderColor = ok ? '#3a4048' : '#e06c75';
    el.style.boxShadow  = ok ? 'none' : '0 0 0 2px rgba(224,108,117,0.35)';
    el.title = ok ? ('MCU 实际: ' + mcu) : ('MCU 实际: ' + mcu + ' (不一致!)');
  });
}
function applyHdir(){ cmd('#HDIR='+document.getElementById('hdir').value+String.fromCharCode(10)); }
function applyPhold(){ cmd('#PHOLD='+(parseInt(document.getElementById('phold').value)||0)+NL); }
function applyPkv(){ cmd('#PKV='+(parseFloat(document.getElementById('pkv').value)||0)+NL); }
function applyPka(){ cmd('#PKA='+(parseFloat(document.getElementById('pka').value)||0)+NL); }
function applyPvmax(){ cmd('#PVMAX='+Math.round(parseFloat(document.getElementById('pvmax').value)||0)+NL); }

/* ---------- 绘图 ---------- */
function robustRange(a,frac){
  if(!a.length) return [0,1];
  var s=a.slice().sort(function(x,y){return x-y;});
  return [s[Math.floor((s.length-1)*frac)], s[Math.ceil((s.length-1)*(1-frac))]];
}
function draw(cv,series,title,fixed,subtitle){
  var dpr=window.devicePixelRatio||1, w=cv.clientWidth, h=cv.clientHeight;
  if(!h) h=120;
  if(!w) w=600;
  cv.width=w*dpr; cv.height=h*dpr;
  var g=cv.getContext('2d'); g.setTransform(dpr,0,0,dpr,0,0);
  g.fillStyle='#0d0f12'; g.fillRect(0,0,w,h);
  var all=[]; series.forEach(function(s){ all=all.concat(hist[s.key]); });
  if(!all.length) all=[0,1];
  var lo,hi;
  if(fixed){ lo=fixed[0]; hi=fixed[1]; }
  else { var rg=robustRange(all,0.01); lo=rg[0]; hi=rg[1];
         if(hi-lo<1e-6) hi=lo+(Math.abs(lo)*0.1||1);
         var p=(hi-lo)*0.15; lo-=p; hi+=p; }
  g.strokeStyle='#1c2129';
  for(var i=0;i<=4;i++){ var yy=h*i/4; g.beginPath(); g.moveTo(0,yy); g.lineTo(w,yy); g.stroke(); }
  var n=hist.t.length;
  var X=function(i){ return 56+(w-70)*i/Math.max(n-1,1); };
  var Y=function(v){ var y=h-12-(h-28)*(v-lo)/(hi-lo); return Math.max(12,Math.min(h-12,y)); };
  g.font='10px monospace'; g.fillStyle='#5c646f';
  for(var k=0;k<=4;k++) g.fillText((hi-(hi-lo)*k/4).toFixed(2), 2, h*k/4+12);
  var stride=Math.max(1,Math.ceil(n/1800));       /* 点数过多时抽点绘制 */
  series.forEach(function(s){
    g.strokeStyle=s.color; g.lineWidth=s.w||1.4;
    if(s.dashPat) g.setLineDash(s.dashPat);
    else if(s.dash) g.setLineDash([4,3]);
    else g.setLineDash([]);
    g.beginPath(); var d=hist[s.key], first=true;
    for(var i=0;i<d.length;i+=stride){
      var x=X(i),y=Y(d[i]); first?(g.moveTo(x,y),first=false):g.lineTo(x,y);
    }
    if(d.length){ g.lineTo(X(d.length-1),Y(d[d.length-1])); }
    g.stroke(); g.setLineDash([]);
  });
  g.fillStyle='#e6e9ef'; g.font='bold 11px system-ui'; g.fillText(title,58,13);
  var lx=58+g.measureText(title).width+16;
  series.forEach(function(s){
    var d=hist[s.key], v=d.length?d[d.length-1]:NaN;
    g.fillStyle=s.color; g.beginPath(); g.arc(lx+4,9,3.5,0,7); g.fill();
    g.fillStyle='#c8ccd4'; g.font='11px monospace';
    var txt=s.name+' '+(isFinite(v)?v.toFixed(2)+s.unit:'--');
    g.fillText(txt,lx+12,13); lx+=g.measureText(txt).width+22;
  });
  if(subtitle){ g.fillStyle='#7a8290'; g.font='11px monospace';
    g.fillText(subtitle, w-8-g.measureText(subtitle).width, 13); }
}
function redraw(){
  var tv = hist.temp.length? hist.temp[hist.temp.length-1] : NaN;
  document.getElementById('tval').textContent =
    '温度 '+(isFinite(tv)? tv.toFixed(1)+' °C' : '--');
  draw(document.getElementById('c_cur'),
    [{key:'cur',    name:'滤波',color:'#4ea1ff',unit:'mA',w:1.5},
     {key:'curRaw', name:'原始',color:'#ff9f43',unit:'mA',w:1.0,dashPat:[4,3]},
     {key:'ref',    name:'目标',color:'#5ad27a',unit:'mA',w:1.1,dashPat:[1,4]}],'电流(mA)');
  draw(document.getElementById('c_out'),
    [{key:'duty',name:'输出',color:'#c678dd',unit:''}],'输出占空比');
  draw(document.getElementById('c_ang'),
    [{key:'deg',name:'角度',color:'#e06c75',unit:'°'},
       {key:'pref',name:'目标',color:'#5ad27a',unit:'°',w:1.3,dashPat:[5,3]}],'角度(输出轴)');
}

/* ---------- 数据 ---------- */
async function tick(){
  if(!frozen){
    try{
      var r=await fetch('/data?since='+lastIdx+'&limit='+Math.max(winSize,4000));
      var j=await r.json();
      if(j.d.length){
        var refv=parseFloat(document.getElementById('ref').value)||0;
        for(var i=0;i<j.d.length;i++){
          var row=j.d[i], cur=row[1]*1000;
          hist.t.push(row[0]); hist.cur.push(cur); hist.curRaw.push(row[5]*1000);
          hist.deg.push(row[2]);
          hist.duty.push(row[3]); hist.temp.push(row[4]);
          hist.ref.push(refv); hist.err.push(refv-cur);
            hist.pref.push(j.pref); hist.vref.push(j.vref);
          lastIdx=row[0];
        }
        var cap=Math.max(winSize,600);
        if(hist.t.length>cap) for(var k in hist) hist[k]=hist[k].slice(-cap);
        redraw(); updateStats(j);
      }
      if(j.params) checkParams(j.params);
      var _cstat = '';
      if(j.params && j.params.rxdrop !== undefined){
        _cstat = ' · 指令丢字 '+j.params.rxdrop+' 溢出 '+j.params.rxore+
                 ' 坏行 '+j.params.cmdbad;
      }
      document.getElementById('stat').textContent='帧 '+j.n+'  '+j.rate.toFixed(0)+' Hz'+_cstat;
      var bd=document.getElementById('bad');
      var tot=j.n+j.bad;
      bd.textContent='坏帧 '+j.bad+(tot>0?' ('+(j.bad/tot*100).toFixed(2)+'%)':'');
      bd.style.color = (tot>0 && j.bad/tot > 0.01) ? '#e06c75' : '#7a8290';
      document.getElementById('clrBtn').style.display = j.fault ? 'inline-block' : 'none';
      if(j.vbus) document.getElementById('vbus').textContent='母线 '+(j.vbus/1000).toFixed(2)+' V';
      if(j.rate>100 && Math.abs(j.rate-curRate)>10){
        curRate=j.rate;
        var sel=document.getElementById('win');
        winSize=Math.round(winSec*curRate);
      }
      if(j.n>lastTotal){ stall=0; lastTotal=j.n; }
    }catch(e){}
  }
  setTimeout(tick,80);
}
function updateStats(j){
  var n=hist.cur.length; if(!n) return;
  function st(a){ var m=a.reduce(function(x,y){return x+y;},0)/a.length;
    return {m:m,mn:Math.min.apply(null,a),mx:Math.max.apply(null,a),
            pp:Math.max.apply(null,a)-Math.min.apply(null,a)}; }
  function rmsOf(a,m){ var s=0; for(var i=0;i<a.length;i++){ var d=a[i]-m; s+=d*d; } return Math.sqrt(s/a.length); }
  var p=(j && j.params) ? j.params : {};
  var am=(p.mode!==undefined && p.mode!==null) ? p.mode : mode;
  var MNAMES=['① PWM 直接','② 电流闭环','③ 速度闭环','④ 位置闭环'];
  var rate=(j && j.rate>0) ? j.rate : curRate;
  var win=rate>0 ? n/rate : 0;
  var c=st(hist.cur), o=st(hist.duty);
  var rows='';
  function addRow(name, s, digits, extra){
    rows += '<tr><td class="nm">'+name+'</td>'+
            '<td>'+s.m.toFixed(digits)+'</td>'+
            '<td>'+s.mn.toFixed(digits)+'</td>'+
            '<td>'+s.mx.toFixed(digits)+'</td>'+
            '<td>'+s.pp.toFixed(digits)+'</td>'+
            '<td class="ex">'+(extra||'')+'</td></tr>';
  }
  /* 按当前模式只显示有意义的量, 顺序: 被控量 -> 速度 -> 电流 -> 输出 */
  if(am===3){
    var d=st(hist.deg);
    var pt=(j && j.pref!==undefined && isFinite(j.pref)) ? j.pref : null;
    addRow('角度 °', d, 2, pt!==null ? ('目标 '+pt.toFixed(2)+'°') : '');
  }
  if(am===2 || am===3){
    var vn=velHist.length;
    if(vn>5){
      var vv=velHist.map(function(r){return r[1];});
      var vs=st(vv);
      var vt=(p.vref!==undefined && p.vref!==null) ? p.vref/10.0
             : (parseFloat(document.getElementById('vref').value)||0);
      addRow('速度 rpm', vs, 2,
             'σ '+rmsOf(vv,vs.m).toFixed(2)+' · '+(am===2?'目标 ':'内环目标 ')+vt.toFixed(1)+
             ' · 偏差 '+(vt-vs.m).toFixed(2));
    }
  }
  addRow('电流 mA', c, 1, '');
  if(am===1){
    var ctar=(p.cref!==undefined && p.cref!==null) ? p.cref
              : (parseFloat(document.getElementById('ref').value)||0);
    var ea=hist.cur.map(function(x){return x-ctar;});
    var es=st(ea);
    addRow('电流误差 mA', es, 1,
           'RMS '+rmsOf(ea,es.m).toFixed(1)+' · 目标 '+ctar.toFixed(1)+' mA');
  }
  addRow('输出 duty', o, 0, '');
  var html='<div class="sthead"><span class="stmode">'+(MNAMES[am]||('模式'+am))+'</span>'+
           '<span>'+(rate>0 ? (rate/1000).toFixed(2)+' kHz · ' : '')+
           n+' 点 · 窗口 '+win.toFixed(3)+' s</span></div>'+
           '<table class="sttab"><thead><tr><th>信号</th><th>均值</th><th>最小</th>'+
           '<th>最大</th><th>峰峰</th><th>补充</th></tr></thead><tbody>'+rows+
           '</tbody></table>';
  document.getElementById('stats').innerHTML=html;
}

/* ---------- 按模式切换测试项 ---------- */
function updateTestUI(m){
  var secStep=document.getElementById('secStep');
  var secSweep=document.getElementById('secSweep');
  var title=document.getElementById('stepTitle');
  var amp=document.getElementById('stepAmp');
  if(m===1){
    secStep.style.display=''; secSweep.style.display='';
    title.textContent='阶跃测试（电流）';
    amp.value='200';
  }else if(m===2){
    secStep.style.display=''; secSweep.style.display='';
    title.textContent='阶跃测试（转速）';
    amp.value='30';
  }else if(m===3){
    secStep.style.display=''; secSweep.style.display='';
    title.textContent='阶跃测试（角度）';
    amp.value='90';
  }else{
    secStep.style.display=''; secSweep.style.display='none';
    title.textContent='阶跃测试（占空比）';
    amp.value='300';
  }
  document.getElementById('stepUnit').textContent =
    (m===1)?'mA':((m===2)?'rpm':((m===3)?'deg':'duty'));
}

/* ---------- 阶跃测试 ---------- */
function avgTail(a, n){
  if(!a.length) return 0;
  var s = a.slice(-Math.min(n, a.length));
  var t = 0; for(var i=0;i<s.length;i++) t += s[i];
  return t / s.length;
}
async function runStep(){
  var amp=parseFloat(document.getElementById('stepAmp').value)||0;
  var res=document.getElementById('stepRes');
  res.textContent='执行中...';
  if(!(Math.abs(amp)>1e-9)){ res.textContent='阶跃值不能为 0'; return; }

  if(mode===0){                       /* PWM 模式: 占空比阶跃 */
    cmd('#DUTY=0'+NL); await sleep(400);
    var d0=await (await fetch('/data?since='+lastIdx+'&limit=3000')).json();
    cmd('#DUTY='+Math.round(amp)+NL); await sleep(600);
    var d1=await (await fetch('/data?since='+lastIdx+'&limit=3000')).json();
    res.textContent='已施加占空比 '+Math.round(amp)+'（PWM 模式只做阶跃，不做指标分析）';
    return;
  }

  if(mode===3){                        /* 位置模式: 角度阶跃 */
    if(!enabled) setEnable(1);
    await sleep(300);
    var pre=await (await fetch('/data?since=-1&limit=50')).json();
    if(!pre.d.length){ res.textContent='数据不足'; return; }
    var base=pre.d[pre.d.length-1][2];
    var t0=pre.d[pre.d.length-1][0];
    var tgt=base+amp; while(tgt>=360)tgt-=360; while(tgt<0)tgt+=360;
    document.getElementById('pref').value=tgt.toFixed(2); applyPref();
    await sleep(2000);
    var j=await (await fetch('/data?since='+t0+'&limit=40000')).json();
    var rows=j.d;
    if(rows.length<200){ res.textContent='数据不足'; return; }
    var raw=rows.map(function(r){return r[2];});
    var ts=rows.map(function(r){return r[6]*1000;});      /* ms, 服务端接收时间戳 */
    var wa=function(e){ while(e>180)e-=360; while(e<-180)e+=360; return e; };
    var errs=raw.map(function(x){return wa(tgt-x);});
    var n=errs.length;
    /* 阶跃起点: 误差最大的点(窗口从阶跃时刻起, 正常在开头) */
    var k0=0, emax=0;
    for(var i=0;i<n;i++){ if(Math.abs(errs[i])>emax){ emax=Math.abs(errs[i]); k0=i; } }
    /* 上升时间 10%-90% (用时间戳) */
    var t10=null,t90=null;
    for(var i=k0;i<n;i++){
      var p=(amp-errs[i])/amp;
      if(t10===null && p>=0.1) t10=ts[i];
      if(t90===null && p>=0.9){ t90=ts[i]; break; }
    }
    /* 过冲(反向误差最大值) */
    var over=0;
    for(var i=k0;i<n;i++){
      if((amp>0 && errs[i]<over) || (amp<0 && errs[i]>over)) over=errs[i];
    }
    var peak=amp-over;
    var ess=errs.slice(-30).reduce(function(a,b){return a+b;},0)/30;
    /* 稳定时间(进入 ±5% 且之后不再超出), 用时间戳 */
    var settle=null, band=Math.abs(amp)*0.05;
    for(var i=k0;i<n;i++){
      if(Math.abs(errs[i])<band){
        var ok=true, stp=Math.max(1,Math.floor((n-i)/50));
        for(var q=i;q<n;q+=stp){ if(Math.abs(errs[q])>=band){ ok=false; break; } }
        if(ok){ settle=ts[i]-ts[k0]; break; }
      }
    }
    document.getElementById('pref').value=base.toFixed(2); applyPref();
    res.textContent =
      '阶跃 0 -> '+amp+' deg  (已回原位)'+NL+
      '上升(10-90%) '+((t10!==null&&t90!==null)?(t90-t10).toFixed(1)+' ms':'--')+NL+
      '峰值 '+peak.toFixed(2)+' deg  超调 '+(over!==0?(Math.abs(over)/Math.abs(amp)*100).toFixed(1):'0')+'%'+NL+
      '稳态误差 '+ess.toFixed(2)+' deg  实际位移 '+(amp-ess).toFixed(2)+' deg'+NL+
      '稳定(±5%) '+(settle!==null?settle.toFixed(0)+' ms':'未稳定');
    return;
  }

  /* 电流/速度模式: 先归零并等稳态, 再记录基线/起点, 施加阶跃后采 5 秒 */
  var preUrl = (mode===1) ? '/data?since=-1&limit=100' : '/vel?since=-1&limit=100';
  if(mode===1){
    if(!enabled) setEnable(1);
    document.getElementById('ref').value='0'; applyRef(); await sleep(500);
  }else{
    if(!enabled) setEnable(1);
    document.getElementById('vref').value='0'; applyVref(); await sleep(1500);
  }
  var pre=await (await fetch(preUrl)).json();
  var t0 = pre.d.length ? pre.d[pre.d.length-1][0] : lastIdx;
  var preY = pre.d.map(function(r){ return (mode===1) ? r[1]*1000 : r[1]; });
  var y0 = avgTail(preY, 50);
  if(mode===1){ document.getElementById('ref').value=amp; applyRef(); }
  else       { document.getElementById('vref').value=amp; applyVref(); }

  await sleep(5000);   /* 采 5 秒 */
  var url = (mode===1) ? ('/data?since='+t0+'&limit=40000')
                       : ('/vel?since='+t0+'&limit=8000');
  var j = await (await fetch(url)).json();
  var rows=j.d;
  if(rows.length<20){ res.textContent='数据不足'; return; }
  var y = rows.map(function(r){ return (mode===1) ? r[1]*1000 : r[1]; });  // 电流 mA / 速度 rpm
  var ts = rows.map(function(r){ return ((mode===1) ? r[6] : r[5])*1000; }); /* ms */
  var yf = y[y.length-1];
  var peak = (amp>=0) ? Math.max.apply(null,y) : Math.min.apply(null,y);
  var t10=null, t90=null;
  for(var i=0;i<y.length;i++){
    var p=(y[i]-y0)/amp;
    if(t10===null && p>=0.1) t10=ts[i];
    if(t90===null && p>=0.9){ t90=ts[i]; break; }
  }
  var os=(peak-y0-amp)/Math.abs(amp)*100;
  var unit=(mode===1)?'mA':'rpm';
  /* 测完自动停止电机 */
  if(mode===1){ document.getElementById('ref').value='0'; applyRef(); }
  else       { document.getElementById('vref').value='0'; applyVref(); }

  res.textContent =
    '阶跃 0 -> '+amp+' '+unit+'  (已自动停机)'+NL+
    '上升(10-90%) '+((t10!==null&&t90!==null)?(t90-t10).toFixed(1)+' ms':'--')+NL+
    '峰值 '+peak.toFixed(1)+' '+unit+'  超调 '+(os>0?os.toFixed(1):'0')+'%'+NL+
    '稳态 '+yf.toFixed(1)+' '+unit+'  误差 '+(amp-yf).toFixed(1)+' '+unit;
}

/* ---------- 预设 ---------- */
var DEF={pdb:0.7,phold:3,hdir:3,pkp:8,pki:2,pkd:0.5,pvmax:55,pilim:0.5,vilim:0.5,cilim:1.0,vkp:30,vki:6,vimax:2200,pdbv:3,pdig:10,pdih:5};
function savePreset(){
  localStorage.setItem('ch32_cur_preset', JSON.stringify({
    kp:document.getElementById('kp').value, ki:document.getElementById('ki').value,
    ref:document.getElementById('ref').value, lim:document.getElementById('lim').value,
    lp:document.getElementById('lp').value, duty:document.getElementById('duty').value,
    vref:document.getElementById('vref').value, vkp:document.getElementById('vkp').value,
    vki:document.getElementById('vki').value, vimax:document.getElementById('vimax').value,
    pref:document.getElementById('pref').value, pkp:document.getElementById('pkp').value,
    pki:document.getElementById('pki').value, pkd:document.getElementById('pkd').value,
    pkv:document.getElementById('pkv').value, pka:document.getElementById('pka').value,
    pvmax:document.getElementById('pvmax').value}));
  alert('已保存');
}
function loadPreset(){
  var t=localStorage.getItem('ch32_cur_preset');
  if(!t){ alert('没有保存的预设'); return; }
  var o=JSON.parse(t);
  document.getElementById('kp').value=o.kp; document.getElementById('ki').value=o.ki;
  document.getElementById('ref').value=o.ref; document.getElementById('lim').value=o.lim;
  document.getElementById('lp').value=(o.lp!==undefined?o.lp:DEF.lp);
  document.getElementById('duty').value=(o.duty!==undefined?o.duty:0);
  document.getElementById('vref').value=(o.vref!==undefined?o.vref:0);
  document.getElementById('vkp').value=(o.vkp!==undefined?o.vkp:DEF.vkp);
  document.getElementById('vki').value=(o.vki!==undefined?o.vki:DEF.vki);
  document.getElementById('vimax').value=(o.vimax!==undefined?o.vimax:DEF.vimax);
  applyKp(); applyKi(); applyRef(); applyLim(); applyLp(); applyDuty();
  applyVref(); applyVkp(); applyVki(); applyVimax();
}
function resetPreset(){
  /* 电流环 */
  document.getElementById('kp').value=DEF.kp;
  document.getElementById('ki').value=DEF.ki;
  document.getElementById('ref').value=DEF.ref;
  document.getElementById('lim').value=DEF.lim;
  document.getElementById('lp').value=DEF.lp;
  document.getElementById('duty').value=0;
  /* 速度环 */
  document.getElementById('vref').value=0;
  document.getElementById('vkp').value=DEF.vkp;
  document.getElementById('vki').value=DEF.vki;
  document.getElementById('vimax').value=DEF.vimax;
  /* 位置环 */
  document.getElementById('pref').value=0;
  document.getElementById('pkp').value=DEF.pkp;
  document.getElementById('pki').value=DEF.pki;
  document.getElementById('pkd').value=DEF.pkd;
  document.getElementById('pkv').value=0;
  document.getElementById('pka').value=0;
  document.getElementById('pvmax').value=DEF.pvmax;
  applyKp(); applyKi(); applyRef(); applyLim(); applyLp(); applyDuty();
  applyVref(); applyVkp(); applyVki(); applyVimax();
  applyPref(); applyPkp(); applyPki(); applyPkd(); applyPkv(); applyPka(); applyPvmax();
}

/* ---------- 示波器 ---------- */
async function grab(){
  var info=document.getElementById('info');
  info.textContent='抓取中...';
  try{
    var j=await (await fetch('/burst')).json();
    if(!j.ok){ info.textContent='抓取失败'; return; }
    burst={adc:j.adc, hz:j.adc_hz, pwm:j.pwm_hz, n:j.n, duty:j.duty};
    view={a:0,b:j.n};
    renderScope(); scopeStats();
  }catch(e){ info.textContent='抓取出错: '+e; }
}
function fullView(){ if(burst){ view={a:0,b:burst.n}; renderScope(); } }
function zoomAt(fx,k){
  if(!burst) return;
  var span=view.b-view.a, c=view.a+span*fx;
  var half=Math.max(6, Math.min(burst.n/2, span*k/2));
  view.a=Math.max(0, Math.min(burst.n-half*2, c-half));
  view.b=Math.min(burst.n, view.a+half*2);
  renderScope();
}
function toMA(adc){
  /* 检流: R2=25mΩ, INA181 增益20 -> 0.5V/A, 即 1mV 分流压降 = 2mA */
  return (adc*3300.0/4095.0 - 1650.0) * 2.0;
}
function renderScope(){
  var cv=document.getElementById('scope');
  var dpr=window.devicePixelRatio||1, w=cv.clientWidth, h=cv.clientHeight;
  if(!h) h=120;
  if(!w) w=600;
  cv.width=w*dpr; cv.height=h*dpr;
  var g=cv.getContext('2d'); g.setTransform(dpr,0,0,dpr,0,0);
  g.fillStyle='#0d0f12'; g.fillRect(0,0,w,h);
  if(!burst) return;
  var L=78,R=18,T=30,B=34;
  var a=Math.max(0,Math.floor(view.a)), b=Math.min(burst.n,Math.ceil(view.b));
  var pts=[]; for(var i=a;i<b;i++) pts.push(toMA(burst.adc[i]));
  var rg=robustRange(pts,0.01), lo=rg[0], hi=rg[1];
  if(hi-lo<1e-6) hi=lo+1;
  var pad=(hi-lo)*0.12; lo-=pad; hi+=pad;
  var X=function(i){ return L+(w-L-R)*(i-a)/Math.max(b-a-1,1); };
  var Y=function(v){ var y=h-B-(h-T-B)*(v-lo)/(hi-lo); return Math.max(T,Math.min(h-B,y)); };
  g.strokeStyle='#1c2129';
  for(var k=0;k<=5;k++){ var yy=T+(h-T-B)*k/5;
    g.beginPath(); g.moveTo(L,yy); g.lineTo(w-R,yy); g.stroke();
    g.fillStyle='#5c646f'; g.font='11px monospace';
    g.fillText((hi-(hi-lo)*k/5).toFixed(1), 4, yy+4); }
  g.fillStyle='#5c646f'; g.fillText('mA', 4, T-10);
  var dtUs=(b-a)/burst.hz*1e6;
  for(var q=0;q<=6;q++){ var xx=L+(w-L-R)*q/6;
    g.fillStyle='#5c646f'; g.font='11px monospace';
    g.fillText((dtUs*q/6).toFixed(1)+'us', xx-14, h-12); }
  /* 零电流基准线: 落在 Y 范围内就画出来 */
  if(lo < 0 && hi > 0){
    var y0=Y(0);
    g.strokeStyle='#5a6470'; g.setLineDash([6,4]); g.lineWidth=1;
    g.beginPath(); g.moveTo(L,y0); g.lineTo(w-R,y0); g.stroke();
    g.setLineDash([]);
    g.fillStyle='#7a8290'; g.font='10px monospace';
    g.fillText('0mA', w-R-34, y0-3);
  }
  var per=burst.hz/burst.pwm;
  g.strokeStyle='#3a4450';
  for(var kk=Math.ceil(a/per)*per; kk<b; kk+=per){ var xp=X(kk);
    g.beginPath(); g.moveTo(xp,T); g.lineTo(xp,h-B); g.stroke(); }
  g.strokeStyle='#4ea1ff'; g.lineWidth=1.4; g.beginPath();
  for(var i2=a;i2<b;i2++){ var x2=X(i2), y2=Y(toMA(burst.adc[i2]));
    i2===a?g.moveTo(x2,y2):g.lineTo(x2,y2); }
  g.stroke();
  if(hoverX!==null){
    var idx=Math.round(a+(hoverX-L)/(w-L-R)*(b-a-1));
    if(idx>=a&&idx<b){
      var xh=X(idx), yh=Y(toMA(burst.adc[idx]));
      g.strokeStyle='#7a8290'; g.setLineDash([3,3]);
      g.beginPath(); g.moveTo(xh,T); g.lineTo(xh,h-B); g.stroke(); g.setLineDash([]);
      g.fillStyle='#ffb454'; g.beginPath(); g.arc(xh,yh,3.5,0,7); g.fill();
      g.fillStyle='#e6e9ef'; g.font='12px monospace';
      g.fillText(toMA(burst.adc[idx]).toFixed(1)+' mA  @ '+((idx-a)/burst.hz*1e6).toFixed(2)+' us',
                 Math.min(xh+8,w-190), T+14);
    }
  }
  g.fillStyle='#c8ccd4'; g.font='11px monospace';
  g.fillText('显示 '+a+'~'+b+' 点  总 '+burst.n+' 点 @462kHz  duty='+burst.duty+'  灰线=20kHz PWM 周期', L, T-10);
}
function scopeStats(){
  if(!burst) return;
  var v=burst.adc.map(toMA);
  var mn=Math.min.apply(null,v), mx=Math.max.apply(null,v);
  var mean=v.reduce(function(x,y){return x+y;},0)/v.length;
  var t=0; for(var k=0;k<v.length;k++) t+=(v[k]-mean)*(v[k]-mean);
  var sd=Math.sqrt(t/v.length);
  document.getElementById('info').textContent =
    '占空比 '+burst.duty+' ('+(burst.duty/10).toFixed(1)+'%)   均值 '+mean.toFixed(1)
    +'   最小 '+mn.toFixed(1)+'   最大 '+mx.toFixed(1)+'   峰峰 '+(mx-mn).toFixed(1)
    +'   sd '+sd.toFixed(1)+' mA'+NL+
    '时长 '+(burst.n/burst.hz*1000).toFixed(2)+' ms = '
    +(burst.n/burst.hz*burst.pwm).toFixed(1)+' 个 20kHz 周期';
}
function calcFFT(){
  if(!burst) return;
  var N=Math.min(1024,burst.n), v=burst.adc.slice(0,N).map(toMA);
  var mean=v.reduce(function(x,y){return x+y;},0)/v.length;
  var x=v.map(function(a){return a-mean;}), res=[];
  for(var k=1;k<N/2;k++){
    var re=0,im=0;
    for(var n=0;n<N;n++){ var ph=2*Math.PI*k*n/N; re+=x[n]*Math.cos(ph); im-=x[n]*Math.sin(ph); }
    res.push([Math.hypot(re,im)*2/N, k*burst.hz/N]);
  }
  res.sort(function(a,b){return b[0]-a[0];});
  var txt='频谱(前 6 峰, 分辨率 '+(burst.hz/N).toFixed(0)+' Hz):'+NL;
  var seen=[],cnt=0;
  for(var m=0;m<res.length&&cnt<6;m++){
    var amp=res[m][0], f=res[m][1], dup=false;
    for(var q=0;q<seen.length;q++){ if(Math.abs(seen[q]-f)<burst.hz/N*1.5){dup=true;break;} }
    if(dup) continue;
    seen.push(f); cnt++;
    txt+='  '+f.toFixed(0)+' Hz   幅度 '+amp.toFixed(1)+' mA'+NL;
  }
  document.getElementById('info').textContent=txt;
}
var sc=document.getElementById('scope');
sc.addEventListener('wheel', function(e){
  e.preventDefault();
  var r=sc.getBoundingClientRect(), L=78, R=18;
  var fx=Math.min(1,Math.max(0,(e.clientX-r.left-L)/(r.width-L-R)));
  zoomAt(fx, e.deltaY>0?1.3:0.77);
}, {passive:false});
var drag=null;
sc.addEventListener('mousedown', function(e){ drag={x:e.clientX, a:view.a, b:view.b}; });
window.addEventListener('mouseup', function(){ drag=null; });
sc.addEventListener('mousemove', function(e){
  var r=sc.getBoundingClientRect();
  hoverX=e.clientX-r.left;
  if(drag && burst){
    var L=78,R=18;
    var d=(e.clientX-drag.x)/(r.width-L-R)*(drag.b-drag.a), span=drag.b-drag.a;
    view.a=Math.max(0, Math.min(burst.n-span, drag.a-d));
    view.b=view.a+span;
  }
  renderScope();
});
sc.addEventListener('mouseleave', function(){ hoverX=null; renderScope(); });

/* ---------- 扫频测带宽 ---------- */
async function runSweep(){
  var t=document.getElementById('bwRes');
  t.textContent='扫频中(约 5 秒)...';
  try{
    var j=await (await fetch('/sweep'+(mode===2?'?v=1':(mode===3?'?v=2':'')))).json();
    if(!j.ok){ t.textContent='扫频失败(请确认已在电流闭环模式并使能)'; return; }
    var d=j.d;
    if(d.length<2){ t.textContent='频点不足'; return; }

    /* 线性插值求 -3dB (0.707) 交点 */
    var f3=null;
    for(var i=0;i<d.length-1;i++){
      if(d[i].gain>=0.707 && d[i+1].gain<0.707){
        var g1=d[i].gain, g2=d[i+1].gain;
        var k=(g1-0.707)/(g1-g2);
        f3=d[i].f+(d[i+1].f-d[i].f)*k;
        break;
      }
    }
    var lines='';
    for(var m=0;m<d.length;m++){
      var db=20*Math.log10(Math.max(d[m].gain,1e-4));
      lines += (d[m].f+'Hz').padStart(6) + '  ' + d[m].gain.toFixed(3).padStart(6)
             + '  ' + (db>=0?'+':'') + db.toFixed(1) + 'dB' + NL;
    }
    var head = f3!==null
      ? '-3dB 带宽 ≈ '+f3.toFixed(0)+' Hz' + NL
      : '-3dB 带宽 > '+d[d.length-1].f+' Hz (增益仍 >0.707)' + NL;
    t.textContent = head + lines;
  }catch(e){ t.textContent='扫频出错: '+e; }
}


/* ---------- 速度曲线(PLL vs 差分) ---------- */
var velHist=[], lastVelIdx=-1;

async function tickVel(){
  try{
    var j=await (await fetch('/vel?since='+lastVelIdx+'&limit=2000')).json();
    if(j.d.length){
      for(var i=0;i<j.d.length;i++){ velHist.push(j.d[i]); lastVelIdx=j.d[i][0]; }
      /* 按时间窗口裁剪(用速度样本自带的时间戳, 不再假定固定 500Hz) */
      if(velHist.length>2 && isFinite(velHist[velHist.length-1][5])){
        var tlast=velHist[velHist.length-1][5];
        var cut=0;
        while(cut < velHist.length-2 && (tlast-velHist[cut][5]) > winSec) cut++;
        if(cut>0) velHist=velHist.slice(cut);
      }else{
        var vcap=Math.max(50, Math.round(winSec*500));
        if(velHist.length>vcap) velHist=velHist.slice(-vcap);
      }
      drawVel();
    }
  }catch(e){}
  setTimeout(tickVel,150);
}

function drawVel(){
  var cv=document.getElementById('c_vel');
  var dpr=window.devicePixelRatio||1, w=cv.clientWidth, h=cv.clientHeight;
  if(!h) h=120;
  if(!w) w=600;
  cv.width=w*dpr; cv.height=h*dpr;
  var g=cv.getContext('2d'); g.setTransform(dpr,0,0,dpr,0,0);
  g.fillStyle='#0d0f12'; g.fillRect(0,0,w,h);
  if(!velHist.length){ g.fillStyle='#5c646f'; g.font='12px monospace';
    g.fillText('等待速度数据...',12,h/2); return; }
  var L=58,R=14,T=24,B=14;
  var pll=velHist.map(function(r){return r[1];});
  var raw=velHist.map(function(r){return r[2];});
  /* 目标值也要算进 Y 轴范围, 否则目标超出量程时绿线画不出来 */
  var vr0=parseFloat(document.getElementById('vref').value)||0;
  if(mode!==2 && hist.vref.length) vr0=hist.vref[hist.vref.length-1];
  var all=pll.concat(raw).concat([vr0]).sort(function(a,b){return a-b;});
  var lo=all[Math.floor(all.length*0.01)], hi=all[Math.ceil(all.length*0.99)-1];
  if(vr0<lo) lo=vr0; if(vr0>hi) hi=vr0;
  if(hi-lo<1) hi=lo+1;
  var pad=(hi-lo)*0.15; lo-=pad; hi+=pad;
  if(lo>-0.5 && hi<0.5){ lo=-1; hi=1; }
  var X=function(i){ return L+(w-L-R)*i/Math.max(velHist.length-1,1); };
  var Y=function(v){ return Math.max(T,Math.min(h-B, T+(h-T-B)*(hi-v)/(hi-lo))); };
  g.strokeStyle='#1c2129';
  for(var k=0;k<=4;k++){ var yy=T+(h-T-B)*k/4;
    g.beginPath(); g.moveTo(L,yy); g.lineTo(w-R,yy); g.stroke();
    g.fillStyle='#5c646f'; g.font='10px monospace';
    g.fillText((hi-(hi-lo)*k/4).toFixed(1), 2, yy+4); }
  if(lo<0 && hi>0){ g.strokeStyle='#2a2f38'; g.beginPath();
    g.moveTo(L,Y(0)); g.lineTo(w-R,Y(0)); g.stroke(); }
  var vr=parseFloat(document.getElementById('vref').value)||0;
    if(mode!==2 && hist.vref.length) vr=hist.vref[hist.vref.length-1];
  if(vr>=lo && vr<=hi){
    g.strokeStyle='#5ad27a'; g.lineWidth=1.2; g.setLineDash([5,4]);
    g.beginPath(); g.moveTo(L,Y(vr)); g.lineTo(w-R,Y(vr)); g.stroke();
    g.setLineDash([]);
  }
  /* 原始值(4点差分, 未滤波) */
  g.strokeStyle='#ffb454'; g.lineWidth=1.0; g.globalAlpha=0.7; g.beginPath();
  raw.forEach(function(v,i){ i?g.lineTo(X(i),Y(v)):g.moveTo(X(i),Y(v)); });
  g.stroke(); g.globalAlpha=1.0;
  g.strokeStyle='#4ea1ff'; g.lineWidth=1.7; g.beginPath();
  pll.forEach(function(v,i){ i?g.lineTo(X(i),Y(v)):g.moveTo(X(i),Y(v)); });
  g.stroke();
  g.fillStyle='#e6e9ef'; g.font='bold 11px system-ui';
  g.fillText('速度 (rpm)',L,13);
  var n=velHist.length, p=pll[n-1];
  g.font='11px monospace';
  g.fillStyle='#4ea1ff'; g.fillText('PLL '+p.toFixed(2)+' rpm', L+80, 13);
  g.fillStyle='#ffb454'; g.fillText('原始 '+raw[n-1].toFixed(2)+' rpm', L+195, 13);
  /* 目标速度(位置模式下来自遥测 vref, 速度模式下来自输入框) */
  g.fillStyle='#5ad27a'; g.fillText('目标 '+vr.toFixed(2)+' rpm', L+310, 13);
  g.fillStyle='#5c646f'; g.textAlign='right'; g.fillText('范围 '+lo.toFixed(1)+'~'+hi.toFixed(1), w-8, 13); g.textAlign='left';
}

loadPorts();
redraw(); tick(); tickVel();
window.addEventListener('resize', function(){ redraw(); renderScope(); drawVel(); });
setTimeout(function(){ applyPdb(); applyPhold(); applyHdir(); applyPkp(); applyPki(); applyPkd(); applyPvmax(); applyPilim(); applyPdbv2(); applyPdig(); applyPdih(); applyTpv(); applyTpa(); applyKp(); applyKi(); applyRef(); applyLim(); applyLp(); }, 600);
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        try:
            self._do_GET()
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception:
            import traceback; traceback.print_exc()

    def _do_GET(self):
        u = urlparse(self.path)

        if u.path == "/":
            # 服务端直接注入端口列表, 不依赖前端 fetch
            try:
                _ports = list_ports()
            except Exception:
                _ports = []
            _inject = json.dumps({"ports": _ports, "state": dict(port_state)})
            body = PAGE.replace("__PORTS_JSON__", _inject).encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if u.path == "/data":
            q = parse_qs(u.query)
            since = int(q.get("since", ["-1"])[0])
            limit = min(int(q.get("limit", ["600"])[0]), MAXLEN)
            with lock:
                rows = [r for r in samples if r[0] > since][-limit:]
                n, bad, rate = stats["frames"], stats["bad"], stats["rate"]
                sw = stats.get("sw", 0)
            js = json.dumps({
                "d": [[r[0], round(r[1], 4), round(r[2], 2), r[3], round(r[4], 1),
                       round(r[6], 4), round(r[7], 6)]
                      for r in rows],
                "n": n, "bad": bad, "rate": rate, "sw": sw, "fault": stats.get("fault", 0),
                "vbus": stats.get("vbus_mv", 0), "kff": stats.get("kff", 1.0),
                "pref": round(target_vals["pref"], 2),
                "params": dict(mcu_params), "pfn": _PF_N[0], "dbg60": dict(DBG60), "raw60": list(RAW60),
                "vref": round(target_vals["vref"], 2),
            }).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(js)))
            self.end_headers()
            self.wfile.write(js)
            return

        if u.path == "/vel":
            q = parse_qs(u.query)
            since = int(q.get("since", ["-1"])[0])
            limit = min(int(q.get("limit", ["1500"])[0]), 8000)
            with lock:
                rows = [r for r in vel_samples if r[0] > since][-limit:]
            js = json.dumps({"d": [[r[0], r[1], r[2], r[3], r[4], round(r[5], 6)]
                                    for r in rows]}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(js)))
            self.end_headers()
            self.wfile.write(js)
            return

        if u.path == "/burst":
            with lock:
                gen0 = burst_gen[0]
                burst_buf[:] = [0] * 1024
            try:
                tty_write(b"B")
            except (OSError, TypeError, ValueError):
                pass
            t0 = time.time()
            while time.time() - t0 < 4.0:
                time.sleep(0.02)
                with lock:
                    if burst_gen[0] != gen0:
                        break
            with lock:
                data = list(burst_buf)
                duty = samples[-1][3] if samples else 0
                got = (burst_gen[0] != gen0)
            js = json.dumps({"ok": bool(got), "n": len(data), "adc": data,
                             "adc_hz": 462000.0, "pwm_hz": 20000.0,
                             "duty": duty}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(js)))
            self.end_headers()
            self.wfile.write(js)
            return

        if u.path == "/raw":
            hx = parse_qs(u.query).get("hex", [""])[0]
            try:
                data = bytes.fromhex(hx)
                if data and _port_ok(tfd):
                    with cmd_lock:
                        _write_full(tfd, data)      # 写"遥测口"(USART1), 不是命令口
            except SERIAL_ERRORS:
                pass
            self.send_response(204)
            self.end_headers()
            return

        if u.path == "/sweep":
            sv = parse_qs(u.query).get("v", ["0"])[0]
            vsweep = (sv == "1")
            psweep = (sv == "2")
            global sweep_need, sweep_fscale, sweep_wait
            # 三种扫频的点数和时长都不同:
            #   电流环 10 点(10~400Hz, 每点 3+12 周期) -> 约 4 秒
            #   速度环  8 点(1~20Hz,   每点 3+8  周期) -> 约 26 秒
            #   位置环  8 点(0.5~8Hz,  每点 2+6  周期) -> 约 41 秒
            if vsweep:      sweep_need, sweep_wait = 8, 60.0
            elif psweep:    sweep_need, sweep_wait = 8, 90.0
            else:           sweep_need, sweep_wait = 10, 30.0
            sweep_fscale = 0.1 if psweep else 1.0
            with lock:
                sweep_pts.clear()
            try:
                tty_write(b"#CLR=1\n")   # 先清故障(过温保护会锁存, 不清则环路禁用)
                time.sleep(0.08)
                tty_write(b"#VSW=1\n" if vsweep else (b"#PSW=1\n" if psweep else b"#SW=1\n"))
            except (OSError, TypeError, ValueError):
                pass
            t0 = time.time()
            while time.time() - t0 < sweep_wait:
                time.sleep(0.1)
                with lock:
                    if len(sweep_pts) >= sweep_need:
                        break
            with lock:
                pts = sorted(sweep_pts.items())
            res = [{"f": v[0], "gain": v[1], "ph": v[2]} for k, v in pts]
            js = json.dumps({"ok": len(res) >= 2, "d": res}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(js)))
            self.end_headers()
            self.wfile.write(js)
            return

        if u.path == "/bust/start":
            if tfd is None or cfd is None:
                js = json.dumps({"ok": False, "msg": "请先在页面顶部连接串口"}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(js)))
                self.end_headers()
                self.wfile.write(js)
                return
            q = parse_qs(u.query)
            n   = int(q.get("n", ["200"])[0])
            tmo = float(q.get("tmo", ["200"])[0]) / 1000.0
            with bus_test_lock:
                bus_test.update({"running": True, "total": n, "sent": 0, "ok": 0,
                                 "bad": 0, "timeout": 0, "pending": {},
                                 "tmo": tmo,
                                 "bad_seqs": [], "tmo_seqs": []})
                # 清空调试统计, 否则跨测试无限累积会把 stats 响应撑爆
                bus_rd_dbg["bytes"] = 0
                bus_rd_dbg["seql"].clear()
                bus_rd_dbg["chunks"].clear()
                bus_rd_dbg["sends"].clear()
            try:
                tty_write(b"X")            # 停遥测
                # X 只是不再产生新帧, tx_queue 里积压的还要发几百 ms(实测约 6KB)。
                # 半双工总线被这些积压占着时, 回显是发不出去的 ——
                # 如果这时就发 #BUST=1, 一开始的若干帧必然超时(表现为"压测全超时")。
                # 所以这里等总线真正安静下来再继续。
                with lock:
                    bus_rd_dbg["bytes"] = 0
                quiet = 0
                for _ in range(40):        # 最多 2 秒
                    time.sleep(0.05)
                    with lock:
                        cur = bus_rd_dbg["bytes"]
                        bus_rd_dbg["bytes"] = 0
                    if cur == 0:
                        quiet += 1
                        if quiet >= 2:     # 连续 100ms 没有数据 = 总线安静
                            break
                    else:
                        quiet = 0
                # 强制 MCU 总线波特率与主机一致(调试口是 USART2, 不受总线波特率影响)
                tty_write(("#BD=%d\n" % cur_baud[0]).encode())
                time.sleep(0.08)
                # 开回环并做自检: 板子有时收不到这一条(命令口偶发丢字节),
                # 之后所有帧都会超时, 看起来像"压测全是超时"。
                # 这里发一帧探测, 用读线程统计的字节数判断回显是否真的通了,
                # 没通就再发一次 #BUST=1, 最多 3 次。
                probe = _build_bus_frame(0)
                probe = probe[:4] + b"\xFD" + probe[5:]   # 非测试 ID, 不计入统计
                # 命令口偶发丢字节, #BUST=1 丢了会导致之后所有帧全超时
                # (表现为"压测全是超时")。这里连发两次做保险, 不依赖回显判断。
                for _try in range(2):
                    tty_write(b"#BUST=1\n")
                    time.sleep(0.08)
            except (OSError, TypeError, ValueError):
                pass
            threading.Thread(target=bus_test_worker, args=(tfd, cfd), daemon=True).start()
            self.send_response(200); self.send_header("Content-Length","2"); self.end_headers()
            self.wfile.write(b"{}"); return

        if u.path == "/bust/baud":
            if tfd is None or cfd is None:
                js = json.dumps({"ok": False, "msg": "请先在页面顶部连接串口"}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(js)))
                self.end_headers()
                self.wfile.write(js)
                return
            q = parse_qs(u.query)
            rate = int(q.get("rate", ["4000000"])[0])
            res = {"ok": False, "rate": rate}
            try:
                tty_write(b"X")                       # 先停遥测
                time.sleep(0.06)
                tty_write(("#BD=%d\n" % rate).encode())   # MCU 侧改波特率
                time.sleep(0.06)
                set_baud(tfd, rate)                       # 主机侧改波特率
                cur_baud[0] = rate
                tfd.reset_input_buffer()
                rd_clr_flag.set()
                time.sleep(0.05)
                tty_write(b"S")                       # 恢复遥测(用新波特率)
                res = {"ok": True, "rate": rate}
            except SERIAL_ERRORS as e:
                res["err"] = str(e)
            js = json.dumps(res).encode()
            self.send_response(200); self.send_header("Content-Type","application/json")
            self.send_header("Content-Length", str(len(js))); self.end_headers()
            self.wfile.write(js); return

        if u.path == "/bust/stop":
            with bus_test_lock:
                bus_test["running"] = False
            # 关回环并把遥测重新打开: 压测一开始发了 X(停遥测), 只停测试
            # 不恢复的话曲线会一直不动, 看起来像整块功能坏了。
            try:
                tty_write(b"#BUST=0\n")
                time.sleep(0.05)
                tty_write(b"S")
                streaming_state["on"] = True
            except (OSError, TypeError, ValueError):
                pass
            self.send_response(200); self.send_header("Content-Length","2"); self.end_headers()
            self.wfile.write(b"{}"); return

        if u.path == "/bust/stats":
            now = time.time()
            with bus_test_lock:
                bt = {k: v for k, v in bus_test.items() if k != "pending"}
                rtt = bus_test["rtt"]
            # 已完成帧 = ok + bad + timeout(同步模式下每帧都有确定结果)
            bt["done"] = bt.get("ok", 0) + bt.get("bad", 0) + bt.get("timeout", 0)
            _n = bt.get("rtt_n", 0)
            bt["rtt_avg"] = (bt.get("rtt_sum", 0.0) / _n) if _n else 0
            bt["rtt"]     = _n
            # 回环自检结果: False 说明 #BUST=1 三次都没生效, 之后必然全超时,
            # 前端可以据此提示"板子没进回环模式", 而不是让用户干等。
            bt["rx_bytes"] = bus_rd_dbg.get("bytes")
            js = json.dumps(bt).encode()
            self.send_response(200); self.send_header("Content-Type","application/json")
            self.send_header("Content-Length", str(len(js))); self.end_headers()
            self.wfile.write(js); return

        if u.path == "/ports":
            js = json.dumps({"ports": list_ports(), "state": dict(port_state)}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(js)))
            self.end_headers()
            self.wfile.write(js)
            return

        if u.path == "/connect":
            q = parse_qs(u.query)
            tele = q.get("tele", [""])[0] or None
            cmdp = q.get("cmd", [""])[0] or None
            ok, msg = reopen_ports(tele, cmdp)
            js = json.dumps({"ok": ok, "msg": msg, "state": dict(port_state)}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(js)))
            self.end_headers()
            self.wfile.write(js)
            return

        if u.path == "/disconnect":
            close_ports()
            port_state["open"] = False
            streaming_state["on"] = False
            try:
                with cmd_cv:
                    cmd_queue.clear()      # 清掉排队中的旧命令, 避免下次连接时补发
            except (NameError, TypeError, ValueError):
                pass
            js = json.dumps({"ok": True, "state": dict(port_state)}).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(js)))
            self.end_headers()
            self.wfile.write(js)
            return

        if u.path == "/cmd":
            c = parse_qs(u.query).get("c", [""])[0][:32]   # 支持批量, 如 "+++++" 连加
            # 文本命令必须有换行才执行; 若调用方漏了换行, 这里补上, 避免静默无反应
            if c.startswith('#') and not c.endswith('\n') and not c.endswith('\r'):
                c += '\n'
            if "S" in c: streaming_state["on"] = True
            if "X" in c: streaming_state["on"] = False
            if c:
                try:
                    enqueue_cmd(c.encode())
                except (OSError, TypeError, ValueError):
                    pass
            self.send_response(204)
            self.end_headers()
            return

        self.send_response(404)
        self.end_headers()


print("MG996Pro调试")
print(f"遥测波特率 {TELE_BAUD}   命令波特率 {CMD_BAUD}")
print(f"打开浏览器: http://127.0.0.1:{HTTP_PORT}")
print("在页面顶部选择串口 -> 点『连接』, 再点『开始采集』")
print("-" * 56)

srv = ThreadingHTTPServer(("127.0.0.1", HTTP_PORT), Handler)


def _open_browser_later(url):
    time.sleep(0.6)
    try:
        webbrowser.open(url)
    except Exception:
        pass


# Windows exe 双击启动时自动打开页面; Linux 仍由 start.sh/用户手动打开。
# HOST_UI_OPEN_BROWSER=1 可在其它平台强制打开, --no-browser 可关闭。
_want_browser = (os.name == "nt"
                 or os.environ.get("HOST_UI_OPEN_BROWSER", "").lower()
                 in ("1", "true", "yes"))
if _want_browser and not NO_BROWSER:
    threading.Thread(target=_open_browser_later,
                     args=(f"http://127.0.0.1:{HTTP_PORT}",),
                     daemon=True).start()

try:
    srv.serve_forever()
except KeyboardInterrupt:
    print("\n退出")
finally:
    close_ports()

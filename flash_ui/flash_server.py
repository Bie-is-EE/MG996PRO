#!/usr/bin/env python3
"""MG996Pro 烧录上位机（浏览器界面）。

Python 标准库 HTTP 服务 + pyserial；TCP 只监听 127.0.0.1。
前端页面在本目录 page.html，后端串口逻辑在 flash_core.py。
"""
import argparse
import base64
import json
import os
import sys
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

sys.path.insert(0, str(Path(__file__).resolve().parent))
import flash_core as core  # noqa: E402

PAGE_PATH = Path(__file__).resolve().with_name("page.html")
MAX_BODY = 8 * 1024 * 1024
API_VERSION = 7
# 页面与后台的 API 版本必须同步修改
STATE_LOCK = threading.Lock()
TASK_LOCK = threading.Lock()
SCAN_CANCEL = threading.Event()


def _new_scan():
    return {
        "running": False,
        "phase": "idle",
        "cancelled": False,
        "done": 0,
        "total": 0,
        "current_baud": 0,
        "current_id": 0,
        "devices": [],
        "error": None,
    }


def _new_ota():
    return {
        "running": False,
        "phase": "idle",
        "done": 0,
        "total": 0,
        "percent": 0,
        "log": [],
        "error": None,
        "post_info": None,
        "job": {},
    }


SCAN = _new_scan()
OTA = _new_ota()


class BusyError(RuntimeError):
    pass


def _scan_snapshot():
    with STATE_LOCK:
        s = dict(SCAN)
        s["devices"] = list(SCAN["devices"])
        return s


def _ota_snapshot():
    with STATE_LOCK:
        s = dict(OTA)
        s["log"] = list(OTA["log"])
        s["job"] = dict(OTA["job"])
        if OTA["post_info"] is not None:
            s["post_info"] = dict(OTA["post_info"])
        return s


def _scan_progress(done, total, baud, dxl_id):
    with STATE_LOCK:
        SCAN["done"] = int(done)
        SCAN["total"] = int(total)
        SCAN["current_baud"] = int(baud)
        SCAN["current_id"] = int(dxl_id)
        SCAN["phase"] = "scanning"


def _scan_worker(port, bauds, id_start, id_end):
    devices = []
    err = None
    try:
        devices = core.scan_devices(port, bauds, id_start, id_end,
                                    _scan_progress, SCAN_CANCEL)
    except Exception as e:  # noqa: BLE001
        err = str(e)
    with STATE_LOCK:
        SCAN["devices"] = devices
        SCAN["running"] = False
        SCAN["cancelled"] = SCAN_CANCEL.is_set()
        if err is not None:
            SCAN["phase"] = "error"
            SCAN["error"] = err
        elif SCAN_CANCEL.is_set():
            SCAN["phase"] = "cancelled"
        else:
            SCAN["phase"] = "done"
            SCAN["done"] = SCAN["total"]
    TASK_LOCK.release()


def _ota_log(msg):
    line = "%s %s" % (time.strftime("%H:%M:%S"), msg)
    with STATE_LOCK:
        OTA["log"].append(line)
        if len(OTA["log"]) > 600:
            del OTA["log"][:-600]


def _ota_progress(phase, done, total):
    if phase == "send" and total:
        pct = int(100 * done / total)
    elif phase in ("verify", "end", "reboot", "done"):
        pct = 100
    else:
        pct = 0
    with STATE_LOCK:
        OTA["phase"] = phase
        OTA["done"] = int(done)
        OTA["total"] = int(total)
        OTA["percent"] = max(0, min(100, pct))


def _ota_worker(port, image, dxl_id, app_baud, no_trigger):
    err = None
    info = None
    try:
        info = core.run_ota(port, image, dxl_id, app_baud, no_trigger,
                            _ota_log, _ota_progress)
    except Exception as e:  # noqa: BLE001
        err = str(e)
        _ota_log("失败：%s" % err)
    with STATE_LOCK:
        OTA["running"] = False
        OTA["post_info"] = info
        if err is not None:
            OTA["phase"] = "error"
            OTA["error"] = err
        else:
            OTA["phase"] = "done"
            OTA["percent"] = 100
            OTA["error"] = None
    TASK_LOCK.release()


def _require_port(body):
    p = str(body.get("port") or "").strip()
    if not p:
        raise ValueError("请选择串口")
    return p


def _parse_id_baud(body):
    dxl_id = int(body.get("id"))
    baud = int(body.get("baud"))
    if not (0 <= dxl_id <= 252):
        raise ValueError("ID 必须在 0..252")
    if baud not in core.BAUD_RATES:
        raise ValueError("不支持的波特率")
    return dxl_id, baud


def start_scan(body):
    port = _require_port(body)
    bauds = body.get("bauds")
    if not isinstance(bauds, list):
        raise ValueError("bauds 必须是列表")
    bauds = [int(b) for b in bauds]
    if not bauds:
        raise ValueError("至少选择一个波特率")
    if any(b not in core.BAUD_RATES for b in bauds):
        raise ValueError("包含不支持的波特率")
    id_start = int(body.get("id_start", 0))
    id_end = int(body.get("id_end", 252))
    if id_start < 0 or id_end > 252 or id_start > id_end:
        raise ValueError("ID 范围必须在 0..252 之间")
    if not TASK_LOCK.acquire(False):
        raise BusyError("总线忙：请等待扫描、OTA 或校准完成")
    SCAN_CANCEL.clear()
    with STATE_LOCK:
        SCAN.update(_new_scan())
        SCAN.update({
            "running": True,
            "phase": "starting",
            "total": len(bauds) * (id_end - id_start + 1),
        })
    try:
        t = threading.Thread(target=_scan_worker,
                             args=(port, bauds, id_start, id_end), daemon=True)
        t.start()
    except Exception:
        TASK_LOCK.release()
        with STATE_LOCK:
            SCAN["running"] = False
            SCAN["phase"] = "error"
            SCAN["error"] = "无法启动扫描线程"
        raise
    return _scan_snapshot()


def start_ota(body):
    port = _require_port(body)
    dxl_id, app_baud = _parse_id_baud(body)
    no_trigger = bool(body.get("no_trigger"))
    image_b64 = body.get("image_b64")
    if not isinstance(image_b64, str) or not image_b64:
        raise ValueError("请选择固件 .bin")
    try:
        image = base64.b64decode(image_b64, validate=True)
    except Exception:
        raise ValueError("固件文件编码无效")
    if not image:
        raise ValueError("固件文件为空")
    if len(image) > core.ota_lib.OTA_APP_MAX_SIZE:
        raise ValueError("镜像 %d 字节超过 App 区上限 %d 字节" %
                         (len(image), core.ota_lib.OTA_APP_MAX_SIZE))
    core.ota_lib.validate_app_image(image)
    if not TASK_LOCK.acquire(False):
        raise BusyError("总线忙：请等待扫描、OTA 或校准完成")
    with STATE_LOCK:
        OTA.update(_new_ota())
        OTA.update({
            "running": True,
            "phase": "starting",
            "job": {
                "port": port,
                "id": dxl_id,
                "baud": app_baud,
                "image_size": len(image),
                "no_trigger": no_trigger,
            },
        })
    _ota_log("开始升级：ID=%d，App 波特率=%s，镜像=%d B，%s" %
               (dxl_id, core.BAUD_LABELS.get(app_baud, app_baud),
                len(image), "直接连接 Bootloader" if no_trigger else "DXL 触发"))
    try:
        t = threading.Thread(target=_ota_worker,
                             args=(port, image, dxl_id, app_baud, no_trigger),
                             daemon=True)
        t.start()
    except Exception:
        TASK_LOCK.release()
        with STATE_LOCK:
            OTA["running"] = False
            OTA["phase"] = "error"
            OTA["error"] = "无法启动 OTA 线程"
        _ota_log("无法启动 OTA 线程")
        raise
    return _ota_snapshot()


def _with_bus(fn):
    if not TASK_LOCK.acquire(timeout=0.3):
        raise BusyError("总线忙：请等待扫描、OTA 或校准完成")
    try:
        return fn()
    finally:
        TASK_LOCK.release()


class Handler(BaseHTTPRequestHandler):
    server_version = "MG996ProFlash/1.0"

    def log_message(self, fmt, *args):
        # 轮询 /api/scan 和 /api/ota 很频繁，不打印日志。
        if self.path.startswith("/api/scan") or self.path.startswith("/api/ota"):
            return
        sys.stderr.write("[%s] %s\n" % (self.address_string(), fmt % args))

    def _send_bytes(self, code, data, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _send_json(self, code, obj):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self._send_bytes(code, data, "application/json; charset=utf-8")

    def _read_json(self):
        n = int(self.headers.get("Content-Length", "0") or "0")
        if n < 0 or n > MAX_BODY:
            raise ValueError("请求体过大")
        raw = self.rfile.read(n) if n else b"{}"
        if not raw:
            return {}
        try:
            obj = json.loads(raw.decode("utf-8"))
        except Exception:
            raise ValueError("请求 JSON 无效")
        if not isinstance(obj, dict):
            raise ValueError("请求 JSON 必须是对象")
        return obj

    def _dispatch(self, fn):
        try:
            obj = fn()
            self._send_json(200, obj)
        except BusyError as e:
            self._send_json(409, {"ok": False, "error": str(e)})
        except (ValueError, TypeError, KeyError, core.DxlError) as e:
            self._send_json(400, {"ok": False, "error": str(e)})
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            self._send_json(500, {"ok": False, "error": "服务端错误：%s" % e})

    def do_GET(self):
        path = urlparse(self.path).path
        try:
            if path in ("/", "/index.html"):
                page = PAGE_PATH.read_bytes()
                self._send_bytes(200, page, "text/html; charset=utf-8")
                return
            if path == "/favicon.ico":
                self._send_bytes(204, b"", "image/x-icon")
                return
            if path == "/api/ports":
                self._send_json(200, {"ok": True, "ports": core.list_ports()})
                return
            if path == "/api/health":
                self._send_json(200, {"ok": True, "api_version": API_VERSION})
                return
            if path == "/api/scan":
                self._send_json(200, dict({"ok": True}, **_scan_snapshot()))
                return
            if path == "/api/ota":
                self._send_json(200, dict({"ok": True}, **_ota_snapshot()))
                return
            self._send_json(404, {"ok": False, "error": "not found"})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as e:  # noqa: BLE001
            traceback.print_exc()
            self._send_json(500, {"ok": False, "error": str(e)})

    def do_POST(self):
        path = urlparse(self.path).path

        def route():
            body = self._read_json()
            if path == "/api/scan":
                return dict({"ok": True}, **start_scan(body))
            if path == "/api/scan/cancel":
                SCAN_CANCEL.set()
                return {"ok": True, "cancelling": True}
            if path == "/api/info":
                port = _require_port(body)
                dxl_id, baud = _parse_id_baud(body)
                info = _with_bus(lambda: core.read_info(port, dxl_id, baud))
                return {"ok": True, "info": info}
            if path == "/api/custom/read":
                port = _require_port(body)
                dxl_id, baud = _parse_id_baud(body)
                data = _with_bus(lambda: core.read_custom(port, dxl_id, baud))
                return {"ok": True, "data": list(data)}
            if path == "/api/calibration/read":
                port = _require_port(body)
                dxl_id, baud = _parse_id_baud(body)
                st = _with_bus(lambda: core.read_calibration(
                    port, dxl_id, baud))
                return {"ok": True, "status": st}
            if path == "/api/calibration/calibrate":
                port = _require_port(body)
                dxl_id, baud = _parse_id_baud(body)
                invert = body.get("invert")
                if not isinstance(invert, bool):
                    raise ValueError("invert 必须是布尔值")
                st = _with_bus(lambda: core.calibrate(
                    port, dxl_id, baud, invert=invert))
                return {"ok": True, "status": st}
            if path == "/api/calibration/clear":
                port = _require_port(body)
                dxl_id, baud = _parse_id_baud(body)
                st = _with_bus(lambda: core.clear_calibration(
                    port, dxl_id, baud))
                return {"ok": True, "status": st}
            if path == "/api/raw/read":
                port = _require_port(body)
                dxl_id, baud = _parse_id_baud(body)
                addr = int(body.get("address"))
                size = int(body.get("size"))
                data = _with_bus(lambda: core.read_register(
                    port, dxl_id, baud, addr, size))
                value = int.from_bytes(data, "little")
                return {"ok": True, "value": value, "size": size,
                        "bytes": list(data),
                        "hex": " ".join("%02X" % b for b in data)}
            if path == "/api/raw/write":
                port = _require_port(body)
                dxl_id, baud = _parse_id_baud(body)
                addr = int(body.get("address"))
                size = int(body.get("size"))
                value = int(body.get("value"))
                _with_bus(lambda: core.write_register(
                    port, dxl_id, baud, addr, size, value))
                note = ""
                if addr in (7, 8):
                    note = "ID/波特率已修改，请重新扫描以刷新设备列表"
                return {"ok": True, "note": note}
            if path == "/api/ota":
                return dict({"ok": True}, **start_ota(body))
            raise ValueError("not found")

        self._dispatch(route)


def main():
    ap = argparse.ArgumentParser(description="MG996Pro 烧录上位机（TTL OTA / DXL）")
    ap.add_argument("--port", type=int,
                    default=int(os.environ.get("FLASH_UI_PORT", "8082")),
                    help="HTTP 端口（默认 8082，或环境变量 FLASH_UI_PORT）")
    ap.add_argument("--no-browser", action="store_true",
                    help="不要自动打开浏览器")
    args = ap.parse_args()
    if not PAGE_PATH.exists():
        print("缺少 %s" % PAGE_PATH, file=sys.stderr)
        return 2
    srv = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    url = "http://127.0.0.1:%d" % args.port
    print("MG996Pro 烧录上位机: %s" % url, flush=True)
    print("TTL 串口: 页面顶部选择；仅支持 Release OTA（Bootloader 1 Mbps）", flush=True)
    print("按 Ctrl+C 停止", flush=True)
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

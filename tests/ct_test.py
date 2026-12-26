#!/usr/bin/env python3
"""Release 控制表逐项测试 —— 只报告，不修改固件；保护动作类跳过。

  用法: MG996PRO_PORT=/dev/ttyUSB0 python3 tests/ct_test.py
  串口可通过环境变量 MG996PRO_PORT 指定，默认 /dev/ttyUSB0。
  测试计划见 tests/ct_test_plan.md。
  """
import os, time, termios, sys, re

PORT = os.environ.get("MG996PRO_PORT", "/dev/ttyUSB0")
FAILS = []
SKIPS = []
# Baud Rate(8) 索引 -> 实际波特率；termios 波特率常量表。
BAUD_INDEX = {
    0: 9600, 1: 57600, 2: 115200, 3: 1000000,
    4: 2000000, 5: 3000000, 6: 4000000,
}
BAUD_OS = {
    9600: termios.B9600, 57600: termios.B57600, 115200: termios.B115200,
    1000000: termios.B1000000, 2000000: termios.B2000000,
    3000000: termios.B3000000, 4000000: termios.B4000000,
}


def _expected_fw_version():
    """当前源码的编译期固件版本，用于核对寄存器 6。"""
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    header = os.path.join(root, "firmware", "fw_version.h")
    try:
        with open(header, "r", encoding="utf-8") as f:
            m = re.search(r"^\s*#define\s+MG_FW_VERSION\s+([0-9]+)[uUlL]*\b",
                          f.read(), re.MULTILINE)
        return int(m.group(1)) if m else None
    except Exception:
        return None


EXPECTED_FW_VERSION = _expected_fw_version()

# ---------------- 协议层 ----------------
def crc16(d):
    c = 0
    for b in d:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x8005) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
    return c & 0xFFFF

def frame(i, inst, param=b""):
    body = b"\xFF\xFF\xFD\x00" + bytes([i]) + bytes([len(param) + 3, 0, inst]) + param
    c = crc16(body)
    return body + bytes([c & 0xFF, c >> 8])

def open_port(baud=4000000):
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    sp = BAUD_OS.get(baud, termios.B4000000)
    a[4] = sp; a[5] = sp
    a[0] = 0; a[1] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[3] = 0
    a[6][termios.VMIN] = 0; a[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    time.sleep(0.4)
    return fd

class Dev:
    def __init__(self, fd, dxl_id=1):
        self.fd = fd
        self.id = dxl_id

    def close(self):
        os.close(self.fd)

    def reopen(self, baud=4000000):
        self.close()
        self.fd = open_port(baud)

    def drain(self):
        try:
            while os.read(self.fd, 1024):
                pass
        except BlockingIOError:
            pass

    def xfer(self, f, to=0.06, expect_id=None):
        """发送并等一个合法状态包。返回 (pkt, latency_ms) 或 (None, None)。"""
        eid = self.id if expect_id is None else expect_id
        self.drain()
        t0 = time.time()
        os.write(self.fd, f)
        buf = bytearray()
        while time.time() - t0 < to:
            try:
                d = os.read(self.fd, 256)
                if d:
                    buf.extend(d)
            except BlockingIOError:
                pass
            k = buf.find(b"\xFF\xFF\xFD\x00")
            if k >= 0 and len(buf) >= k + 7:
                ln = buf[k + 5] | (buf[k + 6] << 8)
                tot = k + 7 + ln
                if len(buf) >= tot and buf[k + 4] == eid:
                  pkt = bytes(buf[k:k + tot])
                  if (pkt[-2] | (pkt[-1] << 8)) == crc16(pkt[:-2]):
                      return pkt, (time.time() - t0) * 1000.0
            time.sleep(0.0005)
        return None, None

    def ping(self, dxl_id=None):
        i = self.id if dxl_id is None else dxl_id
        p, _ = self.xfer(frame(i, 0x01), 0.15, expect_id=i)
        return p is not None

    def write(self, addr, data, dxl_id=None, retry=5):
        """data 是纯数据，地址单独拼 —— 不做任何自动拼装。
        带重试: 写 EEPROM 参数后 200ms 会触发 Flash 保存。正常追加期间
        固件会在每个编程字之间继续服务 DXL；整页擦除仍可能造成一次较长
        停顿，所以保留重试。"""
        i = self.id if dxl_id is None else dxl_id
        for _ in range(retry):
            p, _ = self.xfer(frame(i, 0x03,
                                   bytes([addr & 0xFF, (addr >> 8) & 0xFF]) + bytes(data)))
            if p is not None:
                return p[8]
        return None

    def read(self, addr, n, signed=False, dxl_id=None, retry=5):
        """读寄存器。带重试: 写 EEPROM 参数后 200ms 会触发 Flash 保存；
        整页擦除时仍可能短暂阻塞，因此保留重试。"""
        i = self.id if dxl_id is None else dxl_id
        for _ in range(retry):
            v = self._read_once(addr, n, signed, i)
            if v is not None:
                return v
        return None

    def _read_once(self, addr, n, signed, i):
        p, _ = self.xfer(frame(i, 0x02, bytes([addr & 0xFF, (addr >> 8) & 0xFF, n & 0xFF, 0x00])))
        if p is None:
            return None
        if (p[5] | (p[6] << 8)) != 4 + n:      # LEN 必须匹配，否则是别的包
            return None
        if p[8] != 0:
            return None
        return int.from_bytes(p[9:9 + n], "little", signed=signed)

# ---------------- 断言工具 ----------------
def check(group, name, ok, detail=""):
    tag = "PASS" if ok else "FAIL"
    print("  [%s] %-4s %-42s %s" % (tag, group, name, detail))
    if not ok:
        FAILS.append((group, name, detail))

def skip(group, name, why):
    print("  [SKIP] %-4s %-42s %s" % (group, name, why))
    SKIPS.append((group, name, why))

def wr(d, addr, val, n=1, signed=False, dxl_id=None):
    data = int(val).to_bytes(n, "little", signed=signed)
    return d.write(addr, list(data), dxl_id=dxl_id)

def rd(d, addr, n=1, signed=False, dxl_id=None):
    return d.read(addr, n, signed=signed, dxl_id=dxl_id)

def settle(d, tol=2, need=6, timeout=3.0):
    last = None; n = 0; t0 = time.time()
    while time.time() - t0 < timeout:
        c = d.read(132, 4, signed=True)
        if c is not None:
            if last is not None and abs(c - last) <= tol:
                n += 1
                if n >= need:
                    return c
            else:
                n = 0
            last = c
        time.sleep(0.01)
    return last

def goto(d, tgt, tol=12, timeout=3.0):
    d.write(116, [tgt & 0xFF, (tgt >> 8) & 0xFF, (tgt >> 16) & 0xFF, (tgt >> 24) & 0xFF])
    t0 = time.time()
    while time.time() - t0 < timeout:
        c = d.read(132, 4, signed=True)
        if c is not None and abs(c - tgt) <= tol:
            return True, (time.time() - t0) * 1000.0
        time.sleep(0.005)
    return False, None

def wait_pos(d, tgt, tol=20, timeout=4.0):
    """轮询 Present Position，直到进入目标 ±tol；返回 (ok, 实测位置)。"""
    t0 = time.time()
    last = None
    while time.time() - t0 < timeout:
        c = d.read(132, 4, signed=True)
        if c is not None:
            last = c
            if abs(c - tgt) <= tol:
                return True, c
        time.sleep(0.01)
    return False, last

def signed14(delta):
    delta &= 0x3FFF
    return delta - 0x4000 if delta & 0x2000 else delta

def wait_reboot_cycle(d, timeout=6.0):
    """等设备因 FACTORY_RESET/REBOOT 离线并重新上线。
    返回 (首次离线时刻, 离线持续时间) 或 None。"""
    t0 = time.time()
    off_at = None
    while time.time() - t0 < timeout:
        ok = d.ping()
        if ok:
            if off_at is not None:
                return off_at - t0, time.time() - off_at
        else:
            if off_at is None:
                off_at = time.time()
        time.sleep(0.01)
    return None

def find_baud(d, dxl_id=1, bauds=(4000000, 1000000, 2000000, 3000000, 115200)):
    """通信异常时扫描波特率找回设备，返回可用波特率或 None。"""
    for b in bauds:
        try:
            d.reopen(b)
            time.sleep(0.08)
            if d.ping(dxl_id):
                return b
        except (OSError, termios.error):
            pass
    return None

def reset_state(d):
    d.write(64, [0])

def test_eeprom_rw(d):
    """T: 所有可写 EEPROM 项的寄存器读写(保护阈值只读写，不触发保护动作)。"""
    print("\n=== T EEPROM 寄存器读写(含保护阈值；不触发保护) ===")
    d.write(64, [0])
    time.sleep(0.15)
    # (addr, size, test_value, default, label, signed)
    cases = [
        (9, 1, 100, 250, "ReturnDelayTime", False),
        (10, 1, 1, 0, "DriveMode", False),
        (13, 1, 3, 2, "ProtocolType", False),
        (20, 4, 100, 0, "HomingOffset", True),
        (24, 4, 20, 13, "MovingThreshold", False),
        (31, 1, 71, 70, "TemperatureLimit", False),
        (32, 2, 86, 85, "MaxVoltageLimit", False),
        (34, 2, 61, 60, "MinVoltageLimit", False),
        (36, 2, 800, 885, "PWMLimit", False),
        (38, 2, 2000, 2200, "CurrentLimit", False),
        (44, 4, 500, 1000, "VelocityLimit", False),
        (48, 4, 4000, 4095, "MaxPositionLimit", False),
        (52, 4, 100, 0, "MinPositionLimit", False),
        (62, 1, 50, 0, "PWMSlope", False),
        (63, 1, 52, 53, "Shutdown", False),
    ]
    for addr, n, testval, dflt, label, signed in cases:
        e1 = wr(d, addr, testval, n, signed=signed)
        time.sleep(0.02)
        got = rd(d, addr, n, signed=signed)
        check("T", "%s(%d) 写 %s 读回" % (label, addr, testval),
              e1 == 0 and got == testval, "err=%s 读到 %s" % (e1, got))
        e2 = wr(d, addr, dflt, n, signed=signed)
        time.sleep(0.02)
        got = rd(d, addr, n, signed=signed)
        check("T", "%s(%d) 恢复默认 %s" % (label, addr, dflt),
              e2 == 0 and got == dflt, "err=%s 读到 %s" % (e2, got))
    time.sleep(0.5)       # 等最后一次 EEPROM 落盘窗口结束
    check("T", "全部 EEPROM 读写后仍 Torque=0", rd(d, 64, 1) == 0,
          "读到 %s" % rd(d, 64, 1))

def test_position_limits(d):
    print("\n=== U1 位置模式 Min/Max Position Limit ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.2)
    d.write(64, [1]); time.sleep(0.1)
    wr(d, 116, 2048, 4, signed=True)
    wait_pos(d, 2048, tol=30, timeout=5)
    d.write(64, [0]); time.sleep(0.15)
    wr(d, 52, 1800, 4); wr(d, 48, 2300, 4)
    time.sleep(0.2)
    d.write(64, [1]); time.sleep(0.15)
    wr(d, 116, 4095, 4, signed=True)
    ok1, pos_hi = wait_pos(d, 2300, tol=30, timeout=4)
    check("U", "单圈模式 Goal > 上限时钳到 MaxPosition(2300)",
          ok1, "到位=%s 目标=2300" % pos_hi)
    wr(d, 116, 0, 4, signed=True)
    ok2, pos_lo = wait_pos(d, 1800, tol=30, timeout=4)
    check("U", "单圈模式 Goal < 下限时钳到 MinPosition(1800)",
          ok2, "到位=%s 目标=1800" % pos_lo)
    d.write(64, [0]); time.sleep(0.15)
    wr(d, 48, 4095, 4); wr(d, 52, 0, 4)
    time.sleep(0.2)
    p = rd(d, 132, 4, signed=True)
    if p is not None:
        wr(d, 116, p, 4, signed=True)
    print("\n=== U2 Homing Offset ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.15)
    p0 = rd(d, 132, 4, signed=True)
    wr(d, 20, 100, 4, signed=True)
    time.sleep(0.15)
    p1 = rd(d, 132, 4, signed=True)
    exp = None if p0 is None else (p0 - 100) % 4096
    check("U", "HomingOffset=100 时 PresentPosition 减 100",
          p1 == exp, "原=%s 现=%s 期望=%s" % (p0, p1, exp))
    wr(d, 20, 0, 4, signed=True)
    time.sleep(0.15)
    p2 = rd(d, 132, 4, signed=True)
    check("U", "HomingOffset 恢复 0 后位置恢复",
          p0 is not None and p2 == p0 % 4096, "原=%s 现=%s" % (p0, p2))

def test_profile_move(d):
    print("\n=== U3 Profile / 轨迹 / Moving / MovingThreshold ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.15)
    wr(d, 24, 13, 4)                     # MovingThreshold 默认 13
    wr(d, 112, 200, 4)                   # Profile Velocity ≈45.8 rpm
    wr(d, 108, 200, 4)                   # Profile Acceleration ≈715 rpm/s
    time.sleep(0.15)
    p0 = rd(d, 132, 4, signed=True)
    tgt = (p0 + 1024) % 4096
    d.write(64, [1]); time.sleep(0.1)
    wr(d, 116, tgt, 4, signed=True)
    saw_mv = False
    saw_status = 0
    saw_traj = False
    pt_vals = set()
    t0 = time.time()
    pos = p0
    while time.time() - t0 < 3.5:
        mv = rd(d, 122, 1)
        st = rd(d, 123, 1)
        vt = rd(d, 136, 4, signed=True)
        pt = rd(d, 140, 4, signed=True)
        pos = rd(d, 132, 4, signed=True)
        if mv == 1: saw_mv = True
        if st is not None:
            if st & 0x01: saw_status |= 0x01
            if st & 0x04: saw_status |= 0x04
        if vt not in (None, 0): saw_traj = True
        if pt is not None: pt_vals.add(pt)
        if pos is not None and abs(pos - tgt) <= 30:
            break
        time.sleep(0.005)
    check("U", "Profile 运动时 Moving(122)=1", saw_mv, "")
    check("U", "运动时 MovingStatus bit0/bit2 出现",
          (saw_status & 0x05) == 0x05, "status=0x%02X" % saw_status)
    check("U", "运动时 VelocityTrajectory(136) 非 0", saw_traj, "")
    check("U", "运动时 PositionTrajectory(140) 采到多个值", len(pt_vals) >= 2,
          "采样值数=%d" % len(pt_vals))
    d.write(64, [0]); time.sleep(0.1)

    # MovingThreshold: 设成高于当前运动速度，Moving 应保持 0，
    # 但轨迹状态应仍在推进。
    wr(d, 24, 1023, 4)
    time.sleep(0.1)
    tgt2 = p0
    wr(d, 116, tgt2, 4, signed=True)
    d.write(64, [1]); time.sleep(0.1)
    saw_mv_hi = False
    saw_traj_hi = False
    t0 = time.time()
    while time.time() - t0 < 3.5:
        mv = rd(d, 122, 1)
        st = rd(d, 123, 1)
        vt = rd(d, 136, 4, signed=True)
        pos = rd(d, 132, 4, signed=True)
        if mv == 1: saw_mv_hi = True
        if st is not None and (st & 0x04): saw_traj_hi = True
        if vt not in (None, 0): saw_traj_hi = True
        if pos is not None and abs(pos - tgt2) <= 30:
            break
        time.sleep(0.005)
    d.write(64, [0]); time.sleep(0.1)
    check("U", "MovingThreshold=1023(≈234rpm) 时 45rpm 运动 Moving=0",
          not saw_mv_hi, "")
    check("U", "高阈值下轨迹/速度轨迹仍在推进",
          saw_traj_hi, "")
    wr(d, 24, 13, 4)
    wr(d, 112, 0, 4); wr(d, 108, 0, 4)
    time.sleep(0.15)
    d.write(64, [0])

def test_modes45(d):
    print("\n=== U4 Extended Position(4) / Current-based Position(5) ===")
    d.write(64, [0]); time.sleep(0.1)
    # 模式 4：线性多圈位置
    d.write(11, [4]); time.sleep(0.2)
    p4 = rd(d, 132, 4, signed=True)
    tgt4 = p4 + 8192                 # 两整圈，必须超出单圈 0~4095
    wr(d, 116, tgt4, 4, signed=True)
    d.write(64, [1]); time.sleep(0.12)
    ok4, got4 = wait_pos(d, tgt4, tol=30, timeout=5)
    check("U", "OpMode=4 线性多圈 p+8192(两圈)到位",
          ok4, "p=%s 目标=%s 实测=%s" % (p4, tgt4, got4))
    d.write(64, [0]); time.sleep(0.15)
    # 模式 5：Current-based Position；Goal Current 作为电流限幅
    d.write(11, [5]); time.sleep(0.2)
    p5 = rd(d, 132, 4, signed=True)
    wr(d, 102, 500, 2)
    tgt5 = p5 + 8192                 # 再跨两整圈
    wr(d, 116, tgt5, 4, signed=True)
    d.write(64, [1]); time.sleep(0.12)
    ok5, got5 = wait_pos(d, tgt5, tol=30, timeout=5)
    check("U", "OpMode=5 电流式位置 p+8192(两圈)到位",
          ok5, "p=%s 目标=%s 实测=%s" % (p5, tgt5, got5))
    d.write(64, [0]); time.sleep(0.15)
    d.write(11, [3]); time.sleep(0.2)
    p = rd(d, 132, 4, signed=True)
    if p is not None:
        wr(d, 116, p, 4, signed=True)

def test_velocity_limit(d):
    print("\n=== U6 Velocity Limit(44) 位置环速度上限 ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.15)
    # 44=300 -> 68 rpm；写回模式 3 让 dxl_reset_goal_limits 应用 s_pvmax
    wr(d, 44, 300, 4)
    d.write(11, [3]); time.sleep(0.2)
    wr(d, 112, 0, 4); wr(d, 108, 0, 4)
    p = rd(d, 132, 4, signed=True)
    tgt = (p + 1024) % 4096 if p < 3000 else (p - 1024) % 4096
    d.write(64, [1]); time.sleep(0.1)
    wr(d, 116, tgt, 4, signed=True)
    peak = 0.0
    reached = False
    t0 = time.time()
    while time.time() - t0 < 3.0:
        v = rd(d, 128, 4, signed=True)
        pos = rd(d, 132, 4, signed=True)
        if v is not None:
            peak = max(peak, abs(v) * 0.229)
        if pos is not None and abs(pos - tgt) <= 30:
            reached = True
            break
        time.sleep(0.005)
    d.write(64, [0]); time.sleep(0.1)
    check("U", "VelocityLimit=300 时位置目标仍可达", reached, "目标=%d" % tgt)
    check("U", "位置模式峰值速度受 VelocityLimit≈68rpm 限制(≤100rpm)",
          peak <= 100.0, "峰值=%.1f rpm" % peak)
    wr(d, 44, 1000, 4)
    d.write(11, [3]); time.sleep(0.2)
    p = rd(d, 132, 4, signed=True)
    if p is not None:
        wr(d, 116, p, 4, signed=True)

def test_velocity_mode_clamp(d):
    print("\n=== U7 Velocity Limit(44) 速度模式 Goal Velocity(104) 钳位 ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [1]); time.sleep(0.2)
    wr(d, 44, 100, 4)                 # 100 * 0.229 = 22.9 rpm
    time.sleep(0.1)
    wr(d, 104, 400, 4, signed=True)   # 91.6 rpm，超过限值应被钳位到 22.9 rpm
    time.sleep(0.1)
    d.write(64, [1]); time.sleep(0.25)
    peak = 0.0
    t0 = time.time()
    while time.time() - t0 < 0.8:
        v = rd(d, 128, 4, signed=True)
        if v is not None:
            peak = max(peak, abs(v) * 0.229)
        time.sleep(0.01)
    d.write(64, [0]); time.sleep(0.12)
    check("U", "GoalVelocity=400 且 VelocityLimit=100 时正向速度受限",
          peak <= 50.0, "峰值=%.1f rpm" % peak)
    wr(d, 104, -400, 4, signed=True)
    time.sleep(0.1)
    d.write(64, [1]); time.sleep(0.25)
    peak = 0.0
    t0 = time.time()
    while time.time() - t0 < 0.8:
        v = rd(d, 128, 4, signed=True)
        if v is not None:
            peak = max(peak, abs(v) * 0.229)
        time.sleep(0.01)
    d.write(64, [0]); time.sleep(0.12)
    check("U", "GoalVelocity=-400 且 VelocityLimit=100 时反向速度受限",
          peak <= 50.0, "峰值=%.1f rpm" % peak)
    wr(d, 104, 0, 4, signed=True)
    wr(d, 44, 1000, 4)
    d.write(11, [3]); time.sleep(0.2)
    p = rd(d, 132, 4, signed=True)
    if p is not None:
        wr(d, 116, p, 4, signed=True)

def test_drive_direction(d):
    print("\n=== U8 Drive Mode bit0 方向相反(原始编码器判定) ===")
    d.write(64, [0]); time.sleep(0.15)
    d.write(11, [3]); time.sleep(0.15)
    wr(d, 10, 0, 1)
    time.sleep(0.35)
    # 位置模式: 显示位置 +512 时，DriveMode 0/1 的物理编码器方向应相反。
    wr(d, 116, 2048, 4, signed=True)
    d.write(64, [1]); time.sleep(0.15)
    wait_pos(d, 2048, tol=30, timeout=5)
    d.write(64, [0]); time.sleep(0.2)
    r0 = d.read(165, 2)
    wr(d, 116, 2560, 4, signed=True)
    d.write(64, [1]); time.sleep(0.15)
    ok0, pos0 = wait_pos(d, 2560, tol=30, timeout=5)
    d.write(64, [0]); time.sleep(0.2)
    r1 = d.read(165, 2)
    # 回到中心，切到反向模式，再在同样的显示坐标基准下做 +512。
    wr(d, 116, 2048, 4, signed=True)
    d.write(64, [1]); time.sleep(0.15)
    wait_pos(d, 2048, tol=30, timeout=5)
    d.write(64, [0]); time.sleep(0.2)
    wr(d, 10, 1, 1)
    time.sleep(0.35)
    wr(d, 116, 2048, 4, signed=True)
    d.write(64, [1]); time.sleep(0.15)
    wait_pos(d, 2048, tol=30, timeout=5)
    d.write(64, [0]); time.sleep(0.2)
    r2 = d.read(165, 2)
    wr(d, 116, 2560, 4, signed=True)
    d.write(64, [1]); time.sleep(0.15)
    ok1, pos1 = wait_pos(d, 2560, tol=30, timeout=5)
    d.write(64, [0]); time.sleep(0.2)
    r3 = d.read(165, 2)
    dr0 = None if None in (r0, r1) else signed14(r1 - r0)
    dr1 = None if None in (r2, r3) else signed14(r3 - r2)
    check("U", "DriveMode=0/1 均能到达相同显示目标",
          ok0 and ok1, "0:%s/%s 1:%s/%s" % (ok0, pos0, ok1, pos1))
    check("U", "DriveMode=0/1 相同 +512 命令的物理方向相反",
          dr0 is not None and dr1 is not None and
          abs(dr0) > 1000 and abs(dr1) > 1000 and (dr0 > 0) != (dr1 > 0),
          "原始编码器位移 0:%s, 1:%s" % (dr0, dr1))
    # 恢复默认方向/模式/扭矩
    wr(d, 10, 0, 1)
    time.sleep(0.35)
    d.write(64, [0])
    p = d.read(132, 4, signed=True)
    if p is not None:
        wr(d, 116, p, 4, signed=True)

def test_goal_update_modes(d):
    """XL330 Drive Mode bit3 在电流/速度/PWM模式的 Goal 更新自动使能。"""
    print("\n=== U9 Drive Mode bit3: 电流/速度/PWM Goal 自动使能 ===")
    cases = (
        (0, 102, 2, "GoalCurrent", "电流模式"),
        (1, 104, 4, "GoalVelocity", "速度模式"),
        (16, 100, 2, "GoalPWM", "PWM 模式"),
    )
    for mode, addr, n, goal_name, mode_name in cases:
        d.write(64, [0]); time.sleep(0.1)
        wr(d, 10, 0, 1)
        d.write(11, [mode]); time.sleep(0.7)   # 等模式变更保存完成，排除落盘延后
        d.write(64, [0]); time.sleep(0.1)

        # bit3=0：写目标不能自动使能。
        wr(d, addr, 0, n)
        time.sleep(0.15)
        neg = rd(d, 64, 1)
        check("U", "%s bit3=0: 写 %s 不自动使能" % (mode_name, goal_name),
              neg == 0, "读到 %s" % neg)

        # bit3=1：写当前模式的 Goal 应自动 Torque Enable=1。
        wr(d, 10, 8, 1)
        time.sleep(0.7)
        d.write(64, [0]); time.sleep(0.1)
        wr(d, addr, 0, n)
        time.sleep(0.15)
        pos = rd(d, 64, 1)
        check("U", "%s DriveMode bit3: 写 %s 自动使能" % (mode_name, goal_name),
              pos == 1, "读到 %s" % pos)

        d.write(64, [0]); time.sleep(0.1)
        wr(d, 10, 0, 1)
        time.sleep(0.7)

    # bit3 也必须随 EEPROM 配置在重启后恢复：
    # 重启前把 PWM 模式 + bit3=1 保存，重启后写 GoalPWM 仍应自动使能。
    d.write(64, [0]); time.sleep(0.1)
    wr(d, 10, 0, 1)
    d.write(60, [0]); time.sleep(0.7)         # 确保重启不会自动使能/恢复 RAM
    d.write(11, [16]); time.sleep(0.7)
    d.write(64, [0]); time.sleep(0.1)
    wr(d, 10, 8, 1)
    time.sleep(0.7)
    p, _ = d.xfer(frame(d.id, 0x08), 0.3)     # REBOOT
    check("U", "DriveMode bit3 重启 REBOOT 有应答", p is not None, "")
    time.sleep(2.5)
    if not d.ping():
        check("U", "DriveMode bit3 重启后在线", False, "PING 无应答")
    else:
        check("U", "DriveMode bit3 重启后读回 8",
              rd(d, 10, 1) == 8, "读到 %s" % rd(d, 10, 1))
        check("U", "DriveMode bit3 重启后初始 Torque=0",
              rd(d, 64, 1) == 0, "读到 %s" % rd(d, 64, 1))
        wr(d, 100, 0, 2)
        time.sleep(0.15)
        check("U", "DriveMode bit3 重启后写 GoalPWM 仍自动使能",
              rd(d, 64, 1) == 1, "读到 %s" % rd(d, 64, 1))
        d.write(64, [0]); time.sleep(0.1)

    # 恢复默认位置模式/方向/扭矩
    d.write(64, [0]); time.sleep(0.1)
    wr(d, 10, 0, 1)
    d.write(11, [3]); time.sleep(0.2)

def test_goal_limit_guards(d):
    """U10: Goal PWM/Current 不得绕过 PWM Limit/Current Limit。"""
    print("\n=== U10 Goal PWM/Current 严格 Limit 校验 ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.7)
    wr(d, 10, 0, 1); time.sleep(0.7)
    d.write(60, [0]); time.sleep(0.7)         # 禁止上电自动使能/恢复 RAM

    check("U", "U10 准备 CurrentLimit=2200",
          wr(d, 38, 2200, 2) == 0, "")
    time.sleep(0.7)
    check("U", "U10 准备 PWMLimit=300",
          wr(d, 36, 300, 2) == 0 and rd(d, 36, 2) == 300,
          "读到 %s" % rd(d, 36, 2))
    time.sleep(0.7)

    d.write(11, [16]); time.sleep(0.7)       # 进入 PWM 模式应默认输出 0
    d.write(64, [0]); time.sleep(0.1)
    check("U", "U10 PWM 模式 GoalPWM 安全初始化=0",
          rd(d, 100, 2) == 0, "读到 %s" % rd(d, 100, 2))

    # 超出 PWM Limit 的单寄存器写入必须返回 DATA_LIMIT(6)，且不改变原值。
    e = wr(d, 100, 300, 2)
    check("U", "U10 GoalPWM=300 等于 PWMLimit 可写",
          e == 0 and rd(d, 100, 2) == 300, "err=%s" % e)
    e = wr(d, 100, 301, 2)
    check("U", "U10 GoalPWM=301 > PWMLimit=300 返回 DATA_LIMIT",
          e == 6, "err=%s" % e)
    check("U", "U10 超限 GoalPWM 写入后保持 300",
          rd(d, 100, 2) == 300, "读到 %s" % rd(d, 100, 2))

    # 同一事务里 PWM 超限、GoalCurrent 合法：整帧必须回滚。
    gp_before = rd(d, 100, 2)
    gc_before = rd(d, 102, 2)
    e = d.write(100, [0x2D, 0x01, 0x58, 0x02])   # 301 / 600
    check("U", "U10 多字节事务含超限 GoalPWM 返回 DATA_LIMIT",
          e == 6, "err=%s" % e)
    check("U", "U10 失败事务不改变 GoalPWM",
          rd(d, 100, 2) == gp_before,
          "原=%s 现=%s" % (gp_before, rd(d, 100, 2)))
    check("U", "U10 失败事务不改变 GoalCurrent",
          rd(d, 102, 2) == gc_before,
          "原=%s 现=%s" % (gc_before, rd(d, 102, 2)))

    # Limit 降低后，已有 Goal 寄存器保留原值，但实际输出必须立即收窄。
    check("U", "U10 恢复 PWMLimit=885", wr(d, 36, 885, 2) == 0, "")
    time.sleep(0.7)
    check("U", "U10 885 限值下 GoalPWM=800 可写",
          wr(d, 100, 800, 2) == 0 and rd(d, 100, 2) == 800,
          "读到 %s" % rd(d, 100, 2))
    check("U", "U10 降低 PWMLimit 到 300", wr(d, 36, 300, 2) == 0, "")
    time.sleep(0.7)
    check("U", "U10 降 Limit 后 GoalPWM 原值保留",
          rd(d, 100, 2) == 800, "读到 %s" % rd(d, 100, 2))
    d.write(64, [1]); time.sleep(0.25)
    pp = rd(d, 124, 2, signed=True)
    check("U", "U10 降 PWMLimit 后 PresentPWM 被限制到约 300",
          pp is not None and 250 <= pp <= 320, "PresentPWM=%s" % pp)
    d.write(64, [0]); time.sleep(0.1)
    e = wr(d, 100, 801, 2)
    check("U", "U10 降 Limit 后写 GoalPWM=801 返回 DATA_LIMIT",
          e == 6 and rd(d, 100, 2) == 800,
          "err=%s 读到=%s" % (e, rd(d, 100, 2)))

    # Goal Current 的严格写入上限。
    wr(d, 36, 885, 2); time.sleep(0.7)
    d.write(11, [3]); time.sleep(0.7)
    d.write(64, [0]); time.sleep(0.1)
    check("U", "U10 准备 CurrentLimit=500",
          wr(d, 38, 500, 2) == 0 and rd(d, 38, 2) == 500,
          "读到 %s" % rd(d, 38, 2))
    time.sleep(0.7)
    gc_before = rd(d, 102, 2)
    e = wr(d, 102, 600, 2)
    check("U", "U10 GoalCurrent=600 > CurrentLimit=500 返回 DATA_LIMIT",
          e == 6, "err=%s" % e)
    check("U", "U10 超限 GoalCurrent 写入后保持原值",
          rd(d, 102, 2) == gc_before,
          "原=%s 现=%s" % (gc_before, rd(d, 102, 2)))
    check("U", "U10 CurrentLimit 内 GoalCurrent=500 可写",
          wr(d, 102, 500, 2) == 0 and rd(d, 102, 2) == 500,
          "读到 %s" % rd(d, 102, 2))
    e = wr(d, 102, 501, 2)
    check("U", "U10 GoalCurrent=501 返回 DATA_LIMIT",
          e == 6 and rd(d, 102, 2) == 500,
          "err=%s 读到=%s" % (e, rd(d, 102, 2)))

    wr(d, 38, 2200, 2); time.sleep(0.7)
    d.write(11, [3]); time.sleep(0.7)
    d.write(64, [0]); time.sleep(0.1)
    wr(d, 10, 0, 1); time.sleep(0.2)

def test_mode_safe_defaults(d):
    """U11: 进入 Current/PWM 直接输出模式时，Goal 目标默认必须为 0。"""
    print("\n=== U11 直接输出模式安全默认目标 ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.7)
    wr(d, 10, 0, 1); time.sleep(0.7)
    d.write(60, [0]); time.sleep(0.7)         # 禁止上电自动使能/恢复 RAM

    # Current Control Mode(0): GoalCurrent 默认 0，使能不应有最大电流输出。
    d.write(11, [0]); time.sleep(0.7)
    d.write(64, [0]); time.sleep(0.1)
    check("U", "U11 切入 Current 模式后 GoalCurrent=0",
          rd(d, 102, 2) == 0, "读到 %s" % rd(d, 102, 2))
    d.write(64, [1]); time.sleep(0.25)
    cur = rd(d, 126, 2, signed=True)
    check("U", "U11 Current 模式使能且未给目标时电流接近 0",
          cur is not None and abs(cur) <= 100, "PresentCurrent=%s" % cur)
    d.write(64, [0]); time.sleep(0.1)

    # 以保存的 Current 模式重启，启动默认仍应为 0。
    p, _ = d.xfer(frame(d.id, 0x08), 0.3)
    check("U", "U11 Current 模式 REBOOT 有应答", p is not None, "")
    time.sleep(2.5)
    check("U", "U11 Current 模式重启后在线", d.ping(), "")
    check("U", "U11 重启后仍为 Current 模式且 GoalCurrent=0",
          rd(d, 11, 1) == 0 and rd(d, 102, 2) == 0,
          "mode=%s gc=%s" % (rd(d, 11, 1), rd(d, 102, 2)))

    # PWM Control Mode(16): GoalPWM 默认 0，使能不应有占空比输出。
    d.write(11, [16]); time.sleep(0.7)
    d.write(64, [0]); time.sleep(0.1)
    check("U", "U11 切入 PWM 模式后 GoalPWM=0",
          rd(d, 100, 2) == 0, "读到 %s" % rd(d, 100, 2))
    d.write(64, [1]); time.sleep(0.25)
    pwm = rd(d, 124, 2, signed=True)
    check("U", "U11 PWM 模式使能且未给目标时输出为 0",
          pwm is not None and abs(pwm) <= 2, "PresentPWM=%s" % pwm)
    d.write(64, [0]); time.sleep(0.1)

    p, _ = d.xfer(frame(d.id, 0x08), 0.3)
    check("U", "U11 PWM 模式 REBOOT 有应答", p is not None, "")
    time.sleep(2.5)
    check("U", "U11 PWM 模式重启后在线", d.ping(), "")
    check("U", "U11 重启后仍为 PWM 模式且 GoalPWM=0",
          rd(d, 11, 1) == 16 and rd(d, 100, 2) == 0,
          "mode=%s gp=%s" % (rd(d, 11, 1), rd(d, 100, 2)))

    # 恢复默认位置模式/方向/扭矩
    d.write(11, [3]); time.sleep(0.7)
    d.write(64, [0]); time.sleep(0.1)
    wr(d, 10, 0, 1); time.sleep(0.2)

def test_drive_led_startup(d):
    print("\n=== U5 Drive Mode / LED / Startup Configuration ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.15)
    # Drive Mode bit3: 写 Goal Position 自动使能扭矩
    p = rd(d, 132, 4, signed=True)
    wr(d, 10, 8, 1)
    time.sleep(0.1)
    d.write(64, [0]); time.sleep(0.1)
    wr(d, 116, p, 4, signed=True)
    time.sleep(0.15)
    check("U", "DriveMode bit3: 写 GoalPosition 自动 Torque Enable=1",
          rd(d, 64, 1) == 1, "读到 %s" % rd(d, 64, 1))
    d.write(64, [0]); time.sleep(0.1)
    wr(d, 10, 0, 1)
    time.sleep(0.2)
    # LED
    wr(d, 65, 1, 1); time.sleep(0.1)
    check("U", "LED(65)=1 读回 1", rd(d, 65, 1) == 1, "读到 %s" % rd(d, 65, 1))
    wr(d, 65, 0, 1); time.sleep(0.1)
    check("U", "LED(65)=0 读回 0", rd(d, 65, 1) == 0, "读到 %s" % rd(d, 65, 1))
    # Startup Configuration：位置模式下使能后上电自动使能
    d.write(64, [0]); time.sleep(0.1)
    p = rd(d, 132, 4, signed=True)
    wr(d, 116, p, 4, signed=True)
    wr(d, 60, 1, 1)
    time.sleep(0.7)
    p, _ = d.xfer(frame(d.id, 0x08))
    check("U", "StartupConfig 测试 REBOOT 有应答", p is not None, "")
    time.sleep(2.5)
    if not d.ping():
        check("U", "StartupConfig 重启后在线", False, "PING 无应答")
    else:
        check("U", "StartupConfig=1 重启后自动 Torque Enable=1",
              rd(d, 64, 1) == 1, "读到 %s" % rd(d, 64, 1))
        check("U", "StartupConfig 重启后 OpMode=3",
              rd(d, 11, 1) == 3, "读到 %s" % rd(d, 11, 1))
        d.write(64, [0]); time.sleep(0.15)
        wr(d, 60, 0, 1)
        time.sleep(0.7)

def test_flash_log(d):
    print("\n=== W 配置保存 / 重启保持 ===")

    d.write(64, [0]); time.sleep(0.2)
    orig = rd(d, 24, 4)
    if orig is None:
        check("W", "MovingThreshold(24) 可读", False, "无应答")
        return
    check("W", "MovingThreshold(24) 可读", True, "读到 %s" % orig)

    first = (orig + 1) % 1000
    if first == orig:
        first = (orig + 2) % 1000
    e = wr(d, 24, first, 4)
    check("W", "首次配置写入并读回",
          e == 0 and rd(d, 24, 4) == first,
          "err=%s 读到=%s" % (e, rd(d, 24, 4)))

    # 配置保存期间持续发 PING，确认 Flash 编程不把 DXL 应答堵住。
    lat_max = 0.0
    missed = 0
    t0 = time.time()
    while time.time() - t0 < 0.5:
        p, lat = d.xfer(frame(1, 0x01), 0.2)
        if p is None:
            missed += 1
        elif lat is not None and lat > lat_max:
            lat_max = lat
        time.sleep(0.005)
    check("W", "保存期间 DXL PING 最大响应 < 40ms",
          missed == 0 and lat_max < 40.0,
          "max=%.1fms missed=%d" % (lat_max, missed))

    # 连续改变配置，覆盖追加日志的多槽路径；不直接观察内部槽位。
    last = first
    bad = 0
    for i in range(22):
        val = (orig + 100 + i * 7) % 1000
        if val == last:
            val = (val + 1) % 1000
        e = wr(d, 24, val, 4)
        time.sleep(0.32)
        if e != 0 or rd(d, 24, 4) != val:
            bad += 1
        last = val
    check("W", "连续配置写入均读回一致", bad == 0, "失败次数=%d" % bad)

    p, _ = d.xfer(frame(1, 0x08))
    check("W", "配置保存后 REBOOT 有应答", p is not None, "")
    time.sleep(2.5)
    if not d.ping():
        check("W", "配置保存重启后在线", False, "PING 无应答")
        return

    v = rd(d, 24, 4)
    check("W", "重启后保留最新配置", v == last,
          "期望=%s 读到=%s" % (last, v))
    e = wr(d, 24, orig, 4)
    time.sleep(0.4)
    check("W", "恢复 MovingThreshold 原值",
          e == 0 and rd(d, 24, 4) == orig,
          "err=%s 读到=%s" % (e, rd(d, 24, 4)))


def test_custom_regs(d):
    print("\n=== X 自定义 RAM 参数 ===")

    defaults = {148:1, 149:70, 150:3, 151:10, 152:5,
                153:50, 154:50, 155:100}
    cur_defaults = {156:2000, 158:6000, 160:400}
    def state():
        return {a: rd(d, a, 1) for a in defaults}
    def cur_state():
        return {a: rd(d, a, 2) for a in cur_defaults}

    d.write(64, [0]); time.sleep(0.15)
    got = state()
    got_cur = cur_state()
    check("X", "自定义参数默认值",
          got == defaults and got_cur == cur_defaults,
          "字节=%s 电流环=%s" % (got, got_cur))

    test_values = {148:0, 149:80, 150:7, 151:20, 152:6,
                   153:40, 154:60, 155:90}
    bad = 0
    for a, v in test_values.items():
        if wr(d, a, v, 1) != 0:
            bad += 1
    cur_values = {156:1500, 158:3000, 160:800}
    for a, v in cur_values.items():
        if wr(d, a, v, 2) != 0:
            bad += 1
    got = state()
    got_cur = cur_state()
    check("X", "自定义参数写入并读回",
          bad == 0 and got == test_values and got_cur == cur_values,
          "错误=%d 字节=%s 电流环=%s" % (bad, got, got_cur))

    range_err = [wr(d, 148, 2, 1), wr(d, 153, 101, 1),
                 wr(d, 154, 101, 1), wr(d, 155, 101, 1)]
    check("X", "越界值返回 DATA_LIMIT(6)",
          all(e == 6 for e in range_err), "错误码=%s" % range_err)

    # 电流环 16 位参数由控制层夹紧，读回必须与实际生效值一致。
    wr(d, 156, 20000, 2)
    wr(d, 158, 40000, 2)
    wr(d, 160, 50, 2)
    clamped = cur_state()
    check("X", "电流环参数越界后夹紧并读回",
          clamped == {156:10000, 158:30000, 160:100},
          "读到 %s" % clamped)

    reserved = rd(d, 162, 3)
    check("X", "162–164 保留区读回 0",
          reserved == 0, "读到 %s" % reserved)
    e_res = wr(d, 163, 1, 1)
    check("X", "162–164 保留区拒绝写入", e_res == 4,
          "err=%s" % e_res)
    check("X", "OTA 地址 167 读取为 0", rd(d, 167, 1) == 0,
          "读到 %s" % rd(d, 167, 1))

    bad = 0
    for a, v in defaults.items():
        if wr(d, a, v, 1) != 0:
            bad += 1
    for a, v in cur_defaults.items():
        if wr(d, a, v, 2) != 0:
            bad += 1
    check("X", "恢复自定义参数默认值",
          bad == 0 and state() == defaults and cur_state() == cur_defaults,
          "错误=%d" % bad)


def test_write_transactions(d):
    print("\n=== Y 多字节写入事务 / OTA 触发边界 ===")
    d.write(64, [0]); time.sleep(0.15)

    before = rd(d, 32, 2)
    e = d.write(32, [150, 1])
    after = rd(d, 32, 2)
    check("Y", "WRITE 多字节失败不落半值",
          e == 6 and before is not None and before == after,
          "err=%s before=%s after=%s" % (e, before, after))

    before = rd(d, 32, 2)
    param = bytes([32, 0, 2, 0]) + bytes([1, 150, 1])
    d.xfer(frame(0xFE, 0x83, param), 0.1)
    time.sleep(0.05)
    after = rd(d, 32, 2)
    check("Y", "SYNC_WRITE 失败不落半值",
          before is not None and before == after,
          "before=%s after=%s" % (before, after))

    before = rd(d, 32, 2)
    bw = bytes([1, 32, 0, 2, 0, 150, 1])
    d.xfer(frame(0xFE, 0x93, bw), 0.15)
    time.sleep(0.05)
    after = rd(d, 32, 2)
    check("Y", "BULK_WRITE 失败不落半值",
          before is not None and before == after,
          "before=%s after=%s" % (before, after))

    before = rd(d, 32, 2)
    d.xfer(frame(1, 0x04, bytes([32, 0, 150, 1])), 0.1)
    p, _ = d.xfer(frame(1, 0x05), 0.2)
    after = rd(d, 32, 2)
    e = p[8] if p is not None else None
    check("Y", "ACTION 失败不落半值",
          e == 6 and before is not None and before == after,
          "err=%s before=%s after=%s" % (e, before, after))

    d.write(65, [0]); time.sleep(0.05)
    led_before = rd(d, 65, 1)
    wd_before = rd(d, 98, 1)
    wr(d, 168, 65, 2)
    wr(d, 170, 98, 2)
    e = d.write(224, [1, 200])
    time.sleep(0.05)
    led_after = rd(d, 65, 1)
    wd_after = rd(d, 98, 1)
    check("Y", "间接写入失败不落半值",
          e == 6 and led_before is not None and led_before == led_after and
          wd_before == wd_after,
          "err=%s LED %s→%s BW %s→%s" %
          (e, led_before, led_after, wd_before, wd_after))
    wr(d, 168, 224, 2)
    wr(d, 170, 225, 2)
    wr(d, 224, 0, 1)
    wr(d, 225, 0, 1)
    d.write(65, [0]); time.sleep(0.05)

    e = d.write(165, [0, 0, 1])
    time.sleep(0.8)
    check("Y", "WRITE 跨 167 但整帧失败不触发 OTA",
          e == 4 and d.ping() and rd(d, 167, 1) == 0,
          "err=%s ping=%s ota=%s" % (e, d.ping(), rd(d, 167, 1)))

    e = d.write(166, [0, 1])
    time.sleep(0.8)
    check("Y", "WRITE 覆盖 167 但前字节非法不触发 OTA",
          e == 4 and d.ping() and rd(d, 167, 1) == 0,
          "err=%s ping=%s ota=%s" % (e, d.ping(), rd(d, 167, 1)))

    # SYNC/BULK 的 OTA 触发也必须以整段成功为前提
    param = bytes([165, 0, 3, 0]) + bytes([1, 0, 0, 1])
    d.xfer(frame(0xFE, 0x83, param), 0.1)
    time.sleep(0.8)
    check("Y", "SYNC_WRITE 跨 167 但含错误字节不触发 OTA",
          d.ping() and rd(d, 167, 1) == 0,
          "ping=%s ota=%s" % (d.ping(), rd(d, 167, 1)))

    bw = bytes([1, 165, 0, 3, 0, 0, 0, 1])
    d.xfer(frame(0xFE, 0x93, bw), 0.15)
    time.sleep(0.8)
    check("Y", "BULK_WRITE 覆盖 167 但前字节非法不触发 OTA",
          d.ping() and rd(d, 167, 1) == 0,
          "ping=%s ota=%s" % (d.ping(), rd(d, 167, 1)))

    # OTA 地址在前，后续字节报错：也不能先触发再报错
    e = d.write(167, [1, 63])
    time.sleep(0.8)
    check("Y", "WRITE 先写 167 再遇错不触发 OTA",
          e == 6 and d.ping() and rd(d, 167, 1) == 0,
          "err=%s ping=%s ota=%s" % (e, d.ping(), rd(d, 167, 1)))

    param = bytes([167, 0, 2, 0]) + bytes([1, 1, 63])
    d.xfer(frame(0xFE, 0x83, param), 0.1)
    time.sleep(0.8)
    check("Y", "SYNC_WRITE 先写 167 再遇错不触发 OTA",
          d.ping() and rd(d, 167, 1) == 0,
          "ping=%s ota=%s" % (d.ping(), rd(d, 167, 1)))

    bw = bytes([1, 167, 0, 2, 0, 1, 63])
    d.xfer(frame(0xFE, 0x93, bw), 0.15)
    time.sleep(0.8)
    check("Y", "BULK_WRITE 先写 167 再遇错不触发 OTA",
          d.ping() and rd(d, 167, 1) == 0,
          "ping=%s ota=%s" % (d.ping(), rd(d, 167, 1)))
    d.write(64, [0]); time.sleep(0.15)


def test_identity(d):
    print("\n=== S ID / Secondary ID / Baud Rate(8) ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.15)
    # ID(7) 改动与恢复
    e = d.write(7, [2])
    check("S", "写 ID(7)=2 err=0", e == 0, "err=%s" % e)
    time.sleep(0.2)
    check("S", "原 ID=1 不再应答", not d.ping(1), "")
    d.id = 2
    check("S", "新 ID=2 应答 PING", d.ping(2), "")
    check("S", "读回 ID(7)=2", rd(d, 7, 1) == 2, "读到 %s" % rd(d, 7, 1))
    e = d.write(7, [1])
    check("S", "写回 ID(7)=1 err=0", e == 0, "err=%s" % e)
    d.id = 1
    time.sleep(0.2)
    check("S", "恢复后 ID=1 应答 PING", d.ping(1), "")
    check("S", "恢复后 ID=2 不应答", not d.ping(2), "")
    time.sleep(0.3)
    # Secondary ID(12): 按 XL330 语义
    e = d.write(12, [2])
    check("S", "写 SecondaryID(12)=2 err=0", e == 0, "err=%s" % e)
    time.sleep(0.1)
    check("S", "主 ID=1 仍应答 PING", d.ping(1), "")
    check("S", "Secondary ID=2 不回状态包(PING)", not d.ping(2), "")
    p, _ = d.xfer(frame(2, 0x02, bytes([7, 0, 1, 0])), 0.15, expect_id=2)
    check("S", "Secondary ID 不回状态包(READ)", p is None, "")
    # 副 ID 可以写 RAM，但不回状态包
    d.write(65, [0]); time.sleep(0.05)
    p, _ = d.xfer(frame(2, 0x03, bytes([65, 0, 1])), 0.15, expect_id=2)
    v = rd(d, 65, 1)
    check("S", "Secondary ID 写 RAM 不回状态包", p is None, "")
    check("S", "Secondary ID 写 RAM 实际生效(LED=1)", v == 1, "读到 %s" % v)
    d.write(65, [0]); time.sleep(0.05)
    # 副 ID 不能写 EEPROM
    before = rd(d, 31, 1)
    p, _ = d.xfer(frame(2, 0x03, bytes([31, 0, 71])), 0.15, expect_id=2)
    after = rd(d, 31, 1)
    check("S", "Secondary ID 不能写 EEPROM(TempLimit 不变)",
          p is None and before == after,
          "应答=%s before=%s after=%s" % (p is not None, before, after))
    wr(d, 31, 70, 1)
    # 253/254/255 都是合法的关闭值
    for val in (253, 254, 255):
        e = d.write(12, [val]); time.sleep(0.05)
        rb = rd(d, 12, 1)
        check("S", "SecondaryID(12)=%d 可写并读回" % val,
              e == 0 and rb == val, "err=%s 读到 %s" % (e, rb))
        check("S", "SecondaryID=%d 时主 ID 仍应答" % val, d.ping(1), "")
        # 旧的副 ID2 必须不再生效
        d.write(65, [0]); time.sleep(0.05)
        p, _ = d.xfer(frame(2, 0x03, bytes([65, 0, 1])), 0.15, expect_id=2)
        check("S", "SecondaryID=%d 后旧副 ID=2 不执行" % val,
              p is None and rd(d, 65, 1) == 0,
              "应答=%s LED=%s" % (p is not None, rd(d, 65, 1)))
        # 253/255 本身也不能作为副 ID 生效；254 是广播 ID，不能这样测
        if val in (253, 255):
            d.write(65, [0]); time.sleep(0.05)
            p, _ = d.xfer(frame(val, 0x03, bytes([65, 0, 1])), 0.15, expect_id=val)
            check("S", "SecondaryID=%d 本身不执行副 ID 指令" % val,
                  p is None and rd(d, 65, 1) == 0,
                  "应答=%s LED=%s" % (p is not None, rd(d, 65, 1)))
        d.write(65, [0]); time.sleep(0.05)
    # Baud Rate(8): 3=1Mbps，6=4Mbps
    e = d.write(8, [3])
    check("S", "写 BaudRate(8)=3(1Mbps) err=0", e == 0, "err=%s" % e)
    time.sleep(0.2)
    d.reopen(1000000)
    time.sleep(0.1)
    ok1m = d.ping()
    check("S", "1Mbps 下 PING 正常", ok1m, "")
    if not ok1m:
        found = find_baud(d)
        check("S", "1Mbps 失败后自动扫描", found == 1000000, "扫描到 %s" % found)
    e = d.write(8, [6])
    check("S", "写 BaudRate(8)=6(4Mbps) err=0", e == 0, "err=%s" % e)
    time.sleep(0.2)
    d.reopen(4000000)
    time.sleep(0.1)
    check("S", "恢复 4Mbps 后 PING 正常", d.ping(), "")

def final_cleanup(d):
    print("\n=== 最终清理: FACTORY_RESET ===")
    d.write(64, [0]); time.sleep(0.15)
    d.write(11, [3]); time.sleep(0.15)
    d.write(64, [0]); time.sleep(0.15)
    p, _ = d.xfer(frame(d.id, 0x06, b"\xFF"), 0.3)
    check("Z", "FACTORY_RESET 应答 err=0",
          p is not None and p[8] == 0, "err=%s" % (p[8] if p else "无应答"))
    cyc = wait_reboot_cycle(d, 6.0)
    check("Z", "FACTORY_RESET 后自动重启", cyc is not None, "")
    if not d.ping():
        check("Z", "最终清理后设备在线", False, "PING 无应答")
        return
    check("Z", "最终清理后 ID=1", rd(d, 7, 1) == 1, "读到 %s" % rd(d, 7, 1))
    check("Z", "最终清理后 OpMode=3", rd(d, 11, 1) == 3, "读到 %s" % rd(d, 11, 1))
    check("Z", "最终清理后 TorqueEnable=0", rd(d, 64, 1) == 0, "读到 %s" % rd(d, 64, 1))
    check("Z", "最终清理后 TempLimit=70", rd(d, 31, 1) == 70, "读到 %s" % rd(d, 31, 1))
    check("Z", "最终清理后 PosP=800", rd(d, 84, 2) == 800, "读到 %s" % rd(d, 84, 2))

def test_voltage_startup(d):
    """上电时不能把滤波初值 8.0V 当成真实电压误报过压。

    仅当现场母线在 6.0~7.0V（与用户实际使用范围一致）时执行：
    先写 MaxVoltageLimit=7.0V、MinVoltageLimit=6.0V，再 REBOOT，
    在不使能扭矩的情况下确认 Hardware Error bit0 没有重新置位。
    """
    print("\n=== Y3 上电电压保护不误报 ===")
    d.write(64, [0]); time.sleep(0.15)

    startup = rd(d, 60, 1)
    if startup != 0:
        skip("Y3", "上电电压保护不误报",
             "StartupConfig=%s，上电会自动使能扭矩，跳过" % startup)
        return

    v_now = rd(d, 144, 2)
    if v_now is None:
        check("Y3", "启动测试前可读母线电压", False, "读电压失败")
        return
    if not (60 <= v_now <= 70):
        skip("Y3", "上电电压保护不误报",
             "当前母线 %.1fV 不在 6.0~7.0V，跳过" % (v_now / 10.0))
        return

    max0 = rd(d, 32, 2)
    min0 = rd(d, 34, 2)
    sh0  = rd(d, 63, 1)
    if max0 is None or min0 is None or sh0 is None:
        check("Y3", "启动测试前可读限值/Shutdown", False,
              "max=%s min=%s shutdown=%s" % (max0, min0, sh0))
        return

    check("Y3", "写入 MaxVoltageLimit=70", wr(d, 32, 70, 2) == 0, "")
    check("Y3", "写入 MinVoltageLimit=60", wr(d, 34, 60, 2) == 0, "")
    if (sh0 & 1) == 0:
        d.write(63, [sh0 | 1])
    time.sleep(0.7)                    # 等配置落盘，REBOOT 才会重新加载

    p, _ = d.xfer(frame(d.id, 0x08), 0.3)     # REBOOT
    check("Y3", "REBOOT 有应答", p is not None and p[8] == 0,
          "err=%s" % (p[8] if p else "无应答"))
    time.sleep(2.5)                    # Bootloader 救援窗口 500ms + App 启动

    if not d.ping():
        check("Y3", "REBOOT 后设备在线", False, "PING 无应答")
    else:
        hw = rd(d, 70, 1)
        vv = rd(d, 144, 2)
        check("Y3", "上电后无输入电压错误 bit0",
              hw is not None and (hw & 1) == 0,
              "HWErr=%s Volt=%s" % (hw, vv))
        check("Y3", "上电后电压读数在测试范围内",
              vv is not None and 60 <= vv <= 70, "Volt=%s" % vv)

    # 恢复测试前的限值/Shutdown；最终清理还会 FACTORY_RESET。
    wr(d, 32, max0, 2)
    wr(d, 34, min0, 2)
    d.write(63, [sh0])
    time.sleep(0.7)

def test_backup_restore(d):
    """B2: Control Table Backup(0x20) / Startup Configuration RAM Restore。"""
    print("\n=== B2 控制表备份 / 上电 RAM 恢复 / Restore EEPROM ===")
    d.write(64, [0]); time.sleep(0.15)
    d.write(11, [3]); time.sleep(0.3)          # 位置模式，便于安全地上力矩
    d.write(60, [0]); time.sleep(0.7)          # 备份快照里 StartupConfig=0

    base_temp = rd(d, 31, 1)
    base_cur  = rd(d, 38, 2)
    check("B2", "读取备份前 EEPROM 基线", base_temp is not None and base_cur is not None,
          "temp=%s cur=%s" % (base_temp, base_cur))

    vals_a = {
        78: 2500, 84: 600, 90: 50, 108: 100, 168: 225,
        149: 55, 156: 1500, 158: 5500, 160: 800,
    }
    vals_b = {
        78: 2600, 84: 700, 90: 60, 108: 120, 168: 226,
        149: 60, 156: 1600, 158: 5600, 160: 700,
    }
    defaults = {
        78: 3000, 84: 800, 90: 0, 108: 0, 168: 224,
        149: 70, 156: 2000, 158: 6000, 160: 400,
    }
    sizes = {108: 4, 149: 1}

    def put(vals):
        bad = 0
        for a, v in vals.items():
            e = wr(d, a, v, sizes.get(a, 2))
            if e != 0:
                bad += 1
        return bad

    def get():
        return {a: rd(d, a, sizes.get(a, 2)) for a in vals_a}

    def reboot_and_wait():
        p, _ = d.xfer(frame(d.id, 0x08), 0.3)
        time.sleep(2.5)
        return p is not None and p[8] == 0 and d.ping()

    # 错误固定值必须被拒绝。
    p, _ = d.xfer(frame(d.id, 0x20, b"\x01CTRM"), 0.8)
    check("B2", "0x20 错误固定值返回 DATA_RANGE",
          p is not None and p[8] == 4, "resp=%s" % (p[8] if p else "无应答"))

    check("B2", "写入备份用非默认 RAM 值", put(vals_a) == 0, "")
    p, _ = d.xfer(frame(d.id, 0x20, b"\x01CTRL"), 0.8)
    check("B2", "0x20 P1=1 备份成功",
          p is not None and p[8] == 0, "resp=%s" % (p[8] if p else "无应答"))
    check("B2", "备份后 Backup Ready(147)=1", rd(d, 147, 1) == 1,
          "读到 %s" % rd(d, 147, 1))

    check("B2", "写入备份后要覆盖的 RAM 值", put(vals_b) == 0, "")
    check("B2", "覆盖值读回", get() == vals_b, "读到 %s" % get())

    # 60=2：只恢复 RAM，不使能。
    d.write(60, [2]); time.sleep(0.8)
    check("B2", "60=2 REBOOT 后在线", reboot_and_wait(), "")
    check("B2", "60=2 RAM 从备份恢复", get() == vals_a, "读到 %s" % get())
    check("B2", "60=2 不自动使能", rd(d, 64, 1) == 0, "读到 %s" % rd(d, 64, 1))

    # 60=3：恢复 RAM 并使能；位置模式目标对齐当前位置，安全。
    d.write(60, [3]); time.sleep(0.8)
    check("B2", "60=3 REBOOT 后在线", reboot_and_wait(), "")
    check("B2", "60=3 自动使能", rd(d, 64, 1) == 1, "读到 %s" % rd(d, 64, 1))
    check("B2", "60=3 RAM 仍从备份恢复", get() == vals_a, "读到 %s" % get())
    d.write(64, [0]); time.sleep(0.1)

    # 60=1：不恢复 RAM，只使能；RAM 应为固件/模式默认值。
    d.write(60, [1]); time.sleep(0.8)
    check("B2", "60=1 REBOOT 后在线", reboot_and_wait(), "")
    check("B2", "60=1 自动使能", rd(d, 64, 1) == 1, "读到 %s" % rd(d, 64, 1))
    check("B2", "60=1 不恢复备份 RAM", get() == defaults, "读到 %s" % get())
    d.write(64, [0]); time.sleep(0.1)

    d.write(60, [0]); time.sleep(0.8)
    check("B2", "60=0 REBOOT 后在线", reboot_and_wait(), "")
    check("B2", "60=0 不使能", rd(d, 64, 1) == 0, "读到 %s" % rd(d, 64, 1))

    # P1=2：恢复 EEPROM 后自动重启。先改掉 TempLimit，并置 60=2 以便验证
    # 恢复后的 60 回到快照中的 0。
    diff_temp = (base_temp + 1) if base_temp < 100 else (base_temp - 1)
    check("B2", "制造 EEPROM 差异", wr(d, 31, diff_temp, 1) == 0, "")
    d.write(60, [2]); time.sleep(0.8)
    p, _ = d.xfer(frame(d.id, 0x20, b"\x02CTRL"), 1.0)
    check("B2", "0x20 P1=2 恢复 EEPROM 应答成功",
          p is not None and p[8] == 0, "resp=%s" % (p[8] if p else "无应答"))
    cyc = wait_reboot_cycle(d, 6.0)
    check("B2", "Restore EEPROM 后自动重启", cyc is not None, "")
    if d.ping():
        check("B2", "Restore EEPROM 恢复 TempLimit",
              rd(d, 31, 1) == base_temp,
              "期望=%s 读到=%s" % (base_temp, rd(d, 31, 1)))
        check("B2", "Restore EEPROM 恢复 StartupConfig=0",
              rd(d, 60, 1) == 0, "读到 %s" % rd(d, 60, 1))
        check("B2", "Restore EEPROM 恢复 CurrentLimit",
              rd(d, 38, 2) == base_cur, "期望=%s 读到=%s" % (base_cur, rd(d, 38, 2)))
    else:
        check("B2", "Restore EEPROM 后在线", False, "PING 无应答")

    # Factory Reset 不擦除备份页，之后还能用备份恢复 EEPROM。
    p, _ = d.xfer(frame(d.id, 0x06, b"\x02"), 0.3)
    check("B2", "FACTORY_RESET 0x02 应答成功",
          p is not None and p[8] == 0, "resp=%s" % (p[8] if p else "无应答"))
    cyc = wait_reboot_cycle(d, 6.0)
    check("B2", "FACTORY_RESET 后自动重启", cyc is not None, "")
    if d.ping():
        check("B2", "FACTORY_RESET 后 Backup Ready 仍为 1",
              rd(d, 147, 1) == 1, "读到 %s" % rd(d, 147, 1))
        check("B2", "FACTORY_RESET 确实清掉 EEPROM",
              rd(d, 31, 1) == 70, "TempLimit=%s" % rd(d, 31, 1))
        p, _ = d.xfer(frame(d.id, 0x20, b"\x02CTRL"), 1.0)
        check("B2", "FACTORY_RESET 后 Restore EEPROM 成功",
              p is not None and p[8] == 0, "resp=%s" % (p[8] if p else "无应答"))
        cyc = wait_reboot_cycle(d, 6.0)
        check("B2", "FACTORY_RESET 后 Restore EEPROM 自动重启", cyc is not None, "")
        if d.ping():
            check("B2", "FACTORY_RESET 后从备份恢复 TempLimit",
                  rd(d, 31, 1) == base_temp,
                  "期望=%s 读到=%s" % (base_temp, rd(d, 31, 1)))
    else:
        check("B2", "FACTORY_RESET 后在线", False, "PING 无应答")

    d.write(60, [0]); time.sleep(0.2)

def test_factory_reset_options(d):
    print("\n=== P2 FACTORY_RESET 0x01/0x02/广播保护 ===")
    d.write(64, [0]); time.sleep(0.15)

    def to_link(new_id, baud_idx, baud_value):
        d.write(64, [0]); time.sleep(0.05)
        e1 = d.write(7, [new_id])
        d.id = new_id
        time.sleep(0.1)
        e2 = d.write(8, [baud_idx])
        time.sleep(0.2)
        d.reopen(baud_value)
        time.sleep(0.1)
        return e1, e2

    # 广播 ID + 0xFF 必须不执行。
    wr(d, 104, 123, 4, signed=True)
    time.sleep(0.05)
    p, _ = d.xfer(frame(0xFE, 0x06, b"\xFF"), 0.2)
    check("P", "广播 FACTORY_RESET(0xFF) 无应答", p is None, "")
    time.sleep(2.0)
    gv = rd(d, 104, 4, signed=True)
    check("P", "广播 FACTORY_RESET(0xFF) 未执行(GoalVelocity 仍 123)",
          gv == 123 and d.ping(), "读到 %s" % gv)
    wr(d, 104, 0, 4, signed=True)

    # 0x01: 保留 ID，其他(含 Baud)复位
    e1, e2 = to_link(2, 3, 1000000)
    check("P", "0x01 准备: 切到 ID=2/1Mbps",
          e1 == 0 and e2 == 0 and d.ping(2), "")
    d.write(64, [0])
    wr(d, 31, 71, 1)
    wr(d, 104, 123, 4, signed=True)
    time.sleep(0.1)
    p, _ = d.xfer(frame(2, 0x06, b"\x01"), 0.3)
    check("P", "FACTORY_RESET(0x01) 应答 err=0",
          p is not None and p[8] == 0, "err=%s" % (p[8] if p else "无应答"))
    time.sleep(3.0)
    d.reopen(4000000); time.sleep(0.1)
    check("P", "0x01 重启后在线(ID=2/4Mbps)", d.ping(2), "")
    check("P", "0x01 保留 ID=2", rd(d, 7, 1) == 2, "读到 %s" % rd(d, 7, 1))
    check("P", "0x01 复位 Baud=6(4Mbps)", rd(d, 8, 1) == 6, "读到 %s" % rd(d, 8, 1))
    check("P", "0x01 复位 TempLimit=70", rd(d, 31, 1) == 70, "读到 %s" % rd(d, 31, 1))
    check("P", "0x01 重启清除 GoalVelocity", rd(d, 104, 4, signed=True) == 0,
          "读到 %s" % rd(d, 104, 4, signed=True))

    # 清理: 用 0xFF 恢复 ID1/4Mbps
    p, _ = d.xfer(frame(2, 0x06, b"\xFF"), 0.3)
    check("P", "0x01 后清理 FACTORY_RESET(0xFF) 应答 err=0",
          p is not None and p[8] == 0, "err=%s" % (p[8] if p else "无应答"))
    time.sleep(3.0)
    d.reopen(4000000); time.sleep(0.1)
    d.id = 1
    check("P", "0x01 后清理恢复 ID=1/4Mbps", d.ping(), "")

    # 0x02: 保留 ID 和 Baud，其他复位
    e1, e2 = to_link(2, 3, 1000000)
    check("P", "0x02 准备: 切到 ID=2/1Mbps",
          e1 == 0 and e2 == 0 and d.ping(2), "")
    d.write(64, [0])
    wr(d, 31, 71, 1)
    wr(d, 104, 123, 4, signed=True)
    time.sleep(0.1)
    p, _ = d.xfer(frame(2, 0x06, b"\x02"), 0.3)
    check("P", "FACTORY_RESET(0x02) 应答 err=0",
          p is not None and p[8] == 0, "err=%s" % (p[8] if p else "无应答"))
    time.sleep(3.0)
    d.reopen(1000000); time.sleep(0.1)
    check("P", "0x02 重启后在线(ID=2/1Mbps)", d.ping(2), "")
    check("P", "0x02 保留 ID=2", rd(d, 7, 1) == 2, "读到 %s" % rd(d, 7, 1))
    check("P", "0x02 保留 Baud=3(1Mbps)", rd(d, 8, 1) == 3, "读到 %s" % rd(d, 8, 1))
    check("P", "0x02 复位 TempLimit=70", rd(d, 31, 1) == 70, "读到 %s" % rd(d, 31, 1))
    check("P", "0x02 重启清除 GoalVelocity", rd(d, 104, 4, signed=True) == 0,
          "读到 %s" % rd(d, 104, 4, signed=True))

    # 清理: 用 0xFF 从非默认 Baud/ID 恢复全默认
    p, _ = d.xfer(frame(2, 0x06, b"\xFF"), 0.3)
    check("P", "0x02 后清理 FACTORY_RESET(0xFF) 应答 err=0",
          p is not None and p[8] == 0, "err=%s" % (p[8] if p else "无应答"))
    time.sleep(3.0)
    d.reopen(4000000); time.sleep(0.1)
    d.id = 1
    check("P", "0x02 后清理恢复 ID=1/4Mbps", d.ping(), "")
    check("P", "0x02 后清理复位 Baud=6", rd(d, 8, 1) == 6, "读到 %s" % rd(d, 8, 1))

# ---------------- 主流程 ----------------
def main():
    fd = open_port()
    d = Dev(fd)
    if not d.ping():
        print("PING 无应答，退出")
        return 1
    reset_state(d)

    print("\n=== A 识别信息 (只读) ===")
    model = d.read(0, 2)
    check("A", "Model Number(0) == 1200", model == 1200, "读到 %s" % model)
    info = d.read(2, 4)
    check("A", "Model Information(2) == 996(项目标识)", info == 996,
          "读到 %s" % info)
    ver = d.read(6, 1)
    check("A", "Firmware Version(6) == 编译常量版本",
          EXPECTED_FW_VERSION is not None and ver == EXPECTED_FW_VERSION,
          "读到 %s，期望 %s" % (ver, EXPECTED_FW_VERSION))
    proto = d.read(13, 1)
    check("A", "Protocol Type(13) == 2", proto == 2, "读到 %s" % proto)
    pb, _ = d.xfer(frame(0xFE, 0x01), 0.15)
    check("A", "广播 PING 用本机 ID 应答",
          pb is not None and pb[4] == 1 and
          (pb[9] | (pb[10] << 8)) == 1200 and ver is not None and pb[11] == ver,
          "id/model/fw=%s" % ((None if pb is None else
                               (pb[4], pb[9] | (pb[10] << 8), pb[11])),))
    pbad, _ = d.xfer(frame(2, 0x01), 0.15)
    check("A", "其他 ID PING 不应答", pbad is None, "")

    print("\n=== B 默认值 (只读) ===")
    exp = {7: 1, 8: 6, 9: 250, 10: 0, 11: 3, 12: 255, 20: 0, 24: 13,
           31: 70, 32: 85, 34: 60, 36: 885, 38: 2200, 44: 1000, 48: 4095,
           52: 0, 60: 0, 62: 0, 63: 53,
           64: 0, 65: 0, 68: 2, 69: 0, 70: 0,
           76: 600, 78: 3000, 80: 50, 82: 200, 84: 800, 88: 0, 90: 0,
           98: 0, 100: 885, 102: 2200, 104: 0, 108: 0, 112: 0}
    names = {7: "ID", 8: "Baud", 9: "RDT", 10: "DriveMode", 11: "OpMode",
             12: "SecondaryID", 20: "HomingOffset", 24: "MovingThr",
             31: "TempLimit", 32: "MaxVolt", 34: "MinVolt", 36: "PWMLimit",
             38: "CurLimit", 44: "VelLimit", 48: "MaxPos", 52: "MinPos",
             60: "StartupCfg", 62: "PWMSlope", 63: "Shutdown",
             64: "TorqueEnable", 65: "LED", 68: "StatusReturn", 69: "Registered",
             70: "HWError", 76: "VelI", 78: "VelP", 80: "PosD", 82: "PosI",
             84: "PosP", 88: "FF2", 90: "FF1", 98: "BusWatchdog",
             100: "GoalPWM", 102: "GoalCurrent", 104: "GoalVelocity",
             108: "ProfileAcc", 112: "ProfileVel"}
    sizes = {20: 4, 24: 4, 44: 4, 48: 4, 52: 4, 32: 2, 34: 2, 36: 2,
             38: 2, 76: 2, 78: 2, 80: 2, 82: 2, 84: 2, 88: 2, 90: 2,
             100: 2, 102: 2, 104: 4, 108: 4, 112: 4}
    # 官方默认: Indirect Address 1..28 = 224..251, Indirect Data 1..28 = 0
    for k in range(28):
        a = 168 + 2 * k
        x = 224 + k
        exp[a] = 224 + k; names[a] = "IndAddr%d" % (k + 1); sizes[a] = 2
        exp[x] = 0;       names[x] = "IndData%d" % (k + 1)
    for a in sorted(exp):
        v = d.read(a, sizes.get(a, 1))
        check("B", "%s(%d) == %d" % (names[a], a, exp[a]), v == exp[a], "读到 %s" % v)

    print("\n=== F Present 量程合理性 ===")
    pp = d.read(132, 4, signed=True)
    check("F", "Present Position(132) 在 -4000000~4000000", pp is not None and abs(pp) < 4000000, "读到 %s" % pp)
    pv = d.read(128, 4, signed=True)
    check("F", "Present Velocity(128) |值| < 2000", pv is not None and abs(pv) < 2000, "读到 %s (%.1f rpm)" % (pv, (pv or 0) * 0.229))
    pc = d.read(126, 2, signed=True)
    check("F", "Present Current(126) |值| < 3000", pc is not None and abs(pc) < 3000, "读到 %s mA" % pc)
    vol = d.read(144, 2)
    check("F", "Present Voltage(144) 在 300~100 (0.1V)", vol is not None and 30 <= vol <= 100, "读到 %s (%.1fV)" % (vol, (vol or 0) / 10.0))
    tmp = d.read(146, 1)
    check("F", "Present Temperature(146) 在 0~100", tmp is not None and 0 <= tmp <= 100, "读到 %s C" % tmp)
    bk = d.read(147, 1)
    check("F", "Backup Ready(147) 可读", bk is not None, "读到 %s" % bk)

    print("\n=== G Realtime Tick(120) ===")
    t1 = d.read(120, 2)
    w1 = time.time()
    time.sleep(1.0)
    t2 = d.read(120, 2)
    w2 = time.time()
    if t1 is not None and t2 is not None:
        dt = (t2 - t1) & 0xFFFF
        if dt > 32767:
            dt -= 65536
        check("G", "Tick 差值 ≈ 墙钟 (1ms 单位)", abs(dt - (w2 - w1) * 1000) < 100,
              "tick %d ms vs 墙钟 %.0f ms" % (dt, (w2 - w1) * 1000))
        check("G", "Tick 在 0~32767", 0 <= t2 <= 32767, "读到 %d" % t2)
    else:
        check("G", "Realtime Tick 可读", False, "读失败")

    print("\n=== H Moving(122) ===")
    mv_still = d.read(122, 1)
    check("H", "静止时 Moving == 0", mv_still == 0, "读到 %s" % mv_still)

    print("\n=== C ROM Lock ===")
    d.write(64, [1]); time.sleep(0.15)
    e = d.write(9, [200])
    check("C", "Torque=1 写 ReturnDelay(9) 返回 err=7", e == 7, "err=%s" % e)
    e2 = d.write(84, [0xE8, 0x03])
    check("C", "Torque=1 写 PosP(84) 应成功", e2 == 0, "err=%s" % e2)
    d.write(64, [0]); time.sleep(0.15)

    print("\n=== D RAM 区读写 ===")
    d.write(84, [0xD2, 0x04])          # 1234
    time.sleep(0.1)
    v = d.read(84, 2)
    check("D", "PosP(84) 写 1234 读回一致", v == 1234, "读到 %s" % v)
    d.write(84, [0x20, 0x03])          # 恢复默认 800
    time.sleep(0.1)
    v = d.read(84, 2)
    check("D", "PosP(84) 恢复默认 800", v == 800, "读到 %s" % v)

    # 其余 RAM 可写寄存器逐项写→读→恢复默认(只在 Torque=0 下进行)
    ram_cases = [
        (76, 2, 700, 600, "VelI"), (78, 2, 3100, 3000, "VelP"),
        (80, 2, 60, 50, "PosD"), (82, 2, 210, 200, "PosI"),
        (84, 2, 810, 800, "PosP"), (88, 2, 10, 0, "FF2"),
        (90, 2, 20, 0, "FF1"), (108, 4, 100, 0, "ProfileAcc"),
        (112, 4, 100, 0, "ProfileVel"), (100, 2, 300, 885, "GoalPWM"),
        (102, 2, 500, 2200, "GoalCurrent"),
        (104, 4, 100, 0, "GoalVelocity"),
    ]
    for addr, n, testval, dflt, label in ram_cases:
        wr(d, addr, testval, n)
        time.sleep(0.02)
        got = rd(d, addr, n)
        check("D", "%s(%d) 写 %d 读回一致" % (label, addr, testval),
              got == testval, "读到 %s" % got)
        wr(d, addr, dflt, n)
        time.sleep(0.02)
        got = rd(d, addr, n)
        check("D", "%s(%d) 恢复默认 %d" % (label, addr, dflt),
              got == dflt, "读到 %s" % got)

    print("\n=== E 位置模式运动 ===")
    d.write(11, [3]); time.sleep(0.15)
    cur = settle(d)
    tgt = 2000
    if cur is not None and abs(cur - tgt) < 30:
        tgt = 2600 if cur < 2000 else 1400
    d.write(64, [1]); time.sleep(0.15)
    ok, ms = goto(d, tgt)
    check("E", "写 Goal Position 后到位(±12)", ok, "目标 %d 用时 %s" % (tgt, ("%.0f ms" % ms) if ms else "超时"))
    settle(d)                                   # 先等位置稳定
    time.sleep(0.15)
    mv = d.read(122, 1)
    check("H", "运动结束后 Moving == 0", mv == 0, "读到 %s" % mv)

    print("\n=== I 速度模式 ===")
    d.write(64, [0]); time.sleep(0.15)
    d.write(11, [1]); time.sleep(0.2)
    d.write(104, [240 & 0xFF, 0, 0, 0])
    d.write(64, [1]); time.sleep(0.6)
    sp = d.read(128, 4, signed=True)
    check("I", "速度模式 GoalVel=240 -> 转速 >10rpm", sp is not None and abs(sp) * 0.229 > 10,
          "%.1f rpm" % ((sp or 0) * 0.229))
    d.write(64, [0]); time.sleep(0.2)

    print("\n=== J 电流模式 ===")
    d.write(11, [0]); time.sleep(0.2)
    # 切到电流模式时 Goal Current 会复位为 Current Limit。扭矩仍关闭时
    # 不应因为命令值等于限值而提前累计过载，否则后面使能会被 OL 拒绝。
    time.sleep(1.2)
    hw = d.read(70, 1)
    check("J", "电流模式 Torque=0 1.4s 不误报 OL",
          hw is not None and (hw & 0x20) == 0,
          "hw=0x%02X" % (hw or 0))
    d.write(102, [0x2C, 0x01])         # 300 mA
    d.write(64, [1]); time.sleep(0.5)
    cu = d.read(126, 2, signed=True)
    check("J", "电流模式 GoalCur=300 -> 电流 >50mA", cu is not None and abs(cu) > 50, "%s mA" % cu)
    time.sleep(1.0)
    hw = d.read(70, 1)
    check("J", "电流模式 300mA 持续 1s 不误报 OL",
          hw is not None and (hw & 0x20) == 0,
          "hw=0x%02X" % (hw or 0))
    d.write(64, [0]); time.sleep(0.15)
    d.write(102, [0x98, 0x08]); time.sleep(0.1)

    print("\n=== K PWM 模式 ===")
    d.write(64, [0]); time.sleep(0.15)
    d.write(11, [16]); time.sleep(0.25)
    _op = d.read(11, 1)
    check("K", "OpMode(11) == 16", _op == 16, "读到 %s" % _op)
    d.write(100, [0x2C, 0x01])              # Goal PWM=300, 扭矩关着写
    time.sleep(0.1)
    check("K", "GoalPWM(100) 回读 300", d.read(100, 2) == 300, "读到 %s" % d.read(100, 2))
    d.write(64, [1]); time.sleep(0.4)
    pwm = d.read(124, 2, signed=True)
    check("K", "扭矩关写目标 -> 使能后有输出", pwm is not None and abs(pwm) > 100, "PresentPWM=%s" % pwm)
    d.write(100, [0xD4, 0xFE]); time.sleep(0.4)     # -300
    pwm2 = d.read(124, 2, signed=True)
    check("K", "负 GoalPWM(-300) 输出为负", pwm2 is not None and pwm2 < -100, "PresentPWM=%s" % pwm2)
    d.write(100, [0, 0]); time.sleep(0.2)
    d.write(64, [0]); time.sleep(0.15)
    d.write(11, [3]); time.sleep(0.2)

    print("\n=== L REG_WRITE + ACTION ===")
    d.write(64, [0]); time.sleep(0.1)
    d.write(11, [3]); time.sleep(0.2)
    cur = settle(d)
    reg = d.read(69, 1)
    check("L", "REG_WRITE 前 RegisteredInstruction(69) == 0",
          reg == 0, "读到 %s" % reg)
    # 关键: 先把 Goal Position 设成当前位置并稳定, 否则使能扭矩时会执行
    # 上一次遗留的 Goal Position 而"自己跑起来"(这是正确行为, 不是 bug)。
    d.write(116, [(cur or 0) & 0xFF, ((cur or 0) >> 8) & 0xFF,
                  ((cur or 0) >> 16) & 0xFF, ((cur or 0) >> 24) & 0xFF])
    time.sleep(0.3)
    cur = settle(d)
    tgt = (cur or 2000) + 200 if (cur or 2000) < 3500 else (cur or 2000) - 200
    p, _ = d.xfer(frame(1, 0x04, bytes([116, 0, tgt & 0xFF, (tgt >> 8) & 0xFF,
                                        (tgt >> 16) & 0xFF, (tgt >> 24) & 0xFF])))
    check("L", "REG_WRITE 应答 err=0", p is not None and p[8] == 0, "err=%s" % (p[8] if p else "无应答"))
    reg = d.read(69, 1)
    check("L", "REG_WRITE 后 RegisteredInstruction(69) == 1",
          reg == 1, "读到 %s" % reg)
    d.write(64, [1]); time.sleep(0.3)
    mid = d.read(132, 4, signed=True)
    check("L", "ACTION 之前不运动", mid is not None and abs(mid - (cur or 0)) < 30, "位置 %s (原 %s)" % (mid, cur))
    p, _ = d.xfer(frame(0xFE, 0x05))
    check("L", "ACTION 广播无应答(正确)", p is None, "")
    time.sleep(0.6)
    end = d.read(132, 4, signed=True)
    check("L", "ACTION 之后到达目标", end is not None and abs(end - tgt) <= 15, "位置 %s 目标 %d" % (end, tgt))
    reg = d.read(69, 1)
    check("L", "ACTION 后 RegisteredInstruction(69) == 0",
          reg == 0, "读到 %s" % reg)
    d.write(64, [0]); time.sleep(0.15)

    print("\n=== M Sync / Bulk ===")
    cur = settle(d)
    tgt = (cur or 2000) + 150 if (cur or 2000) < 3600 else (cur or 2000) - 150
    param = bytes([116, 0, 4, 0]) + bytes([1]) + bytes([tgt & 0xFF, (tgt >> 8) & 0xFF,
                                                         (tgt >> 16) & 0xFF, (tgt >> 24) & 0xFF])
    d.write(64, [1]); time.sleep(0.2)
    p, _ = d.xfer(frame(0xFE, 0x83, param))
    time.sleep(0.5)
    end = d.read(132, 4, signed=True)
    check("M", "Sync Write 生效", end is not None and abs(end - tgt) <= 15, "位置 %s 目标 %d" % (end, tgt))
    # Sync Read
    param = bytes([132, 0, 4, 0]) + bytes([1])
    p, _ = d.xfer(frame(0xFE, 0x82, param))
    sync_pos = None
    if p is not None and len(p) >= 13:
        sync_pos = int.from_bytes(p[9:13], "little", signed=True)
    check("M", "Sync Read 有应答且带 4 字节位置",
          p is not None and len(p) >= 13, "len=%s" % (None if p is None else len(p)))
    pos_now = d.read(132, 4, signed=True)
    check("M", "Sync Read 数据与 PresentPosition 一致",
          sync_pos is not None and pos_now is not None and abs(sync_pos - pos_now) <= 20,
          "sync=%s 读=%s" % (sync_pos, pos_now))

    # Bulk Write: 每个设备不同地址/长度，这里只挂本机
    cur = d.read(132, 4, signed=True) or 2000
    tgt = cur + 200 if cur < 3700 else cur - 200
    bw = bytes([1, 116, 0, 4, 0]) + (tgt & 0xFFFFFFFF).to_bytes(4, "little")
    d.xfer(frame(0xFE, 0x93, bw), 0.05)
    time.sleep(0.5)
    end = d.read(132, 4, signed=True)
    check("M", "Bulk Write 生效", end is not None and abs(end - tgt) <= 20,
          "位置 %s 目标 %d" % (end, tgt))
    # Bulk Read
    br = bytes([1, 132, 0, 4, 0])
    p, _ = d.xfer(frame(0xFE, 0x92, br))
    bulk_pos = None
    if p is not None and len(p) >= 13:
        bulk_pos = int.from_bytes(p[9:13], "little", signed=True)
    pos_now = d.read(132, 4, signed=True)
    check("M", "Bulk Read 有应答且数据一致",
          bulk_pos is not None and pos_now is not None and abs(bulk_pos - pos_now) <= 20,
          "bulk=%s 读=%s" % (bulk_pos, pos_now))
    d.write(64, [0]); time.sleep(0.1)

    print("\n=== N Indirect Address/Data ===")
    d.write(168, [132, 0])             # Indirect Address 1 = 132
    time.sleep(0.15)
    ia = d.read(168, 2)
    check("N", "Indirect Address1(168) == 132", ia == 132, "读到 %s" % ia)
    pp = d.read(132, 4, signed=True)
    id1 = d.read(224, 1)
    check("N", "Indirect Data1(224) == PresentPos 最低字节",
          id1 is not None and pp is not None and id1 == (pp & 0xFF),
          "224=%s, 132低字节=%s" % (id1, None if pp is None else pp & 0xFF))
    # 28 组 Indirect Address/Data 全量映射：把 N 映射到 LED(65)，
    # 通过 Indirect Data N 写 1/0 并读回 LED。这样每个 Address 和 Data
    # 项都会实际走一遍写转发。
    bad = 0
    for k in range(28):
        a = 168 + 2 * k
        x = 224 + k
        if wr(d, a, 65, 2) != 0:
            bad += 1
            continue
        time.sleep(0.005)
        if rd(d, a, 2) != 65:
            bad += 1
            continue
        if wr(d, x, 1, 1) != 0 or rd(d, 65, 1) != 1:
            bad += 1
            continue
        if wr(d, x, 0, 1) != 0 or rd(d, 65, 1) != 0:
            bad += 1
    check("N", "28 组 Indirect Address/Data 全部映射成功", bad == 0,
          "失败项=%d" % bad)
    # 恢复官方默认: Indirect Address 1..28 = 224..251，Indirect Data = 0。
    for k in range(28):
        wr(d, 168 + 2 * k, 224 + k, 2)
    for k in range(28):
        wr(d, 224 + k, 0, 1)
    time.sleep(0.1)

    # 官方默认映射指向各自 Indirect Data，数据区可当普通 RAM 使用。
    bad_ram = 0
    for k in range(28):
        val = (0x80 + k) & 0xFF
        e = wr(d, 224 + k, val, 1)
        got = rd(d, 224 + k, 1)
        if e != 0 or got != val:
            bad_ram += 1
    check("N", "默认自映射时 28 个 Indirect Data 可作普通 RAM",
          bad_ram == 0, "失败项=%d" % bad_ram)
    for k in range(28):
        wr(d, 224 + k, 0, 1)

    # 官方限制 Indirect Address 目标地址为 RAM 区 64~251。
    bad_range = 0
    for badval in (63, 252):
        e = wr(d, 168, badval, 2)
        if e != 6:
            bad_range += 1
    check("N", "Indirect Address 目标 63/252 返回 DATA_LIMIT",
          bad_range == 0, "失败项=%d" % bad_range)
    ok_range = (wr(d, 168, 64, 2) == 0 and rd(d, 168, 2) == 64 and
                wr(d, 168, 251, 2) == 0 and rd(d, 168, 2) == 251)
    check("N", "Indirect Address 目标边界 64/251 可用", ok_range, "")
    wr(d, 168, 224, 2)
    time.sleep(0.1)

    print("\n=== O EEPROM 持久化 + REBOOT ===")
    d.write(64, [0]); time.sleep(0.15)
    e = d.write(62, [50])
    check("O", "写 PWMSlope(62)=50 err=0", e == 0, "err=%s" % e)
    time.sleep(0.6)
    d.write(64, [1]); time.sleep(0.2)
    p, _ = d.xfer(frame(1, 0x08))       # REBOOT
    check("O", "REBOOT 有应答", p is not None, "")
    time.sleep(2.5)
    if not d.ping():
        check("O", "REBOOT 后设备在线", False, "PING 无应答")
    else:
        v = d.read(62, 1)
        check("O", "REBOOT 后 PWMSlope 仍为 50(持久化)", v == 50, "读到 %s" % v)
        tq = d.read(64, 1)
        check("O", "REBOOT 后 Torque Enable 回 0(RAM 清零)", tq == 0, "读到 %s" % tq)

    print("\n=== P FACTORY_RESET ===")
    d.write(64, [0]); time.sleep(0.15)
    # 先改成非默认映射/数据，验证 FACTORY_RESET 会恢复 Indirect 区默认值
    wr(d, 224, 1, 1)                 # 默认自映射下把 Indirect Data1 存成 1
    wr(d, 168, 65, 2)                # Indirect Address1 改为 LED
    wr(d, 104, 123, 4, signed=True)  # RAM 标记: 真正的重启会把它清 0
    time.sleep(0.1)
    p, _ = d.xfer(frame(1, 0x06, b"\xFF"), 0.3)   # 全复位(1 字节)
    check("P", "FACTORY_RESET 应答 err=0",
          p is not None and p[8] == 0, "err=%s" % (p[8] if p else "无应答"))
    cyc = wait_reboot_cycle(d, 6.0)
    off_dur = None if cyc is None else cyc[1]
    check("P", "FACTORY_RESET 后自动重启", cyc is not None,
          "离线窗口=%s" % (None if off_dur is None else "%.2fs" % off_dur))
    check("P", "启动时 LED 4 次闪灯窗口(离线>=0.5s)",
          off_dur is not None and off_dur >= 0.5, "实测=%s" % (None if off_dur is None else "%.2fs" % off_dur))
    if not d.ping():
        check("P", "FACTORY_RESET 后在线", False, "PING 无应答")
    else:
        v = d.read(31, 1)
        check("P", "复位后 TempLimit(31) == 70", v == 70, "读到 %s" % v)
        v = d.read(7, 1)
        check("P", "复位后 ID(7) == 1", v == 1, "读到 %s" % v)
        v = d.read(44, 4)
        check("P", "复位后 VelLimit(44) == 1000", v == 1000, "读到 %s" % v)
        v = d.read(168, 2)
        check("P", "复位后 Indirect Address1(168) == 224",
              v == 224, "读到 %s" % v)
        v = d.read(224, 1)
        check("P", "复位后 Indirect Data1(224) == 0",
              v == 0, "读到 %s" % v)
        v = d.read(104, 4, signed=True)
        check("P", "复位后 GoalVelocity(104) == 0 (RAM 确已重启)",
              v == 0, "读到 %s" % v)

    test_factory_reset_options(d)

    print("\n=== Q Status Return Level(68) ===")
    d.write(68, [0]); time.sleep(0.1)
    d.drain()
    p, _ = d.xfer(frame(1, 0x02, bytes([7, 0, 1, 0])), 0.1)
    check("Q", "Level=0 时 READ 无应答", p is None, "")
    check("Q", "Level=0 时 PING 仍应答", d.ping(1), "")
    # 用原始 WRITE 写回 Level=2(此时 Level=0 不会回包)
    d.xfer(frame(1, 0x03, bytes([68, 0, 2])), 0.05)
    time.sleep(0.15)
    check("Q", "Level=0 时写回 Level=2 后 READ 恢复",
          d.read(7, 1) == 1, "")
    # Level=1: PING/READ 回, WRITE 不回
    d.write(68, [1]); time.sleep(0.1)
    check("Q", "Level=1 时 PING 应答", d.ping(1), "")
    check("Q", "Level=1 时 READ 应答", d.read(7, 1) == 1, "")
    # 用非 Status Return Level 的寄存器(LED=65)测 Level=1 的 WRITE 无应答，
    # 避免这次写入本身把 Level 改成 2 而影响是否回包的判定。
    p, _ = d.xfer(frame(1, 0x03, bytes([65, 0, 1])), 0.1)
    check("Q", "Level=1 时 WRITE 无应答", p is None, "")
    time.sleep(0.15)
    check("Q", "Level=1 时 WRITE 仍执行(LED=1)", d.read(65, 1) == 1, "")
    d.write(65, [0]); time.sleep(0.1)
    # 写回 Level=2(此时 Level=1，所以这次 WRITE 可能无应答；忽略应答)
    d.xfer(frame(1, 0x03, bytes([68, 0, 2])), 0.1)
    time.sleep(0.15)
    check("Q", "Level=1 写回 Level=2 后 READ 恢复", d.read(7, 1) == 1, "")

    print("\n=== R Bus Watchdog(98) ===")
    d.write(64, [1]); time.sleep(0.15)
    e = d.write(98, [10])
    check("R", "写 BusWatchdog(98)=10 err=0", e == 0, "err=%s" % e)
    time.sleep(0.5)
    tq = d.read(64, 1)
    check("R", "超时后 Torque 自动变 0", tq == 0, "读到 %s" % tq)
    bwd = d.read(98, 1)
    check("R", "超时后 BusWatchdog(98) == -1 (0xFF)", bwd == 0xFF,
          "读到 0x%02X" % (bwd or 0))
    eg = d.write(116, [0x00, 0x08, 0, 0])
    check("R", "超时后写 GoalPosition 返回 DATA_RANGE(4)", eg == 4, "err=%s" % eg)
    d.write(98, [0]); time.sleep(0.15)
    check("R", "写 98=0 后 GoalPosition 恢复可写", d.write(116, [0x00, 0x08, 0, 0]) == 0, "")

    test_eeprom_rw(d)
    test_position_limits(d)
    test_profile_move(d)
    test_velocity_limit(d)
    test_velocity_mode_clamp(d)
    test_modes45(d)
    test_drive_led_startup(d)
    test_goal_update_modes(d)
    test_goal_limit_guards(d)
    test_mode_safe_defaults(d)
    test_drive_direction(d)
    test_flash_log(d)
    test_identity(d)
    test_custom_regs(d)
    test_write_transactions(d)
    test_voltage_startup(d)
    test_backup_restore(d)
    final_cleanup(d)

    print("\n=== 保护动作类测试(本轮按要求跳过) ===")
    for name in (
        "过流/过载保护(bit5, 1s 去抖)",
        "过温保护(bit2, 200ms 去抖)",
        "过压/欠压保护(bit0, 50ms 去抖)",
        "Shutdown(63) 掩码停机行为",
        "Hardware Error / Alert(bit7) 错误状态",
        "Current Limit(38)/PWM Limit(36) 保护触发",
    ):
        skip("V", name, "本轮先不测保护动作")

    print("\n=== 结果汇总 ===")
    print("  FAIL: %d   SKIP: %d" % (len(FAILS), len(SKIPS)))
    for g, n, dt in FAILS:
        print("    FAIL %-4s %-42s %s" % (g, n, dt))
    os.close(fd)
    return 0 if not FAILS else 2

if __name__ == "__main__":
    sys.exit(main())

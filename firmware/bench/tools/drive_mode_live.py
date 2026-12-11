#!/usr/bin/env python3
"""Terminal demo screen: who drives the car right now? (drive_mode_demo bench sketch)

  python3 firmware/bench/tools/drive_mode_live.py                 # first /dev/ttyACM*, full-screen view
  python3 firmware/bench/tools/drive_mode_live.py --port /dev/ttyACM1
  python3 firmware/bench/tools/drive_mode_live.py --demo          # no Teensy: built-in simulator
  python3 firmware/bench/tools/drive_mode_live.py --plain         # no curses: one line per change + events
  python3 firmware/bench/tools/drive_mode_live.py --plain --demo  # same, simulator
  python3 firmware/bench/tools/drive_mode_live.py --selftest      # parser + mode logic checks, exit 0/1

What it shows (for the TA / professor, in a terminal):
  1. gate LOW  (pin 21)              -> relays K1-K4 at STOCK, the stock ECU drives (car remote / pedals)
  2. gate HIGH + SwA (CH5) high      -> Pololu signal MUX on SLAVE: our FS-i6 transmitter drives (Layer B)
  3. gate HIGH + SwA (CH5) low       -> MUX on MASTER: the Teensy has the wheels (pins 2/3 held at 1500 us)
  4. E-stop sense LOW (pin 20)       -> button pressed (hardware cuts the contactor and the relay coils) OR
                                        the sense wire is open (contactor may still be closed!); either way the
                                        firmware drops the gate (GATE_LOW_AUTO) and keeps it LOW until `g`.

Serial protocol (Teensy -> PC, 115200, newline-terminated ASCII):
  # <free text>                                  boot / info lines
  ST,t_ms,sense,gate,ch1,ch2,ch5,ch6,rc_age_ms,rc_ok,rc_bad,sense_transitions,bounces   every 100 ms
  EV,t_ms,code,text                              SENSE_LOW SENSE_HIGH GATE_HIGH GATE_LOW_CMD GATE_LOW_AUTO
                                                 REFUSED BOUNCE RC_LOST RC_BACK BOOT
PC -> Teensy: single bytes 'g' (gate HIGH, refused while sense LOW) and 'x' (gate LOW).

The SwA side is modelled with the Pololu 2806 default threshold (~1700 us, +-64 us hysteresis):
SLAVE when CH5 > 1764, MASTER when CH5 < 1636, unchanged in between. With no i-BUS signal (no frame yet,
or none for >= 500 ms) the MUX side is shown as UNKNOWN: the Pololu reads SEL from the receiver's CH5 PWM
wire, not from this i-BUS stream, so a dead i-BUS lead says nothing about which side it picked.

The screen only shows state as current while ST lines arrive on the open port (< 1 s old); a lost port or
silence turns the banner into a 'not current' one. EV lines (gate / sense changes) update the view at once.
`g` is only sent after a valid ST from this connection in the last second (the wrong board or another
sketch on the port never gets it); `x` is always sent.

Every raw line is saved with a PC timestamp to ~/mrider_bench_logs/drive_mode_<time>.txt.

Keys:  g = gate HIGH (DBW)   x = gate LOW (stock)   r = show raw lines   q = quit
Quitting sends NOTHING: the gate stays as it is, and the tool says which state it left it in.
With --plain on a terminal, type g / x / q and Enter.
The serial port is used by ONE program at a time: close pio monitor / other tools first.
"""
import argparse
import collections
import datetime as dt
import glob
import locale
import math
import os
import queue
import random
import signal
import sys
import threading
import time
import unicodedata

SLAVE_ABOVE_US = 1764     # Pololu 2806: 1700 us threshold + 64 us hysteresis
MASTER_BELOW_US = 1636    # 1700 us - 64 us
RC_LOST_MS = 500
ST_TIMEOUT_S = 1.0
NO_FRAME_AGE = 65535

EV_TEXT = {
    "SENSE_LOW": ("E-stop 감지 LOW (HIGH→LOW): 버튼 눌림 또는 감지선 끊김", "bad"),
    "SENSE_HIGH": ("E-stop 감지 HIGH (LOW→HIGH): 풀림·코일 전원 복귀 — 게이트는 LOW 유지, DBW로 가려면 g", "ok"),
    "GATE_HIGH": ("게이트 HIGH → DBW (g)", "dbw"),
    "GATE_LOW_CMD": ("게이트 LOW → 순정 (x)", "stock"),
    "GATE_LOW_AUTO": ("게이트 자동 LOW → 순정 (E-stop 감지 LOW)", "bad"),
    "REFUSED": ("g 거부: E-stop 감지 LOW (버튼 눌림 또는 감지선 끊김)", "warn"),
    "BOUNCE": ("접점 바운스: 20 ms 안에 감지가 다시 바뀜", "warn"),
    "RC_LOST": ("i-BUS 프레임 끊김 (500 ms 이상: 수신기 전원·선 또는 송신기) — 신호 MUX 쪽은 화면에서 알 수 없음", "warn"),
    "RC_BACK": ("i-BUS 프레임 다시 들어옴", "ok"),
    "BOOT": ("Teensy 부팅 — 게이트 LOW (순정)", "info"),
}

# EV codes that tell the newest gate / sense level (applied to the view before the next ST arrives)
EV_STATE = {
    "GATE_HIGH": ("gate", 1), "GATE_LOW_CMD": ("gate", 0), "GATE_LOW_AUTO": ("gate", 0), "BOOT": ("gate", 0),
    "SENSE_LOW": ("sense", 0), "SENSE_HIGH": ("sense", 1),
}
ESTOP_LOW_TEXT = "E-STOP 감지 LOW: 버튼 눌림이면 컨택터 끊김·모터 전원 없음 (감지선 끊김일 수도 있음 — 버튼 확인)"


# ============================================================================ text width helpers
def dwidth(s):
    """Display width in terminal cells (Hangul = 2)."""
    w = 0
    for ch in s:
        if unicodedata.combining(ch):
            continue
        w += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return w


def clip(s, width):
    """Cut s so it fits in `width` cells."""
    if width <= 0:
        return ""
    out, w = [], 0
    for ch in s:
        cw = 0 if unicodedata.combining(ch) else (2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1)
        if w + cw > width:
            break
        out.append(ch)
        w += cw
    return "".join(out)


def pad(s, width):
    s = clip(s, width)
    return s + " " * (width - dwidth(s))


# ============================================================================ protocol + model
ST_FIELDS = ("t_ms", "sense", "gate", "ch1", "ch2", "ch5", "ch6", "rc_age", "rc_ok", "rc_bad", "trans", "bounces")


def parse_line(line):
    """('ST', dict) | ('EV', dict) | ('INFO', text) | None for anything else."""
    line = line.strip()
    if line.startswith("#"):
        return ("INFO", line[1:].strip())
    if line.startswith("ST,"):
        p = line.split(",")
        if len(p) != 1 + len(ST_FIELDS):
            return None
        try:
            v = [int(x) for x in p[1:]]
        except ValueError:
            return None
        st = dict(zip(ST_FIELDS, v))
        if st["sense"] not in (0, 1) or st["gate"] not in (0, 1):
            return None
        return ("ST", st)
    if line.startswith("EV,"):
        p = line.split(",", 3)
        if len(p) < 3:
            return None
        try:
            t_ms = int(p[1])
        except ValueError:
            return None
        return ("EV", {"t_ms": t_ms, "code": p[2].strip(), "text": p[3].strip() if len(p) > 3 else ""})
    return None


def swc_position(us):
    if us <= 0:
        return "—"
    if us < 1250:
        return "위"
    if us > 1750:
        return "아래"
    return "가운데"


class Model:
    """Latest Teensy status + the PC-side reading of it (SwA hysteresis, driving authority)."""

    def __init__(self):
        self.st = None
        # Pololu MUX side: True = SLAVE (receiver), False = MASTER (Teensy), None = cannot tell from here
        self.sel_slave = None
        self.rc_state = "none"       # none / ok / lost
        self.key = None
        self.swc = None

    @staticmethod
    def rc_state_of(st):
        if st["ch5"] == 0 or st["rc_age"] >= NO_FRAME_AGE:
            return "none"
        if st["rc_age"] >= RC_LOST_MS:
            return "lost"
        return "ok"

    def update(self, st):
        """Take one ST dict; return derived log messages [(text, kind)]."""
        msgs = []
        first = self.st is None
        self.st = st
        rc = self.rc_state_of(st)
        prev_sel = self.sel_slave
        if rc != "ok":
            # No i-BUS here does not tell the MUX side: SEL is the receiver's CH5 PWM wire, not pin 15.
            self.sel_slave = None
        elif st["ch5"] > SLAVE_ABOVE_US:
            self.sel_slave = True
        elif st["ch5"] < MASTER_BELOW_US:
            self.sel_slave = False
        # in between: keep the previous side (hysteresis); unknown stays unknown
        self.rc_state = rc
        if self.sel_slave != prev_sel and not first:
            if self.sel_slave is True:
                msgs.append((f"[판단] SwA → 송신기 수동 (MUX SLAVE, CH5 {st['ch5']} µs)", "dbw"))
            elif self.sel_slave is False:
                msgs.append((f"[판단] SwA → Teensy (MUX MASTER, CH5 {st['ch5']} µs)", "info"))
            else:
                msgs.append(("[판단] 신호 MUX 쪽 판단 불가: i-BUS 프레임 없음 (SEL은 수신기 CH5 PWM선에서 직접 감)", "warn"))
        swc = swc_position(st["ch6"]) if rc == "ok" else None
        if swc is not None and self.swc is not None and swc != self.swc:
            msgs.append((f"[판단] SwC (CH6) → {swc} ({st['ch6']} µs)", "info"))
        if swc is not None:
            self.swc = swc
        return msgs + self.sync(first)

    def apply_event(self, code):
        """A gate / sense EV is newer than the last ST: apply it to the view now. True if applied."""
        if self.st is None or code not in EV_STATE:
            return False
        field, val = EV_STATE[code]
        st = dict(self.st)
        st[field] = val
        self.st = st
        return True

    def sync(self, first=False):
        """Log the driving authority when the banner changed since the last call."""
        if self.st is None:
            return []
        msgs = []
        b = self.banner()
        key = (b["key"], b["estop"])
        if key != self.key:
            if self.key is not None and self.key[0] == key[0] and self.key[1] and not key[1]:
                msgs.append((f"[판단] E-STOP 감지 HIGH(풀림) — 권한은 그대로 {b['title']} (g 전까지)", b["kind"]))
            else:
                word = "첫 상태" if first else "구동 권한"
                extra = " · E-STOP 감지 LOW" if b["estop"] else ""
                msgs.append((f"[판단] {word} → {b['title']}{extra}", b["kind"]))
            self.key = key
        return msgs

    def banner(self):
        st = self.st
        if st is None:
            return dict(key="NODATA", title="상태 모름 — Teensy 데이터 기다리는 중", kind="info",
                        sub="ST 줄이 아직 없습니다", note="", estop=False, fault=False)
        estop = st["sense"] == 0
        fault = estop and st["gate"] == 1
        note = ""
        if st["gate"] == 0:
            b = dict(key="STOCK", title="순정 ECU 모드 (릴레이 STOCK)", kind="stock",
                     sub="게이트 LOW → 릴레이 K1-K4 STOCK → 모터 ← 순정 ECU (차 리모컨·페달)")
        elif self.sel_slave is True:
            b = dict(key="DBW_RC", title="DBW · 송신기 수동 (Layer B)", kind="dbw",
                     sub="게이트 HIGH → MDDS30 ← 신호 MUX SLAVE ← 수신기 CH1 조향 / CH2 전후진")
        elif self.sel_slave is False:
            b = dict(key="DBW_TEENSY", title="DBW · Teensy 선택 (정지 신호 1500 µs)", kind="teensy",
                     sub="게이트 HIGH → MDDS30 ← 신호 MUX MASTER ← Teensy 핀 2/3 (1500 µs = 정지)")
        else:
            b = dict(key="DBW_UNKNOWN", title="DBW · 신호 MUX 쪽 확인 불가", kind="warn",
                     sub="게이트 HIGH → MDDS30 ← 신호 MUX: 송신기(SLAVE)인지 Teensy 1500 µs(MASTER)인지 여기서 모름")
        if self.rc_state != "ok":
            why = "수신 프레임 없음" if self.rc_state == "none" else "500 ms 이상 끊김"
            note = (f"i-BUS 없음({why}: 수신기 전원·선 또는 송신기) → MUX 쪽 모름. SEL은 수신기 CH5 PWM선: "
                    f"수신기가 살아 있고 SwA HIGH면 송신기가 몰 수 있음, SEL도 없으면 FAILMODE 점퍼 따라 "
                    f"MASTER 또는 출력 LOW")
        elif self.sel_slave is None:
            note = f"SwA(CH5) {st['ch5']} µs가 문턱 사이({MASTER_BELOW_US}–{SLAVE_ABOVE_US}) — MUX 쪽 판단 보류"
        b.update(note=note, estop=estop, fault=fault)
        return b

    def side_text(self, short=False):
        if self.sel_slave is True:
            return "송신기" if short else "송신기 수동 (SLAVE)"
        if self.sel_slave is False:
            return "Teensy" if short else "Teensy (MASTER)"
        return "모름" if short else "확인 불가"

    def status_line(self):
        """One human-readable line (for --plain)."""
        st = self.st
        b = self.banner()
        if st is None:
            return b["title"]
        rc = {"ok": "수신 중", "lost": "끊김", "none": "프레임 없음"}[self.rc_state]
        s = (f"{b['title']} | 게이트 {'HIGH' if st['gate'] else 'LOW'} | "
             f"E-stop 감지 {'HIGH(풀림)' if st['sense'] else 'LOW(눌림 또는 감지선 끊김)'} | i-BUS {rc} | "
             f"SwA {st['ch5']} µs→{self.side_text(short=True)} | "
             f"CH1 {st['ch1']} CH2 {st['ch2']} | SwC {swc_position(st['ch6'])}")
        if b["estop"]:
            s += " | " + ESTOP_LOW_TEXT
        if b["fault"]:
            s += " | 주의: 감지 LOW인데 게이트 HIGH"
        return s

    def plain_key(self):
        st = self.st
        if st is None:
            return None
        q = lambda v: int(round(v / 100.0)) if v else 0
        return (self.banner()["key"], st["gate"], st["sense"], self.rc_state, self.sel_slave,
                q(st["ch1"]), q(st["ch2"]), swc_position(st["ch6"]))


# ============================================================================ sources
class SerialSource:
    """Reader thread on the Teensy USB serial port; reconnects when the port disappears."""

    def __init__(self, port, q):
        self.port_arg, self.q = port, q
        self.ser = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.status = "Teensy 찾는 중…"
        self.connected_at = None
        self.name = port or "/dev/ttyACM*"

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            import serial
        except ImportError:
            self.status = "pyserial 없음: pip install pyserial"
            self.q.put(("STATUS", time.time(), self.status))
            return
        announced = None
        while not self.stop.is_set():
            port = self.port_arg or (sorted(glob.glob("/dev/ttyACM*")) or [None])[0]
            if not port:
                msg = "/dev/ttyACM* 없음 — Teensy USB를 확인하세요 (재연결 대기)"
            else:
                try:
                    ser = serial.Serial(port, 115200, timeout=0.1)
                except Exception as e:
                    ser = None
                    msg = f"{port} 열기 실패: {e} (재시도)"
            if port and ser is not None:
                with self.lock:
                    self.ser = ser
                self.name = port
                self.connected_at = time.time()
                self.status = f"{port} 연결됨"
                self.q.put(("STATUS", time.time(), self.status))
                announced = None
                buf = b""
                try:
                    while not self.stop.is_set():
                        chunk = ser.read(4096)
                        if not chunk:
                            continue
                        now = time.time()
                        buf += chunk
                        while b"\n" in buf:
                            line, buf = buf.split(b"\n", 1)
                            self.q.put(("LINE", now, line.decode("utf-8", errors="replace").rstrip("\r")))
                        if len(buf) > 4096:       # no newline in a long time: not our sketch
                            buf = b""
                except Exception as e:
                    msg = f"{port} 끊김 ({type(e).__name__}) — 재연결 대기 중…"
                finally:
                    with self.lock:
                        self.ser = None
                    self.connected_at = None
                    try:
                        ser.close()
                    except Exception:
                        pass
                if self.stop.is_set():
                    return
            if msg != announced:
                self.status = msg
                self.q.put(("STATUS", time.time(), msg))
                announced = msg
            self.stop.wait(1.0)

    def send(self, byte):
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.write(byte)
                self.ser.flush()
                return True
            except Exception:
                return False

    def close(self):
        self.stop.set()


class Simulator:
    """Fake Teensy that prints the exact protocol, with a scripted demo cycle. g / x act on it."""
    CYCLE_S = 46.0
    ACTIONS = ((4.0, "g"), (23.0, "g"), (30.0, "g"), (37.0, "x"))   # what the 'operator' presses

    def __init__(self, q, realtime=True, seed=1):
        self.q, self.realtime = q, realtime
        self.rng = random.Random(seed)
        self.stop = threading.Event()
        self.cmds = queue.Queue()
        self.status = "데모 시뮬레이터 (Teensy 아님)"
        self.name = "demo"
        self.connected_at = time.time()
        self.ms = 0
        self.sense, self.gate = True, False
        self.last_change = -1000
        self.trans = self.bounces = 0
        self.ch = {1: 0, 2: 0, 5: 0, 6: 0}
        self.rc_ok = self.rc_bad = 0
        self.last_frame = None
        self.rc_lost = False
        self.out = []          # lines produced (non-realtime use)

    # ---- the scripted world
    def world(self, ms):
        cyc = int(ms // (self.CYCLE_S * 1000))
        c = (ms % (self.CYCLE_S * 1000)) / 1000.0
        pressed = 20.0 <= c < 26.0
        if cyc % 2 == 1 and (20.006 <= c < 20.011):
            pressed = False                              # contact bounce on every 2nd press
        rc_present = not (40.0 <= c < 43.0)
        if c < 10.0:
            ch5 = 1000
        elif c < 11.0:
            ch5 = 1000 + 1000 * (c - 10.0)
        elif c < 34.0:
            ch5 = 2000
        elif c < 35.0:
            ch5 = 2000 - 1000 * (c - 34.0)
        else:
            ch5 = 1000
        if 12.0 <= c < 20.0 or 30.0 <= c < 34.0:
            ch1 = 1500 + 420 * math.sin(c * 1.3)
            ch2 = 1500 + 330 * math.sin(c * 0.8 + 1.0)
        else:
            ch1 = ch2 = 1500
        ch6 = 1000 if c < 15.0 else (1500 if c < 30.0 else 2000)
        return c, pressed, rc_present, (ch1, ch2, ch5, ch6)

    def emit(self, line):
        if self.realtime:
            self.q.put(("LINE", time.time(), line))
        else:
            self.out.append(line)

    def ev(self, code, text):
        self.emit(f"EV,{self.ms},{code},{text}")

    def command(self, c):
        if c == "g":
            if not self.sense:
                self.ev("REFUSED", "sense LOW")
            else:
                self.gate = True
                self.ev("GATE_HIGH", "gate HIGH by g")
        elif c == "x":
            self.gate = False
            self.ev("GATE_LOW_CMD", "gate LOW by x")

    def step_ms(self):
        ms = self.ms
        c, pressed, rc_present, chs = self.world(ms)
        for t, key in self.ACTIONS:                         # scripted operator keys
            if abs(c - t) < 0.0005:
                self.emit(f"# demo script: operator sends {key}")
                self.command(key)
        while not self.cmds.empty():
            self.command(self.cmds.get())
        level = not pressed
        if level != self.sense:
            held = ms - self.last_change
            self.trans += 1
            self.sense, self.last_change = level, ms
            self.ev("SENSE_HIGH" if level else "SENSE_LOW", "button released" if level else "button pressed")
            if held < 20:
                self.bounces += 1
                self.ev("BOUNCE", f"previous state lasted {held} ms")
            if not level and self.gate:
                self.gate = False
                self.ev("GATE_LOW_AUTO", "gate dropped by E-stop")
        if rc_present and ms % 7 == 0:                      # i-BUS frame ~143 Hz
            if self.rng.random() < 0.002:
                self.rc_bad += 1
            else:
                self.rc_ok += 1
                self.last_frame = ms
                for k, v in zip((1, 2, 5, 6), chs):
                    self.ch[k] = int(round(v)) + (self.rng.randint(-2, 2) if k in (1, 2) else 0)
                if self.rc_lost:
                    self.rc_lost = False
                    self.ev("RC_BACK", "frames again")
        if self.last_frame is not None and not self.rc_lost and ms - self.last_frame >= RC_LOST_MS:
            self.rc_lost = True
            self.ev("RC_LOST", "no frame for 500 ms")
        if ms % 100 == 0 and ms > 0:
            age = NO_FRAME_AGE if self.last_frame is None else min(NO_FRAME_AGE, ms - self.last_frame)
            self.emit(f"ST,{ms},{int(self.sense)},{int(self.gate)},{self.ch[1]},{self.ch[2]},{self.ch[5]},"
                      f"{self.ch[6]},{age},{self.rc_ok},{self.rc_bad},{self.trans},{self.bounces}")
        self.ms += 1

    def boot(self):
        self.emit("# MRider bench -- drive_mode_demo (SIMULATED by drive_mode_live.py --demo)")
        self.emit("# gate pin 21 LOW at boot = STOCK; pulses pins 2/3 held at 1500 us")
        self.ms = 5
        self.ev("BOOT", "gate LOW at boot")

    def start(self):
        self.q.put(("STATUS", time.time(), self.status))
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        self.boot()
        t0 = time.monotonic() - self.ms / 1000.0
        while not self.stop.is_set():
            target = int((time.monotonic() - t0) * 1000)
            n = 0
            while self.ms < target and n < 500:
                self.step_ms()
                n += 1
            self.stop.wait(0.01)

    def send(self, byte):
        self.cmds.put(byte.decode())
        return True

    def close(self):
        self.stop.set()


# ============================================================================ app state
class App:
    def __init__(self, source=None, log_path=None):
        self.model = Model()
        self.source = source
        self.q = queue.Queue()
        self.events = collections.deque(maxlen=500)   # (text, kind)
        self.raw = collections.deque(maxlen=300)
        self.last_st_pc = None       # PC time of the newest ST line
        self.last_state_pc = None    # PC time of the newest ST or gate/sense EV (newest known state)
        self.last_send = None        # (pc, 'g'|'x') of the last byte actually sent
        self.stale_announced = False
        self.log = None
        self.log_path = log_path
        self.status = ""
        self.new_events = []                           # for --plain printing
        if log_path:
            os.makedirs(os.path.dirname(log_path), exist_ok=True)
            self.log = open(log_path, "w", encoding="utf-8")
            self.log.write(f"# drive_mode_live.py log, started {dt.datetime.now().isoformat(timespec='seconds')}"
                           f" source={'demo simulator' if isinstance(source, Simulator) else 'serial'}\n")
            self.log.flush()

    @staticmethod
    def stamp(pc):
        d = dt.datetime.fromtimestamp(pc)
        return d.strftime("%H:%M:%S.") + f"{d.microsecond // 1000:03d}"

    def add_event(self, pc, t_ms, text, kind):
        t = f"(t={t_ms}ms) " if t_ms is not None else ""
        entry = (f"{self.stamp(pc)} {t}{text}", kind)
        self.events.append(entry)
        self.new_events.append(entry)

    def feed(self, line, pc=None):
        pc = time.time() if pc is None else pc
        self.raw.append(line)
        if self.log:
            d = dt.datetime.fromtimestamp(pc)
            self.log.write(d.strftime("%Y-%m-%d %H:%M:%S.") + f"{d.microsecond // 1000:03d}\t{line}\n")
        r = parse_line(line)
        if r is None:
            return
        kind, v = r
        if kind == "ST":
            self.last_st_pc = self.last_state_pc = pc
            if self.stale_announced:
                self.stale_announced = False
                self.add_event(pc, v["t_ms"], "Teensy 응답 다시 들어옴", "ok")
            for text, k in self.model.update(v):
                self.add_event(pc, v["t_ms"], text, k)
        elif kind == "EV":
            text, k = EV_TEXT.get(v["code"], (f"{v['code']} {v['text']}", "info"))
            self.add_event(pc, v["t_ms"], text, k)
            if self.model.apply_event(v["code"]):   # newer than the last ST: banner follows at once
                self.last_state_pc = pc
        elif kind == "INFO":
            self.add_event(pc, None, f"Teensy: {v}", "dim")

    def pump(self):
        """Drain the reader queue; log authority changes from EVs; check the 1 s ST timeout."""
        while True:
            try:
                kind, pc, payload = self.q.get_nowait()
            except queue.Empty:
                break
            if kind == "LINE":
                self.feed(payload, pc)
            elif kind == "STATUS":
                self.status = payload
                self.add_event(pc, None, payload, "warn" if ("없음" in payload or "끊김" in payload
                                                             or "실패" in payload) else "info")
        # once per drain, so SENSE_LOW + GATE_LOW_AUTO from the same firmware pass log one change
        for text, k in self.model.sync():
            self.add_event(self.last_state_pc or time.time(), None, text, k)
        if self.log:
            self.log.flush()
        ls = self.link_state()
        if ls == "disconnected":
            self.stale_announced = False       # announce again if the next connection stays silent
        elif ls == "timeout" and not self.stale_announced:
            self.stale_announced = True
            self.add_event(time.time(), None, "Teensy 응답 없음 (펌웨어가 drive_mode_demo인지 확인)", "bad")

    def link_state(self, now=None):
        """None = the view is current; 'disconnected' (no port), 'waiting' (port open, no ST on it yet,
        < 1 s), 'timeout' (no ST for > 1 s on this connection)."""
        src = self.source
        if src is None:
            return None
        if src.connected_at is None:
            return "disconnected"
        now = time.time() if now is None else now
        if not (self.last_st_pc and self.last_st_pc > src.connected_at):
            return "timeout" if now - src.connected_at > ST_TIMEOUT_S else "waiting"
        return "timeout" if now - self.last_st_pc > ST_TIMEOUT_S else None

    def stale(self):
        return self.link_state() is not None

    def send(self, ch):
        stamp = dt.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]
        label = {"g": "g (게이트 HIGH 요청)", "x": "x (게이트 LOW 요청)"}[ch]
        if ch == "g" and self.source is not None and self.link_state() is not None:
            # Only to a board that is answering with this sketch's ST lines right now: another sketch
            # (estop_relay_check also obeys g) or another Teensy on the port must never get it.
            if self.log:
                self.log.write(f"{stamp}\t>> PC->Teensy g NOT SENT (no ST from this connection in 1 s)\n")
            self.add_event(time.time(), None, "PC → Teensy: g 안 보냄 — 이 연결에서 drive_mode_demo 상태(ST)를 "
                                              "1초 안에 못 받음 (펌웨어·포트 확인, x는 언제나 보냄)", "bad")
            return
        ok = self.source.send(ch.encode()) if self.source else False
        if self.log:
            self.log.write(f"{stamp}\t>> PC->Teensy {ch}{'' if ok else ' (FAILED: no port)'}\n")
        if ok:
            self.last_send = (time.time(), ch)
            self.add_event(time.time(), None, f"PC → Teensy: {label} 보냄", "dim")
        else:
            self.add_event(time.time(), None, f"PC → Teensy: {label} 못 보냄 — 포트 없음", "bad")

    def unconfirmed_send(self):
        """The last sent key when no ST/EV came back after it, else None."""
        if self.last_send is None:
            return None
        pc, ch = self.last_send
        return None if (self.last_state_pc and self.last_state_pc > pc) else ch

    def settle(self, window_s=0.3, wait_s=0.3):
        """Before quitting: if a key went out < window_s ago, wait up to wait_s for the state after it."""
        if self.last_send is None or time.time() - self.last_send[0] > window_s:
            return
        deadline = time.time() + wait_s
        while time.time() < deadline:
            self.pump()
            if self.unconfirmed_send() is None:    # an ST or a gate/sense EV came after the key
                return
            time.sleep(0.02)
        self.pump()

    def status_line(self):
        """--plain line: the model's line, marked when it is not current."""
        s = self.model.status_line()
        ls = self.link_state()
        if self.model.st is not None and ls in ("disconnected", "timeout"):
            why = "Teensy 연결 끊김" if ls == "disconnected" else "Teensy 응답 없음"
            s = f"[{why} — 아래는 마지막 상태, 현재 아님] " + s
        return s

    def plain_key(self):
        k = self.model.plain_key()
        if k is None:
            return None
        ls = self.link_state()
        return k + (ls if ls in ("disconnected", "timeout") else None,)

    def exit_message(self):
        st = self.model.st
        where = " (데모 시뮬레이터)" if isinstance(self.source, Simulator) else ""
        if st is None:
            return f"종료{where}: Teensy 상태를 받지 못했습니다. 툴은 종료할 때 아무것도 보내지 않았습니다."
        gate = "HIGH (DBW)" if st["gate"] else "LOW (순정 ECU)"
        sense = "HIGH(풀림)" if st["sense"] else "LOW(눌림 또는 감지선 끊김)"
        s = (f"종료{where}: 마지막으로 본 게이트 상태 = {gate}, E-stop 감지 = {sense}.\n"
             f"툴은 종료할 때 아무것도 보내지 않았으므로 게이트는 그대로입니다.")
        ls = self.link_state()
        if ls == "disconnected":
            s += ("\n주의: Teensy 연결이 끊긴 채 종료 — 위 상태는 끊기기 전 값입니다"
                  " (리셋·업로드로 끊겼다면 지금 게이트는 LOW = 순정).")
        elif ls == "timeout":
            s += "\n주의: Teensy 응답이 1초 넘게 없는 채 종료 — 위 상태는 현재와 다를 수 있습니다."
        pending = self.unconfirmed_send()
        if pending:
            s += (f"\n주의: 마지막으로 보낸 {pending} 이후 Teensy 상태를 받지 못했습니다 — "
                  f"실제 게이트는 {'HIGH일 수 있습니다' if pending == 'g' else '확실하지 않습니다'}.")
        if (st["gate"] or pending == "g" or ls is not None) and not where:
            s += "\n순정으로 돌리려면: 다시 실행해서 x, 또는 Teensy 리셋/전원 차단(부팅 시 게이트 LOW)."
        if self.log_path:
            s += f"\n로그: {self.log_path}"
        return s

    def close(self):
        if self.source:
            self.source.close()
        if self.log:
            self.log.close()
            self.log = None


# ============================================================================ curses view
KEYMAP = {"g": "g", "G": "g", "ㅎ": "g", "x": "x", "X": "x", "ㅌ": "x",
          "r": "r", "R": "r", "ㄱ": "r", "q": "q", "Q": "q", "ㅂ": "q"}


class View:
    def __init__(self, scr, app):
        import curses
        self.c, self.scr, self.app = curses, scr, app
        self.show_raw = False
        self.col = {}
        self.ban = {}
        try:
            curses.curs_set(0)
        except curses.error:
            pass
        scr.timeout(50)
        scr.keypad(True)
        if curses.has_colors():
            curses.start_color()
            bg = -1
            try:
                curses.use_default_colors()
            except curses.error:
                bg = curses.COLOR_BLACK
            pairs = {   # name: (fg, bg) -- text colours
                "ok": (curses.COLOR_GREEN, bg), "bad": (curses.COLOR_RED, bg), "warn": (curses.COLOR_YELLOW, bg),
                "dbw": (curses.COLOR_GREEN, bg), "stock": (curses.COLOR_CYAN, bg), "teensy": (curses.COLOR_YELLOW, bg),
                # banners
                "B_STOCK": (curses.COLOR_WHITE, curses.COLOR_BLUE), "B_DBW_RC": (curses.COLOR_BLACK, curses.COLOR_GREEN),
                "B_DBW_TEENSY": (curses.COLOR_BLACK, curses.COLOR_YELLOW), "B_ESTOP": (curses.COLOR_WHITE, curses.COLOR_RED),
                "B_NODATA": (curses.COLOR_WHITE, curses.COLOR_MAGENTA), "B_BAR": (curses.COLOR_BLACK, curses.COLOR_CYAN),
                "B_DBW_UNKNOWN": (curses.COLOR_WHITE, curses.COLOR_MAGENTA),
            }
            for i, (name, (fg, b)) in enumerate(pairs.items(), start=1):
                try:
                    curses.init_pair(i, fg, b)
                    self.col[name] = curses.color_pair(i)
                except curses.error:
                    pass
        self.col["dim"] = curses.A_DIM          # "info" stays the terminal's default colour

    def attr(self, kind, bold=False):
        a = self.col.get(kind, 0)
        if bold:
            a |= self.c.A_BOLD
        return a

    def banner_attr(self, name):
        a = self.col.get("B_" + name)
        return (a | self.c.A_BOLD) if a else (self.c.A_REVERSE | self.c.A_BOLD)

    def put(self, y, x, s, a=0, w=None):
        h, W = self.scr.getmaxyx()
        if y < 0 or y >= h or x < 0 or x >= W:
            return
        room = W - x if w is None else min(w, W - x)
        if y == h - 1:
            room = min(room, W - x - 1)      # bottom-right cell cannot be written
        s = clip(s, room)
        if not s:
            return
        try:
            self.scr.addstr(y, x, s, a)
        except self.c.error:
            pass

    def kv(self, y, x, w, label, value, a):
        self.put(y, x, label, 0, w)
        lw = dwidth(label)
        self.put(y, x + lw, value, a, w - lw)

    def fill(self, y, x, w, a):
        self.put(y, x, " " * max(0, w), a)

    def hline(self, y, title):
        h, W = self.scr.getmaxyx()
        self.put(y, 0, "-" * W, self.attr("dim"))     # ASCII: ACS line chars show as letters on some terminals
        self.put(y, 2, f" {title} ", self.c.A_BOLD)

    def vline(self, y, x, n):
        for i in range(n):
            self.put(y + i, x, "|", self.attr("dim"))

    def bar(self, y, x, w, val):
        """Horizontal bar around 1500 us over 1000..2000."""
        if w < 5:
            return
        self.put(y, x, "[" + "-" * (w - 2) + "]", self.attr("dim"))
        inner = w - 2
        mid = inner // 2
        if val:
            p = int(round((min(max(val, 1000), 2000) - 1000) / 1000.0 * (inner - 1)))
            lo, hi = sorted((mid, p))
            self.fill(y, x + 1 + lo, hi - lo + 1, self.banner_attr("BAR") if self.col else self.c.A_REVERSE)
        self.put(y, x + 1 + mid, "|", self.c.A_BOLD)

    def draw_banner(self, y, W, rows):
        app, m = self.app, self.app.model
        b = m.banner()
        ls = app.link_state()
        stale = ls is not None and m.st is not None
        last = ("마지막 상태: " + b["title"]) if m.st else ""
        if ls == "disconnected":
            if m.st:
                name, title = "NODATA", "Teensy 연결 끊김 — 화면 상태는 현재가 아님"
                sub = last + " (리셋·업로드였다면 지금은 게이트 LOW = 순정)"
            else:
                name, title, sub = "NODATA", "Teensy 연결 안 됨", "Teensy USB를 확인하세요 (재연결 대기)"
        elif ls == "timeout":
            name, title = "NODATA", "Teensy 응답 없음 (펌웨어가 drive_mode_demo인지 확인)"
            sub = last or "ST 줄이 1초 넘게 없습니다"
        elif ls == "waiting":
            name, title = "NODATA", "Teensy 연결됨 — 상태 기다리는 중"
            sub = (last + " (이전 연결)") if m.st else "ST 줄이 아직 없습니다"
        else:
            name = "ESTOP" if b["estop"] else b["key"]
            title, sub = b["title"], b["sub"]
        a = self.banner_attr(name)
        for i in range(rows):
            self.fill(y + i, 0, W, a)
        ty = y + (1 if rows >= 3 else 0)
        self.put(ty, max(0, (W - dwidth(title)) // 2), title, a)
        if rows >= 3:
            self.put(y + rows - 1, max(0, (W - dwidth(sub)) // 2), sub, a & ~self.c.A_BOLD)
        return b, stale

    def draw(self):
        scr, app, m = self.scr, self.app, self.app.model
        scr.erase()
        h, W = scr.getmaxyx()
        if h < 3 or W < 20:
            self.put(0, 0, "창이 너무 작음")
            scr.refresh()
            return
        small = h < 24 or W < 80
        src = app.source
        head = f" MRider 구동 권한 모니터 | {src.name if src else '-'} | {app.status}"
        if m.st is not None:
            head += f" | Teensy t={m.st['t_ms']} ms"
        if app.log_path:
            head += f" | 로그 {os.path.basename(app.log_path)}"
        self.put(0, 0, pad(head, W), self.c.A_REVERSE)
        if small:
            self.draw_small(h, W)
            scr.refresh()
            return
        b, stale = self.draw_banner(1, W, 3)
        st = m.st
        # E-stop row
        if stale:
            self.put(4, 1, "※ 아래 값은 마지막으로 받은 상태입니다 — 지금 값이 아님", self.attr("bad", True))
        elif st is not None and b["estop"]:
            txt = ESTOP_LOW_TEXT
            more = "  ·  풀어도 게이트 LOW 유지 (g로만 DBW)"
            if dwidth(txt + more) + 2 <= W:
                txt += more
            self.fill(4, 0, W, self.banner_attr("ESTOP"))
            self.put(4, 1, txt, self.banner_attr("ESTOP"))
        elif b["note"]:
            self.put(4, 1, "※ " + b["note"], self.attr("warn", True))
        elif st is not None:
            self.put(4, 1, "E-stop 풀림 (감지 HIGH) — 컨택터 붙음, 모터 전원 있음", self.attr("ok"))
        if st is not None and b["fault"] and not stale:
            self.put(4, W // 2, " 주의: 감지 LOW인데 게이트 HIGH (펌웨어 확인) ", self.banner_attr("NODATA"))

        # ---- panels
        y = 5
        lw = W // 2 - 1
        rx = lw + 2
        rw = W - rx - 1
        self.put(y, 1, "[ 릴레이 · E-stop ]", self.c.A_BOLD)
        self.put(y, rx, "[ 송신기 FS-i6 → 수신기 i-BUS ]", self.c.A_BOLD)
        self.vline(y, lw + 1, 6)
        if st is None:
            self.put(y + 1, 1, "Teensy 데이터 없음", self.attr("dim"))
        else:
            g = st["gate"]
            self.kv(y + 1, 1, lw, "게이트 (핀 21)   : ", "HIGH → DBW (MDDS30)" if g else "LOW → 순정 (STOCK)",
                    self.attr("dbw" if g else "stock", True))
            self.kv(y + 2, 1, lw, "E-stop 감지 (20) : ", "HIGH = 풀림" if st["sense"] else "LOW = 눌림·선 끊김",
                    self.attr("ok" if st["sense"] else "bad", True))
            self.put(y + 3, 1, "Teensy 펄스 (2/3): 1500 µs 고정 (정지)", self.attr("teensy"), lw)
            self.put(y + 4, 1, f"감지 변화 {st['trans']}회 · 바운스 {st['bounces']}회", 0, lw)
            self.put(y + 5, 1, f"i-BUS 프레임 정상 {st['rc_ok']} · 오류 {st['rc_bad']}", 0, lw)
            # right panel
            rc = m.rc_state
            if rc == "ok":
                link, lk = f"수신 중 ({st['rc_age']} ms 전 프레임)", "ok"
            elif rc == "lost":
                link, lk = f"끊김 ({st['rc_age'] if st['rc_age'] < NO_FRAME_AGE else '65535+'} ms) → MUX 쪽 모름", "bad"
            else:
                link, lk = "프레임 없음 (수신기 전원·i-BUS 선 확인)", "bad"
            self.kv(y + 1, rx, rw, "링크 : ", link, self.attr(lk, True))
            sk = {True: "dbw", False: "teensy", None: "warn"}[m.sel_slave]
            self.kv(y + 2, rx, rw, f"SwA(CH5) {st['ch5']:4d} µs → ", m.side_text(), self.attr(sk, True))
            label_w, val_w = 11, 8
            bw = max(5, rw - label_w - val_w)
            for i, (lab, key) in enumerate((("CH1 조향", "ch1"), ("CH2 전후진", "ch2"))):
                yy = y + 3 + i
                self.put(yy, rx, pad(lab, label_w))
                self.bar(yy, rx + label_w, bw, st[key] if rc != "none" else 0)
                self.put(yy, rx + label_w + bw + 1, f"{st[key]:4d} µs", 0, val_w)
            self.put(y + 5, rx, f"SwC(CH6) {st['ch6']:4d} µs → {swc_position(st['ch6'])} (미사용)", 0, rw)

        # ---- log (+ raw)
        ly = y + 6
        bottom = h - 2
        if self.show_raw:
            if W >= 130:
                self.hline(ly, "이벤트 기록 (최신이 아래)")
                half = W // 2
                self.put(ly, half + 2, " Teensy 원본 출력 (받은 그대로) ", self.c.A_BOLD)
                self.draw_events(ly + 1, bottom, 0, half - 1)
                self.vline(ly + 1, half, bottom - ly)
                self.draw_raw(ly + 1, bottom, half + 1, W - half - 1)
            else:
                mid = ly + (bottom - ly) // 2
                self.hline(ly, "이벤트 기록 (최신이 아래)")
                self.draw_events(ly + 1, mid - 1, 0, W)
                self.hline(mid, "Teensy 원본 출력 (받은 그대로)")
                self.draw_raw(mid + 1, bottom, 0, W)
        else:
            self.hline(ly, "이벤트 기록 (최신이 아래)")
            self.draw_events(ly + 1, bottom, 0, W)
        foot = " g = 게이트 HIGH (DBW)   x = 게이트 LOW (순정)   r = 원본 줄 " + ("숨기기" if self.show_raw else "보기") + "   q = 종료"
        self.put(h - 1, 0, pad(foot, W), self.c.A_REVERSE)
        scr.refresh()

    def draw_events(self, y0, y1, x, w):
        rows = y1 - y0 + 1
        if rows <= 0:
            return
        ev = list(self.app.events)[-rows:]
        for i, (text, kind) in enumerate(ev):
            self.put(y0 + i, x + 1, text, self.attr(kind, kind in ("bad",)), w - 1)

    def draw_raw(self, y0, y1, x, w):
        rows = y1 - y0 + 1
        if rows <= 0:
            return
        for i, line in enumerate(list(self.app.raw)[-rows:]):
            a = self.attr("warn") if line.startswith("EV,") else self.attr("dim")
            self.put(y0 + i, x + 1, line, a, w - 1)

    def draw_small(self, h, W):
        m = self.app.model
        b, stale = self.draw_banner(1, W, 1)
        y = 2
        st = m.st
        if st is not None:
            if stale:
                self.put(y, 0, "※ 마지막으로 받은 상태 — 지금 값이 아님", self.attr("bad", True))
                y += 1
            elif b["estop"]:
                self.put(y, 0, pad(ESTOP_LOW_TEXT, W), self.banner_attr("ESTOP"))
                y += 1
            self.put(y, 0, f"게이트 {'HIGH' if st['gate'] else 'LOW'} · 감지 "
                           f"{'HIGH 풀림' if st['sense'] else 'LOW 눌림/선끊김'}"
                           f" · SwA {st['ch5']}→{m.side_text(short=True)}"
                           f" · CH1 {st['ch1']} CH2 {st['ch2']}")
            y += 1
        self.put(y, 0, f"창을 80x24 이상으로 키우세요 (지금 {W}x{h})", self.attr("warn"))
        y += 1
        if h - 2 > y:
            self.draw_events(y, h - 2, -1, W + 1)
        self.put(h - 1, 0, pad(" g=HIGH x=LOW r=원본 q=종료", W), self.c.A_REVERSE)


def run_curses(app):
    import curses

    def main(scr):
        view = View(scr, app)
        while True:
            app.pump()
            view.draw()
            try:
                k = scr.get_wch()
            except curses.error:
                continue
            if k == curses.KEY_RESIZE:
                try:
                    curses.update_lines_cols()
                except Exception:
                    pass
                scr.clear()
                continue
            if not isinstance(k, str):
                continue
            act = KEYMAP.get(k)
            if act in ("g", "x"):
                app.send(act)
            elif act == "r":
                view.show_raw = not view.show_raw
            elif act == "q":
                return
    curses.wrapper(main)


# ============================================================================ plain view
def run_plain(app):
    stop = threading.Event()
    if sys.stdin.isatty():
        def keys():
            for line in sys.stdin:
                for ch in line.strip():
                    act = KEYMAP.get(ch)
                    if act in ("g", "x"):
                        app.q.put(("SEND", time.time(), act))
                    elif act == "q":
                        stop.set()
                        return
        threading.Thread(target=keys, daemon=True).start()
        print("키: g / x / q + Enter", flush=True)
    last = None
    while not stop.is_set():
        # pull SEND requests out of the queue before pump() sees them
        pending = []
        while True:
            try:
                item = app.q.get_nowait()
            except queue.Empty:
                break
            if item[0] == "SEND":
                app.send(item[2])
            else:
                pending.append(item)
        for item in pending:
            app.q.put(item)
        app.pump()
        for text, _ in app.new_events:
            print("  EV  " + text, flush=True)
        app.new_events.clear()
        key = app.plain_key()
        if key is not None and key != last:
            last = key
            print(f"[{App.stamp(time.time())}] {app.status_line()}", flush=True)
        time.sleep(0.05)


# ============================================================================ selftest
def selftest():
    fails = []

    def check(name, cond, detail=""):
        print(("PASS " if cond else "FAIL ") + name + (f"  ({detail})" if detail and not cond else ""))
        if not cond:
            fails.append(name)

    def st(t, sense, gate, ch5, age=5, ch1=1500, ch2=1500, ch6=1000, ok=100, bad=0, tr=0, bo=0):
        return f"ST,{t},{sense},{gate},{ch1},{ch2},{ch5},{ch6},{age},{ok},{bad},{tr},{bo}"

    # parser
    check("parse ST", parse_line(st(100, 1, 0, 1000))[0] == "ST")
    check("parse EV", parse_line("EV,123,GATE_HIGH,gate HIGH by g") ==
          ("EV", {"t_ms": 123, "code": "GATE_HIGH", "text": "gate HIGH by g"}))
    check("parse INFO", parse_line("# hello") == ("INFO", "hello"))
    check("reject short ST", parse_line("ST,1,2,3") is None)
    check("reject bad int", parse_line("ST,1,1,0,a,1500,1000,1000,5,1,0,0,0") is None)
    check("reject sense=2", parse_line(st(1, 2, 0, 1000)) is None)
    check("ignore junk", parse_line("sense HIGH  gate LOW  transitions 0") is None)
    check("width hangul", dwidth("순정 ECU") == 8 and clip("순정 ECU", 3) == "순")

    # banners through a canned stream (line, expected banner key, expected sel_slave, estop)
    app = App()
    seq = [
        ("# boot", "NODATA", None, False),
        (st(100, 1, 0, 1000), "STOCK", False, False),
        (st(200, 1, 0, 0, age=65535, ok=0), "STOCK", None, False),          # no frames yet: MUX side unknown
        ("EV,250,GATE_HIGH,g", "DBW_UNKNOWN", None, False),                  # EV is newer than the ST: applied
        (st(300, 1, 1, 1000), "DBW_TEENSY", False, False),
        (st(400, 1, 1, 1700), "DBW_TEENSY", False, False),                   # inside band: keep MASTER
        (st(500, 1, 1, 1764), "DBW_TEENSY", False, False),                   # not > 1764
        (st(600, 1, 1, 1765), "DBW_RC", True, False),                        # SLAVE
        (st(700, 1, 1, 1700), "DBW_RC", True, False),                        # inside band: keep SLAVE
        (st(800, 1, 1, 1636), "DBW_RC", True, False),                        # not < 1636
        (st(900, 1, 1, 1635), "DBW_TEENSY", False, False),                   # MASTER
        (st(1000, 1, 1, 2000), "DBW_RC", True, False),
        (st(1100, 1, 1, 2000, age=499), "DBW_RC", True, False),              # still fresh
        (st(1200, 1, 1, 2000, age=500), "DBW_UNKNOWN", None, False),         # i-BUS lost: SEL is a PWM wire -> unknown
        (st(1300, 1, 1, 1700, age=3), "DBW_UNKNOWN", None, False),           # back but inside band -> still unknown
        (st(1400, 1, 1, 1900, age=3), "DBW_RC", True, False),
        (st(1500, 1, 1, 1900, age=65535), "DBW_UNKNOWN", None, False),       # capped age = lost
        (st(1600, 1, 1, 1900), "DBW_RC", True, False),
        (st(1700, 0, 1, 1900), "DBW_RC", True, True),                        # sense LOW while gate HIGH (fault)
        (st(1800, 0, 0, 1900), "STOCK", True, True),                         # gate dropped, E-stop still pressed
        (st(1900, 1, 0, 1900), "STOCK", True, False),                        # released: stays STOCK
        (st(2000, 1, 1, 1900), "DBW_RC", True, False),
    ]
    for i, (line, key, sel, estop) in enumerate(seq):
        app.feed(line)
        b = app.model.banner()
        check(f"step {i:2d} {line[:34]:34s} -> {key}{' +ESTOP' if estop else ''}",
              b["key"] == key and app.model.sel_slave == sel and b["estop"] == estop,
              f"got {b['key']} sel={app.model.sel_slave} estop={b['estop']}")
    app.feed(st(2100, 0, 1, 1900))
    check("fault flag when sense LOW & gate HIGH", app.model.banner()["fault"])
    sl = app.model.status_line()
    check("E-stop text: sense LOW may be an open wire", "감지선 끊김" in sl and "버튼 눌림이면 컨택터" in sl, sl)
    app.feed(st(2200, 1, 1, 2000, age=900))
    note = app.model.banner()["note"]
    check("i-BUS lost: banner DBW_UNKNOWN, note says SEL is the CH5 PWM wire",
          app.model.banner()["key"] == "DBW_UNKNOWN" and "CH5 PWM" in note and "MASTER(Teensy)로 봄" not in note, note)
    texts = [t for t, _ in app.events]
    check("event text GATE_HIGH", any("게이트 HIGH → DBW (g)" in t for t in texts))
    check("event text SENSE/REFUSED never claim only 'pressed'",
          all("감지선 끊김" in EV_TEXT[c][0] for c in ("SENSE_LOW", "REFUSED")))
    check("RC_LOST text does not claim the MUX side", "MASTER" not in EV_TEXT["RC_LOST"][0])
    check("derived SwA -> 송신기 수동 logged", any("SwA → 송신기 수동" in t for t in texts))
    check("derived i-BUS lost -> MUX side unknown logged", any("MUX 쪽 판단 불가" in t for t in texts))
    check("derived E-STOP release logged (gate stays STOCK)",
          any("E-STOP 감지 HIGH(풀림) — 권한은 그대로 순정" in t for t in texts))
    check("event format HH:MM:SS.mmm (t=..ms)", any(t[2] == ":" and t[8] == "." and "(t=250ms)" in t for t in texts))

    # EVs move the view at once; the exit message follows them
    a3 = App()
    a3.feed(st(100, 1, 0, 1000))
    a3.feed("EV,142,GATE_HIGH,relays DBW")
    check("EV GATE_HIGH -> banner DBW at once", a3.model.banner()["key"] == "DBW_TEENSY")
    em = a3.exit_message()
    check("exit after g (no ST yet) says gate HIGH + how to return", "HIGH (DBW)" in em and "순정으로 돌리려면" in em, em)
    a3.pump()
    n3 = len(a3.events)
    a3.feed("EV,300,SENSE_LOW,pressed or wire open after 99 ms")
    a3.feed("EV,300,GATE_LOW_AUTO,sense LOW -> relays STOCK")
    b3 = a3.model.banner()
    check("EV SENSE_LOW + GATE_LOW_AUTO -> STOCK + E-STOP at once", b3["key"] == "STOCK" and b3["estop"], str(b3))
    a3.pump()
    t3 = [t for t, _ in list(a3.events)[n3:]]
    check("one derived log for the auto drop, no intermediate DBW+E-STOP line",
          sum("[판단]" in t for t in t3) == 1 and any("구동 권한 → 순정" in t for t in t3), str(t3))

    # link state: a vanished port / silence is never shown as the current mode; g only to a live sketch
    class FakeSrc:
        def __init__(self):
            self.connected_at, self.sent = time.time() - 5.0, []

        def send(self, b):
            self.sent.append(b)
            return True

        def close(self):
            pass
    fs = FakeSrc()
    a4 = App(fs)
    a4.send("g")
    check("g refused before any ST on this connection", fs.sent == [] and "g 안 보냄" in a4.events[-1][0])
    a4.send("x")
    check("x always sent", fs.sent == [b"x"])
    a4.feed(st(100, 1, 1, 2000))
    a4.send("g")
    check("fresh ST: view current, g sent", a4.link_state() is None and fs.sent == [b"x", b"g"], str(fs.sent))
    fs.connected_at = None
    check("port gone: link_state disconnected", a4.link_state() == "disconnected" and a4.stale())
    check("port gone: plain line marked not current", "현재 아님" in a4.status_line(), a4.status_line())
    check("port gone: exit message warns", "연결이 끊긴" in a4.exit_message(), a4.exit_message())
    fs.connected_at = time.time()
    check("reconnected, no ST yet: waiting", a4.link_state() == "waiting")
    a4.send("g")
    check("g refused after reconnect until a new ST", fs.sent == [b"x", b"g"], str(fs.sent))
    check("silence > 1 s: timeout", a4.link_state(now=time.time() + 2.0) == "timeout")
    a4.last_send = (time.time(), "g")
    check("unconfirmed g flagged on exit", "HIGH일 수 있습니다" in a4.exit_message(), a4.exit_message())

    # simulator: one full cycle, fast-forward, check the safety story
    sim = Simulator(None, realtime=False)
    sim.boot()
    while sim.ms < int(Simulator.CYCLE_S * 1000 * 2) + 200:
        sim.step_ms()
    a2 = App()
    for line in sim.out:
        a2.feed(line)
    codes = [parse_line(l)[1]["code"] for l in sim.out if l.startswith("EV,")]
    check("sim: every line parses", all(parse_line(l) is not None for l in sim.out))
    check("sim: BOOT first", codes[:1] == ["BOOT"])
    i_low = codes.index("SENSE_LOW")
    check("sim: GATE_LOW_AUTO right after SENSE_LOW", codes[i_low + 1] == "GATE_LOW_AUTO", str(codes))
    check("sim: REFUSED while pressed", "REFUSED" in codes)
    check("sim: BOUNCE in 2nd cycle", "BOUNCE" in codes)
    check("sim: RC_LOST then RC_BACK", "RC_LOST" in codes and codes.index("RC_BACK") > codes.index("RC_LOST"))
    sts = [parse_line(l)[1] for l in sim.out if l.startswith("ST,")]
    check("sim: no ST with sense 0 and gate 1", not any(s["sense"] == 0 and s["gate"] == 1 for s in sts))
    after = [s for s in sts if 26000 < s["t_ms"] < 30000]           # released, before the scripted g
    check("sim: gate stays LOW after release until g", after and all(s["sense"] == 1 and s["gate"] == 0 for s in after))
    keys = set()
    m = Model()
    for s in sts:
        m.update(s)
        keys.add(m.banner()["key"])
    check("sim: shows all three authorities", {"STOCK", "DBW_RC", "DBW_TEENSY"} <= keys, str(keys))
    print(f"\n{len(fails)} failed" if fails else "\nall passed")
    return 0 if not fails else 1


# ============================================================================ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default=None, help="serial port (default: first /dev/ttyACM*)")
    ap.add_argument("--demo", action="store_true", help="built-in simulator instead of a Teensy")
    ap.add_argument("--plain", action="store_true", help="no curses: print status changes and events")
    ap.add_argument("--selftest", action="store_true", help="run the parser/mode checks and exit 0/1")
    ap.add_argument("--out", default=os.path.expanduser("~/mrider_bench_logs"), help="log directory")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(selftest())
    locale.setlocale(locale.LC_ALL, "")

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)      # `timeout`, kill: leave cleanly, still print the gate state
    q = queue.Queue()
    log_path = os.path.join(args.out, "drive_mode_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ".txt")
    source = Simulator(q) if args.demo else SerialSource(args.port, q)
    app = App(source, log_path)
    app.q = q
    source.start()
    try:
        if args.plain or not sys.stdout.isatty():
            run_plain(app)
        else:
            run_curses(app)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            app.settle()           # a key sent just before q: wait briefly for the state after it
        except KeyboardInterrupt:
            pass
        app.pump()
        app.close()
    print(app.exit_message())


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Live Hall-encoder view for the closed_loop_check bench sketch (for demos / video).

  python3 firmware/bench/tools/hall_live.py              # open the first /dev/ttyACM*, show the window
  python3 firmware/bench/tools/hall_live.py --demo       # no Teensy: fake data, to try the window
  python3 firmware/bench/tools/hall_live.py --shot a.png # draw one frame to a file and exit (no window)

It sends `slog on` and reads the sketch's 100 Hz rows
  S,t_ms,raw,agc,status,read_ok,magnet_ok,enc,rc_fresh,ch1,ch5
and shows: the count (big), wheel turns (count / 36), direction, speed, a dial that turns with the
ring, and a scrolling graph.  Every row is also saved to ~/mrider_bench_logs/hall_live_<time>.csv.

Keys in the window:  r = set zero here   space = pause the graph   q = quit
The serial port is used by ONE program at a time: close steer_console / pio monitor first.
"""
import argparse
import collections
import datetime as dt
import glob
import math
import os
import sys
import threading
import time

COUNTS_PER_REV = 36          # 18 magnets x 2 edges... as decoded by the Teensy QDC (docs: +-36 per turn)
WINDOW_S = 20.0              # seconds of history on the graph

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--port", default=None)
ap.add_argument("--demo", action="store_true", help="fake data instead of a Teensy")
ap.add_argument("--shot", default=None, help="render one frame to this PNG and exit")
ap.add_argument("--out", default=os.path.expanduser("~/mrider_bench_logs"))
ap.add_argument("--replay", default=None, help="play back a hall_live_*.csv recording instead of a Teensy")
ap.add_argument("--at", type=float, default=None, help="with --replay: start (window) / --shot: frame time [s]")
args = ap.parse_args()

import matplotlib
matplotlib.use("Agg" if args.shot else "TkAgg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle, Wedge

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
if os.path.exists(FONT):
    fm.fontManager.addfont(FONT)
    fm.fontManager.addfont(FONT.replace("Regular", "Bold"))
    plt.rcParams["font.family"] = fm.FontProperties(fname=FONT).get_name()
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["toolbar"] = "None"
for _k in ("keymap.grid", "keymap.grid_minor", "keymap.save", "keymap.quit"):
    plt.rcParams[_k] = []

BG, PANEL, INK, MUTED, GRID = "#0f1412", "#161d1a", "#e8efe9", "#93a39a", "#2a3530"
UP, DOWN, IDLE, ACC = "#3aa0ff", "#ff7a45", "#93a39a", "#3cc99a"

# ------------------------------------------------------------------------------------------ data
lock = threading.Lock()
T = collections.deque(maxlen=8000)    # seconds since start
C = collections.deque(maxlen=8000)    # raw encoder count from the Teensy
state = {"ok": False, "msg": "Teensy 연결 중…", "rows": 0, "last_rx": 0.0, "ser": None, "relay": None, "estop": None, "rc": None}
stop = threading.Event()


def demo_reader():
    t0 = time.time()
    c = 0.0
    state.update(ok=True, msg="데모 데이터 (Teensy 아님)")
    while not stop.is_set():
        t = time.time() - t0
        v = 28 * math.sin(t / 3.0) if int(t / 9) % 2 == 0 else 0.0   # counts per second
        c += v * 0.01
        with lock:
            T.append(t); C.append(int(round(c))); state["rows"] += 1; state["last_rx"] = time.time()
        time.sleep(0.01)


def serial_reader():
    """Read the Teensy; if the USB link drops, keep the CSV and reconnect by itself."""
    try:
        import serial
    except ImportError:
        state["msg"] = "pyserial 없음: pip install pyserial"
        return
    os.makedirs(args.out, exist_ok=True)
    log = open(os.path.join(args.out, "hall_live_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"), "w")
    log.write("t_s,t_ms,enc\n")
    t0 = None; last_ms = None; offset = 0.0; drops = 0
    try:
        while not stop.is_set():
            port = args.port or (sorted(glob.glob("/dev/ttyACM*")) or [None])[0]
            if not port:
                state.update(ok=False, msg="Teensy USB 없음 — 다시 연결 기다리는 중" + (f" (끊김 {drops}회)" if drops else ""))
                time.sleep(0.5); continue
            try:
                ser = serial.Serial(port, 115200, timeout=0.1)
                time.sleep(0.3)
                ser.reset_input_buffer()
                ser.write(b"slog on\n")
            except Exception as e:
                state.update(ok=False, msg=f"{port} 여는 중… ({e.__class__.__name__})")
                time.sleep(0.5); continue
            state["ser"] = ser
            state.update(ok=True, msg=f"{port} 연결됨" + (f" · USB 끊김 후 재연결 {drops}회" if drops else ""))
            buf = b""
            try:
                while not stop.is_set():
                    chunk = ser.read(4096)
                    if not chunk:
                        continue
                    buf += chunk
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        text = line.decode(errors="replace").strip()
                        p = text.split(",")
                        if len(p) < 8 or p[0] != "S":
                            if "relay DBW" in text:
                                state["relay"] = "DBW"
                            elif "relay STOCK" in text:
                                state["relay"] = "STOCK"
                            if "estop released" in text or "(released)" in text:
                                state["estop"] = True
                            elif "estop LOW" in text or "(pressed or wire open)" in text:
                                state["estop"] = False
                            continue
                        try:
                            t_ms, enc = int(p[1]), int(p[7])
                        except ValueError:
                            continue
                        if len(p) >= 11:
                            try:
                                state["rc"] = (int(p[8]), int(p[9]), int(p[10]))
                            except ValueError:
                                pass
                        if t0 is None:
                            t0 = t_ms
                        elif last_ms is not None and t_ms < last_ms - 1000:   # the Teensy itself restarted
                            offset += (last_ms - t0) / 1000.0
                            t0 = t_ms
                        last_ms = t_ms
                        t = offset + (t_ms - t0) / 1000.0
                        with lock:
                            T.append(t); C.append(enc); state["rows"] += 1; state["last_rx"] = time.time()
                        log.write(f"{t:.3f},{t_ms},{enc}\n")
                    log.flush()
            except Exception:
                drops += 1
                state.update(ok=False, msg=f"USB 끊김 — 다시 연결하는 중 (끊김 {drops}회)")
            finally:
                state["ser"] = None
                try:
                    ser.close()
                except Exception:
                    pass
            time.sleep(0.5)
    finally:
        try:
            ser.write(b"slog off\n"); time.sleep(0.1); ser.close()
        except Exception:
            pass
        log.close()


def replay_reader():
    rows = []
    for ln in open(args.replay).read().splitlines()[1:]:
        p = ln.split(",")
        if len(p) == 3:
            try:
                rows.append((float(p[0]), int(p[2])))
            except ValueError:
                pass
    state.update(ok=True, msg="기록 재생: " + os.path.basename(args.replay))
    t_end = args.at if args.at is not None else (rows[-1][0] if rows else 0)
    if args.shot:  # load everything up to --at at once
        with lock:
            for t, c in rows:
                if t > t_end:
                    break
                T.append(t); C.append(c)
            state["last_rx"] = time.time()
        return
    t0w = time.time() - (args.at or 0.0)
    for t, c in rows:
        if args.at and t < args.at - WINDOW_S:
            continue
        while not stop.is_set() and time.time() - t0w < t:
            time.sleep(0.005)
        if stop.is_set():
            return
        with lock:
            T.append(t); C.append(c); state["last_rx"] = time.time()


threading.Thread(target=replay_reader if args.replay else (demo_reader if args.demo else serial_reader), daemon=True).start()

# ------------------------------------------------------------------------------------------ figure
fig = plt.figure(figsize=(16, 9), facecolor=BG)
try:
    fig.canvas.manager.set_window_title("Hall 엔코더 실시간 카운트")
except Exception:
    pass
gs = fig.add_gridspec(2, 3, width_ratios=[1.05, 1.0, 2.3], height_ratios=[1, 1.15], left=0.035, right=0.975, top=0.85, bottom=0.1, wspace=0.16, hspace=0.2)
fig.text(0.035, 0.935, "Hall 엔코더 실시간 카운트", fontsize=30, fontweight="bold", color=INK)
fig.text(0.035, 0.892, "DRV5013 × 2 (A, B) → Teensy 4.1 하드웨어 쿼드러처 디코더 (핀 0, 1) · 자석 18개 링 · 36카운트 = 1바퀴 · 100 Hz 기록", fontsize=14, color=MUTED)
status_txt = fig.text(0.975, 0.935, "", fontsize=13, color=MUTED, ha="right")
fig.text(0.035, 0.03, "r = 여기를 0으로   space = 일시정지   g = 릴레이 DBW   x = 릴레이 순정   q = 종료", fontsize=12, color=MUTED)
drive_txt = fig.text(0.975, 0.03, "", fontsize=13, color=MUTED, ha="right", fontweight="bold")


def panel(ax):
    ax.set_facecolor(PANEL)
    for s in ax.spines.values():
        s.set_color(GRID)
    ax.set_xticks([]); ax.set_yticks([])


ax_cnt = fig.add_subplot(gs[0, 0]); panel(ax_cnt)
ax_cnt.text(0.06, 0.86, "카운트", fontsize=17, color=MUTED, transform=ax_cnt.transAxes)
cnt_txt = ax_cnt.text(0.5, 0.42, "0", fontsize=92, fontweight="bold", color=INK, ha="center", va="center", transform=ax_cnt.transAxes)

ax_rev = fig.add_subplot(gs[0, 1]); panel(ax_rev)
ax_rev.text(0.06, 0.86, "바퀴 수 (카운트 ÷ 36)", fontsize=17, color=MUTED, transform=ax_rev.transAxes)
rev_txt = ax_rev.text(0.5, 0.5, "0.00", fontsize=58, fontweight="bold", color=INK, ha="center", va="center", transform=ax_rev.transAxes)
dir_txt = ax_rev.text(0.5, 0.14, "정지", fontsize=24, fontweight="bold", color=IDLE, ha="center", va="center", transform=ax_rev.transAxes)

ax_dial = fig.add_subplot(gs[1, 0:2]); panel(ax_dial)
ax_dial.set_xlim(-2.6, 2.6); ax_dial.set_ylim(-1.25, 1.25); ax_dial.set_aspect("equal")
ax_dial.add_patch(Circle((0, 0), 1.0, fill=False, ec=GRID, lw=18))
mags = []
for i in range(18):
    a = 2 * math.pi * i / 18
    m = Circle((math.cos(a), math.sin(a)), 0.085, color="#d23c3c" if i % 2 == 0 else "#2f6fd0", zorder=3)
    ax_dial.add_patch(m); mags.append(m)
mark = Circle((0, 1.0), 0.13, fill=False, ec="#ffd34d", lw=3.5, zorder=4)
ax_dial.add_patch(mark)
ax_dial.plot([0, 0], [1.12, 1.24], color=INK, lw=4, solid_capstyle="round")       # fixed sensor position
ax_dial.text(-2.5, 1.02, "자석 링 (모형)", fontsize=17, color=MUTED, va="top")
ax_dial.text(-2.5, -1.12, "노란 원 = 링의 한 점\n위쪽 눈금 = 센서 위치", fontsize=13, color=MUTED, va="bottom")
spd_txt = ax_dial.text(2.5, 1.02, "0.0 카운트/s", fontsize=22, fontweight="bold", color=INK, va="top", ha="right")
rpm_txt = ax_dial.text(2.5, 0.72, "0.00 바퀴/s", fontsize=16, color=MUTED, va="top", ha="right")
arc = Wedge((0, 0), 0.72, 90, 90, width=0.1, color=UP, alpha=0.9, zorder=2)
ax_dial.add_patch(arc)

ax = fig.add_subplot(gs[:, 2]); ax.set_facecolor(PANEL)
for s in ax.spines.values():
    s.set_color(GRID)
ax.tick_params(colors=MUTED, labelsize=13)
ax.grid(color=GRID, lw=1)
ax.set_xlabel("시간 [s]", fontsize=15, color=MUTED)
ax.set_ylabel("카운트", fontsize=15, color=MUTED)
ax.text(0.02, 0.97, f"카운트 그래프 (최근 {WINDOW_S:.0f}초)", fontsize=17, color=MUTED, transform=ax.transAxes, va="top")
(line,) = ax.plot([], [], color=ACC, lw=3)
(dot,) = ax.plot([], [], "o", color=ACC, ms=11)
rev_lines = []
ax2 = ax.secondary_yaxis("right", functions=(lambda c: c / COUNTS_PER_REV, lambda r: r * COUNTS_PER_REV))
ax2.tick_params(colors=MUTED, labelsize=13); ax2.set_ylabel("바퀴", fontsize=15, color=MUTED)

view = {"zero": None, "paused": False, "frozen": None}


def on_key(ev):
    if ev.key == "q":
        stop.set(); plt.close(fig)
    elif ev.key == "r":
        with lock:
            view["zero"] = C[-1] if C else 0
    elif ev.key == " ":
        view["paused"] = not view["paused"]
    elif ev.key in ("g", "x"):
        ser = state.get("ser")
        if ser is not None:
            try:
                ser.write(b"relay on\n" if ev.key == "g" else b"relay off\n")
            except Exception:
                pass


fig.canvas.mpl_connect("key_press_event", on_key)


def update(_):
    with lock:
        t = list(T); c = list(C)
    alive = time.time() - state["last_rx"] < 1.0 or bool(args.replay)
    status_txt.set_text(state["msg"] + ("" if alive or not state["ok"] else "  ·  데이터 끊김") + ("  ·  일시정지" if view["paused"] else ""))
    status_txt.set_color(ACC if (state["ok"] and alive) else "#ff6b5e")
    relay, estop, rc = state.get("relay"), state.get("estop"), state.get("rc")
    parts = ["릴레이 " + ("DBW" if relay == "DBW" else "순정 ECU" if relay == "STOCK" else "?"),
             "E-stop " + ("풀림" if estop else "눌림/선 끊김" if estop is False else "?")]
    if rc and rc[0]:
        parts.append(("SwA 수동" if rc[2] > 1700 else "SwA Teensy") + f" (CH5 {rc[2]})")
    else:
        parts.append("수신기 신호 없음")
    drive_txt.set_text("   ·   ".join(parts))
    drive_txt.set_color("#ff6b5e" if estop is False else ACC if (relay == "DBW" and rc and rc[0] and rc[2] > 1700) else MUTED)
    if not t:
        return
    if view["zero"] is None:
        view["zero"] = c[0]
    z = view["zero"]
    now, cur = t[-1], c[-1] - z
    # speed over the last 0.3 s
    k = len(t) - 1
    while k > 0 and now - t[k] < 0.3:
        k -= 1
    v = (c[-1] - c[k]) / max(now - t[k], 1e-3) if k < len(t) - 1 else 0.0
    col = UP if v > 1.5 else DOWN if v < -1.5 else IDLE
    cnt_txt.set_text(f"{cur:+d}" if cur else "0"); cnt_txt.set_color(INK if col == IDLE else col)
    rev_txt.set_text(f"{cur / COUNTS_PER_REV:+.2f}")
    dir_txt.set_text("정방향 ▲ (+)" if v > 1.5 else "역방향 ▼ (−)" if v < -1.5 else "정지"); dir_txt.set_color(col)
    spd_txt.set_text(f"{v:+.1f} 카운트/s"); spd_txt.set_color(INK if col == IDLE else col)
    rpm_txt.set_text(f"{v / COUNTS_PER_REV:+.2f} 바퀴/s")
    ang = 2 * math.pi * (cur % COUNTS_PER_REV) / COUNTS_PER_REV
    for i, m in enumerate(mags):
        a = 2 * math.pi * i / 18 + ang
        m.center = (math.sin(a), math.cos(a))
    mark.center = (math.sin(ang), math.cos(ang))
    sweep = max(-170.0, min(170.0, v * 4.0))             # direction arc, grows with speed
    arc.set_color(col)
    if sweep >= 0:
        arc.set_theta1(90 - sweep); arc.set_theta2(90)
    else:
        arc.set_theta1(90); arc.set_theta2(90 - sweep)
    if view["paused"]:
        return
    i0 = 0
    while i0 < len(t) and t[i0] < now - WINDOW_S:
        i0 += 1
    xs = t[i0:]; ys = [x - z for x in c[i0:]]
    line.set_data(xs, ys); dot.set_data([xs[-1]], [ys[-1]]); line.set_color(ACC)
    ax.set_xlim(max(0.0, now - WINDOW_S), max(WINDOW_S, now) + 0.4)
    lo, hi = min(ys), max(ys)
    span = max(hi - lo, COUNTS_PER_REV * 0.6)
    mid = (hi + lo) / 2
    ax.set_ylim(mid - span * 0.62, mid + span * 0.62)
    for ln in rev_lines:
        ln.remove()
    rev_lines.clear()
    y0, y1 = ax.get_ylim()
    for n in range(math.ceil(y0 / COUNTS_PER_REV), math.floor(y1 / COUNTS_PER_REV) + 1):
        rev_lines.append(ax.axhline(n * COUNTS_PER_REV, color="#ffd34d" if n else MUTED, lw=1.2, ls="--", alpha=0.55))


if args.shot:
    time.sleep(0.5 if args.replay else 2.5)
    update(0)
    fig.savefig(args.shot, dpi=80, facecolor=BG)
    stop.set()
    print(args.shot)
    sys.exit(0)

ani = FuncAnimation(fig, update, interval=40, cache_frame_data=False)
try:
    plt.show()
finally:
    stop.set()
    time.sleep(0.3)

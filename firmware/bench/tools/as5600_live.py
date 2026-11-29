#!/usr/bin/env python3
"""Live AS5600 steering-angle check for the closed_loop_check bench sketch (bench checks, demos, video).

  python3 firmware/bench/tools/as5600_live.py              # open the first /dev/ttyACM*, show the window
  python3 firmware/bench/tools/as5600_live.py --demo       # no Teensy: fake data, to try the window
  python3 firmware/bench/tools/as5600_live.py --shot a.png # draw one frame to a file and exit (no window)

It sends `slog on` and reads the sketch's 100 Hz rows
  S,t_ms,raw,agc,status,read_ok,magnet_ok,enc,rc_fresh,ch1,ch5
and shows, live:
  - the angle the sensor reads (0..360 from the raw 12-bit value) and the angle turned since zero,
    with the 0/360 seam unwrapped so one full turn reads 360, not a jump back to 0;
  - the magnet state from the STATUS register (MD / ML / MH): OK, too weak (too far), too strong
    (too close), no magnet, or no I2C answer;
  - AGC against the 40..90 band (docs/build/03-electrical.md, breadboard step 4: target ~64 on a
    3.3 V board). High AGC = weak field = magnet too far; low AGC = magnet too close;
  - a dial that turns with the magnet, a scrolling angle graph and a scrolling AGC graph;
  - running checks: I2C answer rate, share of samples with a healthy magnet, noise while still,
    the largest continuous turn each way.

Every row is saved, unchanged, to ~/mrider_bench_logs/as5600_live_<time>.txt, the same format
record_sensors.py writes, so `python3 firmware/bench/tools/sensor_report.py <that file>` makes the
report figures afterwards. A short summary is printed when the window closes.

Keys in the window:  r = set zero here   space = pause the graphs   q = quit
The serial port is used by ONE program at a time: close steer_console / hall_live / pio monitor first.
"""
import argparse
import collections
import datetime as dt
import glob
import math
import os
import statistics
import sys
import threading
import time

COUNTS = 4096                 # AS5600 12-bit
AGC_LO, AGC_HI, AGC_TARGET = 40, 90, 64
MD, ML, MH = 0x20, 0x10, 0x08  # STATUS register 0x0B bits
WINDOW_S = 20.0

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--port", default=None)
ap.add_argument("--demo", action="store_true", help="fake data instead of a Teensy")
ap.add_argument("--shot", default=None, help="render one frame to this PNG and exit")
ap.add_argument("--out", default=os.path.expanduser("~/mrider_bench_logs"))
args = ap.parse_args()

import matplotlib
matplotlib.use("Agg" if args.shot else "TkAgg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.animation import FuncAnimation
from matplotlib.patches import Circle, Rectangle

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
if os.path.exists(FONT):
    fm.fontManager.addfont(FONT)
    fm.fontManager.addfont(FONT.replace("Regular", "Bold"))
    plt.rcParams["font.family"] = fm.FontProperties(fname=FONT).get_name()
plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["toolbar"] = "None"

BG, PANEL, INK, MUTED, GRID = "#0f1412", "#161d1a", "#e8efe9", "#93a39a", "#2a3530"
OK, WARN, BAD, ACC, BLUE = "#3cc99a", "#f5b942", "#ff6b5e", "#3aa0ff", "#3aa0ff"


def mag_state(read_ok, status):
    """(label, colour, hint) for one sample."""
    if not read_ok:
        return "I²C 응답 없음", BAD, "배선 SDA 18 / SCL 19 · 3.3 V · GND 확인"
    if not status & MD:
        return "자석 없음", BAD, "칩 정중앙 위에 자석을 놓으세요"
    if status & ML:
        return "자석 약함 (멀다)", WARN, "자석을 칩에 더 가깝게"
    if status & MH:
        return "자석 강함 (가깝다)", WARN, "자석을 칩에서 조금 떨어뜨리세요"
    return "자석 정상", OK, ""


# ------------------------------------------------------------------------------------------ data
lock = threading.Lock()
T = collections.deque(maxlen=9000)       # s since start
RAW = collections.deque(maxlen=9000)     # 0..4095
UNW = collections.deque(maxlen=9000)     # unwrapped angle [deg] since start (counts * 360/4096)
AGC = collections.deque(maxlen=9000)
STA = collections.deque(maxlen=9000)     # status byte
ROK = collections.deque(maxlen=9000)     # read ok
MOK = collections.deque(maxlen=9000)     # magnet ok (MD and not ML/MH)
state = {"ok": False, "msg": "Teensy 연결 중…", "last_rx": 0.0, "rows": 0, "read_ok": 0, "mag_ok": 0,
         "log": None}
unwrap = {"prev": None, "acc": 0.0}
stop = threading.Event()


def push(t, raw, agc, status, read_ok, mag_ok):
    with lock:
        if read_ok and (status & MD):
            if unwrap["prev"] is not None:
                d = raw - unwrap["prev"]
                d -= COUNTS * round(d / COUNTS)          # shortest way across the 0/4095 seam
                unwrap["acc"] += d * 360.0 / COUNTS
            unwrap["prev"] = raw
        T.append(t); RAW.append(raw); UNW.append(unwrap["acc"]); AGC.append(agc); STA.append(status)
        ROK.append(read_ok); MOK.append(mag_ok)
        state["rows"] += 1; state["read_ok"] += read_ok; state["mag_ok"] += mag_ok
        state["last_rx"] = time.time()


def demo_reader():
    t0 = time.time(); ang = 1000.0
    state.update(ok=True, msg="데모 데이터 (Teensy 아님)")
    while not stop.is_set():
        t = time.time() - t0
        ang += (35 * math.sin(t / 2.5) if (t % 12) < 8 else 0.0) * 0.01 * COUNTS / 360
        agc = int(70 + 25 * math.sin(t / 5.0))
        status = MD | (ML if agc > 92 else 0)
        push(t, int(ang) % COUNTS, agc, status, 1, int(agc <= 92))
        time.sleep(0.01)


def serial_reader():
    try:
        import serial
    except ImportError:
        state["msg"] = "pyserial 없음: pip install pyserial"
        return
    port = args.port or (sorted(glob.glob("/dev/ttyACM*")) or [None])[0]
    if not port:
        state["msg"] = "/dev/ttyACM* 없음 — Teensy USB를 확인하세요"
        return
    try:
        ser = serial.Serial(port, 115200, timeout=0.1)
    except Exception as e:
        state["msg"] = f"{port} 열기 실패: {e}"
        return
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "as5600_live_" + dt.datetime.now().strftime("%Y%m%d_%H%M%S") + ".txt")
    log = open(path, "w")
    state["log"] = path
    time.sleep(0.3)
    ser.reset_input_buffer()
    ser.write(b"slog on\n")
    state.update(ok=True, msg=f"{port} 연결됨")
    buf = b""; t0 = None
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
                if len(p) < 7 or p[0] != "S":
                    continue
                try:
                    t_ms, raw, agc, status, rok, mok = (int(p[1]), int(p[2]), int(p[3]), int(p[4]), int(p[5]), int(p[6]))
                except ValueError:
                    continue
                log.write(text + "\n")
                if t0 is None:
                    t0 = t_ms
                push((t_ms - t0) / 1000.0, raw, agc, status, rok, mok)
    except Exception as e:
        state.update(ok=False, msg=f"시리얼 오류: {e}")
    finally:
        try:
            ser.write(b"slog off\n"); time.sleep(0.1); ser.close()
        except Exception:
            pass
        log.close()


threading.Thread(target=demo_reader if args.demo else serial_reader, daemon=True).start()


# ------------------------------------------------------------------------------------------ checks
def runs_extent(t, unw, mok):
    """Largest continuous increase / decrease [deg] inside stretches where the magnet stayed healthy."""
    best_up = best_dn = 0.0
    i = 0; n = len(t)
    while i < n:
        if not mok[i]:
            i += 1; continue
        j = i
        lo = hi = unw[i]; lo_i = hi_i = i
        up = dn = 0.0
        while j < n and mok[j]:
            v = unw[j]
            up = max(up, v - lo); dn = max(dn, hi - v)
            if v < lo: lo = v
            if v > hi: hi = v
            j += 1
        best_up, best_dn = max(best_up, up), max(best_dn, dn)
        i = j
    return best_up, best_dn


def still_noise(t, unw, mok, win=1.0):
    """1-sigma of the angle over the last `win` s, if the magnet was healthy and the angle barely moved."""
    if not t:
        return None
    k = len(t) - 1
    while k > 0 and t[-1] - t[k] < win:
        k -= 1
    seg = [unw[i] for i in range(k, len(t)) if mok[i]]
    if len(seg) < 20 or max(seg) - min(seg) > 2.0:
        return None
    return statistics.pstdev(seg)


# ------------------------------------------------------------------------------------------ figure
fig = plt.figure(figsize=(16, 9), facecolor=BG)
try:
    fig.canvas.manager.set_window_title("AS5600 조향각 센서 실시간 점검")
except Exception:
    pass
gs = fig.add_gridspec(3, 3, width_ratios=[1.0, 1.0, 2.2], height_ratios=[1.0, 1.0, 0.95],
                      left=0.035, right=0.975, top=0.85, bottom=0.08, wspace=0.17, hspace=0.32)
fig.text(0.035, 0.935, "AS5600 조향각 센서 실시간 점검", fontsize=30, fontweight="bold", color=INK)
fig.text(0.035, 0.892, "I²C 0x36 (Teensy 핀 18 SDA, 19 SCL) · 12비트 = 4096카운트 = 360° · 100 Hz · 자석 상태 = STATUS 레지스터 MD/ML/MH",
         fontsize=14, color=MUTED)
status_txt = fig.text(0.975, 0.935, "", fontsize=13, color=MUTED, ha="right")
fig.text(0.035, 0.025, "r = 여기를 0으로   space = 일시정지   q = 종료 (종료 시 요약 출력)", fontsize=12, color=MUTED)


def panel(ax):
    ax.set_facecolor(PANEL)
    for s in ax.spines.values():
        s.set_color(GRID)
    ax.set_xticks([]); ax.set_yticks([])


ax_ang = fig.add_subplot(gs[0, 0]); panel(ax_ang)
ax_ang.text(0.06, 0.86, "돌린 각도 (0점 기준)", fontsize=16, color=MUTED, transform=ax_ang.transAxes)
ang_txt = ax_ang.text(0.5, 0.45, "0.0°", fontsize=58, fontweight="bold", color=INK, ha="center", va="center", transform=ax_ang.transAxes)
raw_txt = ax_ang.text(0.5, 0.1, "센서 각도 0.0° (raw 0)", fontsize=14, color=MUTED, ha="center", transform=ax_ang.transAxes)

ax_mag = fig.add_subplot(gs[0, 1]); panel(ax_mag)
ax_mag.text(0.06, 0.86, "자석 상태", fontsize=16, color=MUTED, transform=ax_mag.transAxes)
mag_txt = ax_mag.text(0.5, 0.55, "-", fontsize=30, fontweight="bold", color=MUTED, ha="center", va="center", transform=ax_mag.transAxes)
hint_txt = ax_mag.text(0.5, 0.28, "", fontsize=14, color=MUTED, ha="center", va="center", transform=ax_mag.transAxes)
rate_txt = ax_mag.text(0.5, 0.08, "", fontsize=12.5, color=MUTED, ha="center", transform=ax_mag.transAxes)

ax_dial = fig.add_subplot(gs[1, 0]); panel(ax_dial)
ax_dial.set_ylim(-1.35, 1.35); ax_dial.set_aspect("equal", adjustable="datalim")
ax_dial.add_patch(Circle((0, 0), 1.0, fill=False, ec=GRID, lw=3))
for k in range(12):
    a = math.radians(k * 30)
    ax_dial.plot([0.9 * math.sin(a), 1.0 * math.sin(a)], [0.9 * math.cos(a), 1.0 * math.cos(a)], color=MUTED, lw=1.5)
for k, lab in enumerate(["0°", "90°", "180°", "270°"]):
    a = math.radians(k * 90)
    ax_dial.text(1.2 * math.sin(a), 1.2 * math.cos(a), lab, color=MUTED, fontsize=11, ha="center", va="center")
needle, = ax_dial.plot([0, 0], [0, 0.85], color=ACC, lw=5, solid_capstyle="round")
ax_dial.add_patch(Circle((0, 0), 0.07, color=INK))
ax_dial.text(0.04, 0.88, "센서가 읽은\n자석 방향", fontsize=13, color=MUTED, transform=ax_dial.transAxes, va="top")

ax_agc = fig.add_subplot(gs[1, 1]); panel(ax_agc)
ax_agc.set_xlim(0, 140); ax_agc.set_ylim(0, 1)
ax_agc.text(0.06, 0.86, "자석 간격 AGC", fontsize=16, color=MUTED, transform=ax_agc.transAxes)
ax_agc.add_patch(Rectangle((0, 0.38), 140, 0.16, color=GRID))
ax_agc.add_patch(Rectangle((AGC_LO, 0.38), AGC_HI - AGC_LO, 0.16, color=OK, alpha=0.35))
ax_agc.plot([AGC_TARGET, AGC_TARGET], [0.34, 0.58], color=OK, lw=2)
for v in (0, AGC_LO, AGC_TARGET, AGC_HI, 128):
    ax_agc.text(v, 0.27, str(v), color=MUTED, fontsize=10.5, ha="center")
ax_agc.text(4, 0.6, "← 가깝다/강함", fontsize=10.5, color=MUTED); ax_agc.text(136, 0.6, "멀다/약함 →", fontsize=10.5, color=MUTED, ha="right")
agc_mark, = ax_agc.plot([0], [0.46], marker="v", ms=20, color=INK, transform=ax_agc.transData)
agc_txt = ax_agc.text(0.5, 0.08, "", fontsize=15, fontweight="bold", color=INK, ha="center", transform=ax_agc.transAxes)

ax_chk = fig.add_subplot(gs[2, 0:2]); panel(ax_chk)
ax_chk.text(0.03, 0.85, "점검 (이번 실행 전체)", fontsize=15, color=MUTED, transform=ax_chk.transAxes)
chk_rows = []
for i in range(4):
    lt = ax_chk.text(0.03, 0.62 - i * 0.19, "", fontsize=13.5, color=INK, transform=ax_chk.transAxes)
    rt = ax_chk.text(0.97, 0.62 - i * 0.19, "", fontsize=13.5, fontweight="bold", color=MUTED, ha="right", transform=ax_chk.transAxes)
    chk_rows.append((lt, rt))

ax = fig.add_subplot(gs[0:2, 2]); ax.set_facecolor(PANEL)
ax_a2 = fig.add_subplot(gs[2, 2], sharex=ax); ax_a2.set_facecolor(PANEL)
for a in (ax, ax_a2):
    for s in a.spines.values():
        s.set_color(GRID)
    a.tick_params(colors=MUTED, labelsize=12); a.grid(color=GRID, lw=1)
ax.text(0.02, 0.97, f"돌린 각도 [°] (최근 {WINDOW_S:.0f}초)", fontsize=15, color=MUTED, transform=ax.transAxes, va="top")
ax_a2.text(0.02, 0.93, "AGC", fontsize=14, color=MUTED, transform=ax_a2.transAxes, va="top")
ax.tick_params(labelbottom=False)
ax_a2.set_xlabel("시간 [s]", fontsize=14, color=MUTED)
(l_ok,) = ax.plot([], [], color=ACC, lw=2.8)
(l_bad,) = ax.plot([], [], color=WARN, lw=1.6, alpha=0.8)
(dot,) = ax.plot([], [], "o", color=ACC, ms=10)
(l_agc,) = ax_a2.plot([], [], color="#e8c26a", lw=2)
ax_a2.axhspan(AGC_LO, AGC_HI, color=OK, alpha=0.15)
ax_a2.set_ylim(0, 140)
turn_lines = []

view = {"zero": 0.0, "paused": False}


def on_key(ev):
    if ev.key == "q":
        stop.set(); plt.close(fig)
    elif ev.key == "r":
        with lock:
            view["zero"] = UNW[-1] if UNW else 0.0
    elif ev.key == " ":
        view["paused"] = not view["paused"]


fig.canvas.mpl_connect("key_press_event", on_key)


def update(_):
    with lock:
        t = list(T); raw = list(RAW); unw = list(UNW); agc = list(AGC); sta = list(STA); rok = list(ROK); mok = list(MOK)
        rows, n_rok, n_mok = state["rows"], state["read_ok"], state["mag_ok"]
    alive = time.time() - state["last_rx"] < 1.0
    status_txt.set_text(state["msg"] + ("" if alive or not state["ok"] else "  ·  데이터 끊김") + ("  ·  일시정지" if view["paused"] else ""))
    status_txt.set_color(OK if (state["ok"] and alive) else BAD)
    if not t:
        return
    z = view["zero"]
    cur = unw[-1] - z
    lab, col, hint = mag_state(rok[-1], sta[-1])
    ang_txt.set_text(f"{cur:+.1f}°"); ang_txt.set_color(INK if mok[-1] else WARN)
    raw_txt.set_text(f"센서 각도 {raw[-1] * 360.0 / COUNTS:5.1f}°  (raw {raw[-1]})")
    mag_txt.set_text(lab); mag_txt.set_color(col); hint_txt.set_text(hint)
    rate_txt.set_text(f"I²C 응답 {100.0 * n_rok / rows:.1f} %  ·  자석 정상 {100.0 * n_mok / rows:.1f} %")
    a = math.radians(raw[-1] * 360.0 / COUNTS)
    needle.set_data([0, 0.85 * math.sin(a)], [0, 0.85 * math.cos(a)]); needle.set_color(ACC if mok[-1] else WARN)
    g = agc[-1]
    agc_mark.set_data([min(g, 139)], [0.46])
    in_band = AGC_LO <= g <= AGC_HI
    agc_txt.set_text(f"AGC {g}  →  " + ("권장 범위 안" if in_band else ("자석이 가까움" if g < AGC_LO else "자석이 멀거나 약함")))
    agc_txt.set_color(OK if in_band else WARN)
    # checks over the whole run
    up, dn = runs_extent(t, unw, mok)
    sn = still_noise(t, unw, mok)
    ok_agc = [agc[i] for i in range(len(t)) if mok[i]]
    agc_med = statistics.median(ok_agc) if ok_agc else None
    rows_txt = [
        ("I²C 응답률 (기준 100 %)", f"{100.0 * n_rok / rows:.1f} %", OK if n_rok == rows else BAD),
        (f"AGC 중앙값, 자석 정상 구간 (기준 {AGC_LO}~{AGC_HI})", "-" if agc_med is None else f"{agc_med:.0f}",
         MUTED if agc_med is None else (OK if AGC_LO <= agc_med <= AGC_HI else WARN)),
        ("끊김 없이 돌린 최대 각도 (증가 / 감소)", f"+{up:.0f}° / −{dn:.0f}°", OK if min(up, dn) >= 90 else MUTED),
        ("정지 시 잡음 (최근 1초, 1σ)", ("자석 정상 구간 없음" if not mok[-1] else "움직이는 중") if sn is None else f"±{sn:.2f}°", MUTED if sn is None else (OK if sn < 0.5 else WARN)),
    ]
    for (lt, rt), (a1, a2, c) in zip(chk_rows, rows_txt):
        lt.set_text(a1); rt.set_text(a2); rt.set_color(c)
    if view["paused"]:
        return
    now = t[-1]
    i0 = 0
    while i0 < len(t) and t[i0] < now - WINDOW_S:
        i0 += 1
    xs = t[i0:]
    ys_ok = [unw[i] - z if mok[i] else float("nan") for i in range(i0, len(t))]
    ys_bad = [unw[i] - z if not mok[i] and rok[i] and (sta[i] & MD) else float("nan") for i in range(i0, len(t))]
    l_ok.set_data(xs, ys_ok); l_bad.set_data(xs, ys_bad); dot.set_data([xs[-1]], [cur])
    l_agc.set_data(xs, agc[i0:])
    ax.set_xlim(max(0.0, now - WINDOW_S), max(WINDOW_S, now) + 0.4)
    vals = [v for v in ys_ok + ys_bad if v == v] or [0.0]
    lo, hi = min(vals), max(vals)
    span = max(hi - lo, 30.0); mid = (hi + lo) / 2
    ax.set_ylim(mid - span * 0.62, mid + span * 0.62)
    for ln in turn_lines:
        ln.remove()
    turn_lines.clear()
    y0, y1 = ax.get_ylim()
    for n in range(math.ceil(y0 / 360), math.floor(y1 / 360) + 1):
        turn_lines.append(ax.axhline(n * 360, color="#ffd34d" if n else MUTED, lw=1.2, ls="--", alpha=0.55))


def summary():
    with lock:
        t = list(T); unw = list(UNW); agc = list(AGC); mok = list(MOK)
        rows, n_rok, n_mok = state["rows"], state["read_ok"], state["mag_ok"]
    if not rows:
        print("받은 데이터 없음")
        return
    up, dn = runs_extent(t, unw, mok)
    ok_agc = [agc[i] for i in range(len(t)) if mok[i]]
    print(f"\n--- AS5600 점검 요약 ({t[-1]:.1f} s, {rows} 줄) ---")
    print(f"I2C 응답률     {100.0 * n_rok / rows:.1f} %   (기준 100 %)")
    print(f"자석 정상      {100.0 * n_mok / rows:.1f} %")
    print("AGC 중앙값     " + (f"{statistics.median(ok_agc):.0f}   (기준 {AGC_LO}~{AGC_HI})" if ok_agc else "-  (자석 정상 구간 없음)"))
    print(f"최대 연속 회전  +{up:.0f} / -{dn:.0f} deg   (양방향 90 deg 이상이면 회전 추종 확인)")
    if state["log"]:
        print(f"기록: {state['log']}")
        print(f"그림: python3 firmware/bench/tools/sensor_report.py {state['log']}")


if args.shot:
    time.sleep(3.0)
    update(0)
    fig.savefig(args.shot, dpi=80, facecolor=BG)
    stop.set()
    print(args.shot)
    sys.exit(0)

ani = FuncAnimation(fig, update, interval=50, cache_frame_data=False)
try:
    plt.show()
finally:
    stop.set()
    time.sleep(0.3)
    summary()

#!/usr/bin/env python3
"""Turn a closed_loop_check sensor recording into slide-ready figures and a pass/fail summary.

  python3 firmware/bench/tools/sensor_report.py <recording.txt> [--out DIR] [--cpr 36]

The recording is the raw serial text of closed_loop_check after `scan` and `slog on`
(S,t_ms,raw,agc,status,read_ok,magnet_ok,enc,rc_fresh,ch1,ch5 rows, 100 Hz).
Writes into DIR (default: next to the recording):
  01_as5600_angle.png   raw angle over time, magnet state underneath
  02_as5600_agc.png     AGC (air gap) against the 40..90 band
  03_encoder.png        drive-encoder count, forward and reverse
  04_summary.png        pass/fail table for a slide
  summary.md            the same table as text, with the numbers
Figures are 16:9 at 1920x1080, Korean labels (Noto Sans CJK).
"""
import argparse
import os
import re
import sys
import warnings

warnings.filterwarnings("ignore")
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager as fm

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
FONT_B = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
if os.path.exists(FONT):
    fm.fontManager.addfont(FONT)
    fm.fontManager.addfont(FONT_B)
    plt.rcParams["font.family"] = fm.FontProperties(fname=FONT).get_name()
plt.rcParams["axes.unicode_minus"] = False

SURFACE, INK, INK2, MUTED, GRID = "#fcfcfb", "#0b0b0b", "#52514e", "#8a8983", "#e4e3df"
BLUE, ORANGE, AQUA = "#2a78d6", "#eb6834", "#1baf7a"
GOOD, CRIT, WARN = "#0ca30c", "#d03b3b", "#fab219"
MD, ML, MH = 0x20, 0x10, 0x08


def load(path):
    text = open(path, "rb").read().decode(errors="replace")
    rows = []
    for line in text.splitlines():
        if not line.startswith("S,"):
            continue
        p = line.strip().split(",")
        if len(p) != 11:
            continue
        try:
            rows.append([float(x) for x in p[1:]])
        except ValueError:
            continue
    if not rows:
        sys.exit(f"{path}: no S, rows -- was `slog on` sent?")
    a = np.array(rows)
    d = {k: a[:, i] for i, k in enumerate(
        ["t", "raw", "agc", "status", "read_ok", "mag_ok", "enc", "rc_fresh", "ch1", "ch5"])}
    d["t"] = (d["t"] - d["t"][0]) / 1000.0
    wire = re.search(r"Wire  \(18/19\) AS5600:([^\n]*)", text)
    wire1 = re.search(r"Wire1 \(17/16\) IMU   :([^\n]*)", text)
    d["scan_wire"] = wire.group(1).split() if wire else None
    d["scan_wire1"] = wire1.group(1).split() if wire1 else None
    return d


def style(ax):
    ax.set_facecolor(SURFACE)
    ax.grid(color=GRID, lw=0.8)
    for s in ax.spines.values():
        s.set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=15)


def fig16x9():
    fig = plt.figure(figsize=(19.2, 10.8), dpi=100, facecolor=SURFACE)
    return fig


def mag_state(d):
    st = d["status"].astype(int)
    s = np.full(len(st), "none", dtype=object)
    s[(d["read_ok"] > 0) & ((st & MD) > 0)] = "ok"
    s[(d["read_ok"] > 0) & ((st & ML) > 0)] = "weak"
    s[(d["read_ok"] > 0) & ((st & MH) > 0)] = "strong"
    s[d["read_ok"] == 0] = "nobus"
    return s


def analyse(d, cpr):
    r = {}
    ok = d["mag_ok"] > 0
    r["samples"] = len(d["t"])
    r["duration"] = float(d["t"][-1])
    r["rate_hz"] = (len(d["t"]) - 1) / r["duration"] if r["duration"] > 0 else 0
    r["bus_ok_pct"] = 100.0 * float(np.mean(d["read_ok"] > 0))
    r["mag_ok_s"] = float(np.sum(ok)) / r["rate_hz"] if r["rate_hz"] else 0
    agc_ok = d["agc"][ok]
    r["agc_med"] = float(np.median(agc_ok)) if len(agc_ok) else float("nan")
    r["agc_min"] = float(np.min(agc_ok)) if len(agc_ok) else float("nan")
    r["agc_max"] = float(np.max(agc_ok)) if len(agc_ok) else float("nan")
    # unwrap the raw angle over the magnet-ok stretches -> total rotation, both directions
    raw = d["raw"].copy()
    turns_pos = turns_neg = 0.0
    max_step = 0.0
    seen = np.zeros(4096 // 64, bool)
    prev = None
    for i in range(len(raw)):
        if not ok[i]:
            prev = None
            continue
        seen[int(raw[i]) // 64] = True
        if prev is not None:
            dd = raw[i] - prev
            if dd > 2048:
                dd -= 4096
            if dd < -2048:
                dd += 4096
            max_step = max(max_step, abs(dd))
            if dd > 0:
                turns_pos += dd / 4096
            else:
                turns_neg += -dd / 4096
        prev = raw[i]
    # Sustained rotation: unwrap each contiguous magnet-ok run, then the largest rise / fall
    # inside a run. Summing every +-step would let jitter near the seam pile up into "turns".
    best_up = best_dn = 0.0
    i = 0
    n = len(raw)
    while i < n:
        if not ok[i]:
            i += 1
            continue
        j = i
        while j < n and ok[j]:
            j += 1
        u = np.unwrap(raw[i:j] * 2 * np.pi / 4096) * 4096 / (2 * np.pi)
        if len(u) > 1:
            best_up = max(best_up, float(np.max(u - np.minimum.accumulate(u))))
            best_dn = max(best_dn, float(np.max(np.maximum.accumulate(u) - u)))
        i = j
    r["turns_pos"], r["turns_neg"] = best_up / 4096, best_dn / 4096
    r["coverage_pct"] = 100.0 * float(np.mean(seen))
    r["max_step_deg"] = max_step * 360 / 4096  # per 10 ms sample
    # still segment: the quietest 2 s window while the magnet is ok -> noise
    win = int(2 * r["rate_hz"]) if r["rate_hz"] else 0
    best = None
    if win > 10:
        for i in range(0, len(raw) - win, max(1, win // 4)):
            seg_ok = ok[i:i + win]
            if not np.all(seg_ok):
                continue
            seg = raw[i:i + win]
            if seg.max() - seg.min() > 1000:
                continue
            sd = float(np.std(seg))
            if best is None or sd < best[0]:
                best = (sd, i)
    r["noise_counts"] = best[0] if best else float("nan")
    r["noise_deg"] = r["noise_counts"] * 360 / 4096 if best else float("nan")
    r["still_at"] = d["t"][best[1]] if best else None
    enc = d["enc"]
    r["enc_min"], r["enc_max"], r["enc_end"] = float(enc.min()), float(enc.max()), float(enc[-1])
    de = np.diff(enc)
    r["enc_up"] = float(de[de > 0].sum())
    r["enc_down"] = abs(float(de[de < 0].sum()))
    r["enc_max_jump"] = float(np.abs(de).max()) if len(de) else 0
    # sustained travel, not the +1/-1 chatter of one latch toggling back and forth
    r["enc_rise"] = float(np.max(enc - np.minimum.accumulate(enc)))
    r["enc_fall"] = float(np.max(np.maximum.accumulate(enc) - enc))
    r["cpr"] = cpr
    r["rc_seen"] = bool(np.any(d["rc_fresh"] > 0))
    return r


def plot_angle(d, r, out):
    fig = fig16x9()
    ax = fig.add_axes([0.07, 0.30, 0.90, 0.56])
    style(ax)
    ok = d["mag_ok"] > 0
    md = d["read_ok"] > 0
    md &= (d["status"].astype(int) & MD) > 0          # magnet detected (normal OR weak/strong)
    # Unwrapped: one revolution is one smooth 360 deg ramp instead of a saw tooth at the seam.
    raw = d["raw"]
    u = np.full(len(raw), np.nan)
    acc, prev = 0.0, None
    for i in range(len(raw)):
        if not md[i]:
            prev = None
            continue
        if prev is not None:
            dd = raw[i] - prev
            dd -= 4096 * round(dd / 4096)
            acc += dd
        u[i] = acc
        prev = raw[i]
    deg = u * 360 / 4096
    if np.any(~np.isnan(deg)):
        deg -= np.nanmin(deg[: max(1, np.argmax(~np.isnan(deg)) + 1)])  # start at 0
    ax.plot(d["t"], np.where(md, deg, np.nan), color="#9ec5f4", lw=2.2, label="자석 감지 (약함 포함)")
    ax.plot(d["t"], np.where(ok, deg, np.nan), color=BLUE, lw=2.6, label="자석 정상")
    lo, hi = np.nanmin(deg) if np.any(md) else 0, np.nanmax(deg) if np.any(md) else 360
    lo, hi = min(lo, 0), max(hi, 90)
    ax.set_ylim(lo - 0.06 * (hi - lo), hi + 0.08 * (hi - lo))
    step = 90 if hi - lo <= 1080 else 180
    ax.set_yticks(np.arange(np.floor(lo / step) * step, hi + step, step))
    leg = ax.legend(fontsize=15, loc="upper left", frameon=True)
    leg.get_frame().set_edgecolor(GRID)
    ax.set_ylabel("누적 회전각 [deg]  (기록 시작 = 0)", fontsize=17, color=INK2)
    ax.set_xlim(0, d["t"][-1])
    ax.tick_params(labelbottom=False)
    fig.text(0.07, 0.94, "조향각 센서 AS5600: 자석을 돌렸을 때 읽은 각도", fontsize=28, weight="bold", color=INK)
    fig.text(0.07, 0.895,
             f"0°↔360° 경계를 넘어도 이어서 표시 · 끊김 없는 최대 회전: 증가 {r['turns_pos']*360:.0f}° / 감소 {r['turns_neg']*360:.0f}° · "
             f"0~360° 중 {r['coverage_pct']:.0f}% 구간을 지남"
             + (f" · 정지 시 잡음 ±{r['noise_deg']:.2f}° (1σ)" if not np.isnan(r['noise_deg']) else ""),
             fontsize=16, color=INK2)
    # magnet state strip
    ax2 = fig.add_axes([0.07, 0.17, 0.90, 0.09])
    style(ax2)
    st = mag_state(d)
    colors = {"ok": GOOD, "weak": WARN, "strong": WARN, "none": "#c3c2b7", "nobus": CRIT}
    labels = {"ok": "자석 정상", "weak": "너무 약함(멂)", "strong": "너무 강함(가까움)", "none": "자석 없음", "nobus": "I²C 무응답"}
    i0 = 0
    for i in range(1, len(st) + 1):
        if i == len(st) or st[i] != st[i0]:
            ax2.axvspan(d["t"][i0], d["t"][min(i, len(st) - 1)], color=colors[st[i0]], lw=0)
            i0 = i
    ax2.set_xlim(0, d["t"][-1])
    ax2.set_yticks([])
    ax2.set_xlabel("시간 [s]", fontsize=17, color=INK2)
    present = [k for k in ["ok", "weak", "strong", "none", "nobus"] if np.any(st == k)]
    x = 0.07
    for k in present:
        fig.patches.append(matplotlib.patches.Rectangle((x, 0.05), 0.014, 0.025, transform=fig.transFigure, color=colors[k]))
        fig.text(x + 0.019, 0.062, labels[k], fontsize=15, color=INK, va="center")
        x += 0.15
    fig.text(0.97, 0.062, "자석 상태 (AS5600 STATUS 레지스터 MD/ML/MH)", fontsize=13, color=MUTED, ha="right", va="center")
    fig.savefig(os.path.join(out, "01_as5600_angle.png"), facecolor=SURFACE)
    plt.close(fig)


def plot_agc(d, r, out):
    fig = fig16x9()
    ax = fig.add_axes([0.07, 0.12, 0.90, 0.72])
    style(ax)
    ok = d["mag_ok"] > 0
    ax.axhspan(40, 90, color="#e3f1e8", lw=0, zorder=0)
    ax.axhline(64, color=GOOD, lw=1.5, ls=(0, (5, 4)), zorder=1)
    ax.text(d["t"][-1], 64, " 목표 64", color=GOOD, fontsize=15, va="center", ha="right",
            bbox=dict(fc=SURFACE, ec="none", pad=1))
    ax.text(0.5, 88, "정상 범위 40~90 (3.3 V 보드)", color=GOOD, fontsize=15, va="top")
    ax.plot(d["t"], np.where(ok, d["agc"], np.nan), color=ORANGE, lw=2.2, label="자석 정상")
    ax.plot(d["t"], np.where(~ok, d["agc"], np.nan), color="#c3c2b7", lw=2.2, label="자석 없음/비정상")
    ax.set_ylim(0, 135)
    ax.set_xlim(0, d["t"][-1])
    ax.set_ylabel("AGC (자석이 멀수록 큼)", fontsize=17, color=INK2)
    ax.set_xlabel("시간 [s]", fontsize=17, color=INK2)
    leg = ax.legend(fontsize=15, loc="lower right", frameon=True)
    leg.get_frame().set_edgecolor(GRID)
    fig.text(0.07, 0.94, "조향각 센서 AS5600: 자석 간격(AGC)", fontsize=28, weight="bold", color=INK)
    fig.text(0.07, 0.895,
             f"자석 정상 구간 AGC 중앙값 {r['agc_med']:.0f} (최소 {r['agc_min']:.0f}, 최대 {r['agc_max']:.0f}) · "
             "128은 자석이 없어 최대 증폭이라는 뜻",
             fontsize=16, color=INK2)
    fig.savefig(os.path.join(out, "02_as5600_agc.png"), facecolor=SURFACE)
    plt.close(fig)


def plot_encoder(d, r, out):
    fig = fig16x9()
    ax = fig.add_axes([0.07, 0.12, 0.90, 0.72])
    style(ax)
    ax.plot(d["t"], d["enc"], color=AQUA, lw=2.4, drawstyle="steps-post")
    ax.set_xlim(0, d["t"][-1])
    ax.set_ylabel("엔코더 카운트", fontsize=17, color=INK2)
    ax.set_xlabel("시간 [s]", fontsize=17, color=INK2)
    rng = max(1.0, r["enc_max"] - r["enc_min"])
    ax.set_ylim(r["enc_min"] - 0.1 * rng, r["enc_max"] + 0.15 * rng)
    if r["cpr"]:
        for k in range(int(np.floor(r["enc_min"] / r["cpr"])), int(np.ceil(r["enc_max"] / r["cpr"])) + 1):
            ax.axhline(k * r["cpr"], color=GRID, lw=1.4, zorder=0)
            ax.text(d["t"][-1], k * r["cpr"], f"{k:+d}바퀴 ", color=MUTED, fontsize=13, va="bottom", ha="right")
    fig.text(0.07, 0.94, "구동 엔코더 (홀센서 A·B, QDC 직교 디코딩)", fontsize=28, weight="bold", color=INK)
    fig.text(0.07, 0.895,
             f"최대 연속 증가 {r['enc_rise']:.0f} · 최대 연속 감소 {r['enc_fall']:.0f}카운트 · 최고 {r['enc_max']:.0f} / 최저 {r['enc_min']:.0f} · "
             f"설계값 {r['cpr']}카운트 = 허브 1바퀴 (자석 18개 → 9주기 × 4)",
             fontsize=16, color=INK2)
    fig.savefig(os.path.join(out, "03_encoder.png"), facecolor=SURFACE)
    plt.close(fig)


def checks(d, r):
    c = []
    w = d["scan_wire"]
    c.append(("I²C 버스 (18/19)", "0x36 하나만 응답",
              " ".join(w) if w is not None else "기록 없음",
              None if w is None else (w == ["0x36"])))
    w1 = d["scan_wire1"]
    c.append(("IMU 버스 (17/16)", "0x4A 또는 0x4B 하나",
              " ".join(w1) if w1 is not None else "기록 없음",
              None if w1 is None else (len(w1) == 1 and w1[0] in ("0x4A", "0x4B"))))
    c.append(("AS5600 응답률", "100 %", f"{r['bus_ok_pct']:.1f} %", r["bus_ok_pct"] >= 99.9))
    c.append(("자석 감지", "자석을 대면 정상", f"정상 {r['mag_ok_s']:.1f}초", r["mag_ok_s"] > 2.0))
    c.append(("자석 간격 AGC", "40~90 (목표 64)",
              f"중앙값 {r['agc_med']:.0f}" if not np.isnan(r["agc_med"]) else "자석 정상 구간 없음",
              None if np.isnan(r["agc_med"]) else (40 <= r["agc_med"] <= 90)))
    c.append(("각도 회전", "양방향 끊김 없이 90° 이상",
              f"증가 {r['turns_pos']*360:.0f}° / 감소 {r['turns_neg']*360:.0f}°, 0~360°의 {r['coverage_pct']:.0f}%",
              r["turns_pos"] >= 0.25 and r["turns_neg"] >= 0.25))
    c.append(("각도 잡음 (정지)", "작을수록 좋음",
              f"±{r['noise_deg']:.2f}° (1σ)" if not np.isnan(r["noise_deg"]) else "정지 구간 없음",
              None if np.isnan(r["noise_deg"]) else (r["noise_deg"] <= 0.2)))
    c.append(("엔코더 정방향", f"한 바퀴 ≈ {r['cpr']}카운트 연속 변화",
              f"최대 연속 증가 {r['enc_rise']:.0f}", r["enc_rise"] >= 0.9 * r["cpr"] if r["enc_rise"] >= 9 else (False if r["enc_rise"] + r["enc_fall"] >= 9 else None)))
    c.append(("엔코더 역방향", f"한 바퀴 ≈ {r['cpr']}카운트 연속 변화",
              f"최대 연속 감소 {r['enc_fall']:.0f}", r["enc_fall"] >= 0.9 * r["cpr"] if r["enc_fall"] >= 9 else (False if r["enc_rise"] + r["enc_fall"] >= 9 else None)))
    c.append(("엔코더 튐", "10 ms에 몇 카운트 이하",
              f"최대 {r['enc_max_jump']:.0f}", None if r["enc_up"] + abs(r["enc_down"]) == 0 else r["enc_max_jump"] <= 12))
    return c


def plot_summary(d, r, rows, out):
    fig = fig16x9()
    fig.text(0.06, 0.92, "센서 점검 결과 (bench, closed_loop_check)", fontsize=30, weight="bold", color=INK)
    fig.text(0.06, 0.875, f"기록 {r['duration']:.0f}초, {r['rate_hz']:.0f} Hz · Teensy 4.1 · AS5600 + 홀센서 엔코더 + BNO085 연결 확인",
             fontsize=16, color=INK2)
    cols = [0.06, 0.30, 0.55, 0.86]
    heads = ["항목", "기준", "측정", "판정"]
    y = 0.80
    for x, h in zip(cols, heads):
        fig.text(x, y, h, fontsize=16, color=MUTED, weight="bold")
    fig.add_artist(matplotlib.lines.Line2D([0.06, 0.95], [y - 0.02, y - 0.02], color=GRID, lw=1.5, transform=fig.transFigure))
    dy = 0.074
    for i, (name, crit, meas, ok) in enumerate(rows):
        yy = y - 0.065 - i * dy
        fig.text(cols[0], yy, name, fontsize=19, color=INK, va="center")
        fig.text(cols[1], yy, crit, fontsize=17, color=INK2, va="center")
        fig.text(cols[2], yy, meas, fontsize=19, color=INK, va="center", weight="bold")
        label, col = ("PASS", GOOD) if ok is True else (("FAIL", CRIT) if ok is False else ("확인 필요", "#8a6d00"))
        icon = "✓" if ok is True else ("×" if ok is False else "?")
        fig.text(cols[3], yy, f"{icon} {label}", fontsize=19, color=col, va="center", weight="bold")
        fig.add_artist(matplotlib.lines.Line2D([0.06, 0.95], [yy - dy / 2, yy - dy / 2], color=GRID, lw=0.8,
                                               transform=fig.transFigure))
    fig.savefig(os.path.join(out, "04_summary.png"), facecolor=SURFACE)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("recording")
    ap.add_argument("--out", default=None)
    ap.add_argument("--cpr", type=int, default=36, help="encoder counts per hub revolution (design value)")
    a = ap.parse_args()
    d = load(a.recording)
    out = a.out or os.path.splitext(a.recording)[0] + "_report"
    os.makedirs(out, exist_ok=True)
    r = analyse(d, a.cpr)
    rows = checks(d, r)
    plot_angle(d, r, out)
    plot_agc(d, r, out)
    plot_encoder(d, r, out)
    plot_summary(d, r, rows, out)
    with open(os.path.join(out, "summary.md"), "w") as f:
        f.write(f"# 센서 점검 결과\n\n- 기록: `{os.path.basename(a.recording)}`, {r['duration']:.1f} s, {r['rate_hz']:.0f} Hz\n\n")
        f.write("| 항목 | 기준 | 측정 | 판정 |\n|---|---|---|---|\n")
        for name, crit, meas, ok in rows:
            f.write(f"| {name} | {crit} | {meas} | {'PASS' if ok is True else ('FAIL' if ok is False else '확인 필요')} |\n")
        f.write("\n```\n" + "\n".join(f"{k}: {v}" for k, v in r.items()) + "\n```\n")
    print(open(os.path.join(out, "summary.md")).read())
    print("figures:", out)


if __name__ == "__main__":
    main()

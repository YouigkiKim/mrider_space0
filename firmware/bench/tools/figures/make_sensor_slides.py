#!/usr/bin/env python3
"""Slide figures from the 2026-11-28 bench recordings (closed_loop_check, test board, hand-turned ring)."""
import os, sys, importlib.util
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location("sr", sys.argv[1])
sr = importlib.util.module_from_spec(spec); spec.loader.exec_module(sr)
import matplotlib.pyplot as plt, matplotlib
rev_f, fwd_f = sys.argv[2], sys.argv[3]
rev, fwd = sr.load(rev_f), sr.load(fwd_f)
rr, rf = sr.analyse(rev, 36), sr.analyse(fwd, 36)
mag = sr.load(sys.argv[4]); rm = sr.analyse(mag, 36)
ok_pct = 100.0 * float(np.mean(mag["mag_ok"] > 0))

# --- 01 encoder, both directions ---------------------------------------------------------
fig = sr.fig16x9()
fig.text(0.06, 0.93, "구동 엔코더: 자석 링을 돌리면 방향과 회전량을 읽는다", fontsize=28, weight="bold", color=sr.INK)
fig.text(0.06, 0.885, "홀센서 A·B(DRV5013) → Teensy 4.1 QDC 직교 디코딩 · 테스트보드, 링을 손으로 회전 · 설계값 36카운트 = 1바퀴 (자석 18개)",
         fontsize=16, color=sr.INK2)
for k, (d, r, title, col, key, val) in enumerate([
        (rev, rr, "역방향으로 돌림", sr.ORANGE, "최대 연속 감소", rr["enc_fall"]),
        (fwd, rf, "정방향으로 돌림", sr.BLUE, "최대 연속 증가", rf["enc_rise"])]):
    ax = fig.add_axes([0.06 + k * 0.47, 0.13, 0.40, 0.62])
    sr.style(ax)
    e = d["enc"] - d["enc"][0]
    ax.plot(d["t"], e, color=col, lw=2.4, drawstyle="steps-post")
    lo, hi = min(e.min(), 0), max(e.max(), 0)
    tr = matplotlib.transforms.blended_transform_factory(ax.transAxes, ax.transData)
    for m in range(int(np.ceil((lo - 6) / 36)), int(np.floor((hi + 8) / 36)) + 1):
        ax.axhline(m * 36, color="#c3c2b7", lw=1.4, ls=(0, (4, 3)), zorder=0)
        ax.text(1.008, m * 36, f"{m:+d}바퀴", color=sr.MUTED, fontsize=13, ha="left", va="center", transform=tr)
    ax.set_xlim(0, d["t"][-1]); ax.set_ylim(lo - 6, hi + 8)
    ax.set_xlabel("시간 [s]", fontsize=16, color=sr.INK2)
    if k == 0: ax.set_ylabel("카운트 (기록 시작 = 0)", fontsize=16, color=sr.INK2)
    fig.text(0.06 + k * 0.47, 0.80, title, fontsize=21, weight="bold", color=col)
    fig.text(0.06 + k * 0.47 + 0.40, 0.80, f"{key} {val:.0f}카운트 ≈ {val/36:.1f}바퀴", fontsize=18, color=sr.INK, ha="right", weight="bold")
fig.savefig(os.path.join(HERE, "01_encoder_both_directions.png"), facecolor=sr.SURFACE); plt.close(fig)

# --- 02 summary table --------------------------------------------------------------------
rows = [
    ("I²C 버스 (18/19)", "0x36 하나만 응답", " ".join(rev["scan_wire"] or []), rev["scan_wire"] == ["0x36"]),
    ("IMU 버스 (17/16)", "0x4A 또는 0x4B", " ".join(rev["scan_wire1"] or []), rev["scan_wire1"] in (["0x4A"], ["0x4B"])),
    ("AS5600 통신", "100 % 응답", f"{min(rr['bus_ok_pct'], rf['bus_ok_pct'], rm['bus_ok_pct']):.1f} % ({len(rev['t']) + len(fwd['t']) + len(mag['t']):,}회)", min(rr['bus_ok_pct'], rf['bus_ok_pct'], rm['bus_ok_pct']) >= 99.9),
    ("AS5600 자석 감지", "자석을 대면 계속 정상", f"정상 {rm['mag_ok_s']:.0f}초 / {rm['duration']:.0f}초 ({ok_pct:.0f}%)", False),
    ("AS5600 자석 간격", "AGC 40~90 (목표 64)", f"AGC 중앙값 {rm['agc_med']:.0f} → 자석이 멂", False),
    ("AS5600 각도 읽기", "양방향 연속 90° 이상", f"증가 {rm['turns_pos']*360:.0f}° / 감소 {rm['turns_neg']*360:.0f}°", rm["turns_pos"] >= 0.25 and rm["turns_neg"] >= 0.25),
    ("엔코더 정방향", "한 바퀴 ≈ 36카운트", f"연속 증가 {rf['enc_rise']:.0f}카운트", rf["enc_rise"] >= 32),
    ("엔코더 역방향", "한 바퀴 ≈ 36카운트", f"연속 감소 {rr['enc_fall']:.0f}카운트", rr["enc_fall"] >= 32),
    ("카운트 튐", "10 ms에 2카운트 이하", f"최대 {max(rr['enc_max_jump'], rf['enc_max_jump']):.0f}카운트 / 10 ms", max(rr['enc_max_jump'], rf['enc_max_jump']) <= 2),
    ("루프 주기", "200 Hz (5 ms)", f"{rr['rate_hz'] * 2:.0f} Hz (2틱마다 1줄 기록 기준)", abs(rr['rate_hz'] * 2 - 200) < 2 and abs(rf['rate_hz'] * 2 - 200) < 2),
]
fig = sr.fig16x9()
fig.text(0.06, 0.92, "센서 점검 결과 (11/28, 테스트보드)", fontsize=30, weight="bold", color=sr.INK)
fig.text(0.06, 0.875, "펌웨어 closed_loop_check 한 개로 AS5600 · 홀센서 엔코더 · IMU · RC 수신기를 동시에 확인 · 차량 장착 전",
         fontsize=16, color=sr.INK2)
cols = [0.06, 0.30, 0.53, 0.84]
y = 0.80
for x, h in zip(cols, ["항목", "기준", "측정", "판정"]): fig.text(x, y, h, fontsize=16, color=sr.MUTED, weight="bold")
fig.add_artist(matplotlib.lines.Line2D([0.06, 0.95], [y - 0.02, y - 0.02], color=sr.GRID, lw=1.5, transform=fig.transFigure))
dy = 0.066
for i, (n, c, m, ok) in enumerate(rows):
    yy = y - 0.07 - i * dy
    fig.text(cols[0], yy, n, fontsize=18, color=sr.INK, va="center")
    fig.text(cols[1], yy, c, fontsize=17, color=sr.INK2, va="center")
    fig.text(cols[2], yy, m, fontsize=19, color=sr.INK, va="center", weight="bold")
    lab, col = ("✓ PASS", sr.GOOD) if ok is True else (("× FAIL", sr.CRIT) if ok is False else ("? 다음 단계", "#8a6d00"))
    fig.text(cols[3], yy, lab, fontsize=19, color=col, va="center", weight="bold")
    fig.add_artist(matplotlib.lines.Line2D([0.06, 0.95], [yy - dy / 2, yy - dy / 2], color=sr.GRID, lw=0.8, transform=fig.transFigure))
fig.text(0.06, 0.035, "AS5600은 자석을 손으로 칩 위에 들고 시험 → 간격이 고정되지 않아 자석이 자주 약하게 읽힘. 차량 마운트로 간격 고정 후 재시험 · 엔코더 값은 손으로 돌린 연속 구간의 최대치",
         fontsize=13, color=sr.MUTED)
fig.savefig(os.path.join(HERE, "02_sensor_check_summary.png"), facecolor=sr.SURFACE); plt.close(fig)
print("rev", rr["enc_fall"], "fwd", rf["enc_rise"], "jump", rr["enc_max_jump"], rf["enc_max_jump"], "bus", rr["bus_ok_pct"], rf["bus_ok_pct"])

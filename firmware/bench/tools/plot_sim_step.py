#!/usr/bin/env python3
"""Plot the host step simulation (simulated motor, NOT the car).

  g++ -std=c++17 -O1 -o /tmp/sim_step firmware/bench/test/sim_step.cpp && /tmp/sim_step > sim_step.csv
  python3 firmware/bench/tools/plot_sim_step.py sim_step.csv step.png
"""
import csv, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
for f in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"):
    fm.fontManager.addfont(f)
plt.rcParams["font.family"] = fm.FontProperties(fname="/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc").get_name()
plt.rcParams["axes.unicode_minus"] = False
rows = {"step": [], "stall": []}
for r in csv.DictReader(open(sys.argv[1] if len(sys.argv) > 1 else "sim_step.csv")):
    rows[r["phase"]].append([float(r["t"]), float(r["sp_deg"]), float(r["ang_deg"]), float(r["effort"]), int(r["stall"])])
BLUE, ORG, INK, GREY, RED = "#2a78d6", "#eb6834", "#1b1f24", "#6b7280", "#d92d20"
fig = plt.figure(figsize=(16, 7.6), dpi=120, facecolor="white")
gs = fig.add_gridspec(2, 2, width_ratios=[2.2, 1], height_ratios=[3, 1.2], hspace=0.12, wspace=0.16, left=0.06, right=0.98, top=0.84, bottom=0.15)
fig.text(0.06, 0.94, "Closed-loop 조향 제어: PC 모사 모터에서의 스텝 응답", fontsize=22, fontweight="bold", color=INK)
fig.text(0.06, 0.895, "steer_loop_core.h (PID · 200 Hz) + 모사 모터(불감대 0.05, 200°/s, 지연 50 ms, 기계 끝 ±14°) — 실차 측정이 아님. 임시 게인 kp 3 · ki 2 · kd 0.05",
         fontsize=12.5, color=GREY)
s = rows["step"]; t = [r[0] for r in s]
a1 = fig.add_subplot(gs[0, 0]); a2 = fig.add_subplot(gs[1, 0], sharex=a1)
a1.plot(t, [r[1] for r in s], color=BLUE, lw=2.2, label="목표 각도")
a1.plot(t, [r[2] for r in s], color=ORG, lw=2.4, label="모사 각도")
a1.set_ylabel("조향각 [deg]", fontsize=12); a1.grid(alpha=0.3); a1.legend(loc="upper right", fontsize=11, frameon=False)
a1.tick_params(labelbottom=False)
for x, y, txt, ok in [(0.62, 10.9, "0→+10°: 90% 도달 280 ms", True), (2.9, 3.2, "+10→0°: 645 ms", False), (4.62, -11.6, "0→−10°: 250 ms", True), (6.9, -3.6, "−10→0°: 650 ms", False)]:
    a1.text(x, y, txt, fontsize=11.5, color=INK if ok else RED, fontweight="bold")
a1.set_ylim(-13.5, 13.5)
a2.plot(t, [r[3] for r in s], color="#52514e", lw=1.6); a2.axhline(0, color="#999", lw=0.8)
a2.set_ylabel("effort", fontsize=12); a2.set_xlabel("시간 [s]", fontsize=12); a2.grid(alpha=0.3); a2.set_ylim(-0.42, 0.42)
a2.text(1.2, 0.36, "한계 ±0.35", fontsize=10, color=GREY, va="top")
q = rows["stall"]; tq = [r[0] for r in q]
b1 = fig.add_subplot(gs[0, 1]); b2 = fig.add_subplot(gs[1, 1], sharex=b1)
b1.set_title("바퀴가 막혔을 때 (STALL 보호)", fontsize=14, fontweight="bold", loc="left", color=INK)
b1.plot(tq, [r[1] for r in q], color=BLUE, lw=2.2, label="목표 +10°"); b1.plot(tq, [r[2] for r in q], color=ORG, lw=2.4, label="모사 각도 (안 움직임)")
b1.axvline(0.5, color=RED, lw=1.5, ls="--"); b1.text(0.53, 5, "0.5 s 뒤 STALL 판정\n→ 출력 차단(disarm)", fontsize=11.5, color=RED, fontweight="bold")
b1.set_ylim(-1, 12); b1.grid(alpha=0.3); b1.legend(loc="lower right", fontsize=10, frameon=False); b1.tick_params(labelbottom=False)
b2.plot(tq, [r[3] for r in q], color="#52514e", lw=1.6); b2.axvline(0.5, color=RED, lw=1.5, ls="--")
b2.set_xlabel("시간 [s]", fontsize=12); b2.grid(alpha=0.3); b2.set_ylim(-0.05, 0.42)
fig.text(0.06, 0.025, "Merge 1 기준: 90% 도달 ≤ 400 ms · 오버슈트 ≤ 15% · 정상상태 오차 ≤ 1°.  모사 결과: 오버슈트 ≤ 1.1%, 정상상태 ≤ 0.55° 충족 · 복귀 스텝 도달 시간은 기준 초과 → 실차에서 게인 튜닝 필요",
         fontsize=11.5, color=INK)
fig.savefig(sys.argv[2] if len(sys.argv) > 2 else "closed_loop_sim_step.png", facecolor="white")

#!/usr/bin/env python3
"""Block diagram of the closed_loop_check steering loop -> ../21_closed_loop_block.png"""
import sys, cairosvg
INK, GREY, BLUE, ORG, RED, GRN = "#0f172a", "#64748b", "#1d4ed8", "#c2410c", "#b91c1c", "#15803d"
o = []
def a(s): o.append(s)
def t(x, y, s, sz=20, col=INK, w="normal", anc="middle"):
    a(f'<text x="{x}" y="{y}" font-size="{sz}" fill="{col}" font-weight="{w}" text-anchor="{anc}">{s}</text>')
def box(x, y, w, h, title, lines, col=BLUE, fill="#eff6ff"):
    a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{fill}" stroke="{col}" stroke-width="3"/>')
    t(x + w / 2, y + 34, title, 21, col, "bold")
    for i, l in enumerate(lines): t(x + w / 2, y + 62 + i * 24, l, 16, INK)
def arrow(pts, col=INK, lab=None, lx=0, ly=0):
    a('<polyline fill="none" stroke="%s" stroke-width="3.5" marker-end="url(#ah)" points="%s"/>' % (col, " ".join(f"{x},{y}" for x, y in pts)))
    if lab: t(lx, ly, lab, 15, GREY)
W, H = 1800, 800
a(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="\'Noto Sans CJK KR\',sans-serif">')
a(f'<rect width="{W}" height="{H}" fill="#fff"/>')
a('<defs><marker id="ah" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="#0f172a"/></marker></defs>')
t(40, 50, "조향 위치 제어 루프 (closed_loop_check · 200 Hz)", 30, INK, "bold", "start")
y = 110; h = 130
box(40, y, 200, h, "목표 각도", ["시리얼 sp / step", "또는 RC 스틱(CH1)"], GRN, "#f0fdf4")
box(290, y, 190, h, "목표 제한", ["소프트 리밋", "안쪽 0.5°로 자름"])
a(f'<circle cx="540" cy="{y+h/2}" r="24" fill="#fff" stroke="{INK}" stroke-width="3"/>'); t(540, y + h / 2 + 8, "Σ", 26, INK, "bold")
t(516, y + h / 2 - 32, "+", 20, INK, "bold"); t(566, y + h / 2 + 54, "−", 22, INK, "bold")
box(610, y, 250, h, "PID", ["P: 오차", "I: 한계 ±0.2 · anti-windup", "D: 측정값 미분 (20 Hz LPF)"])
box(910, y, 190, h, "출력 제한", ["|effort| ≤ emax", "리밋 밖 방향 0"])
box(1150, y, 200, h, "Teensy 핀 2", ["서보 펄스 50 Hz", "1500 µs ± effort"], ORG, "#fff7ed")
box(1400, y, 170, h, "신호 MUX", ["CH5로 Teensy/", "수신기 선택"], ORG, "#fff7ed")
box(1610, y, 160, h, "MDDS30", ["모터", "드라이버"], ORG, "#fff7ed")
my = y + h / 2
for x0, x1 in [(240, 290), (480, 516), (564, 610), (860, 910), (1100, 1150), (1350, 1400), (1570, 1610)]:
    arrow([(x0, my), (x1, my)])
t(585, my - 12, "오차", 15, GREY)
# plant + feedback row
fy = 360
box(1500, fy, 270, 120, "조향 모터 → 바퀴", ["킹핀 각도 (실측 끝 약 ±14°)"], ORG, "#fff7ed")
arrow([(1690, y + h), (1690, fy)])
box(1060, fy, 300, 120, "AS5600 조향각 센서", ["I²C 0x36 · 매 틱(5 ms) 읽기", "raw → 각도 (영점 · 좌우 끝 보정)"], GRN, "#f0fdf4")
arrow([(1500, fy + 60), (1360, fy + 60)], lab="자석 캡", lx=1430, ly=fy + 48)
box(640, fy, 300, 120, "각도 신뢰 판정", ["버스 · 자석 · 범위 · 3°/틱 점프", "200 ms 연속 정상이어야 신뢰"], RED, "#fef2f2")
arrow([(1060, fy + 60), (940, fy + 60)])
arrow([(640, fy + 60), (540, fy + 60), (540, my + 24)], lab="측정 각도", lx=590, ly=fy + 48)
# safety strip
sy = 540
a(f'<rect x="40" y="{sy}" width="1730" height="220" rx="14" fill="#fef2f2" stroke="{RED}" stroke-width="3"/>')
t(64, sy + 40, "보호 동작 — 아래 중 하나라도 걸리면 출력 0 (disarm), 사람이 다시 arm 해야 동작", 22, RED, "bold", "start")
items = [("워치독 250 ms", "루프가 멈추면 Teensy 리셋"), ("각도 불신", "자석 없음 · I²C 실패 · 값 튐"), ("소프트 리밋 +1° 초과", "바퀴가 끝을 넘어감"),
         ("STALL", "세게 미는데 0.5 s 동안 안 움직임"), ("CH5 = 수신기 모드", "사람이 리모컨으로 넘겨받음"), ("RC 끊김 (RC 모드)", "i-BUS 프레임이 안 들어옴")]
for i, (h1, h2) in enumerate(items):
    x = 64 + (i % 3) * 575; yy = sy + 86 + (i // 3) * 66
    a(f'<circle cx="{x+8}" cy="{yy-7}" r="7" fill="{RED}"/>')
    t(x + 26, yy, h1, 20, INK, "bold", "start"); t(x + 26, yy + 26, h2, 16, GREY, "normal", "start")
a('</svg>')
svg = "\n".join(o)
cairosvg.svg2png(bytestring=svg.encode(), write_to=sys.argv[1], output_width=W)
print(sys.argv[1])

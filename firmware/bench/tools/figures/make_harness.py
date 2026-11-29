#!/usr/bin/env python3
"""Hall bracket -> 4-wire cable -> signal-board DRVS/DRVP wiring figure.  python3 make_harness.py out.svg out.png"""
import math, sys
import cairosvg

svg_out, png_out = sys.argv[1:3]
RED, BLUE, PUR, INK, GREY, GRN = "#dc2626", "#2563eb", "#7c3aed", "#0f172a", "#64748b", "#16a34a"
o = []
def a(s): o.append(s)
def t(x, y, s, sz=22, col=INK, w="normal", anc="start"):
    a(f'<text x="{x}" y="{y}" font-size="{sz}" fill="{col}" font-weight="{w}" text-anchor="{anc}">{s}</text>')
def line(pts, col, w=5):
    a('<polyline fill="none" stroke-linejoin="round" stroke-linecap="round" stroke="%s" stroke-width="%s" points="%s"/>'
      % (col, w, " ".join(f"{x},{y}" for x, y in pts)))
def dot(x, y, col):
    a(f'<circle cx="{x}" cy="{y}" r="7" fill="{col}"/>')
def hop(x, y, col, w=5):  # horizontal wire hopping over a vertical one at x
    a(f'<path d="M{x-12},{y} A12,12 0 0 1 {x+12},{y}" fill="none" stroke="{col}" stroke-width="{w}"/>')

a('<svg xmlns="http://www.w3.org/2000/svg" width="1920" height="1080" viewBox="0 0 1920 1080" '
  'font-family="\'Noto Sans CJK KR\',sans-serif">')
a('<rect width="1920" height="1080" fill="#ffffff"/>')
t(50, 70, "홀센서 배선 — 허브 브래킷 → 4선 케이블(약 1 m) → 신호 기판 DRVS · DRVP", 40, INK, "bold")
t(50, 112, "근거: docs/02_guide/02_power_wire/01_system_wiring_guide.md 연결표, docs/build/03-electrical.md §3.5.2", 22, GREY)

# ---------------- panel 1: bracket ----------------
a('<rect x="40" y="150" width="600" height="620" rx="18" fill="#f8fafc" stroke="#94a3b8" stroke-width="3"/>')
t(60, 190, "① 허브 브래킷 (차량에 장착됨)", 28, INK, "bold")
# magnet ring edge, alternating poles
for i in range(9):
    y0 = 215 + i * 58
    n = i % 2 == 0
    a(f'<rect x="62" y="{y0}" width="46" height="52" rx="6" fill="{"#fecaca" if n else "#bfdbfe"}" stroke="{RED if n else BLUE}" stroke-width="2"/>')
    t(85, y0 + 35, "N" if n else "S", 22, RED if n else BLUE, "bold", "middle")
t(85, 755, "자석 링", 20, GREY, "normal", "middle")
# two TO-92 latches, flat (marked) face toward the ring
for (y, name) in [(270, "H1 (A)"), (440, "H2 (B)")]:
    a(f'<path d="M150,{y} L205,{y} A40,40 0 0 1 205,{y+80} L150,{y+80} Z" fill="#334155"/>')
    t(178, y + 46, "DRV", 15, "#fff", "bold", "middle")
    t(178, y + 64, "5013", 15, "#fff", "bold", "middle")
    t(178, y - 10, name, 22, INK, "bold", "middle")
    for k, (lab, col) in enumerate([("1 VCC", RED), ("2 GND", INK), ("3 OUT", BLUE if y == 270 else PUR)]):
        yy = y + 15 + k * 25
        line([(245, yy), (300, yy)], "#94a3b8", 4)
        t(250, yy - 4, lab, 13, GREY)
# dimension between the sensors
a('<line x1="136" y1="310" x2="136" y2="480" stroke="#475569" stroke-width="2" marker-start="url(#ar)" marker-end="url(#ar)"/>')
a('<defs><marker id="ar" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse">'
  '<path d="M0,0 L10,5 L0,10 z" fill="#475569"/></marker></defs>')
t(146, 405, "6.8 mm", 17, "#475569", "bold")
t(150, 385, "", 1)
t(130, 610, "글씨 면 → 자석 쪽", 17, GREY)
t(130, 634, "다리 순서: 데이터시트", 17, RED, "bold")
# VCC bus x=330, GND bus x=400
line([(300, 285), (330, 285), (330, 690)], RED)
line([(300, 455), (330, 455)], RED)
dot(330, 455, RED); dot(330, 285, RED)
line([(300, 310), (318, 310)], INK); hop(330, 310, INK); line([(342, 310), (400, 310), (400, 690)], INK)
line([(300, 480), (318, 480)], INK); hop(330, 480, INK); line([(342, 480), (400, 480)], INK)
dot(400, 480, INK); dot(400, 310, INK)
# 100 nF at the bracket
line([(330, 690), (355, 690)], RED); line([(375, 690), (400, 690)], INK)
a('<line x1="357" y1="670" x2="357" y2="710" stroke="#0f172a" stroke-width="5"/>')
a('<line x1="373" y1="670" x2="373" y2="710" stroke="#0f172a" stroke-width="5"/>')
t(365, 740, "100 nF — 센서 옆에 납땜", 18, GRN, "bold", "middle")
# outputs to the cable: A 380, B 430, 3V3 520, GND 570 at x=640
line([(300, 335), (318, 335)], BLUE); hop(330, 335, BLUE); line([(342, 335), (388, 335)], BLUE); hop(400, 335, BLUE)
line([(412, 335), (460, 335), (460, 380), (640, 380)], BLUE)
line([(300, 505), (318, 505)], PUR); hop(330, 505, PUR); line([(342, 505), (388, 505)], PUR); hop(400, 505, PUR)
line([(412, 505), (500, 505), (500, 430), (640, 430)], PUR)
line([(330, 535), (388, 535)], RED); hop(400, 535, RED); line([(412, 535), (640, 535)], RED); dot(330, 535, RED)
line([(400, 585), (640, 585)], INK); dot(400, 585, INK)

# ---------------- panel 2: cable ----------------
W = [("A", 380, BLUE), ("B", 430, PUR), ("3.3 V", 535, RED), ("GND", 585, INK)]
cy = 475
for i, (lab, y, col) in enumerate(W):
    pts = [(640, y), (720, y), (770, cy + (y - cy) * 0.3)]
    for k in range(0, 361):
        x = 770 + k
        pts.append((x, cy + 34 * math.sin(2 * math.pi * k / 90 + i * math.pi / 2)))
    pts += [(1180, cy + (y - cy) * 0.3), (1230, y), (1300, y)]
    line(pts, col, 5)
for lab, y, col in W:
    t(655, y - 10, lab, 18, col, "bold")
t(975, 300, "② 4선 케이블 약 1 m", 28, INK, "bold", "middle")
t(975, 340, "허브 → 로직 박스 경로를 실제로 재고 약간 여유", 19, GREY, "normal", "middle")
t(975, 625, "4가닥을 함께 꼬기 (신호선 옆에 GND)", 21, INK, "bold", "middle")
t(975, 657, "모터 전원선과 떨어뜨려 배선", 21, RED, "bold", "middle")
t(975, 689, "신호선 AWG 22–24 · 양 끝에 A / B / 3V3 / GND 라벨", 19, GREY, "normal", "middle")

# ---------------- panel 3: signal board ----------------
a('<rect x="1290" y="150" width="590" height="620" rx="18" fill="#f8fafc" stroke="#94a3b8" stroke-width="3"/>')
t(1310, 190, "③ 신호 기판 (로직 박스)", 28, INK, "bold")
for (y0, name, col, l1, l2) in [(345, "DRVS", BLUE, "A", "B"), (500, "DRVP", RED, "3.3V", "GND")]:
    a(f'<rect x="1300" y="{y0}" width="70" height="120" rx="8" fill="#34d399" stroke="#047857" stroke-width="3"/>')
    for yy in (y0 + 35, y0 + 85):
        a(f'<circle cx="1335" cy="{yy}" r="16" fill="#e2e8f0" stroke="#475569" stroke-width="3"/>')
        a(f'<line x1="1325" y1="{yy-10}" x2="1345" y2="{yy+10}" stroke="#475569" stroke-width="3"/>')
    t(1335, y0 - 10, name, 24, col, "bold", "middle")
    t(1382, y0 + 30, l1, 16, GREY); t(1382, y0 + 80, l2, 16, GREY)
# A -> pin 0, B -> pin 1 with the on-board passives
line([(1351, 380), (1420, 380), (1420, 330), (1710, 330)], BLUE)
line([(1351, 430), (1440, 430), (1440, 470), (1710, 470)], PUR)
line([(1351, 535), (1470, 535)], RED); t(1478, 542, "→ 3.3 V 버스", 20, RED, "bold")
line([(1351, 585), (1470, 585)], INK); t(1478, 592, "→ GND 버스", 20, INK, "bold")
def res(x, y_bot, y_top, lab):
    line([(x, y_bot), (x, y_bot - 25)], "#475569", 3)
    a(f'<rect x="{x-11}" y="{y_top+25}" width="22" height="{y_bot-y_top-50}" fill="#fde68a" stroke="#92400e" stroke-width="2"/>')
    line([(x, y_top + 25), (x, y_top)], "#475569", 3)
    t(x, y_top - 8, "3.3 V", 15, RED, "bold", "middle")
    t(x + 16, (y_bot + y_top) // 2 + 5, lab, 15, "#92400e")
def cap(x, y_top, lab):
    line([(x, y_top), (x, y_top + 18)], "#475569", 3)
    a(f'<line x1="{x-14}" y1="{y_top+18}" x2="{x+14}" y2="{y_top+18}" stroke="#0f172a" stroke-width="4"/>')
    a(f'<line x1="{x-14}" y1="{y_top+28}" x2="{x+14}" y2="{y_top+28}" stroke="#0f172a" stroke-width="4"/>')
    line([(x, y_top + 28), (x, y_top + 42)], "#475569", 3)
    for k, hw in enumerate((14, 9, 4)):
        a(f'<line x1="{x-hw}" y1="{y_top+42+k*5}" x2="{x+hw}" y2="{y_top+42+k*5}" stroke="#0f172a" stroke-width="2"/>')
    t(x - 18, y_top + 30, lab, 15, "#92400e", "normal", "end")
res(1510, 330, 240, "10k"); dot(1510, 330, BLUE)
res(1580, 470, 390, "10k"); dot(1580, 470, PUR)
cap(1630, 330, "1nF"); dot(1630, 330, BLUE)
cap(1660, 470, "1nF"); dot(1660, 470, PUR)
a('<rect x="1480" y="215" width="225" height="300" rx="10" fill="none" stroke="#16a34a" stroke-width="2.5" stroke-dasharray="8 6"/>')
a('<rect x="1712" y="290" width="150" height="220" rx="10" fill="#14532d"/>')
t(1787, 280, "Teensy 4.1", 20, INK, "bold", "middle")
t(1722, 337, "핀 0  QDC A", 18, "#fff", "bold"); t(1722, 477, "핀 1  QDC B", 18, "#fff", "bold")
t(1585, 650, "점선 안 R3·R4(10 kΩ 풀업)와 C1·C2(1 nF)는", 19, GRN, "bold", "middle")
t(1585, 676, "기판 뒷면에 이미 납땜되어 있음", 19, GRN, "bold", "middle")
t(1585, 706, "→ 브래킷 쪽에는 풀업 저항을 달지 않는다", 19, INK, "bold", "middle")
t(1585, 745, "사진 기준: 왼쪽 위 단자 = DRVS, 그 아래 = DRVP", 18, GREY, "normal", "middle")

# ---------------- bottom: order ----------------
steps = [
    ("1  다리 확인", ["DRV5013 TO-92: 글씨 면 기준 1 VCC · 2 GND · 3 OUT", "(데이터시트로 확인 — VCC/GND 반대면 파손)", "두 센서 VCC끼리, GND끼리 묶고 100 nF"]),
    ("2  브레드보드로 먼저 시험", ["브레드보드의 홀센서 2개를 먼저 빼고", "A → 핀 0 줄, B → 핀 1 줄, 3.3 V·GND → 레일", "링 한 바퀴 ≈ ±36 카운트, 방향 따라 부호 반대"]),
    ("3  신호 기판에 고정", ["Teensy 뺀 채 도통(삐): DRVS 위/아래 ↔ 핀 0/1", "DRVP 위 ↔ 3V3,  DRVP 아래 ↔ GND", "확인 후 나사 고정 (VUSB–VIN 컷한 Teensy만)"]),
]
for i, (h, lines) in enumerate(steps):
    x = 40 + i * 627
    a(f'<rect x="{x}" y="800" width="600" height="245" rx="16" fill="#fff7ed" stroke="#f59e0b" stroke-width="3"/>')
    t(x + 24, 845, h, 26, "#9a3412", "bold")
    for k, s in enumerate(lines):
        t(x + 24, 893 + k * 44, s, 20, INK)
a('</svg>')
open(svg_out, "w", encoding="utf-8").write("\n".join(o))
cairosvg.svg2png(url=svg_out, write_to=png_out, output_width=1920)
print(png_out)

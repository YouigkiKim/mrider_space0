#!/usr/bin/env python3
"""Whole bench wiring around the breadboard Teensy (top view, USB up, real pin order) + vehicle mapping.
   python3 make_bench_overall.py out.svg out.png
Pin facts: docs/build/04-firmware.md pin table as used by steer_bench_schematic.svg / signal-board docs."""
import sys
import cairosvg
svg_out, png_out = sys.argv[1:3]
RED, BLUE, PUR, INK, GREY, GRN, ORG, TEAL = "#dc2626", "#2563eb", "#7c3aed", "#0f172a", "#64748b", "#16a34a", "#ea580c", "#0d9488"
o = []
def a(s): o.append(s)
def t(x, y, s, sz=20, col=INK, w="normal", anc="start"):
    a(f'<text x="{x}" y="{y}" font-size="{sz}" fill="{col}" font-weight="{w}" text-anchor="{anc}">{s}</text>')
def line(pts, col, w=4, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    a('<polyline fill="none" stroke-linejoin="round" stroke="%s" stroke-width="%s"%s points="%s"/>' % (col, w, d, " ".join(f"{x},{y}" for x, y in pts)))
def box(x, y, w, h, title, sub="", col=INK, fill="#f8fafc", dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{fill}" stroke="{col}" stroke-width="3"{d}/>')
    t(x + 16, y + 32, title, 22, col, "bold")
    if sub: t(x + 16, y + 58, sub, 17, GREY)
def tag(x, y, s, col, anc="start"):
    w = 13 * len(s) + 24
    x0 = x if anc == "start" else x - w
    a(f'<rect x="{x0}" y="{y-17}" width="{w}" height="30" rx="15" fill="#fff" stroke="{col}" stroke-width="2.5"/>')
    t(x0 + w / 2, y + 5, s, 16, col, "bold", "middle")
def dot(x, y, col): a(f'<circle cx="{x}" cy="{y}" r="6" fill="{col}"/>')

W, H = 1920, 1290
a(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" font-family="\'Noto Sans CJK KR\',sans-serif">')
a(f'<rect width="{W}" height="{H}" fill="#fff"/>')
t(40, 58, "벤치 전체 연결 — 브레드보드 Teensy 4.1 (윗면, USB 위쪽, 실제 핀 순서)", 36, INK, "bold")
t(40, 96, "출처: 레포 steer_bench_schematic.svg · receiver_wiring.svg · 04-firmware.md 핀 표.  실선 = 지금 연결 / 할 것,  점선 = 다음 단계(MUX·모터)", 19, GREY)

# ---- Teensy ----
TX0, TX1, Y0, P = 760, 1160, 200, 33
LEFT = ["GND", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "3.3V", "24", "25", "26", "27", "28", "29", "30", "31", "32"]
RIGHT = ["VIN", "GND", "3.3V", "23", "22", "21", "20", "19", "18", "17", "16", "15", "14", "13", "GND", "41", "40", "39", "38", "37", "36", "35", "34", "33"]
USED_L = {"GND": INK, "0": BLUE, "1": PUR, "2": GREY, "3": GREY}
USED_R = {"VIN": RED, "GND": INK, "3.3V": ORG, "19": TEAL, "18": TEAL, "17": GRN, "16": GRN, "15": RED}
a(f'<rect x="{TX0}" y="{Y0-60}" width="{TX1-TX0}" height="{24*P+70}" rx="16" fill="#14532d"/>')
a(f'<rect x="{(TX0+TX1)/2-45}" y="{Y0-95}" width="90" height="50" rx="6" fill="#cbd5e1" stroke="#475569" stroke-width="2"/>')
t((TX0 + TX1) / 2, Y0 - 63, "USB", 18, INK, "bold", "middle")
t((TX0 + TX1) / 2 + 60, Y0 - 63, "← 노트북 USB (전원 5 V + 시리얼)", 18, GREY)
t((TX0 + TX1) / 2, Y0 + 24 * P - 10, "Teensy 4.1", 26, "#fff", "bold", "middle")
for i, (l, r) in enumerate(zip(LEFT, RIGHT)):
    y = Y0 + i * P
    for (x, lab, used, anc, dx) in [(TX0 + 22, l, USED_L, "start", 18), (TX1 - 22, r, USED_R, "end", -18)]:
        col = used.get(lab) if (lab != "GND" or i < 2) and (lab != "3.3V" or i < 3) else None
        a(f'<circle cx="{x}" cy="{y}" r="9" fill="{col or "#e2e8f0"}" stroke="#fff" stroke-width="2"/>')
        t(x + dx, y + 6, lab, 16, "#fff" if col else "#94a3b8", "bold" if col else "normal", anc)
def R(i): return Y0 + i * P

# ---- left: Hall latches on 0 / 1 ----
box(130, 160, 420, 175, "홀센서 DRV5013 × 2", "브레드보드 왼쪽 · 확인 완료 ✓", BLUE)
t(146, 245, "A OUT → 핀 0,  B OUT → 핀 1", 18, INK)
t(146, 272, "핀마다 10 kΩ → 3.3 V,  1 nF → GND", 17, GREY)
t(146, 299, "VCC → 3.3 V 레일,  GND → GND 레일", 17, GREY)
line([(TX0 + 13, R(1)), (550, R(1))], BLUE); line([(TX0 + 13, R(2)), (550, R(2))], PUR)
line([(TX0 + 13, R(0)), (700, R(0))], INK); tag(700, R(0) - 30, "GND", INK, "end")
# pins 2 / 3 -> MUX (next step)
line([(TX0 + 13, R(3)), (610, R(3)), (610, 420), (550, 420)], GREY, 4, "10 7")
line([(TX0 + 13, R(4)), (640, R(4)), (640, 470), (550, 470)], GREY, 4, "10 7")
box(130, 380, 420, 130, "다음 단계: 신호 MUX", "", GREY, "#fff", "10 7")
t(146, 445, "핀 2 → M1 (조향 PWM)", 18, GREY); t(146, 488, "핀 3 → M2 (구동 PWM)", 18, GREY)

# ---- right: rails ----
t(1250, R(0) - 10, "VIN = USB 5 V → 수신기 전원 (이 브레드보드 Teensy에서만)", 17, RED, "bold")
line([(TX1 - 13, R(1)), (1200, R(1))], INK); tag(1205, R(1), "GND 레일 — 모든 GND 공통", INK)
line([(TX1 - 13, R(2)), (1200, R(2))], ORG); tag(1205, R(2) + 3, "3.3 V 레일 → 센서 VCC · 풀업 (5 V 금지)", ORG)
# AS5600 on 19 / 18
line([(TX1 - 13, R(7)), (1300, R(7)), (1300, 345), (1420, 345)], TEAL)
line([(TX1 - 13, R(8)), (1330, R(8)), (1330, 385), (1420, 385)], TEAL)
box(1420, 300, 360, 130, "AS5600 조향각 센서", "", TEAL)
t(1436, 364, "SCL ← 핀 19,  SDA ← 핀 18", 18, INK); t(1436, 392, "VCC 3.3 V · GND · 4.7 kΩ 풀업", 16, GREY)
t(1436, 419, "I²C 확인 ✓ · 자석 재측정 남음", 16, ORG, "bold")
# IMU on 17 / 16
line([(TX1 - 13, R(9)), (1330, R(9)), (1330, 560), (1420, 560)], GRN)
line([(TX1 - 13, R(10)), (1300, R(10)), (1300, 600), (1420, 600)], GRN)
box(1420, 515, 360, 130, "BNO085 IMU (Wire1)", "", GRN)
t(1436, 579, "SDA1 ← 핀 17,  SCL1 ← 핀 16", 18, INK); t(1436, 607, "VIN 3.3 V · GND", 16, GREY)
t(1436, 634, "주소 0x4A 확인 ✓ · 데이터 기록 남음", 16, ORG, "bold")
# receiver on 15
line([(TX1 - 13, R(11)), (1260, R(11)), (1260, 900), (1440, 900)], RED, 5)
a('<rect x="1420" y="690" width="375" height="330" rx="12" fill="#1e293b" stroke="#dc2626" stroke-width="4"/>')
t(1436, 724, "FS-iA6B 수신기  ← 새로 연결", 22, "#fff", "bold")
t(1436, 750, "라벨을 바로 읽는 방향 (B/VCC 줄이 위)", 15, "#cbd5e1")
# B/VCC row (signal, +, GND)
t(1436, 818, "B/VCC 줄", 16, "#fff", "bold")
for k, (lab, c) in enumerate([("신호", "#475569"), ("+", RED), ("GND", INK)]):
    x = 1640 + k * 50
    a(f'<circle cx="{x}" cy="812" r="10" fill="{c if k else "#475569"}" stroke="#fff" stroke-width="2"/>')
    t(x - 22 if k == 1 else x, 790, lab, 13, "#cbd5e1", "normal", "middle")
line([(TX1 - 13, R(0)), (1860, R(0)), (1860, 770), (1690, 770), (1690, 800)], RED, 5)
line([(1740, 822), (1740, 845)], INK, 4); t(1750, 850, "GND", 14, "#fff", "bold")
# i-BUS SERVO column (top 3 pins)
t(1436, 880, "i-BUS SERVO", 16, "#fca5a5", "bold")
for k, lab in enumerate(["신호", "+5 V", "GND"]):
    y = 900 + k * 36
    a(f'<circle cx="1440" cy="{y}" r="10" fill="{RED if k == 0 else ("#fff" if k == 1 else INK)}" stroke="#fff" stroke-width="2"/>')
    t(1460, y + 6, lab, 16, "#fff")
t(1540, 942, "× 연결 안 함", 16, "#fca5a5", "bold")
t(1540, 978, "→ GND 레일", 16, "#fff", "bold")
t(1436, 1008, "CH1·CH2·CH5 → MUX는 다음 단계", 14, "#94a3b8")
t(1250, 840, "i-BUS 신호", 16, RED, "bold", "end"); t(1250, 862, "→ 핀 15", 16, RED, "bold", "end")

# ---- bottom: bench -> vehicle ----
a('<rect x="40" y="1050" width="1840" height="215" rx="14" fill="#fff7ed" stroke="#f59e0b" stroke-width="3"/>')
t(60, 1088, "같은 연결이 차량에서는 → 신호 기판 단자로 (Teensy 핀 번호는 그대로)", 22, "#9a3412", "bold")
rows = [("홀센서 A/B", "핀 0 / 1", "DRVS (+ DRVP 전원)"), ("AS5600", "핀 18 / 19", "STRS (+ STRP 전원)"),
        ("IMU", "핀 17 / 16", "IMUS (+ IMUP 전원)"), ("수신기 i-BUS", "핀 15", "i-BUS 헤더 (신호 · n/c · GND)"),
        ("조향 / 구동 PWM", "핀 2 / 3", "PWM 1 / PWM 2 헤더 → MUX"),
        ("Teensy 전원", "USB", "PWR 단자 ← UBEC A 5 V (VUSB–VIN 컷한 Teensy)"), ("수신기 전원", "VIN 5 V (벤치만)", "UBEC B 5 V (Teensy와 분리)")]
for k, (n, p, v) in enumerate(rows):
    x = 60 + (k % 2) * 920
    y = 1125 + (k // 2) * 34
    t(x, y, n, 18, INK, "bold"); t(x + 190, y, p, 18, GREY); t(x + 380, y, "→ " + v, 18, INK)
a('</svg>')
open(svg_out, "w", encoding="utf-8").write("\n".join(o))
cairosvg.svg2png(url=svg_out, write_to=png_out, output_width=W)
print(png_out)

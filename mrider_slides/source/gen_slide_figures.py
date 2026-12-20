#!/usr/bin/env python3
"""Clean, slide-sized (1920x1080) figures for the steering-stage presentation.

Usage:
    python3 gen_slide_figures.py            # writes slide_*.svg next to this file

Content follows the repository's detailed figures and the original docs (03-electrical.md §3.3-§3.5.4,
dbw.md §4.1/§11.2, sensors.md §3); only the explanatory text is left out.
"""
from pathlib import Path

HERE = Path(__file__).resolve().parent
W, H = 1920, 1080
FONT = "'Noto Sans KR','Malgun Gothic','Apple SD Gothic Neo',sans-serif"
C = dict(steer="#2563eb", drive="#7c3aed", sel="#059669", inp="#059669", out="#2563eb", i2c="#9333ea",
         pwr="#dc2626", trac="#991b1b", mot="#ea580c", gnd="#64748b", ctl="#0891b2", usb="#475569", mute="#94a3b8")


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


class Fig:
    def __init__(self, title):
        self.o = []
        self.title = title

    def a(self, s):
        self.o.append(s)

    def t(self, x, y, s, size=20, fill="#0f172a", w="normal", anchor="start"):
        self.a(f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" font-weight="{w}" '
               f'text-anchor="{anchor}">{esc(s)}</text>')

    def box(self, x, y, w, h, title, sub="", fill="#ffffff", stroke="#334155", tcol="#0f172a", center=False, tsize=26):
        self.a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="14" fill="{fill}" stroke="{stroke}" stroke-width="2.5"/>')
        if center:
            dy = -10 if sub else 9
            self.t(x + w / 2, y + h / 2 + dy, title, tsize, tcol, "bold", "middle")
            if sub:
                self.t(x + w / 2, y + h / 2 + 22, sub, 18, "#475569", anchor="middle")
        else:
            self.t(x + 20, y + 38, title, tsize, tcol, "bold")
            if sub:
                self.t(x + 20, y + 66, sub, 18, "#475569")

    def wire(self, pts, col, width=5, dash=None, halo=True):
        d = " ".join(f"{'M' if i == 0 else 'L'}{x} {y}" for i, (x, y) in enumerate(pts))
        if halo:
            self.a(f'<path d="{d}" fill="none" stroke="#ffffff" stroke-width="{width + 8}" stroke-linejoin="round"/>')
        extra = f' stroke-dasharray="{dash}"' if dash else ""
        self.a(f'<path d="{d}" fill="none" stroke="{col}" stroke-width="{width}" stroke-linejoin="round" '
               f'stroke-linecap="round"{extra}/>')

    def arrow(self, x, y, direction, col, size=15):
        dx, dy = {"r": (1, 0), "l": (-1, 0), "u": (0, -1), "d": (0, 1)}[direction]
        px, py = -dy, dx
        p = [(x, y), (x - dx * size + px * size * 0.6, y - dy * size + py * size * 0.6),
             (x - dx * size - px * size * 0.6, y - dy * size - py * size * 0.6)]
        self.a('<polygon points="' + " ".join(f"{a:.1f},{b:.1f}" for a, b in p) + f'" fill="{col}"/>')

    def dot(self, x, y, col, r=8):
        self.a(f'<circle cx="{x}" cy="{y}" r="{r}" fill="{col}"/>')

    def tag(self, x, y, s, col="#334155", size=17):
        w = sum(size * (1.0 if ord(c) > 0x2E80 else 0.6) for c in s) + 22
        self.a(f'<rect x="{x - w / 2:.0f}" y="{y - size}" width="{w:.0f}" height="{size + 12}" rx="{(size + 12) / 2}" '
               f'fill="#ffffff" stroke="{col}" stroke-width="1.5"/>')
        self.t(x, y + 1, s, size, col, "bold", "middle")

    def legend(self, items, x, y, step=200):
        for i, (col, name, dash) in enumerate(items):
            xx = x + i * step
            self.wire([(xx, y), (xx + 40, y)], col, 6, dash, halo=False)
            self.t(xx + 52, y + 7, name, 19, "#334155")

    def svg(self):
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
                f'font-family="{FONT}">')
        return "\n".join([head, f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
                          f'<text x="60" y="78" font-size="42" font-weight="bold" fill="#0f172a">{esc(self.title)}</text>']
                         + self.o + ["</svg>"])


# ----------------------------------------------------------------------------------------------------------
def fig_signal_board():
    f = Fig("신호 기판 — Teensy 4.1과 연결되는 장치")
    f.legend([(C["pwr"], "전원", None), (C["out"], "출력", None), (C["inp"], "입력", None), (C["i2c"], "I²C", None)],
             1100, 64, 190)
    bx0, bx1, by0, by1 = 470, 1450, 140, 1040
    f.a(f'<rect x="{bx0}" y="{by0}" width="{bx1 - bx0}" height="{by1 - by0}" rx="18" fill="#fefce8" '
        f'stroke="#ca8a04" stroke-width="2.5"/>')
    f.t(bx0 + 24, by0 + 40, "신호 기판", 24, "#a16207", "bold")
    tx0, tx1, ty0, ty1 = 800, 1120, 270, 950
    left = [(410, "UBEC A", "5 V", "PWR", "Vin · GND", C["pwr"], "in"),
            (620, "릴레이 구동 기판", "GATE · SENSE", "RELAY", "핀 21 · 20", C["out"], "both"),
            (830, "홀센서 ×2", "구동 엔코더", "DRVS · DRVP", "핀 0 · 1", C["inp"], "in")]
    right = [(360, "신호 MUX", "M1 · M2", "PWM 1 · 2", "핀 2 · 3", C["out"], "out"),
             (530, "RC 수신기", "i-BUS", "i-BUS", "핀 15", C["inp"], "in"),
             (700, "AS5600", "조향각 센서", "STRS · STRP", "핀 18 · 19", C["i2c"], "none"),
             (870, "IMU BNO085", "관성 센서", "IMUS · IMUP", "핀 17 · 16", C["i2c"], "none")]
    for y, name, sub, term, pins, col, d in left:
        f.wire([(330, y), (tx0, y)], col, 6)
        f.box(60, y - 62, 270, 124, name, sub, center=True, tsize=24)
        f.a(f'<rect x="{bx0 - 14}" y="{y - 30}" width="28" height="60" rx="4" fill="#1f2937"/>')
        f.t(bx0 + 30, y - 18, term, 18, col, "bold")
        if d == "in":
            f.arrow(tx0 - 2, y, "r", col)
        elif d == "both":
            f.arrow(tx0 - 2, y, "r", col); f.arrow(332, y, "l", col)
    for y, name, sub, term, pins, col, d in right:
        f.wire([(tx1, y), (1590, y)], col, 6)
        f.box(1590, y - 56, 270, 112, name, sub, center=True, tsize=24)
        f.a(f'<rect x="{bx1 - 14}" y="{y - 30}" width="28" height="60" rx="4" fill="#1f2937"/>')
        f.t(bx1 - 30, y - 18, term, 18, col, "bold", "end")
        if d == "out":
            f.arrow(1588, y, "r", col)
        elif d == "in":
            f.arrow(tx1 + 2, y, "l", col)
    # Teensy on top of the wires
    f.a(f'<rect x="{tx0}" y="{ty0}" width="{tx1 - tx0}" height="{ty1 - ty0}" rx="18" fill="#1e293b"/>')
    f.t((tx0 + tx1) / 2, 322, "Teensy 4.1", 34, "#ffffff", "bold", "middle")
    for y, *_r in left:
        pins = _r[3]
        f.t(tx0 + 18, y + 7, pins, 19, "#cbd5e1", "bold")
    for y, *_r in right:
        pins = _r[3]
        f.t(tx1 - 18, y + 7, pins, 19, "#cbd5e1", "bold", "end")
    # on-board parts (short)
    f.tag(640, 830 + 46, "풀업 10 kΩ · 1 nF", "#a16207", 16)
    f.tag(1285, 530 + 46, "R5 점퍼", "#a16207", 16)
    f.tag(1285, 700 + 46, "풀업 4.7 kΩ", "#a16207", 16)
    return f


# ----------------------------------------------------------------------------------------------------------
def fig_receiver():
    f = Fig("RC 수신기 연결 — FS-i6 → FS-iA6B")
    f.legend([(C["inp"], "신호", None), (C["pwr"], "+5 V", None), (C["gnd"], "GND", None)], 1280, 64, 200)
    # transmitter
    f.box(60, 440, 300, 170, "송신기 FS-i6", "스틱 · SwA · SwC", fill="#f8fafc", center=True)
    f.wire([(360, 525), (560, 525)], C["mute"], 4, "10 8", halo=False)
    f.tag(460, 500, "2.4 GHz", C["gnd"], 17)
    # receiver
    rx0, rx1, ry0, ry1 = 560, 1010, 150, 1010
    f.box(rx0, ry0, rx1 - rx0, ry1 - ry0, "수신기 FS-iA6B", fill="#ecfdf5", stroke="#047857")
    ps, pp, pg = 820, 885, 950
    for x, s in ((ps, "신호"), (pp, "+"), (pg, "GND")):
        f.t(x, 248, s, 17, "#475569", "bold", "middle")
    rows = [(330, "i-BUS", "→ Teensy"), (480, "CH1", "조향 스틱"), (600, "CH2", "스로틀 스틱"),
            (720, "CH5", "SwA"), (900, "B/VCC", "전원")]
    for y, name, sub in rows:
        f.t(rx0 + 30, y + 2, name, 26, "#065f46", "bold")
        f.t(rx0 + 30, y + 30, sub, 17, "#475569")
    # targets
    f.box(1320, 250, 340, 130, "Teensy 4.1", "핀 15 · i-BUS", fill="#eff6ff", center=True)
    f.box(1320, 395, 340, 385, "신호 MUX", "", fill="#f5f3ff", stroke="#6d28d9")
    for y, s in ((480, "S1 · 조향"), (600, "S2 · 구동"), (720, "SEL")):
        f.t(1345, y + 7, s, 21, "#5b21b6", "bold")
    f.box(1320, 840, 340, 120, "UBEC B", "5 V", fill="#fef2f2", stroke=C["pwr"], center=True)
    # i-BUS: signal + GND only
    f.wire([(ps, 330), (ps, 300), (1320, 300)], C["inp"], 5)
    f.wire([(pg, 330), (pg, 360), (1320, 360)], C["gnd"], 5)
    f.arrow(1318, 300, "r", C["inp"])
    f.tag(1150, 285, "3.3 V", C["inp"], 17)
    # channels: 3-wire cables
    for y, col in ((480, C["steer"]), (600, C["drive"]), (720, C["sel"])):
        f.wire([(pg, y), (1320, y)], col, 9)
        f.arrow(1318, y, "r", col, 18)
        f.tag(1150, y - 20, "3선", col, 16)
    # power
    f.wire([(1320, 880), (pp, 880), (pp, 900)], C["pwr"], 5)
    f.wire([(1320, 930), (pg, 930), (pg, 900)], C["gnd"], 5)
    # pins drawn last
    for y, *_ in rows:
        for x, col in ((ps, C["inp"]), (pp, C["pwr"]), (pg, C["gnd"])):
            f.dot(x, y, col, 12)
    # i-BUS +5 V not connected
    f.a(f'<circle cx="{pp}" cy="330" r="12" fill="#ffffff" stroke="{C["pwr"]}" stroke-width="3"/>')
    f.t(pp, 372, "연결 안 함", 15, C["pwr"], "bold", "middle")
    return f


# ----------------------------------------------------------------------------------------------------------
def fig_path():
    f = Fig("Teensy → 신호 MUX → 모터 드라이버")
    f.legend([(C["steer"], "조향", None), (C["drive"], "구동", None), (C["sel"], "선택(SEL)", None), (C["mot"], "모터 전류", None)],
             1100, 64, 190)
    # Teensy and receiver
    f.box(70, 200, 360, 330, "Teensy 4.1", fill="#eff6ff", stroke="#1d4ed8")
    f.box(70, 620, 360, 400, "수신기 FS-iA6B", fill="#ecfdf5", stroke="#047857")
    for y, s, col in ((330, "핀 2", C["steer"]), (440, "핀 3", C["drive"])):
        f.t(410, y + 8, s, 24, col, "bold", "end")
    for y, s, col in ((720, "CH1", C["steer"]), (830, "CH2", C["drive"]), (940, "CH5 · SwA", C["sel"])):
        f.t(410, y + 8, s, 24, col, "bold", "end")
    # MUX
    mx0, mx1 = 720, 1140
    f.box(mx0, 200, mx1 - mx0, 820, "신호 MUX", fill="#f5f3ff", stroke="#6d28d9")
    for y, s, col in ((330, "M1", C["steer"]), (440, "M2", C["drive"]), (720, "S1", C["steer"]), (830, "S2", C["drive"]), (940, "SEL", C["sel"])):
        f.t(mx0 + 22, y + 8, s, 24, col, "bold")
    # wires in
    for y, col in ((330, C["steer"]), (440, C["drive"]), (720, C["steer"]), (830, C["drive"]), (940, C["sel"])):
        f.wire([(430, y), (mx0, y)], col, 6)
        f.arrow(mx0 - 2, y, "r", col, 17)
        f.dot(430, y, col, 8)
    # switches
    for cy, col, m, s in ((560, C["steer"], "M1", "S1"), (660, C["drive"], "M2", "S2")):
        cx, px = 960, 1040
        f.a(f'<circle cx="{cx}" cy="{cy - 22}" r="8" fill="#ffffff" stroke="{col}" stroke-width="3.5"/>')
        f.a(f'<circle cx="{cx}" cy="{cy + 22}" r="8" fill="#ffffff" stroke="{col}" stroke-width="3.5"/>')
        f.t(cx - 18, cy - 15, m, 20, col, "bold", "end")
        f.t(cx - 18, cy + 29, s, 20, col, "bold", "end")
        f.wire([(px, cy), (cx + 8, cy - 21)], col, 5, halo=False)
        f.wire([(px, cy), (cx + 8, cy + 21)], col, 3, "7 6", halo=False)
        f.wire([(px, cy), (mx1, cy)], col, 6, halo=False)
        f.dot(px, cy, col, 8)
    # SEL rule, bottom right of the MUX
    f.a(f'<rect x="{mx1 - 250}" y="760" width="226" height="96" rx="12" fill="#ffffff" stroke="{C["sel"]}" stroke-width="2"/>')
    f.t(mx1 - 137, 798, "LOW → Teensy", 21, C["sel"], "bold", "middle")
    f.t(mx1 - 137, 834, "HIGH → 송신기", 21, C["sel"], "bold", "middle")
    # MDDS30
    dx0, dx1 = 1340, 1620
    f.box(dx0, 380, dx1 - dx0, 400, "MDDS30", "모터 드라이버", fill="#fff7ed", stroke="#c2410c")
    for y, s, col in ((560, "RC1", C["steer"]), (660, "RC2", C["drive"])):
        f.wire([(mx1, y), (dx0, y)], col, 6)
        f.arrow(dx0 - 2, y, "r", col, 17)
        f.t(dx0 + 22, y + 8, s, 24, col, "bold")
    # battery
    f.box(dx0, 200, dx1 - dx0, 110, "12 V 배터리", fill="#fef2f2", stroke=C["pwr"], tcol=C["pwr"], center=True, tsize=24)
    f.wire([(dx0 + 90, 310), (dx0 + 90, 380)], C["pwr"], 6)
    f.wire([(dx0 + 190, 310), (dx0 + 190, 380)], C["gnd"], 6)
    # motors
    for y, name, out in ((520, "조향 모터", "MLA · MLB"), (690, "구동 모터", "MRA · MRB")):
        f.wire([(dx1, y), (1720, y)], C["mot"], 9)
        f.t(dx1 - 18, y + 8, out, 19, "#c2410c", "bold", "end")
        f.a(f'<rect x="1720" y="{y - 58}" width="170" height="116" rx="58" fill="#fff7ed" stroke="{C["mot"]}" stroke-width="3"/>')
        f.t(1805, y + 9, name, 23, "#c2410c", "bold", "middle")
    return f


# ----------------------------------------------------------------------------------------------------------
def fig_system():
    """Target architecture. Implemented blocks are in colour; a block that is only partly implemented carries an
    amber "일부" tag. The grey dashed style (ok=False) is kept for anything not started."""
    f = Fig("전체 시스템 구성")
    G, GT, GS = "#cbd5e1", "#94a3b8", "#b6c2cf"       # pending: line, title, subtitle
    PART = "#b45309"                                    # partly implemented: tag colour

    def blk(x, y, w, h, title, sub, ok, fill, stroke, tcol="#0f172a", tsize=24):
        if ok:
            f.box(x, y, w, h, title, sub, fill=fill, stroke=stroke, tcol=tcol, center=True, tsize=tsize)
            return
        f.a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="14" fill="#f8fafc" stroke="{G}" '
            f'stroke-width="2.5" stroke-dasharray="10 7"/>')
        dy = -10 if sub else 9
        f.t(x + w / 2, y + h / 2 + dy, title, tsize, GT, "bold", "middle")
        if sub:
            f.t(x + w / 2, y + h / 2 + 22, sub, 18, GS, anchor="middle")

    def ln(pts, col, width, ok, arrow=None):
        f.wire(pts, col if ok else G, width if ok else min(width, 6), None if ok else "12 9")
        if arrow:
            f.arrow(*arrow, col if ok else G)

    def tg(x, y, s, col, ok, size=16):
        f.tag(x, y, s, col if ok else GT, size)

    # status legend (top right)
    f.a('<rect x="1180" y="44" width="56" height="36" rx="8" fill="#eff6ff" stroke="#1d4ed8" stroke-width="2.5"/>')
    f.t(1250, 70, "구현 완료", 21, "#0f172a", "bold")
    f.tag(1440, 70, "일부", PART, 17)
    f.t(1482, 70, "일부 구현", 21, "#0f172a", "bold")

    # top row
    blk(340, 150, 260, 110, "센서", "AS5600 · 홀 · IMU", True, "#f0fdf4", "#15803d")
    PART_TAGS = [(585, 160)]                            # drawn last, on top of everything
    blk(700, 150, 240, 110, "RC 수신기", "FS-iA6B", True, "#ecfdf5", "#047857")
    blk(1040, 150, 240, 110, "송신기", "FS-i6", True, "#f8fafc", "#334155")
    # main row
    blk(50, 400, 200, 140, "노트북", "ROS 2", True, "#f8fafc", "#334155")
    blk(340, 390, 260, 160, "Teensy 4.1", "신호 기판", True, "#eff6ff", "#1d4ed8", tsize=26)
    blk(700, 400, 240, 140, "신호 MUX", "Pololu 2806", True, "#f5f3ff", "#6d28d9")
    blk(1040, 400, 240, 140, "MDDS30", "모터 드라이버", True, "#fff7ed", "#c2410c")
    blk(1380, 390, 240, 160, "릴레이 MUX", "K1–K4", True, "#ecfeff", "#0e7490")
    for y, s in ((420, "조향 모터"), (540, "구동 모터")):
        f.a(f'<rect x="1720" y="{y - 48}" width="160" height="96" rx="48" fill="#fff7ed" stroke="{C["mot"]}" stroke-width="3"/>')
        f.t(1800, y + 8, s, 21, "#c2410c", "bold", "middle")
    # lower blocks
    blk(1380, 680, 240, 110, "릴레이 구동 기판", "", True, "#ecfeff", "#0e7490", tsize=22)
    blk(1720, 680, 160, 110, "순정 ECU", "", True, "#f8fafc", "#334155", tsize=22)
    blk(380, 880, 240, 110, "E-stop", "", True, "#fef2f2", C["pwr"], C["pwr"], 26)
    blk(1040, 880, 240, 110, "컨택터", "", True, "#fef2f2", C["trac"], C["trac"])
    blk(50, 880, 230, 110, "로직 배터리", "12 V", True, "#fef2f2", C["pwr"], C["pwr"], 22)
    blk(1440, 880, 240, 110, "구동 배터리", "12 V", True, "#fef2f2", C["trac"], C["trac"], 22)

    # pending wiring first, so the verified path is drawn on top
    ln([(130, 880), (130, 620), (400, 620), (400, 550)], C["pwr"], 5, True)        # UBEC A -> Teensy
    tg(265, 640, "UBEC A 5 V", C["pwr"], True)
    ln([(220, 880), (220, 820), (790, 820), (790, 540)], C["pwr"], 5, True)        # UBEC B -> MUX / receiver
    tg(560, 840, "UBEC B 5 V", C["pwr"], True)
    ln([(280, 935), (380, 935)], C["pwr"], 5, True)                                # 12 V -> E-stop
    ln([(620, 910), (720, 910), (720, 735), (1380, 735)], C["ctl"], 5, True)       # NC 2 -> relay coils
    tg(1000, 735, "NC ② 릴레이 코일 전원", C["ctl"], True)
    ln([(620, 960), (1040, 960)], C["ctl"], 5, True)                               # NC 1 -> contactor coil
    tg(830, 960, "NC ① 컨택터 코일", C["ctl"], True)
    ln([(1440, 935), (1280, 935)], C["trac"], 8, True)                             # battery -> contactor
    tg(1360, 912, "25 A 퓨즈", C["trac"], True)
    ln([(1160, 880), (1160, 540)], C["trac"], 8, True)                             # contactor -> MDDS30 B+
    ln([(1250, 990), (1250, 1035), (1800, 1035), (1800, 790)], C["trac"], 8, True)  # contactor -> stock ECU
    ln([(250, 470), (340, 470)], C["usb"], 5, True)
    tg(295, 445, "USB", C["usb"], True)
    ln([(470, 260), (470, 390)], C["inp"], 5, True, (470, 388, "d"))              # sensors -> Teensy
    ln([(1280, 470), (1380, 470)], C["mot"], 9, True)
    tg(1330, 445, "DBW", C["mot"], True)
    ln([(1620, 420), (1720, 420)], C["mot"], 9, True)
    ln([(1620, 540), (1720, 540)], C["mot"], 9, True)
    ln([(1800, 680), (1800, 630), (1580, 630), (1580, 550)], C["mot"], 9, True)   # stock ECU -> relay MUX
    tg(1690, 610, "STOCK", C["mot"], True)
    ln([(520, 550), (520, 660), (1440, 660), (1440, 680)], C["ctl"], 5, True)     # Teensy -> relay board
    tg(980, 660, "GATE · SENSE", C["ctl"], True)
    ln([(1500, 680), (1500, 550)], C["ctl"], 5, True, (1500, 552, "u"))           # coils

    # verified this stage: transmitter -> receiver -> Teensy / MUX -> MDDS30
    f.wire([(1040, 205), (940, 205)], C["inp"], 4, "10 8", halo=False)            # 2.4 GHz
    ln([(780, 260), (780, 400)], C["inp"], 5, True, (780, 398, "d"))
    tg(780, 330, "CH1·CH2·CH5", C["inp"], True, 15)
    ln([(720, 260), (720, 330), (560, 330), (560, 390)], C["inp"], 5, True, (560, 388, "d"))
    tg(640, 312, "i-BUS", C["inp"], True, 15)
    ln([(600, 470), (700, 470)], C["out"], 6, True, (698, 470, "r"))
    tg(650, 445, "PWM", C["out"], True)
    ln([(940, 470), (1040, 470)], C["out"], 6, True, (1038, 470, "r"))
    for x, y in PART_TAGS:
        f.tag(x, y, "일부", PART, 17)
    return f


if __name__ == "__main__":
    for name, fn in (("slide_1_signal_board", fig_signal_board), ("slide_2_receiver", fig_receiver),
                     ("slide_3_system", fig_system), ("slide_4_teensy_mux_driver", fig_path)):
        (HERE / f"{name}.svg").write_text(fn().svg(), encoding="utf-8")
        print("wrote", name)

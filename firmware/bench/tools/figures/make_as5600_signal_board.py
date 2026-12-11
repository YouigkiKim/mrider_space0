#!/usr/bin/env python3
"""AS5600 (HW-993) on its kingpin mount -> labelled 5-wire cable -> signal board STRS / STRP.
Terminal roles: docs/01_development/01_firmware/03_signal_board_design.md (STRS = SDA 18 / SCL 19, STRP = 3.3 V / GND);
photo orientation = doc layout rotated 90 deg clockwise, so each terminal's left doc pin is the UPPER screw.
  python3 make_as5600_signal_board.py <cable.jpg> <sensor_front.jpg> <signal_board.jpg> <out.png>"""
import sys
from PIL import Image, ImageDraw, ImageFont, ImageOps
cable_p, sensor_p, board_p, out_p = sys.argv[1:5]
def F(sz, b=False):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if b else "Regular"), sz, index=1)
INK, GREY = (15, 23, 42), (100, 116, 139)
C = {"SDA": (37, 99, 235), "SCL": (124, 58, 237), "VCC": (220, 38, 38), "GND": (20, 20, 20), "DIR": (13, 148, 136)}
W, H = 3360, 1960
im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
def load(p, box, h):
    x = ImageOps.exif_transpose(Image.open(p)).convert("RGB").crop(box)
    return x.resize((int(x.width * h / x.height), h)), h / (box[3] - box[1]), box
def tag(xy, s, col, sz=30, anchor="la", fill="white"):
    f = F(sz, True); l, t, r, b = d.textbbox(xy, s, font=f, anchor=anchor)
    d.rounded_rectangle([l - 12, t - 8, r + 12, b + 10], radius=10, fill=fill, outline=col, width=4)
    d.text(xy, s, font=f, fill=col, anchor=anchor)
def dot(p, col, r=16, w=6): d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], outline=col, width=w)

d.text((40, 26), "조향각 센서(AS5600) → 신호 기판 STRS · STRP 단자", font=F(58, True), fill=INK)
d.text((40, 104), "근거: docs/01_development/01_firmware/03_signal_board_design.md (STRS = SDA 핀 18 / SCL 핀 19, STRP = 3.3 V / GND) · 기판 사진은 USB가 위인 방향", font=F(26), fill=GREY)

PY, PH = 230, 1180
# 1) sensor front
sen, ss, sb = load(sensor_p, (360, 600, 980, 1140), 760)
SX = 40; im.paste(sen, (SX, PY + 140)); d = ImageDraw.Draw(im)
def sp(x, y): return (SX + (x - sb[0]) * ss, PY + 140 + (y - sb[1]) * ss)
d.text((SX, PY), "① 센서 (킹핀 마운트 앞면)", font=F(34, True), fill=INK)
pins = {"VCC": (520, 795), "GND": (520, 905), "DIR": (815, 762), "SCL": (815, 820), "SDA": (815, 877)}
for k, xy in pins.items(): dot(sp(*xy), C[k])
for k, xy in (("OUT", (520, 850)), ("GPO", (815, 935))): dot(sp(*xy), GREY, 12, 4)
tag((SX, PY + 140 + sen.height + 30), "OUT · GPO 핀은 비움", GREY, 26)
# 2) cable
cab, cs, cb = load(cable_p, (560, 560, 1020, 1480), PH)
CX = SX + sen.width + 90; im.paste(cab, (CX, PY + 60)); d = ImageDraw.Draw(im)
def cp(x, y): return (CX + (x - cb[0]) * cs, PY + 60 + (y - cb[1]) * cs)
d.text((CX, PY), "② 라벨 붙인 케이블 5가닥", font=F(34, True), fill=INK)
for k, xy in {"SDA": (775, 700), "SCL": (822, 895), "GND": (735, 1175), "DIR": (885, 1165), "VCC": (852, 1365)}.items():
    dot(cp(*xy), C[k], 30, 6)
# 3) signal board right column
brd, bs, bb = load(board_p, (980, 480, 1480, 1300), PH)
BX = CX + cab.width + 330; im.paste(brd, (BX, PY + 60)); d = ImageDraw.Draw(im)
def bp(x, y): return (BX + (x - bb[0]) * bs, PY + 60 + (y - bb[1]) * bs)
d.text((BX - 40, PY), "③ 신호 기판 오른쪽 단자 줄", font=F(34, True), fill=INK)
for (x0, y0, x1, y1), name in (((1030, 545, 1345, 690), "PWR (5 V) — 사용 금지"), ((1060, 720, 1370, 870), "RELAY — 사용 안 함")):
    d.rounded_rectangle([bp(x0, y0), bp(x1, y1)], radius=12, outline=GREY, width=4)
for (x0, y0, x1, y1), name, col in (((1095, 900, 1405, 1080), "STRS", C["SDA"]), ((1120, 1085, 1445, 1260), "STRP", C["VCC"])):
    d.rounded_rectangle([bp(x0, y0), bp(x1, y1)], radius=14, outline=col, width=9)
screws = {"SDA": (1325, 942), "SCL": (1332, 1002), "VCC": (1357, 1132), "GND": (1366, 1192)}
for k, xy in screws.items():
    p = bp(*xy); d.ellipse([p[0] - 18, p[1] - 18, p[0] + 18, p[1] + 18], fill=C[k], outline="white", width=4)
tag((bp(1030, 545)[0] - 10, bp(1030, 600)[1]), "PWR = 5 V (금지)", GREY, 24, "rm")
tag((bp(1060, 720)[0] - 10, bp(1060, 790)[1]), "RELAY", GREY, 24, "rm")
# labels to the right of the board
RX = BX + brd.width + 30
rows = [("SDA", "STRS 위 나사 = SDA → 핀 18", screws["SDA"]), ("SCL", "STRS 아래 나사 = SCL → 핀 19", screws["SCL"]),
        ("VCC", "STRP 위 나사 = 3.3 V ← VCC", screws["VCC"]), ("GND", "STRP 아래 나사 = GND ← GND + DIR", screws["GND"])]
for k, s, xy in rows:
    p = bp(*xy)
    d.line([p, (RX - 10, p[1])], fill=C[k], width=4)
    tag((RX, p[1]), s, C[k], 26, "lm")
# connector arrows between panels (role colours)
for k, (x, y) in pins.items():
    p = sp(x, y)
    tag((p[0] + (-60 if k in ("VCC", "GND") else 140), p[1]), k, C[k], 22, "rm" if k in ("VCC", "GND") else "lm")
for k, tgt in (("SDA", "SDA"), ("SCL", "SCL"), ("VCC", "VCC"), ("GND", "GND"), ("DIR", "GND")):
    a = cp(*{"SDA": (775, 700), "SCL": (822, 895), "GND": (735, 1175), "DIR": (885, 1165), "VCC": (852, 1365)}[k])
    b = bp(*screws[tgt])
    mid = CX + cab.width + 40 + (["SDA", "SCL", "VCC", "GND", "DIR"].index(k)) * 45
    d.line([(a[0] + 32, a[1]), (mid, a[1]), (mid, b[1]), (b[0] - 20, b[1])], fill=C[k], width=5, joint="curve")
# table + notes
TY = PY + PH + 110
d.rounded_rectangle([40, TY, W - 40, H - 30], radius=16, fill=(248, 250, 252), outline=(203, 213, 225), width=3)
cols = [70, 400, 760, 1400]
for x, h in zip(cols, ["AS5600 핀", "케이블 라벨", "신호 기판 단자", "Teensy"]):
    d.text((x, TY + 22), h, font=F(26, True), fill=GREY)
table = [("SDA", "SDA", "STRS 위 나사", "핀 18 (SDA)"), ("SCL", "SCL", "STRS 아래 나사", "핀 19 (SCL)"),
         ("VCC", "VCC", "STRP 위 나사", "3.3 V 버스 ← Teensy 3V3 핀"), ("GND", "GND", "STRP 아래 나사", "GND"),
         ("DIR", "DIR", "STRP 아래 나사 (GND와 함께)", "GND (회전 방향 고정, 비워 두지 않기)")]
for i, row in enumerate(table):
    y = TY + 66 + i * 44
    for x, v in zip(cols, row):
        d.text((x, y), v, font=F(26, x == cols[0]), fill=C[row[0]] if x == cols[0] else INK)
d.text((2280, TY + 66), "• DIR선과 GND선을 같이 꼬아 STRP 아래 구멍에 함께 넣고 조인다", font=F(25), fill=INK)
d.text((2280, TY + 110), "• 풀업 4.7 kΩ(R1·R2)은 신호 기판에 이미 있음", font=F(25), fill=INK)
d.text((2280, TY + 154), "• VCC는 3.3 V만 — PWR(5 V) 단자 금지", font=F(25, True), fill=C["VCC"])
d.text((2280, TY + 198), "• 꽂기 전 도통: STRS 위↔핀 18, 아래↔핀 19,", font=F(25), fill=GREY)
d.text((2280, TY + 236), "  STRP 위↔3V3 (단자 위치는 사진으로 읽은 것)", font=F(25), fill=GREY)
im.save(out_p, optimize=True); print(out_p)

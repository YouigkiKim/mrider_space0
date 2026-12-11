#!/usr/bin/env python3
"""FS-iA6B end view as held in the team's photo (label row on top, PPM/CH1 left, B/VCC right): what plugs where.
Pin roles from docs/02_guide/01_firmware/02_rc_receiver_guide.md §3-4 (B/VCC-up view rotated 90° clockwise).
  python3 make_receiver_ports.py <receiver_photo.jpg (1500x2000, 2026-11-29)> <out.png>"""
import sys
from PIL import Image, ImageDraw, ImageFont, ImageOps
src, out_path = sys.argv[1:3]
def F(sz, bold=False):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular"), sz, index=1)
RED, BLK, INK, GREY, BLUE, PUR, GRN, ORG = (220, 38, 38), (20, 20, 20), (15, 23, 42), (100, 116, 139), (37, 99, 235), (124, 58, 237), (21, 128, 61), (217, 119, 6)
ph = ImageOps.exif_transpose(Image.open(src)).convert("RGB").crop((680, 1220, 1020, 1620)).resize((1020, 1200))
W, H = 2700, 1680
im = Image.new("RGB", (W, H), "white"); im.paste(ph, (40, 200)); d = ImageDraw.Draw(im)
OX, OY = 40, 200
def P(x, y): return (OX + x, OY + y)
def tag(xy, s, col, sz=28, anchor="la"):
    f = F(sz, True); l, t, r, b = d.textbbox(xy, s, font=f, anchor=anchor)
    d.rounded_rectangle([l - 10, t - 7, r + 10, b + 9], radius=9, fill="white", outline=col, width=4)
    d.text(xy, s, font=f, fill=col, anchor=anchor)
d.text((40, 28), "수신기 FS-iA6B — 어디에 무엇을 꽂나 (사진과 같은 방향)", font=F(54, True), fill=INK)
d.text((40, 104), "라벨 줄이 위, 왼쪽 PPM/CH1 → 오른쪽 B/VCC.  근거: docs/02_guide/01_firmware/02_rc_receiver_guide.md §3–4,  02_power_wire/01_system_wiring_guide.md 연결표",
       font=F(25), fill=GREY)

COL = {"CH1": 265, "CH2": 345, "CH3": 430, "CH4": 510, "CH5": 590, "CH6": 670, "B/VCC": 750}
Y_IBUS, Y_SIG, Y_PLUS, Y_GND = 632, 785, 862, 940
# i-BUS row
d.rounded_rectangle([P(225, 590), P(470, 680)], radius=10, outline=GREY, width=5)
d.rounded_rectangle([P(545, 590), P(800, 680)], radius=10, outline=RED, width=7)
tag(P(250, 545), "i-BUS SENS (안 씀)", GREY, 24)
tag(P(560, 545), "i-BUS SERVO", RED, 24)
for k, (lab, col) in zip(("CH5", "CH6", "B/VCC"), (("GND", BLK), ("+", RED), ("신호", BLUE))):
    x = COL[k]; d.ellipse([P(x - 16, Y_IBUS - 16), P(x + 16, Y_IBUS + 16)], outline=col, width=5)
# channel block rows
for y, lab, col in ((Y_SIG, "신호", BLUE), (Y_PLUS, "+ (5 V)", RED), (Y_GND, "GND", BLK)):
    d.line([P(205, y), P(820, y)], fill=col, width=2)
    tag(P(830, y), lab, col, 22, "lm")
# columns to use
USE = {"CH1": PUR, "CH2": PUR, "CH5": PUR, "B/VCC": BLUE}
for k, x in COL.items():
    c = USE.get(k)
    if c:
        d.rounded_rectangle([P(x - 32, 740), P(x + 32, 985)], radius=10, outline=c, width=6)
    tag(P(x, 1012), k, c or GREY, 20, "ma")
tag(P(500, 1080), "열(세로 3핀) 하나 = 서보 커넥터 하나", GREY, 22, "ma")

# right: table
TX, TY = 1180, 210
rows = [
    ("i-BUS SERVO (라벨 바로 아래 줄, 오른쪽 3핀)", "→ 신호 기판 i-BUS 헤더 → Teensy 핀 15",
     "오른쪽 = 신호, 가운데 = +, 왼쪽 = GND.  기판 쪽 헤더 가운데 핀은 n/c라 3선 케이블이어도 +는 이어지지 않음", RED),
    ("PPM/CH1 열", "→ 신호 MUX S1 (조향)", "3선 그대로 (신호·+·GND)", PUR),
    ("CH2 열", "→ 신호 MUX S2 (구동)", "3선 그대로", PUR),
    ("CH5 열", "→ 신호 MUX SEL (SwA: Teensy ↔ 리모컨 전환)", "3선 그대로 — MUX 전원(VM)도 이 선으로", PUR),
    ("B/VCC 열", "← UBEC B 5 V", "가운데(+) = UBEC B 빨강, 아래(GND) = 검정, 위(신호)는 비움", BLUE),
    ("i-BUS SENS, CH3, CH4, CH6", "비움", "CH6(SwC 모드)은 i-BUS로 읽으니 선 필요 없음", GREY),
]
y = TY
for a, b, c, col in rows:
    d.rounded_rectangle([TX, y, W - 40, y + 150], radius=14, outline=col, width=4, fill=(250, 250, 252))
    d.text((TX + 20, y + 14), a, font=F(30, True), fill=col)
    d.text((TX + 20, y + 58), b, font=F(28, True), fill=INK)
    d.text((TX + 20, y + 102), c, font=F(22), fill=GREY)
    y += 168
notes = ["• 열(채널) 안의 3핀: 위 = 신호, 가운데 = +, 아래 = GND. 서보 커넥터는 흰·주황·노랑(신호) 선이 위(라벨 쪽), 검정·갈색(GND)이 아래.",
         "• 수신기의 + 핀끼리는 안에서 모두 이어져 있다 → B/VCC에 넣은 UBEC B 5 V가 CH1·CH2·CH5 선으로 MUX까지 간다.",
         "• 사진 기준 위치를 읽은 것: 꽂기 전 전원 끈 상태에서 도통 확인 — 같은 줄 두 핀이 삐 → + 또는 GND 줄, 안 삐 → 신호 줄."]
for i, s in enumerate(notes):
    d.text((40, 1440 + i * 70), s, font=F(27, i == 0), fill=INK if i < 2 else GREY)
im.save(out_path, optimize=True); print(out_path)

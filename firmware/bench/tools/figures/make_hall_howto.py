#!/usr/bin/env python3
"""Follow-along picture: the Hall bracket's legs (top = power, middle = GND, bottom = signal) -> 4 wires
   -> DRVS / DRVP on the signal board photo.
   python3 make_hall_howto.py <signal_board_photo.jpg> <out.png>   (photo = 1512x2016 shot of 2026-11-28)"""
import sys
from PIL import Image, ImageDraw, ImageFont, ImageOps
src, out_path = sys.argv[1:3]
def F(sz, bold=False):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular"), sz, index=1)
BLUE, PUR, RED, BLK, INK, GREY, GRN, ORG = (37, 99, 235), (124, 58, 237), (220, 38, 38), (20, 20, 20), (15, 23, 42), (100, 116, 139), (21, 128, 61), (217, 119, 6)
ph = ImageOps.exif_transpose(Image.open(src)).convert("RGB")
CROP = (60, 380, 1500, 1700); ph = ph.crop(CROP)
LM, TOP, BOT = 960, 170, 430
W, H = LM + ph.width + 40, TOP + ph.height + BOT
im = Image.new("RGB", (W, H), (255, 255, 255)); im.paste(ph, (LM, TOP))
d = ImageDraw.Draw(im)
def q(x, y): return (LM + x - CROP[0], TOP + y - CROP[1])
def tag(xy, s, col, sz=34, anchor="la"):
    f = F(sz, True); l, t, r, b = d.textbbox(xy, s, font=f, anchor=anchor)
    d.rounded_rectangle([l - 12, t - 8, r + 12, b + 10], radius=10, fill=(255, 255, 255), outline=col, width=4)
    d.text(xy, s, font=f, fill=col, anchor=anchor)
def wire(pts, col, w=10):
    d.line(pts, fill=(255, 255, 255), width=w + 10, joint="curve")   # white halo so crossings read as bridges
    d.line(pts, fill=col, width=w, joint="curve")
def dot(p, col, r=14): d.ellipse([p[0] - r, p[1] - r, p[0] + r, p[1] + r], fill=col)

d.text((40, 30), "홀센서 선 4가닥 → 신호 기판 왼쪽 단자 2개", font=F(60, True), fill=INK)
d.text((40, 112), "브래킷 다리 순서: 위 = 전원(+), 가운데 = GND, 아래 = 신호(Teensy).  선 색은 역할 구분용이라 실제 선 색과 다릅니다.  기판은 USB가 위.", font=F(28), fill=GREY)

# terminals on the photo
d.rounded_rectangle([q(190, 735), q(510, 910)], radius=14, outline=BLUE, width=9)
d.rounded_rectangle([q(195, 955), q(510, 1120)], radius=14, outline=RED, width=9)
tag(q(530, 735), "DRVS", BLUE, 44); tag(q(530, 955), "DRVP", RED, 44)
E = {"s1": q(205, 778), "s2": q(205, 852), "v": q(212, 1008), "g": q(216, 1086)}

# bracket: two sensors, each with legs top->bottom = power, GND, signal
bx, bw = 50, 300
legs = {}
leglabs = []
d.text((bx + bw // 2, TOP + 70), "홀센서 브래킷", font=F(36, True), fill=INK, anchor="ma")
d.rounded_rectangle([bx, TOP + 130, bx + bw, TOP + 760], radius=18, fill=(245, 236, 226), outline=(138, 90, 50), width=6)
for i, name in enumerate(["홀센서 1", "홀센서 2"]):
    y0 = TOP + 175 + i * 300
    d.rounded_rectangle([bx + 20, y0, bx + 135, y0 + 240], radius=12, fill=(40, 40, 40))
    d.text((bx + 77, y0 + 105), "홀센서", font=F(25, True), fill=(255, 255, 255), anchor="mm"); d.text((bx + 77, y0 + 140), str(i + 1), font=F(30, True), fill=(255, 255, 255), anchor="mm")
    for k, (lab, col) in enumerate([("전원 +", RED), ("GND", BLK), ("신호", BLUE if i == 0 else PUR)]):
        y = y0 + 50 + k * 70
        d.line([(bx + 135, y), (bx + bw + 20, y)], fill=(150, 150, 150), width=8)          # the metal leg
        leglabs.append(((bx + 148, y - 44), lab, col))
        legs[(i, k)] = (bx + bw + 20, y)
XV, XG, XS2 = 410, 460, 510                                   # routing columns
# power: both top legs -> one wire -> DRVP upper screw
wire([legs[(0, 0)], (XV, legs[(0, 0)][1]), (XV, E["v"][1]), E["v"]], RED)
wire([legs[(1, 0)], (XV, legs[(1, 0)][1])], RED)
# GND: both middle legs -> one wire -> DRVP lower screw
wire([legs[(0, 1)], (XG, legs[(0, 1)][1]), (XG, E["g"][1]), E["g"]], BLK)
wire([legs[(1, 1)], (XG, legs[(1, 1)][1])], BLK)
# signals: one each -> DRVS screws (either order works)
wire([legs[(0, 2)], (XS2 + 50, legs[(0, 2)][1]), (XS2 + 50, E["s1"][1]), E["s1"]], BLUE)
wire([legs[(1, 2)], (XS2, legs[(1, 2)][1]), (XS2, E["s2"][1]), E["s2"]], PUR)
dot((XV, legs[(1, 0)][1]), RED); dot((XG, legs[(1, 1)][1]), BLK)
for (xy, lab, col) in leglabs: d.text(xy, lab, font=F(26, True), fill=col)
d.text((bx, TOP + 775), "● = 납땜으로 묶은 곳   회색 = 센서 다리", font=F(24), fill=GREY)
for k in E: dot(E[k], {"s1": BLUE, "s2": PUR, "v": RED, "g": BLK}[k], 10)
tag((LM - 24, E["s1"][1] - 2), "신호 → DRVS 위 나사 (핀 0)", BLUE, 26, "rm")
tag((LM - 24, E["s2"][1] + 2), "신호 → DRVS 아래 나사 (핀 1)", PUR, 26, "rm")
tag((LM - 24, E["v"][1]), "전원 + → DRVP 위 나사 (3.3 V)", RED, 26, "rm")
tag((LM - 24, E["g"][1]), "GND → DRVP 아래 나사 (GND)", BLK, 26, "rm")

# 5 V warning and continuity check pins (left socket row, counted from the USB end)
d.rounded_rectangle([q(1030, 540), q(1345, 690)], radius=14, outline=ORG, width=7)
tag(q(1020, 560), "PWR = 5 V  (홀센서 선 금지)", ORG, 28, "ra")
for n, name in [(1, "GND"), (2, "핀 0"), (3, "핀 1"), (15, "3.3 V")]:
    x, y = q(733, 629 + (n - 1) * 29)
    d.ellipse([x - 15, y - 15, x + 15, y + 15], outline=GRN, width=5)
    d.text((x + 26, y), f"{name} (왼쪽 줄 {n}번째)", font=F(22, True), fill=GRN, anchor="lm", stroke_width=4, stroke_fill=(255, 255, 255))
tag(q(760, 1140), "도통 확인용: Teensy 왼쪽 줄 핀 (위에서부터 셈)", GRN, 26)

sy = TOP + ph.height + 30
steps = [("① USB와 전원을 모두 뽑는다.", True, INK),
         ("② 위 다리(전원)끼리 묶은 선, 가운데 다리(GND)끼리 묶은 선, 아래 다리(신호) 2가닥에 라벨을 붙인다. 전원선과 GND선 사이는 삐 소리가 나면 안 된다.", False, INK),
         ("③ 도통 확인: DRVS 위/아래 나사 ↔ 핀 0/핀 1,  DRVP 위 나사 ↔ 3.3 V,  DRVP 아래 나사 ↔ GND  (초록 원 위치).", False, INK),
         ("④ 초록 플러그를 뽑아 → 피복 5~6 mm 벗긴 선을 네모 구멍에 넣고 → 나사를 조이고 → 당겨 본 뒤 다시 꽂는다.", True, INK),
         ("⑤ 전원을 넣고 DRVP 위–아래 나사 사이가 약 3.3 V인지 잰다. 링을 돌리면 신호선–GND 전압이 0 ↔ 3.3 V로 바뀐다.", False, INK),
         ("신호 2가닥은 DRVS 위·아래 어느 쪽에 꽂아도 된다(방향 부호만 반대).  단자 위치는 사진으로 읽은 것이라 ③을 꼭 한다.", False, RED)]
for i, (s, b, col) in enumerate(steps):
    d.text((40, sy + i * 62), s, font=F(30, b), fill=col)
im.save(out_path, optimize=True); print(out_path, im.size)

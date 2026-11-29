#!/usr/bin/env python3
"""Where the Teensy 3.3 V goes on the signal board: repo layout (rotated to the photo's orientation) + photo.

  python3 make_3v3_map.py <board_photo.jpg> <signal_board_layout_imu.svg> <out.png>
"""
import io, sys
import cairosvg
from PIL import Image, ImageDraw, ImageFont, ImageOps

photo_path, svg_path, out_path = sys.argv[1:4]
def F(sz, bold=False):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular"), sz, index=1)
RED, ORG, INK, GREY, YEL = (220, 38, 38), (234, 88, 12), (15, 23, 42), (100, 116, 139), (250, 204, 21)

# ---------------- layout: dim, draw the 3.3 V net, rotate 90 deg clockwise ----------------
S = 2
svg = open(svg_path, encoding="utf-8").read().replace("'Noto Sans KR'", "'Noto Sans CJK KR'")
lay = Image.open(io.BytesIO(cairosvg.svg2png(bytestring=svg.encode(), output_width=1180 * S))).convert("RGB")
X0, Y0, X1, Y1 = 52, 95, 870, 908
lay = lay.crop((X0 * S, Y0 * S, X1 * S, Y1 * S))
veil = Image.new("RGB", lay.size, (255, 255, 255))
lay = Image.blend(lay, veil, 0.62)
d = ImageDraw.Draw(lay)
def P(c, r):  # hole (col, row) -> pixel in the cropped, unrotated layout
    return ((108 + (c - 1) * 26 - X0) * S, (150 + (r - 1) * 26 - Y0) * S)
def L(pts, col, w):
    d.line([P(*p) for p in pts], fill=col, width=w * S, joint="curve")
def C(c, r, rad, fill, outline=INK):
    x, y = P(c, r); d.ellipse([x - rad * S, y - rad * S, x + rad * S, y + rad * S], fill=fill, outline=outline, width=2 * S)
L([(5, 6), (19, 6)], RED, 9)                   # 3.3 V (top) bus
L([(4, 24), (17, 24)], RED, 9)                 # 3.3 V (bottom) bus
for pts in ([(18, 3), (18, 6)], [(12, 27), (12, 24)], [(3, 26), (6, 26), (6, 24)],
            [(10, 6), (10, 9)], [(11, 6), (11, 9)], [(4, 19), (4, 24)], [(5, 19), (5, 24)]):
    L(pts, RED, 4)
L([(5, 11), (5, 6)], ORG, 8)                   # wire 12
L([(17, 17), (17, 24)], ORG, 8)                # wire 14
for (c, r) in [(18, 3), (12, 27), (3, 26)]:
    C(c, r, 9, RED)
C(5, 11, 12, YEL); C(17, 17, 12, YEL)
lay = lay.rotate(-90, expand=True)             # clockwise: the layout's top edge becomes the right edge
Hc = (Y1 - Y0) * S                             # height of the unrotated crop
def R(c, r):  # hole -> pixel in the ROTATED layout
    x, y = P(c, r); return (Hc - 1 - y, x)
d = ImageDraw.Draw(lay)
def tag(xy, text, col, sz=30, dx=0, dy=0, anchor="la"):
    x, y = xy[0] + dx, xy[1] + dy
    f = F(sz, True)
    l, t, r_, b = d.textbbox((x, y), text, font=f, anchor=anchor)
    d.rounded_rectangle([l - 10, t - 7, r_ + 10, b + 9], radius=9, fill=(255, 255, 255), outline=col, width=4)
    d.text((x, y), text, font=f, fill=col, anchor=anchor)
tag(R(5, 11), "3V3 패드 ①", INK, 30, -30, -40, "rs")
tag(R(17, 17), "3V3 패드 ②", INK, 30, 30, 30, "la")
tag(R(5, 8), "⑫", ORG, 34, 0, -60, "ms")
tag(R(17, 21), "⑭", ORG, 34, 0, 34, "mt")
tag(R(12, 6), "3.3 V(위) 버스", RED, 28, 26, 0, "lm")
tag(R(10, 24), "3.3 V(아래) 버스", RED, 28, 26, 0, "lm")
tag(R(18, 3), "STRP 3.3 V (AS5600)", RED, 26, -10, 34, "rt")
tag(R(12, 27), "DRVP 3.3 V (홀센서)", RED, 26, 0, -34, "ls")
tag(R(3, 26), "IMUP 3.3 V (IMU)", RED, 26, 0, -34, "ms")

# ---------------- photo: the parts you can see from the front ----------------
ph = ImageOps.exif_transpose(Image.open(photo_path)).convert("RGB")
CROP = (100, 380, 1460, 1660)
ph = ph.crop(CROP)
ov = Image.new("RGBA", ph.size, (0, 0, 0, 0))
do = ImageDraw.Draw(ov)
def q(x, y): return (x - CROP[0], y - CROP[1])
do.line([q(510, 735), q(520, 1025)], fill=RED + (200,), width=22)                 # bottom 3.3 V bus, visible
do.line([q(1060, 690), q(1072, 1090)], fill=RED + (120,), width=22)               # top 3.3 V bus, approximate
do.line([q(905, 688), q(1060, 688)], fill=ORG + (230,), width=10)                 # wire 12 (back)
do.line([q(733, 1035), q(518, 1035)], fill=ORG + (230,), width=10)                # wire 14 (back)
for (x, y) in [(905, 688), (733, 1035)]:
    do.ellipse([q(x - 22, y - 22), q(x + 22, y + 22)], fill=YEL + (230,), outline=INK + (255,), width=4)
ph = Image.alpha_composite(ph.convert("RGBA"), ov).convert("RGB")
dp = ImageDraw.Draw(ph)
def ptag(x, y, text, col, sz=30, anchor="la"):
    f = F(sz, True); x, y = q(x, y)
    l, t, r_, b = dp.textbbox((x, y), text, font=f, anchor=anchor)
    dp.rounded_rectangle([l - 10, t - 7, r_ + 10, b + 9], radius=9, fill=(255, 255, 255), outline=col, width=4)
    dp.text((x, y), text, font=f, fill=col, anchor=anchor)
ptag(940, 600, "3V3 패드 ①  (오른쪽 소켓 줄, 위에서 3번째)", INK, 26, "la")
ptag(600, 1190, "3V3 패드 ②  (왼쪽 소켓 줄, 위에서 15번째)", INK, 26, "la")
ptag(980, 650, "⑫ 뒷면", ORG, 26, "ra")
ptag(560, 1070, "⑭ 뒷면", ORG, 26, "la")
ptag(125, 712, "3.3 V(아래) 버스 — 보이는 맨 구리선", RED, 24, "lb")
ptag(1050, 1105, "3.3 V(위) 버스 (위치 추정)", RED, 24, "ra")

# ---------------- compose ----------------
H = 1300
ph = ph.resize((int(ph.width * H / ph.height), H))
lay = lay.resize((int(lay.width * H / lay.height), H))
pad, top, bot = 40, 190, 330
out = Image.new("RGB", (pad + lay.width + pad + ph.width + pad, top + H + bot), (255, 255, 255))
out.paste(lay, (pad, top)); out.paste(ph, (pad + lay.width + pad, top))
d = ImageDraw.Draw(out)
d.text((pad, 40), "Teensy 3.3 V가 센서 단자까지 가는 길", font=F(64, True), fill=INK)
d.text((pad, 128), "왼쪽: 레포 배치도를 사진과 같은 방향(시계 방향 90°)으로 돌리고 3.3 V만 색칠   ·   오른쪽: 2호차 기판 앞면 사진",
       font=F(32), fill=GREY)
y = top + H + 30
lines = [
    ("① Teensy를 소켓에 꽂으면, Teensy의 3V3 핀이 소켓의 3V3 패드(노란 원) 두 곳에 들어간다.", INK),
    ("② 주황 선 ⑫·⑭ (기판 뒷면의 피복선)이 그 패드를 빨간 3.3 V 버스(맨 구리선) 두 줄에 잇는다.", INK),
    ("③ 버스에서 DRVP(홀센서) · STRP(AS5600) · IMUP(IMU)의 3.3 V 나사로 간다. 풀업 저항 R1–R4도 같은 버스에 붙는다.", INK),
    ("⑫·⑭는 뒷면에 있어 이 사진으로는 안 보인다 → 기판 뒷면 사진으로 확인, 또는 Teensy를 빼고 도통 시험: 소켓 3V3 구멍 ↔ DRVP 위 나사 = 삐.", RED),
]
for k, (s, col) in enumerate(lines):
    d.text((pad, y + k * 66), s, font=F(32, k == 3), fill=col)
out.save(out_path, optimize=True)
print(out_path, out.size)

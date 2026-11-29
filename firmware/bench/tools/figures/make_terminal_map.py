#!/usr/bin/env python3
"""Board photo + repo layout side by side, with the Hall-sensor terminals (DRVS, DRVP) marked.

  python3 make_terminal_map.py <board_photo.jpg> <signal_board_layout_imu.svg> <out.png>
Needs pillow + cairosvg. Photo coordinates are for the 1512x2016 photo taken on 2026-11-28.
"""
import io, sys
import cairosvg
from PIL import Image, ImageDraw, ImageFont, ImageOps

photo_path, svg_path, out_path = sys.argv[1:4]
REG = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
BOLD = "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"
def F(sz, bold=False):
    return ImageFont.truetype(BOLD if bold else REG, sz, index=1)  # index 1 = KR

BLUE, RED, GREY, INK = (37, 99, 235), (220, 38, 38), (100, 116, 139), (15, 23, 42)

# ---- left: the photo, cropped, terminals boxed -------------------------------------------------
ph = ImageOps.exif_transpose(Image.open(photo_path)).convert("RGB")
CROP = (60, 360, 1500, 1840)
ph = ph.crop(CROP)
d = ImageDraw.Draw(ph)
ox, oy = CROP[0], CROP[1]
def box(x0, y0, x1, y1, col, w=9):
    d.rounded_rectangle([x0 - ox, y0 - oy, x1 - ox, y1 - oy], radius=14, outline=col, width=w)
def tag(x, y, text, col, sz=44, anchor="la"):
    f = F(sz, True)
    l, t, r, b = d.textbbox((x - ox, y - oy), text, font=f, anchor=anchor)
    d.rounded_rectangle([l - 12, t - 8, r + 12, b + 10], radius=10, fill=(255, 255, 255), outline=col, width=4)
    d.text((x - ox, y - oy), text, font=f, fill=col, anchor=anchor)

# the two Hall terminals
box(195, 740, 505, 905, BLUE)
box(200, 960, 505, 1115, RED)
tag(520, 760, "DRVS", BLUE, 52)
tag(520, 830, "위 = A → 핀 0", BLUE, 38)
tag(520, 980, "DRVP", RED, 52)
tag(520, 1050, "위 = 3.3 V · 아래 = GND", RED, 38)
tag(520, 880, "아래 = B → 핀 1", BLUE, 38)
# everything else, grey and small
for (x0, y0, x1, y1, name, tx, ty, anc) in [
    (315, 395, 505, 700, "IMUP", 520, 470, "la"),
    (470, 1390, 650, 1800, "IMUS", 670, 1700, "la"),
    (380, 1150, 470, 1400, "PWM", 200, 1440, "la"),
    (1030, 540, 1340, 690, "PWR", 1020, 610, "ra"),
    (1030, 710, 1340, 860, "RELAY", 1020, 780, "ra"),
    (1030, 900, 1340, 1050, "STRS", 1020, 970, "ra"),
    (1030, 1080, 1340, 1230, "STRP", 1020, 1150, "ra"),
    (1180, 1250, 1280, 1420, "i-BUS", 1160, 1320, "ra"),
]:
    box(x0, y0, x1, y1, GREY, 4)
    tag(tx, ty, name, GREY, 30, anc)

# ---- right: the repo layout, cropped to the board, same two terminals boxed -------------------
SCALE = 2
svg = open(svg_path, encoding="utf-8").read().replace("'Noto Sans KR'", "'Noto Sans CJK KR'")
png = cairosvg.svg2png(bytestring=svg.encode(), output_width=1180 * SCALE)
lay = Image.open(io.BytesIO(png)).convert("RGB")
lay = lay.crop((52 * SCALE, 95 * SCALE, 870 * SCALE, 908 * SCALE))
dl = ImageDraw.Draw(lay)
def lbox(x0, y0, x1, y1, col):  # coordinates in the 1180-wide drawing
    dl.rounded_rectangle([(x0 - 52) * SCALE, (y0 - 95) * SCALE, (x1 - 52) * SCALE, (y1 - 95) * SCALE],
                         radius=12, outline=col, width=8)
lbox(228, 778, 352, 876, BLUE)   # DRVS (7,27)-(9,27)
lbox(358, 778, 482, 876, RED)    # DRVP (12,27)-(14,27)

# ---- compose ----------------------------------------------------------------------------------
H = 1480
ph = ph.resize((int(ph.width * H / ph.height), H))
lay = lay.resize((int(lay.width * H / lay.height), H))
pad, top, bot = 40, 190, 250
W = pad + ph.width + pad + lay.width + pad
out = Image.new("RGB", (W, top + H + bot), (255, 255, 255))
out.paste(ph, (pad, top))
out.paste(lay, (pad + ph.width + pad, top))
do = ImageDraw.Draw(out)
do.text((pad, 40), "홀센서 케이블은 신호 기판의 DRVS · DRVP 두 단자로", font=F(64, True), fill=INK)
do.text((pad, 128), "왼쪽: 2호차 신호 기판 사진   ·   오른쪽: 레포 배치도 (docs/02_guide/01_firmware/images/signal_board_layout_imu.svg)",
        font=F(34), fill=GREY)
y = top + H + 30
do.text((pad, y), "사진은 배치도를 시계 방향으로 90° 돌린 모습 — 배치도의 아래쪽 단자 줄(IMUP·DRVS·DRVP·PWM·IMUS)이 사진의 왼쪽 줄.",
        font=F(36), fill=INK)
do.text((pad, y + 62), "배치도에서 DRVS 왼쪽 핀 = A(핀 0), DRVP 왼쪽 핀 = 3.3 V → 사진에서는 각각 위 나사.",
        font=F(36), fill=INK)
do.text((pad, y + 124), "사진에서 읽은 위치이므로, 꽂기 전에 Teensy를 뺀 채 멀티미터 도통으로 확인:  DRVS 위/아래 ↔ 소켓 핀 0/1,  DRVP 위 ↔ 3V3,  DRVP 아래 ↔ GND.",
        font=F(32, True), fill=RED)
out.save(out_path, optimize=True)
print(out_path, out.size)

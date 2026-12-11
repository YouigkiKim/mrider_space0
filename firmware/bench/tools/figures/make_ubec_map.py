#!/usr/bin/env python3
"""Where the two 5 V UBECs go: UBEC A -> signal board PWR (Teensy only), UBEC B -> receiver B/VCC row
(receiver + signal MUX). Source: docs/02_guide/02_power_wire/01_system_wiring_guide.md rows 54, 81, 84,
docs/build/03-electrical.md §3.5 (UBEC A = Teensy alone, UBEC B = receiver + MUX).
  python3 make_ubec_map.py <signal_board_photo.jpg> <receiver_wiring.png (rendered, 1800 wide)> <out.png>"""
import sys
from PIL import Image, ImageDraw, ImageFont, ImageOps
board_src, rx_src, out_path = sys.argv[1:4]
def F(sz, bold=False):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular"), sz, index=1)
RED, BLK, INK, GREY, ORG, BLUE, GRN, PUR = (220, 38, 38), (20, 20, 20), (15, 23, 42), (100, 116, 139), (217, 119, 6), (37, 99, 235), (21, 128, 61), (124, 58, 237)
W, H = 3000, 1960
im = Image.new("RGB", (W, H), "white"); d = ImageDraw.Draw(im)
def box(x0, y0, x1, y1, title, sub, col, fill=(248, 250, 252)):
    d.rounded_rectangle([x0, y0, x1, y1], radius=16, fill=fill, outline=col, width=5)
    d.text(((x0 + x1) // 2, y0 + 20), title, font=F(32, True), fill=col, anchor="ma")
    if sub: d.text(((x0 + x1) // 2, y0 + 66), sub, font=F(22), fill=GREY, anchor="ma")
def arrow(pts, col, w=8):
    d.line(pts, fill=col, width=w, joint="curve")
    (x0, y0), (x1, y1) = pts[-2], pts[-1]
    import math
    a = math.atan2(y1 - y0, x1 - x0)
    d.polygon([(x1, y1), (x1 - 24 * math.cos(a - 0.45), y1 - 24 * math.sin(a - 0.45)), (x1 - 24 * math.cos(a + 0.45), y1 - 24 * math.sin(a + 0.45))], fill=col)
def tag(xy, s, col, sz=30, anchor="la"):
    f = F(sz, True); l, t, r, b = d.textbbox(xy, s, font=f, anchor=anchor)
    d.rounded_rectangle([l - 12, t - 8, r + 12, b + 10], radius=10, fill="white", outline=col, width=4)
    d.text(xy, s, font=f, fill=col, anchor=anchor)

d.text((40, 28), "UBEC 5 V 두 개 — A는 Teensy(신호 기판 PWR), B는 수신기(B/VCC 줄)", font=F(56, True), fill=INK)
d.text((40, 106), "근거: docs/02_guide/02_power_wire/01_system_wiring_guide.md 연결표 · docs/build/03-electrical.md §3.5 (UBEC A = Teensy 전용, UBEC B = 수신기 + 신호 MUX)", font=F(26), fill=GREY)

# ---- flow strip ----
y = 250
box(40, y, 370, y + 120, "로직 배터리 12 V", "→ 5 A 퓨즈", INK)
box(520, y - 60, 900, y + 60, "UBEC A (5 V)", "Teensy 전용", RED, (254, 242, 242))
box(520, y + 120, 900, y + 240, "UBEC B (5 V)", "수신기 + 신호 MUX", BLUE, (239, 246, 255))
arrow([(370, y + 60), (440, y + 60), (440, y), (520, y)], INK)
arrow([(440, y + 60), (440, y + 180), (520, y + 180)], INK)
box(1060, y - 60, 1560, y + 60, "신호 기판 PWR 단자", "→ Teensy VIN (5 V)", RED, (254, 242, 242))
box(1060, y + 120, 1560, y + 240, "수신기 FS-iA6B B/VCC 줄", "가운데 + · 오른쪽 GND", BLUE, (239, 246, 255))
box(1720, y + 120, 2120, y + 240, "신호 MUX", "VM·VS 전원", PUR, (245, 243, 255))
arrow([(900, y), (1060, y)], RED); arrow([(900, y + 180), (1060, y + 180)], BLUE)
arrow([(1560, y + 180), (1720, y + 180)], PUR)
d.text((1560, y + 255), "수신기 CH1·CH2·CH5 → MUX 3선 케이블로 MUX 전원도 같이 공급", font=F(22), fill=GREY)
d.multiline_text((2250, y - 50), "두 전원을 나눈 이유:\nTeensy 쪽 전원이 죽어도\n수신기·MUX는 살아 있어야\n리모컨으로 차를 멈출 수 있다\n(하드웨어 비상 경로)", font=F(22), fill=INK, spacing=6)

# ---- left: signal board photo, PWR terminal ----
ph = ImageOps.exif_transpose(Image.open(board_src)).convert("RGB")
CROP = (700, 420, 1500, 1340); ph = ph.crop(CROP)
S = 1.0; ph = ph.resize((int(ph.width * S), int(ph.height * S)))
PX, PY = 40, 640
im.paste(ph, (PX, PY)); d = ImageDraw.Draw(im)
def q(x, y): return (PX + (x - CROP[0]) * S, PY + (y - CROP[1]) * S)
d.text((PX, PY - 50), "① UBEC A → 신호 기판 PWR 단자 (오른쪽 맨 위)", font=F(34, True), fill=RED)
d.rounded_rectangle([q(1030, 540), q(1345, 690)], radius=14, outline=RED, width=9)
p5, pg = q(1262, 592), q(1262, 652)
for p, c in ((p5, RED), (pg, BLK)): d.ellipse([p[0] - 14, p[1] - 14, p[0] + 14, p[1] + 14], fill=c, outline="white", width=3)
tag((PX + ph.width + 30, p5[1] - 70), "위 나사 = +5 V ← UBEC A 빨강", RED, 30)
tag((PX + ph.width + 30, pg[1] + 20), "아래 나사 = GND ← UBEC A 검정", BLK, 30)
d.line([p5, (PX + ph.width + 18, p5[1] - 50)], fill=RED, width=4); d.line([pg, (PX + ph.width + 18, pg[1] + 40)], fill=BLK, width=4)
for n, name, (x, yy) in ((1, "VIN", (905, 629)), (2, "GND", (905, 658))):
    a = q(x, yy); d.ellipse([a[0] - 13, a[1] - 13, a[0] + 13, a[1] + 13], outline=GRN, width=5)
tag((PX + ph.width + 30, pg[1] + 120), "도통 확인 (초록 원):", GRN, 24); tag((PX + ph.width + 30, pg[1] + 175), "위 나사 ↔ Teensy VIN (오른쪽 줄 1번째)", GRN, 24); tag((PX + ph.width + 30, pg[1] + 230), "아래 나사 ↔ GND (오른쪽 줄 2번째)", GRN, 24)
tag((PX + ph.width + 30, pg[1] + 320), "왼쪽 단자(DRVS·DRVP)는 홀센서용", GREY, 24)

# ---- right: receiver port map ----
rx = Image.open(rx_src).convert("RGB").crop((40, 178, 840, 1080))
RS = 0.85; rx = rx.resize((int(rx.width * RS), int(rx.height * RS)))
RX, RY = 1640, 640
im.paste(rx, (RX, RY)); d = ImageDraw.Draw(im)
def r(x, y): return (RX + (x - 40) * RS, RY + (y - 178) * RS)
d.text((RX, RY - 50), "② UBEC B → 수신기 B/VCC 줄", font=F(34, True), fill=BLUE)
for (x, y), c, lab, ly in (((637, 272), RED, "가운데 = +5 V ← UBEC B 빨강", -40), ((705, 272), BLK, "오른쪽 = GND ← UBEC B 검정", 40)):
    p = r(x, y)
    d.ellipse([p[0] - 24, p[1] - 24, p[0] + 24, p[1] + 24], outline=c if c != BLK else (255, 255, 255), width=7)
    lx, lyy = RX + rx.width + 30, p[1] + ly
    d.line([p, (lx - 14, lyy)], fill=c if c != BLK else (90, 90, 90), width=4)
    tag((lx, lyy), lab, c, 26, "lm")
tag((RX + rx.width + 30, r(637, 272)[1] + 130), "B/VCC 줄 왼쪽(신호) 핀은 비움", GREY, 24, "lm")
tag((RX + rx.width + 30, r(637, 272)[1] + 190), "라벨을 바로 읽는 방향 (B/VCC 줄이 위)", GREY, 24, "lm")

# ---- rules ----
sy = 1640
rules = [("Teensy VUSB–VIN 패드를 끊은 Teensy에서만 PWR에 UBEC A를 넣는다 (안 끊었으면 USB 5 V와 UBEC A가 맞붙음).", RED, True),
         ("UBEC 출력선만 쓴다(빨강 +5 V, 검정 GND). 연결 전에 멀티미터로 출력이 약 5 V인지, 극성이 맞는지 확인한다.", INK, False),
         ("두 UBEC의 +5 V끼리는 절대 잇지 않는다: i-BUS 헤더 가운데 핀, PWM 1·2 헤더 가운데 핀, MUX→MDDS30 빨간 선은 비운다. GND는 신호선으로 공유된다.", INK, False),
         ("입력: 두 UBEC 모두 로직 배터리 12 V(5 A 퓨즈 뒤). 사진 속 단자 위치는 사진으로 읽은 것 → 위의 도통 확인을 먼저 한다.", GREY, False)]
for i, (s, c, b) in enumerate(rules):
    d.text((40, sy + i * 72), "• " + s, font=F(28, b), fill=c)
im.save(out_path, optimize=True); print(out_path)

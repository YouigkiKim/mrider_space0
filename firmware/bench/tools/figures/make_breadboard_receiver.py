#!/usr/bin/env python3
"""Breadboard photo with what is already wired and where the 4 receiver wires go, + receiver port inset.
   python3 make_breadboard_receiver.py <breadboard.jpg> <receiver_wiring.png> <out.png>
Photo coordinates are for the 2576x1932 photo of 2026-11-28 (Teensy USB up, breadboard rows 1-30)."""
import sys
from PIL import Image, ImageDraw, ImageFont, ImageOps
bb_path, rx_path, out_path = sys.argv[1:4]
def F(sz, bold=False):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular"), sz, index=1)
RED, ORG, INK, GREY, BLUE, TEAL, GRN, PUR = (220, 38, 38), (234, 88, 12), (15, 23, 42), (100, 116, 139), (37, 99, 235), (13, 148, 136), (22, 163, 74), (124, 58, 237)
MARK = {1: RED, 2: INK, 3: ORG, 4: INK}

ph = ImageOps.exif_transpose(Image.open(bb_path)).convert("RGB")
CROP = (230, 300, 2420, 1500)
ph = ph.crop(CROP)
d = ImageDraw.Draw(ph)
def q(x, y): return (x - CROP[0], y - CROP[1])
def rect(x0, y0, x1, y1, col, w=6):
    d.rounded_rectangle([q(x0, y0), q(x1, y1)], radius=12, outline=col, width=w)
def tag(x, y, s, col, sz=30, anchor="la", fill=(255, 255, 255)):
    f = F(sz, True); x, y = q(x, y)
    l, t, r, b = d.textbbox((x, y), s, font=f, anchor=anchor)
    d.rounded_rectangle([l - 10, t - 7, r + 10, b + 9], radius=9, fill=fill, outline=col, width=4)
    d.text((x, y), s, font=f, fill=col if fill == (255, 255, 255) else (255, 255, 255), anchor=anchor)
def mark(x, y, n):
    col = MARK[n]; x, y = q(x, y)
    d.ellipse([x - 24, y - 24, x + 24, y + 24], fill=(255, 255, 255), outline=col, width=6)
    d.text((x, y), str(n), font=F(30, True), fill=col, anchor="mm")
def row(r): return 470 + (r - 1) * 34
# what is already there
rect(355, 430, 725, 725, BLUE); tag(360, 760, "홀센서 A·B → 핀 0·1 ✓", BLUE, 28)
rect(1990, 600, 2255, 830, TEAL); tag(1985, 585, "AS5600 → 핀 19·18", TEAL, 26, "rb")
rect(2010, 990, 2292, 1295, GRN); tag(2005, 1310, "BNO085 IMU → 핀 17·16", GRN, 26, "rt")
tag(1440, row(1) - 50, "Teensy 오른쪽 줄 (USB 위)", INK, 24, "rb")
for r, s, col in [(1, "1 VIN 5 V", ORG), (2, "2 GND", INK), (3, "3 3.3 V", ORG), (8, "8 핀 19", TEAL), (9, "9 핀 18", TEAL),
                  (10, "10 핀 17", GRN), (11, "11 핀 16", GRN), (12, "12 핀 15", RED)]:
    tag(1230, row(r), s, col, 20, "rm")
    d.line([q(1236, row(r)), q(1455, row(r))], fill=col, width=3)
tag(1655, 385, "+ 레일 = 3.3 V", ORG, 22, "rb")
tag(1700, 385, "− 레일 = GND", INK, 22, "lb")
# where the receiver wires go
mark(1563, row(12), 1)
mark(1693, 860, 2)
mark(1563, row(1), 3)
mark(1693, 930, 4)
tag(1600, 975, "① j12 = 핀 15 (i-BUS 신호)", RED, 26, "la")
tag(1735, 895, "②④ − 레일 아무 구멍", INK, 24, "lm")
tag(1600, row(1) - 8, "③ j1 = VIN 5 V", ORG, 26, "lb")

# receiver inset (port map from the repo figure)
rx = Image.open(rx_path).convert("RGB").crop((40, 178, 840, 1080))
dr = ImageDraw.Draw(rx)
def rmark(x, y, n):
    x, y = x - 40, y - 178; col = MARK[n]
    dr.ellipse([x - 30, y - 30, x + 30, y + 30], outline=col, width=7)
    dr.ellipse([x + 18, y - 52, x + 58, y - 12], fill=(255, 255, 255), outline=col, width=4)
    dr.text((x + 38, y - 32), str(n), font=F(26, True), fill=col, anchor="mm")
rmark(435, 272, 1); rmark(435, 458, 2); rmark(637, 272, 3); rmark(705, 272, 4)

# compose
H = 1200
ph = ph.resize((int(ph.width * H / ph.height), H))
rx = rx.resize((int(rx.width * 820 / rx.height), 820))
pad, top = 40, 170
W = pad + ph.width + pad + rx.width + pad
out = Image.new("RGB", (W, top + H + 300), (255, 255, 255))
out.paste(ph, (pad, top)); rxx = pad + ph.width + pad; out.paste(rx, (rxx, top))
do = ImageDraw.Draw(out)
do.text((pad, 36), "브레드보드에 수신기 연결 — 선 4가닥", font=F(60, True), fill=INK)
do.text((pad, 116), "왼쪽: 지금 브레드보드 (이미 꽂힌 것 + 새로 꽂을 구멍 ①–④)   ·   오른쪽: 수신기 끝면 (레포 receiver_wiring.svg)", font=F(30), fill=GREY)
ty = top + 850
for k, (n, s) in enumerate([(1, "수신기 i-BUS SERVO 위 (신호) → j12 = Teensy 핀 15"), (2, "수신기 i-BUS SERVO 아래 (GND) → − 레일"),
                            (3, "수신기 B/VCC 가운데 (+) → j1 = Teensy VIN 5 V"), (4, "수신기 B/VCC 오른쪽 (GND) → − 레일")]):
    y = ty + k * 50
    do.ellipse([rxx, y, rxx + 36, y + 36], outline=MARK[n], width=4)
    do.text((rxx + 18, y + 18), str(n), font=F(22, True), fill=MARK[n], anchor="mm")
    do.text((rxx + 50, y + 2), s, font=F(25, True), fill=INK)
do.text((rxx, ty + 210), "i-BUS SERVO 가운데(+5 V)는 비워 둔다.", font=F(25, True), fill=RED)
y = top + H + 30
for k, (s, col) in enumerate([
    ("+ 레일은 3.3 V다. 5 V(③ VIN)를 + 레일이나 센서 쪽에 꽂으면 센서가 망가진다 → ③은 j1에만.", RED),
    ("VIN 5 V로 수신기를 켜는 것은 VUSB–VIN 패드가 안 끊긴 이 브레드보드 Teensy에서만. 차량에서는 수신기 = UBEC B 전원.", INK),
    ("켜는 순서: USB(Teensy) → ③ 꽂기(수신기 전원) → 송신기 ON.  확인: 시리얼 상태 줄의 RC none이 사라지고 CH1·CH5 값이 스틱·SwA에 따라 바뀜.", INK),
    ("구멍 위치는 사진에서 읽은 것 — 꽂기 전에 Teensy 핀 라벨(뒷면 인쇄)이나 줄 번호로 한 번 더 확인.", GREY)]):
    do.text((pad, y + k * 62), s, font=F(30, k == 0), fill=col)
out.save(out_path, optimize=True)
print(out_path, out.size)

#!/usr/bin/env python3
"""FS-i6 transmitter: which control does what on MRider (team setting 2026-11-23: CH5 = SwA -> MUX SEL,
CH6 = SwC mode). Sources: docs/01_development/01_firmware/02_steering_design.md A3 and 4.2.
  python3 make_transmitter_guide.py <fs_i6_photo.jpg (1125x1500)> <out.png>"""
import sys
from PIL import Image, ImageDraw, ImageFont, ImageOps
src, out_path = sys.argv[1:3]
def F(sz, bold=False):
    return ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular"), sz, index=1)
RED, BLK, INK, GREY, BLUE, PUR, GRN, ORG = (220, 38, 38), (20, 20, 20), (15, 23, 42), (100, 116, 139), (37, 99, 235), (124, 58, 237), (21, 128, 61), (217, 119, 6)
ph = ImageOps.exif_transpose(Image.open(src)).convert("RGB").crop((150, 330, 1110, 1420))
W, H = 2700, 1720
PX, PY = 860, 170
im = Image.new("RGB", (W, H), "white"); im.paste(ph, (PX, PY)); d = ImageDraw.Draw(im)
def q(x, y): return (PX + x - 150, PY + y - 330)
def callout(pt, box_xy, lines, col, anchor_right):
    x, y = box_xy
    f1, f2 = F(30, True), F(24)
    w = max(d.textlength(lines[0], font=f1), *[d.textlength(s, font=f2) for s in lines[1:]]) + 36
    h = 50 + 36 * (len(lines) - 1) + 10
    x0 = x - w if anchor_right else x
    d.rounded_rectangle([x0, y, x0 + w, y + h], radius=14, fill="white", outline=col, width=5)
    d.text((x0 + 18, y + 10), lines[0], font=f1, fill=col)
    for i, s in enumerate(lines[1:]):
        d.text((x0 + 18, y + 54 + i * 36), s, font=f2, fill=INK)
    p = q(*pt)
    ex = x0 + w if anchor_right else x0
    d.line([p, (ex, y + 28)], fill=col, width=4)
    d.ellipse([p[0] - 16, p[1] - 16, p[0] + 16, p[1] + 16], outline=col, width=6)
d.text((40, 26), "FS-i6 송신기 — MRider에서 쓰는 것과 안 쓰는 것", font=F(56, True), fill=INK)
d.text((40, 102), "팀 설정(2026-11-23): CH1 = 조향, CH2 = 전후진, CH5 = SwA → 신호 MUX SEL, CH6 = SwC 모드.  근거: docs/01_development/01_firmware/02_steering_design.md A3, §4.2",
       font=F(25), fill=GREY)
# left side callouts
callout((245, 610), (820, 190), ["SwA (CH5) — 누가 운전하나", "한쪽 = Teensy (LOW, 약 1000 µs)", "반대쪽 = 수동 RC (HIGH, 약 2000 µs)", "보통 위 = LOW, 아래 = HIGH → 꼭 확인", "릴레이가 DBW일 때만 의미 있음"], RED, True)
callout((355, 600), (820, 470), ["SwB — 안 씀", "위로 둔다"], GREY, True)
callout((345, 860), (820, 650), ["왼쪽 스틱 (CH3·CH4) — 안 씀", "위아래는 스프링이 없어 제자리에 멈춤", "켤 때는 맨 아래로 내려 둔다"], GREY, True)
callout((925, 1275), (820, 920), ["POWER — 전원 스위치", "위로 밀면 켜짐", "켤 때 경고가 뜨면: 스위치 전부 위,", "왼쪽 스틱 맨 아래로 두면 사라짐"], INK, True)
callout((640, 1190), (820, 1150), ["화면", "RX 배터리 표시 + IntV 약 5 V", "= 수신기 연결됨, UBEC B 정상"], GRN, True)
# right side callouts
callout((935, 845), (1900, 560), ["오른쪽 스틱 (CH1·CH2) — 운전", "좌우 = 조향 (CH1 → MUX S1 → 조향 모터)", "위아래 = 전진 / 후진 (CH2 → MUX S2 → 구동 모터)", "손을 떼면 가운데로 돌아옴 = 정지", "수동 모드에서는 스틱 = 모터 힘 (각도 아님)"], BLUE, False)
callout((925, 590), (1900, 200), ["SwC (CH6, 3단) — 모드 (임시)", "KILL / MANUAL / AUTO", "Teensy 제어 펌웨어에서 쓸 예정", "지금 펌웨어는 읽지 않음"], PUR, False)
callout((1025, 620), (1900, 420), ["SwD — 안 씀", "위로 둔다"], GREY, False)
callout((640, 560), (1900, 940), ["VrA · VrB 다이얼 — 안 씀", "트림(스틱 옆 작은 레버)도 가운데 그대로"], GREY, False)
# how-to strip
sy = 1330
d.rounded_rectangle([40, sy, W - 40, H - 30], radius=16, fill=(255, 247, 237), outline=ORG, width=4)
d.text((70, sy + 18), "수동 RC로 바퀴 돌려 보기 (바퀴를 띄운 상태)", font=F(34, True), fill=(154, 52, 18))
steps = ["① 송신기 켜기 (스위치 전부 위, 왼쪽 스틱 아래) → 수신기 LED 계속 켜짐 확인",
         "② 릴레이 DBW (지금 gate HIGH 상태) → ③ 트랙션 배터리(모터 드라이버)는 이때 켠다 — 스틱은 가운데",
         "④ SwA를 수동(HIGH) 쪽으로 → ⑤ 오른쪽 스틱을 아주 살짝 좌우(조향) / 위아래(바퀴)",
         "멈추기: 스틱 놓기(가운데) → SwA를 Teensy 쪽으로(Teensy는 정지 신호) → 위급하면 E-stop"]
for i, s in enumerate(steps):
    d.text((70, sy + 74 + i * 52), s, font=F(28, i == 3), fill=RED if i == 3 else INK)
im.save(out_path, optimize=True); print(out_path)

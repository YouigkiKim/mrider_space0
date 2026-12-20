"""Usage: <venv with python-pptx>/python build_slides.py IN.pptx OUT.pptx ASSET_DIR
Replace the 정다훈 section of Team2_Space0.pptx (slides 21-32, the midterm 'Sensor 마운트 및 캘리브레이션')
with the sensor-mount + EKF slides: the section title slide (21) is kept and retitled, 22-32 are removed,
the new slides follow it. Photos come from ASSET_DIR/photos (12-17).
New slides copy the deck's own layout, title/body placeholders, caption bars (slide 31) and result table (slide 32)."""
import sys, copy, os, re
from pptx import Presentation
from pptx.util import Inches, Emu
from PIL import Image

IN, OUT, A = sys.argv[1:4]
prs = Presentation(IN)
S = prs.slides
tmpl_body = S[30]            # slide 31: title + body + 2 pictures + caption bars
tmpl_table = S[31]           # slide 32: title + body + result table
divider = S[20]              # slide 21: section title
LAYOUT = tmpl_body.slide_layout
CAPTION = [sh for sh in tmpl_body.shapes if sh.name == '직사각형 4'][0]._element
TABLE = [sh for sh in tmpl_table.shapes if sh.shape_type == 19][0]._element
P = lambda *a: os.path.join(A, *a)

def body(slide, items, box=None):
    ph = [s for s in slide.placeholders if s.placeholder_format.idx == 1][0]
    if box: ph.left, ph.top, ph.width, ph.height = [Inches(v) for v in box]
    tf = ph.text_frame; tf.clear()
    first = True
    for lvl, text in items:
        p = tf.paragraphs[0] if first else tf.add_paragraph(); first = False
        p.level = lvl; p.text = text

def new_slide(title, items, box=None, notes=None):
    s = prs.slides.add_slide(LAYOUT)
    [x for x in s.placeholders if x.placeholder_format.idx == 0][0].text = title
    body(s, items, box)
    if notes: s.notes_slide.notes_text_frame.text = notes
    return s

def caption(slide, text, x, y, w):
    el = copy.deepcopy(CAPTION)
    off = el.find('.//{*}off'); ext = el.find('.//{*}ext')
    off.set('x', str(int(Inches(x)))); off.set('y', str(int(Inches(y)))); ext.set('cx', str(int(Inches(w))))
    ts = el.findall('.//{*}t'); ts[0].text = text
    for t in ts[1:]: t.getparent().getparent().remove(t.getparent())
    ids = [int(e.get('id')) for e in slide.shapes._spTree.iter() if e.tag.endswith('}cNvPr')]
    el.find('.//{*}cNvPr').set('id', str(max(ids + [1]) + 1)); el.find('.//{*}cNvPr').set('name', 'caption ' + text[:20])
    slide.shapes._spTree.append(el)

def fit(path, x, y, w, h):
    iw, ih = Image.open(path).size; r = min(w / iw, h / ih); fw, fh = iw * r, ih * r
    return x + (w - fw) / 2, y + (h - fh) / 2, fw, fh

def picture(slide, path, x, y, w, h, cap=None):
    fx, fy, fw, fh = fit(path, x, y, w, h)
    slide.shapes.add_picture(path, Inches(fx), Inches(fy), Inches(fw), Inches(fh))
    if cap: caption(slide, cap, fx, fy + fh + 0.02, fw)

def movie(slide, path, poster, x, y, w, h, cap=None):
    fx, fy, fw, fh = fit(poster, x, y, w, h)
    slide.shapes.add_movie(path, Inches(fx), Inches(fy), Inches(fw), Inches(fh), poster_frame_image=poster, mime_type='video/mp4')
    if cap: caption(slide, cap, fx, fy + fh + 0.02, fw)

def table(slide, rows, y, colw):
    el = copy.deepcopy(TABLE); tbl = el.find('.//{*}tbl'); trs = tbl.findall('{*}tr')
    head, ok_row, todo_row = trs[0], trs[1], trs[8]
    for tr in trs[1:]: tbl.remove(tr)
    for cells, done in rows:
        tr = copy.deepcopy(ok_row if done else todo_row)
        for tc, text in zip(tr.findall('{*}tc'), cells):
            ts = tc.findall('.//{*}t'); ts[0].text = text
            for t in ts[1:]: t.text = ''
        tbl.append(tr)
    for gc, w in zip(tbl.find('{*}tblGrid').findall('{*}gridCol'), colw): gc.set('w', str(int(Inches(w))))
    el.find('.//{*}off').set('y', str(int(Inches(y)))); el.find('.//{*}off').set('x', str(int(Inches(0.97))))
    el.find('.//{*}ext').set('cx', str(int(Inches(sum(colw)))))
    el.find('.//{*}cNvPr').set('id', '20'); el.find('.//{*}cNvPr').set('name', 'EKF 결과 표')
    slide.shapes._spTree.append(el)

# ---- section title (slide 21 kept) -------------------------------------------------------------------------------
for sh in divider.placeholders:
    if sh.has_text_frame and sh.text_frame.text.strip():
        r0 = sh.text_frame.paragraphs[0].runs[0]; r0.text = '센서 마운트 및 EKF 자세 추정'
        for r in sh.text_frame.paragraphs[0].runs[1:]: r.text = ''
        for p in sh.text_frame.paragraphs[1:]: p._p.getparent().remove(p._p)

new = []
# ---- 0a steering-angle sensor (AS5600) mount ---------------------------------------------------------------------
s = new_slide('조향각 센서(AS5600) 마운트', [
    (0, '킹핀 끝 자석과 센서 사이 간격을 고정하는 마운트 제작·장착 (3D 프린팅)'),
    (1, '1) 장착 후 점검 (12/10): 자석 "약함(멀다)", AGC 128 (기준 40–90), 정상 구간 없음'),
    (1, '2) 실차 영점 저장 거부 (12/19, "no AS5600 reading") → 조향 폐루프 불가'),
    (1, '3) 간격을 고정해도 같은 증상 → 센서 자체 문제로 확인, 팀은 가변저항으로 전환'),
], notes=(
    '중간발표 때 출력 중이던 조향각 센서 마운트를 완성해 차량에 달았습니다. 킹핀 위에 자석 캡을 끼우고, 센서 브래킷은 프레임에 나사로 고정해 '
    '자석과 센서 사이 간격이 흔들리지 않게 했습니다. 영상은 장착 후 실시간 점검 화면인데, 통신은 100 % 되지만 자석 상태가 계속 '
    '"약함(멀다)"이고 자석 세기 AGC가 128로 기준 40–90을 벗어나 정상 구간이 한 번도 없습니다. 12/19에는 영점 저장까지 거부됐고, '
    '간격을 고정한 상태에서도 같은 증상이라 센서 자체 문제로 확인했습니다. 그래서 팀은 조향각 센서를 가변저항으로 바꾸기로 했습니다.'))
movie(s, P('18_as5600_fail.mp4'), P('18_as5600_fail_poster.png'), 0.6, 2.45, 6.3, 3.6, cap='장착 후 점검 화면 (12/10): 자석 약함, AGC 128')
picture(s, P('photos', '12_as5600_mount_side.jpg'), 7.15, 2.45, 2.65, 3.6, cap='장착 (측면)')
picture(s, P('photos', '14_as5600_mount_part.jpg'), 10.05, 2.45, 2.65, 3.6, cap='마운트 부품')
new.append(s)

# ---- 0b potentiometer + IMU mount --------------------------------------------------------------------------------
s = new_slide('가변저항·IMU 마운트', [
    (0, 'AS5600 자리에 가변저항을 다는 마운트로 교체'),
    (1, '1) 가변저항 축을 킹핀에 물려 조향과 함께 회전, 몸체는 브래킷에 고정'),
    (1, '2) 가변저항 조향 판독·보정·제어는 잘 동작 → 이민원 발표에서 설명'),
    (1, '3) IMU(BNO085) 마운트 장착 → 다음 EKF의 회전 속도 입력'),
], notes=(
    '그래서 같은 자리에 가변저항을 다는 마운트로 바꿨습니다. 가변저항 축이 킹핀과 같이 돌고, 몸체는 프레임 브래킷에 고정됩니다. '
    '가변저항으로 조향각을 읽고 보정하는 부분은 잘 동작했고, 자세한 내용은 뒤에서 민원 님이 설명합니다. IMU 마운트도 제가 달았는데, '
    '이 IMU가 다음에 설명할 EKF의 핵심 입력입니다.'))
picture(s, P('photos', '13_as5600_mount_front.jpg'), 3.3, 2.45, 2.93, 3.9, cap='교체 전: AS5600')
picture(s, P('photos', '15_pot_mount.jpg'), 7.1, 2.45, 2.93, 3.9, cap='교체 후: 가변저항')
new.append(s)

# ---- 1 architecture ----------------------------------------------------------------------------------------------
s = new_slide('EKF 아키텍처', [
    (0, '바퀴 오도메트리와 IMU를 EKF로 융합해 차량 자세 추정'),
    (1, '1) 도구: robot_localization EKF, 2D, 50 Hz'),
    (1, '2) 입력'),
    (2, '바퀴 오도메트리 100 Hz: 가변저항 조향각 + 구동 엔코더 → v, ω = v·tanφ/L'),
    (2, 'IMU(BNO085) /imu/data 약 110 Hz: 자이로 yaw rate'),
    (1, '3) 출력: /odometry/filtered, TF odom → base_link'),
    (1, '4) 사용: slam_toolbox(지도 작성) / AMCL(저장 지도) → Nav2'),
    (1, '5) 최종 설정: IMU 자이로 yaw rate가 주 입력, 바퀴 yaw rate는 보조, IMU 절대 yaw는 사용하지 않음'),
], box=(0.78, 0.94, 6.6, 5.9), notes=(
    'EKF는 바퀴 오도메트리와 IMU를 합쳐 차의 위치와 방향을 50 Hz로 냅니다. 바퀴 쪽은 가변저항으로 읽은 조향각과 구동 엔코더 속도로 '
    '회전 속도를 계산하고, IMU는 BNO085 자이로입니다. 이 출력이 SLAM, AMCL, Nav2의 기준이 됩니다. '
    '오른쪽 그림처럼 최종적으로는 IMU 자이로 각속도를 주로 쓰고 IMU 절대 yaw는 끈 상태인데, 왜 이렇게 됐는지가 이번 발표 내용입니다.'))
picture(s, P('01_ekf_architecture.png'), 7.45, 0.95, 5.45, 5.45, cap='EKF 아키텍처 (데모 설정)')
new.append(s)

# ---- 2 rqt graph -------------------------------------------------------------------------------------------------
s = new_slide('실차 노드 연결 (rqt_graph)', [
    (0, '차량 2에서 데모 스택 실행 중 노드·토픽 그래프 추출 (12/20)'),
    (1, '1) EKF 입력: /ackermann_steering_controller/odometry (바퀴), /imu/data (IMU)'),
    (1, '2) EKF 출력: /odometry/filtered, /tf (odom → base_link)'),
    (1, '3) 출력 사용 노드: AMCL(map → odom), Nav2(bt_navigator, controller_server), RViz'),
], notes=(
    '실제 차량에서 데모 스택을 띄운 상태로 뽑은 그래프입니다. 가운데 굵은 노드가 EKF이고, 왼쪽에서 바퀴 오도메트리와 IMU가 들어오고, '
    '오른쪽으로 필터링된 오도메트리와 TF가 나가서 AMCL과 Nav2가 사용합니다.'))
picture(s, P('11_rqt_graph_ekf.png'), 0.6, 2.55, 12.1, 3.75, cap='rqt_graph: ekf_filter_node 중심 (차량 2 데모 스택, 실측)')
new.append(s)

# ---- 3 problem 1: pot yaw ----------------------------------------------------------------------------------------
s = new_slide('문제 ① 바퀴 오도메트리 yaw rate의 치우침', [
    (0, '조향각(가변저항)으로 계산한 yaw rate가 방향마다 다르게 틀림'),
    (1, '1) 계산: ω = v·tanφ / L (조향각 φ, 휠베이스 L = 0.535 m)'),
    (1, '2) 자이로 대비 누적 회전량 (1층 주행 bag)'),
    (2, '왼쪽 회전 53° → 22° (×0.41)'),
    (2, '오른쪽 회전 227° → 233° (×1.03)'),
    (1, '3) 영향: 4분 주행에 yaw 43° 어긋남, 첫 지도는 한 바퀴에 −86.5° 흘러 벽이 번짐'),
    (1, '4) 조치: yaw를 IMU에서 받도록 변경 (IMU 절대 yaw)'),
], box=(0.78, 0.94, 6.5, 5.9), notes=(
    '처음에는 바퀴 오도메트리의 회전 속도, 즉 조향각과 바퀴 속도로 계산한 yaw rate를 썼습니다. 조향 제어 자체는 잘 됐지만, 이 계산값을 '
    '자이로와 비교하면 왼쪽 회전은 절반도 안 되게, '
    '오른쪽은 조금 더 크게 계산됩니다. 그래서 한 바퀴 돌면 방향이 86도나 흘러 지도가 번졌고, 방향은 IMU에서 받도록 바꿨습니다.'))
picture(s, P('05_pot_yaw_rate_bias.png'), 7.3, 1.2, 5.65, 4.9, cap='누적 회전량: IMU 자이로 vs 조향각 기반 계산')
new.append(s)

# ---- 4 problem 2: IMU absolute yaw jump --------------------------------------------------------------------------
s = new_slide('문제 ② IMU 절대 yaw가 130° 튐', [
    (0, '1층 주행 중 IMU 재초기화로 EKF 방향이 한 번에 약 130° 튐 (12/20 16:53)'),
    (1, '1) IMU 12.1 s 끊김 → 재초기화, BNO085 yaw 영점이 새로 잡혀 절대 yaw +159° 변화'),
    (1, '2) EKF가 절대 yaw를 그대로 믿어 방향 −123° 점프 (1 s 동안 −128°)'),
    (1, '3) LiDAR 점이 다른 방향으로 쌓이고 궤적이 꺾임 → 지도가 깨짐'),
], notes=(
    'IMU 절대 yaw로 바꾼 뒤 지도는 깨끗해졌는데, 1층 주행 중 IMU가 12초 끊겼다가 다시 켜지는 일이 생겼습니다. '
    'BNO085는 다시 켜질 때 yaw 영점을 새로 잡기 때문에 절대값이 159도 바뀌었고, EKF는 그 값을 믿어서 방향이 한 번에 123도 튀었습니다. '
    '영상에서 재초기화 직후 궤적이 꺾이고 벽이 다른 방향으로 쌓이는 것이 보입니다. 오른쪽 그래프의 빨간 선이 그 점프입니다.'))
movie(s, P('06_before_imu_abs_yaw.mp4'), P('06_before_imu_abs_yaw_last.png'), 0.45, 2.45, 6.55, 3.9, cap='실제 주행 기록: IMU 절대 yaw 사용 (8배속)')
picture(s, P('02_yaw_timeline.png'), 7.15, 2.45, 5.8, 3.9, cap='yaw 비교: 빨강 = 절대 yaw, 파랑 = 자이로')
new.append(s)

# ---- 5 fix -------------------------------------------------------------------------------------------------------
s = new_slide('해결: IMU 자이로 각속도만 사용', [
    (0, '절대 yaw 대신 자이로 yaw rate를 적분 → 재초기화와 상관없이 연속'),
    (1, '1) IMU: yaw rate만 융합 (공분산 2.5e-5), 절대 yaw 끔'),
    (1, '2) 바퀴 yaw rate: 공분산 0.1로 약하게, IMU가 끊긴 동안만 보완'),
    (1, '3) 같은 bag을 세 설정으로 EKF 재생 → 최대 yaw 점프 122.5° → 0.3°'),
], notes=(
    '해결책은 IMU의 절대 yaw를 끄고 자이로 각속도만 쓰는 것입니다. 각속도는 IMU가 다시 켜져도 이어지기 때문에 영점이 바뀌는 문제가 없습니다. '
    '바퀴 쪽 회전 속도는 공분산을 크게 줘서 IMU가 끊긴 동안만 메우게 했습니다. 같은 주행 데이터를 EKF에 다시 넣어 비교하면, '
    '왼쪽 실제 기록은 재초기화에서 꺾이지만 오른쪽 자이로 설정은 그대로 이어집니다. 가장 큰 점프가 122.5도에서 0.3도로 줄었습니다.'))
movie(s, P('08_before_after.mp4'), P('08_before_after_last.png'), 0.45, 2.45, 6.55, 3.9, cap='같은 데이터: 왼쪽 절대 yaw, 오른쪽 자이로 (8배속)')
picture(s, P('04_yaw_step_by_config.png'), 7.15, 2.45, 5.8, 3.9, cap='EKF 설정별 최대 yaw 점프 (같은 bag 재생)')
new.append(s)

# ---- 5b map + path -----------------------------------------------------------------------------------------------
s = new_slide('결과: 지도 작성과 경로 생성', [
    (0, 'EKF 위에서 지도 → 위치 → 경로 (지하)'),
    (1, '1) 지도: slam_toolbox, 벽이 한 겹'),
    (1, '2) 위치: 저장 지도 + AMCL'),
    (1, '3) 경로: goal 지정 → Nav2 경로'),
    (1, '4) 주행: 자이로 설정으로 goal 도달'),
], box=(0.78, 0.94, 5.55, 5.9), notes=(
    '이렇게 만든 EKF 위에서 실제로 지도를 만들고 경로를 생성했습니다. 왼쪽이 지하에서 만든 지도로, IMU yaw를 쓰니 벽이 한 겹으로 깔끔하게 나왔습니다. '
    '오른쪽은 저장 지도에서 AMCL로 위치를 잡고(차 주변 초록 점이 파티클) goal을 찍었을 때 Nav2가 만든 분홍색 경로입니다. 이 상태로 자이로 설정 EKF를 써서 목표점까지 자율주행했습니다.'))
picture(s, P('photos', '16_map_costmap.png'), 6.5, 0.95, 3.1, 5.3, cap='SLAM 지도 (costmap 표시)')
picture(s, P('photos', '17_nav2_path.png'), 9.85, 0.95, 3.1, 5.3, cap='AMCL + Nav2 경로 생성')
new.append(s)

# ---- 6 results ---------------------------------------------------------------------------------------------------
s = new_slide('결과 및 남은 과제', [
    (0, '자이로 설정으로 지하에서 AMCL + Nav2 자율주행 성공 (12/20)'),
    (1, '1) 남은 과제: IMU 재초기화 원인 조사, 조향각 기반 yaw rate 좌우 비대칭 보정'),
], notes=(
    '재생 결과가 실제와 같은지도 확인했습니다. 절대 yaw 설정을 재생하면 122.5도, 실제 기록은 123.4도로 차이가 0.9도입니다. '
    '지하 리허설에서는 약 9 m 떨어진 목표점까지 도달했습니다. 남은 과제는 IMU가 왜 다시 초기화되는지와 '
    '조향각으로 계산한 회전 속도의 좌우 비대칭 보정입니다.'))
table(s, [
    (('재생 검증 (절대 yaw 설정)', '실제 기록 123.4° vs 재생 122.5° (차이 0.9°)', '통과'), True),
    (('IMU 재초기화 때 yaw 점프', '122.5° → 0.3° (자이로 설정)', '해결'), True),
    (('정지 상태 자이로 드리프트', '0.003 °/s', '통과'), True),
    (('지하 리허설 (AMCL + Nav2)', '약 9 m 떨어진 goal 도달 (12/20 17:43–18:00)', '통과'), True),
    (('바퀴 오도메트리 yaw 치우침', '왼쪽 ×0.41 / 오른쪽 ×1.03 → 보조 입력으로만 사용', '보조로 사용'), False),
    (('IMU 재초기화 원인', '미확인 (12 s 끊김 후 영점 재설정)', '조사 예정'), False),
], y=2.2, colw=(3.4, 6.2, 1.8))
new.append(s)

# ---- reorder: new slides right after the section title, drop 22-32 ------------------------------------------------
sld = prs.slides._sldIdLst; ids = list(sld)
drop = ids[21:32]
for e in drop:
    prs.part.drop_rel(e.get('{http://schemas.openxmlformats.org/officeDocument/2006/relationships}id')); sld.remove(e)
ids = list(sld); new_ids = ids[-len(new):]
for e in new_ids: sld.remove(e)
anchor = list(sld)[20]
for e in reversed(new_ids): anchor.addnext(e)
# sections: rename the 정다훈 section and give it the new slide ids
ns = '{http://schemas.microsoft.com/office/powerpoint/2010/main}'
for sec in prs.part._element.iter(ns + 'section'):
    if sec.get('name') == 'Sensor 마운트 및 캘리브레이션':
        sec.set('name', '센서 마운트 및 EKF 자세 추정 (정다훈)')
        lst = sec.find(ns + 'sldIdLst')
        for c in list(lst)[1:]: lst.remove(c)
        for e in new_ids:
            x = copy.deepcopy(list(lst)[0]); x.set('id', e.get('id')); lst.append(x)
prs.save(OUT)
print('saved', OUT, len(prs.slides), 'slides')

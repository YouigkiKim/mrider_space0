# EKF 발표 자료 (5분) — 차량 2, 2026-12-20

슬라이드를 만들 때 쓰는 그림·영상과 이야기 순서다. 수치는 모두 `numbers.json`과 아래 "출처"에서 왔다.

## 이야기 한 줄

> 가변저항(조향각)으로 계산한 yaw는 방향마다 틀려서 IMU로 바꿨다. 그런데 IMU **절대 yaw**는 IMU가 다시 켜질 때
> 영점이 바뀌어 EKF 방향이 **약 130° 한 번에 튀었다**. IMU **자이로 각속도**만 쓰도록 바꾸자 같은 데이터에서 튐이
> **0.3°**로 줄었고, 그 설정으로 지하에서 Nav2 goal까지 약 9 m를 자율주행했다.

## 실제 덱 (Team2_Space0.pptx 21–30번, 12/20 19:35)

`tools/build_slides.py`가 만든 순서다. 아래 "슬라이드 구성" 표는 처음 계획(EKF 6장)이다.

| 번호 | 제목 | 넣은 것 |
|---|---|---|
| 21 | 센서 마운트 및 EKF 자세 추정 (섹션 표지) | |
| 22 | 조향각 센서(AS5600) 마운트 | `18_as5600_fail.mp4`(12/10 장착 후 점검 화면: 자석 약함, AGC 128), `photos/12`, `14`. 영점 저장 거부(12/19) → 센서 자체 문제 → 가변저항으로 전환 |
| 23 | 가변저항·IMU 마운트 | `photos/13`(교체 전), `15`(교체 후). 가변저항 판독·보정은 이민원 발표에서 설명 |
| 24–28 | EKF 아키텍처, rqt_graph, 문제 ①, 문제 ②, 해결 | 아래 표의 1–5 |
| 29 | 결과: 지도 작성과 경로 생성 | `photos/16`(지하 지도 demo_20261220, 14:55에 IMU 절대 yaw 설정으로 작성), `17`(AMCL + Nav2 경로) |
| 30 | 결과 및 남은 과제 | 결과 표 |

- 문제 ①은 가변저항 센서가 아니라 **조향각으로 계산한 yaw rate**의 문제로 적었다. 가변저항 조향 판독·제어는 잘 됐다(이민원 발표).
- AS5600이 못 읽은 원인(I²C인지 자석인지)은 `docs/01_development/01_firmware/07_steer_pot_development.md` 4.1에 "미확인"으로 남아 있다.
- IMU 마운트 사진은 없다. 있으면 23번에 넣는다.

## 슬라이드 구성 (처음 계획: 5분, 6장)

| # | 시간 | 제목 (예) | 넣을 것 | 말할 것 |
|---|---|---|---|---|
| 1 | 0:40 | EKF가 하는 일 | `01_ekf_architecture.png` | 바퀴 오도메트리(가변저항 조향각 + 구동 엔코더)와 IMU를 robot_localization EKF로 합쳐 `/odometry/filtered`, `odom → base_link`를 50 Hz로 낸다. SLAM·AMCL·Nav2가 이것을 쓴다 |
| 2 | 0:30 | 실제 노드 연결 | `11_rqt_graph_ekf.png` (부록에 `09`, `10`) | 차량 2에서 데모 스택을 띄운 채 뽑은 rqt 그래프. EKF 입력 2개, 출력 2개 |
| 3 | 0:50 | 문제 ① 가변저항 yaw의 치우침 | `05_pot_yaw_rate_bias.png` | 조향각으로 계산한 yaw rate(ω = v·tanφ/L)를 자이로와 비교하면 왼쪽 회전은 0.41배(53° → 22°), 오른쪽은 1.03배. 4분 주행에서 yaw가 43° 어긋난다. 아침 첫 지도는 한 바퀴에 −86.5° 흘러 번졌다 → **IMU yaw로 바꿈** |
| 4 | 1:10 | 문제 ② IMU 절대 yaw가 130° 튐 | `06_before_imu_abs_yaw.mp4`, `02_yaw_timeline.png` | 1층 주행 중 IMU가 12.1 s 끊겼다가 다시 초기화됐다. BNO085는 재초기화 때 yaw 영점을 새로 잡아 원본 yaw가 +159° 바뀌었다. EKF가 그 절대값을 믿어서 방향이 한 번에 −123°(1 s 동안 −128°) 튀고, LiDAR 점이 엉뚱한 방향으로 쌓였다 |
| 5 | 1:10 | 해결: 자이로 각속도만 쓴다 | `07_after_imu_gyro.mp4` 또는 `08_before_after.mp4`, `04_yaw_step_by_config.png` | 각속도는 재초기화와 상관없이 이어진다. 절대 yaw를 끄고 IMU 자이로(공분산 2.5e-5)를 주로, 바퀴 yaw rate(0.1)는 IMU가 끊긴 동안만 메우게 했다. 같은 bag을 세 설정으로 다시 돌린 결과 가장 큰 한 스텝 튐: 원본 178.6°, 절대 yaw 122.5°, **자이로 0.3°** |
| 6 | 0:40 | 결과와 남은 일 | (사진·RViz 캡처가 있으면) | 그 설정으로 지하 리허설에서 AMCL + Nav2로 약 9 m 떨어진 goal 도달(17:43–18:00). 남은 일: IMU가 왜 다시 초기화되는지, 가변저항 → 조향각 보정 |

- 시간이 모자라면 2번을 빼고 rqt 그래프는 부록으로 둔다. 4번과 5번은 `08_before_after.mp4` 하나로 합칠 수 있다(약 45 s).
- 영상은 8배속이고, 재초기화 앞뒤만 2배속이다(화면에 표시). 길이는 약 42 s.

## 파일

| 파일 | 내용 |
|---|---|
| `01_ekf_architecture.png` / `.svg` | EKF 아키텍처. 센서 → 토픽 → ros2_control → EKF(융합하는 값·공분산 표) → SLAM/AMCL·Nav2 |
| `02_yaw_timeline.png` | 1층 bag의 yaw: IMU 원본, 바퀴만, 실제 EKF(절대 yaw), 재생 EKF(자이로). 아래는 yaw rate 비교 |
| `03_trajectory.png` | 같은 주행의 궤적 세 개(출발점·방향을 맞춤). 재초기화 뒤 빨간 궤적이 꺾인다 |
| `04_yaw_step_by_config.png` | 같은 bag을 EKF 설정 세 가지로 재생했을 때 가장 큰 한 스텝 yaw 변화 |
| `05_pot_yaw_rate_bias.png` | 왼쪽·오른쪽 누적 회전량: 자이로 vs 가변저항 조향각 기반 |
| `06_before_imu_abs_yaw.mp4` | BEFORE: 실제 주행 때 돈 EKF(절대 yaw)로 LiDAR 점을 쌓은 영상 |
| `07_after_imu_gyro.mp4` | AFTER: 같은 데이터를 자이로 설정 EKF로 다시 돌려 쌓은 영상 |
| `08_before_after.mp4` | 둘을 나란히 + yaw 그래프 |
| `*_last.png` | 각 영상의 마지막 화면(슬라이드 정지 그림용) |
| `09_rqt_graph_overview.png` | 데모 스택 전체 rqt 그래프 (`docs/01_development/06_ros_stack/images/ros_graph/`) |
| `10_rqt_graph_localization.png` | 센서·위치 추정 줌 |
| `11_rqt_graph_ekf.png` | EKF 노드 줌 (같은 `graph.json`으로 새로 그림) |
| `photos/` | 마운트 사진(12–15, 1200×1600으로 줄임), RViz 지도·경로 캡처(16–17, 지도 부분만 자름) |
| `18_as5600_fail.mp4` | 다운로드 폴더 `Video Clip (2026-12-10 22_07_20).MOV`(13 s)에서 점검 창만 잘라 1280×720으로 키움. 정지 화면은 가장 선명한 프레임(`_poster.png`) |
| `numbers.json` | 그래프에 쓴 수치 |
| `tools/` | 다시 만드는 스크립트 |

## 주의할 점 (발표에서 틀리지 않게)

- **130° 튐은 IMU 절대 yaw 때문이다.** 가변저항 쪽 문제는 튐이 아니라 **천천히 쌓이는 치우침**이다.
  순서는 가변저항 yaw → (치우침) → IMU 절대 yaw → (재초기화 때 130° 튐) → IMU 자이로 각속도.
- **AFTER 영상은 같은 bag의 재생이다.** 수정 뒤에 같은 장소를 다시 달린 기록이 아니다. 입력(바퀴 오도메트리, IMU)은
  실제 주행 그대로이고, EKF만 데모 설정으로 다시 돌렸다. 재생이 실제와 같다는 근거: 절대 yaw 설정을 재생하면 122.5°,
  실제 기록은 123.4°로 0.9° 차이다.
- **"원본" 설정(178.6°)**은 바퀴 yaw rate와 IMU 절대 yaw를 같이 쓰는 교수님 기본 파일 `ekf_indoor.yaml`이다.
  우리가 주행에 쓴 적은 아침뿐이다. 발표에서는 "절대 yaw를 쓰면 설정과 상관없이 튄다"는 근거로만 쓴다.
- 1층 bag은 지도 만들기에 실패한 날의 데이터다(넓은 로비). 영상의 LiDAR 점은 SLAM 지도가 아니라
  **EKF 자세만으로 쌓은 점**이다. 지도 품질이 아니라 방향이 튀는지를 보여 준다.
- 가변저항 비율(0.41, 1.03)은 이 bag 하나에서 누적 회전량으로 잰 값이다. 개발 기록(`4d51067`)의 ×0.68 / ×1.13은 다른 방식으로
  잰 값이라 숫자가 다르다. 결론은 같다: 방향마다 다르게 틀린다.

## 출처

- bag: `~/mitt_bags/floor1_slam_odomtrust_20261220_165021` (1층, 16:50:22부터 254.9 s, 실제 EKF 설정은 `ekf_imu_yaw.yaml`).
  IMU 끊김은 bag 시작 뒤 151.1 s(16:52:54)부터 12.1 s.
- 설정: `ros2_ws/src/mitt_localization/config/ekf_indoor.yaml`, `ros2_ws/tools/real_car/ekf_imu_yaw.yaml`,
  `ros2_ws/tools/real_car/ekf_gyro_yaw.yaml` (`ros/real-car`, 커밋 `4d51067`에서 자이로 설정 도입).
- 지하 리허설·아침 −86.5°: `docs/01_development/06_ros_stack/01_mitt_hardware_development.md`("EKF yaw" 절, "지하 리허설" 절), 커밋 `39952f9`.
- rqt 그래프: `docs/01_development/06_ros_stack/images/ros_graph/graph.json` (데모 스택 실측, `f5e7f7c` + 오버레이 노드).

## 다시 만들기

```bash
cd presentation/ekf_20261220/tools
source /opt/ros/humble/setup.bash && source ../../../ros2_ws/install/setup.bash
D=/tmp/ekf_data; mkdir -p $D
python3 extract_bag.py ~/mitt_bags/floor1_slam_odomtrust_20261220_165021 $D/bag1.npz
./replay_ekf.sh ~/mitt_bags/floor1_slam_odomtrust_20261220_165021 $D      # 약 5분, 도메인 81-83
python3 plots.py $D ..                                                     # 02-05, numbers.json
python3 video.py $D ..                                                     # 06-08 (약 4분)
python3 rqt_ekf_zoom.py ..                                                 # 11
FONTCONFIG_FILE=<fonts.conf에 /mnt/c/Windows/Fonts 추가> dot -Tpng -Gdpi=160 architecture.dot -o ../01_ekf_architecture.png
```

- 한글은 Windows의 맑은 고딕(`/mnt/c/Windows/Fonts/malgun.ttf`)을 쓴다.
- 재생에서 `/tf_static`이 빠지거나 EKF가 시계보다 먼저 뜨면 IMU가 전부 버려진다(`base_link → imu_link` 없음).
  `replay_ekf.sh`가 bag을 먼저 틀고 static TF를 다시 보낸다.

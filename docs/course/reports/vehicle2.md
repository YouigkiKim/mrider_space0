# Vehicle 2 — Final Report

> [!WARNING]
> **작성 중 (2026-12-20 갱신).** `[TODO: …]`로 표시한 칸은 해당 트랙이 채운다.
> 제출 마감은 **12/21 13:00 KST**, 그 시점의 fork 상태가 채점된다
> ([공지 §5](../announcements/2026-12-21-final-demo.md#5-deliverables-and-deadlines)).

| | |
|---|---|
| Team | Team 2 |
| Members and tracks | SeokJaeKim — Simulation & Validation (S) · Leem1nwon — Electrical & Firmware (E) · [TODO: 나머지 팀원 — 트랙] |
| Fork | https://github.com/YouigkiKim/mrider_space0 |
| Fork commit this report describes | [TODO: 제출 직전 `main` 커밋] |
| Firmware commit on the vehicle | [TODO: Teensy에 올라간 펌웨어 커밋] |
| Bring-up stage passed | [TODO: 0–5], on [TODO: 날짜] |
| **Known hardware loss** | **순정 제어박스(ECU, `JR1630RX`) 손상, 교체 불가.** 이 상태로 시연한다 → §4.1, §4.3 한계 |

## 1. Approach

아이용 전동차(차량 2)를 DBW(drive-by-wire) 차량으로 바꾸고, **시뮬레이션과 실차에서 같은 ROS 2 스택**을 돌린다.
두 쪽은 `ros2_control` 하드웨어 플러그인 하나만 다르다([ADR-SW4](../../design/software.md)).
목표 단계는 시연 사다리와 같다: **Teleop → 지도 → Nav2 목표.** 사람은 언제나 RC와 E-stop으로 차를 되찾을 수 있어야 한다.

트랙마다 처음 목표는 [Teams & Tracks](../teams.md#the-four-tracks)의 트랙 표에서 가져왔다.
각 트랙은 저장소에 아직 없던 것을 만들고, 그와 관련된 관문(acceptance gate)을 닫는다.
관문은 [Week 14](../weeks/w14.md#the-acceptance-gates)의 7개다. 트랙 표에 관문이 명시된 것은 E뿐이고,
나머지 트랙의 "관련 관문"은 트랙 산출물과 그 7개를 팀이 대응시킨 것이다.

| Track | 처음 목표 (만들 것) | 관련 관문 | 바뀐 것 |
|---|---|---|---|
| **Electrical & Firmware (E)** | Teensy 4.1 DBW 펌웨어(`firmware/`) · `DbwCommand`/`DbwStatus`를 micro-ROS로 실제 주고받기 · failsafe matrix를 바퀴를 띄운 채 시연 · Teensy에서 IMU `/imu/data` ≥ 100 Hz · [build step 4](../../build/04-firmware.md) 검증 | `/mitt/dbw/status` ≥ 50 Hz · 30분 USB 끊김 0 · RC override 두 층(Layer A·B) 시연 | 순정 ECU 손상으로 STOCK 복귀 경로를 잃음 (§4.3). **조향각 센서를 AS5600(자석)에서 가변저항으로 바꿈** (§4.2). 원본 ADR이 정해 둔 대안이다(`dbw.md` §6). [TODO(E)] |
| **Chassis & Measurement (C)** | 차체 분해, 조향 기어모터 마운트, 조향각 센서, 구동 엔코더, 장비판, 센서 마스트 · **실측한 `vehicle2.yaml`** · 검증 V1–V3 · [build step 2](../../build/02-mechanical.md) 검증 · 보정 상수 기록 | 다른 트랙이 쓰는 실측값(트윈 대 실차 10%의 입력) | `vehicle2.yaml` 실측 완료(휠베이스, 윤거, 바퀴 반지름, 최소 회전반경, 조향 한계). [TODO(C)] |
| **Simulation & Validation (S)** | 실제 시험 장소에 맞춘 파라메트릭 월드 · 관문 측정 도구 `mitt_bench` · 린터가 아닌 기능·launch 테스트 · CI에서 ROS 빌드와 테스트 · 실차와 트윈 10% 이내 | `colcon build && colcon test`(린터 아닌 테스트) · 트윈 대 실차 10% · 같은 launch | 시험 장소를 미리 알 수 없어 루프 코스를 파라메트릭으로 만듦. 실차가 지하를 맵핑한 뒤(12/20)에는 **그 지도로 실제 장소의 트윈**을 만듦. `mitt_hardware`가 12/20에야 들어와 실차 관문은 12/20 밤 한 번에 쟀다(같은 launch는 통과, §3) |
| **Software & Autonomy (W)** | **`mitt_hardware`** (실차 `ros2_control` 플러그인) · `DbwStatus`로 오도메트리 노드(자전거 모델) · 인식 패키지 · RViz 설정 · 실측 기하로 Nav2 재조정 | 같은 launch(플러그인만 다름) · 조이스틱→바퀴 지연 ≤ 100 ms p95 · 오도메트리(20 m 직선 ≤ 2%, 8자 ≤ 5°) · SLAM(≥ 30 m 루프, 벽 10 cm) | `mitt_hardware`는 2026-12-20 PR #10으로 `main`에 들어옴. [TODO(W)] |

## 2. Implementation

### Electrical & Firmware

[TODO(E): fork에 있는 것, 만든 사람, 설계와 다른 점. 참고: `firmware/mitt_dbw`(현재 Stage 0 센싱), `firmware/bench`,
`firmware/closedloop` 브랜치(아직 `main`에 병합 안 됨), 신호 기판·릴레이 기판 문서
`docs/01_development/01_firmware/`, `docs/01_development/03_relay_board/`]

**설계와 다른 점 (확정된 것):**

- **순정 ECU가 없다.** 충전 중 손상되어 떼어 냈고 교체품을 구하지 못했다. 릴레이 MUX의 STOCK 쪽(`87a`)이
  아무 데도 연결되지 않는다. 영향은 §4.3.
- **조향각 센서가 AS5600이 아니라 가변저항이다.** AS5600이 실차에서 값을 내지 않아 원본이 정해 둔 대안으로 바꿨다(§4.2).
  핀 18(원래 AS5600 SDA)을 아날로그 입력으로 쓴다 `[POLICY]`. AS5600 경로는 지우지 않았고 `kSteerSensor` 한 줄로 되돌린다.

**설계 원칙: 조향각은 Teensy가 읽고 Teensy가 내보낸다.**
AS5600이 실패했을 때 쉬운 길은 차 밖에서 조향각을 재는 것이었다. 예를 들어 핸들이나 바퀴에 마커를 붙이고
노트북 카메라로 각도를 추정하는 방법이다. 우리는 그 길을 택하지 않고, **센서만 바꾸고 계층 구조는 그대로 뒀다.**

| 계층 | 맡는 일 | 원본 근거 |
|---|---|---|
| 센서 (킹핀, load-side) | 바퀴가 실제로 꺾인 각도. 기어 백래시와 커플러 미끄러짐이 숨은 편향이 아니라 측정 오차로 드러난다 | `dbw.md` §6 "Mount it load-side", `architecture.md` 구성요소 7 |
| Teensy 4.1 | 센서를 읽고 판정(`AngleCheck`·`ZeroGate`)해 `DbwStatus.steering_angle`(rad)로 내보낸다. 조향 위치 루프(≥ 200 Hz)도 여기서 닫는다 | `architecture.md` 구성요소 2, `dbw.md` ADR E |
| 노트북 (ROS 2) | 해석된 물리량(rad)만 받는다. 저수준 신호(ADC 값, 핀, 센서 종류)를 알 필요가 없다 | `dbw.md` §`DbwStatus` 필드 표 |

- **노트북에서 각도를 재면 루프가 USB를 건넌다.** 원본은 이것을 "노트북 부하에 따라 늘어나는 지연과 지터"로 보고 기각했다
  (`dbw.md` ADR E의 E2). 카메라 추정은 여기에 영상 프레임 주기(우리 카메라 10–14 Hz, §3 센서 행)와 조명·가림 문제가 더해진다.
  우리 가변저항은 Teensy 안에서 **208 Hz**로 상태를 내보낸다(§3).
- **센서를 바꿔도 위쪽은 바뀌지 않았다.** AS5600 → 가변저항 교체는 Teensy의 HAL 한 층(`hal/steer_pot`, `core/input/pot_sample`)에서
  끝났다. 판단 코드, `DbwStatus` 메시지, 노트북 쪽 ROS 코드는 한 줄도 바뀌지 않았다. 계층 구조가 실제로 일한 사례다.
- **안전 경로가 노트북에 기대지 않는다.** 각도 판정과 `FAULT_ENCODER`가 Teensy 안에 있어서, 노트북이나 USB가 멈춰도 센서 이상은 펌웨어가 안다
  (`safety.md` §2 9행: 각도 센서 고장이면 나쁜 각도로 루프를 돌리지 않는다).
- **대가:** 가변저항은 원본이 AS5600을 기본으로 고른 이유를 그대로 떠안는다. 와이퍼 마모, ADC 잡음, 전원 비례 기준이다(`dbw.md` ADR 6 "Rationale").
  잡음은 32회 읽기와 가운데 16개 평균으로 2 counts(0.14°)까지 줄였다. 마모는 장기 시험을 하지 않아 미확인이다.

**Leem1nwon이 만든 것:**

| 만든 것 | 위치 | 커밋 | 설계 문서와 다른 점 |
|---|---|---|---|
| E-stop 감지·릴레이 게이트 벤치 스케치 `estop_relay_check` | `firmware/bench/src/estop_relay_check.cpp` | `4ac7652` (11/28) | 감지 핀 20은 `INPUT_PULLDOWN`이다. 선이 끊기면 "멈춤"으로 읽힌다. 게이트 핀 21은 `setup()` 첫 줄에서 LOW(STOCK)로 둔다. 시험 중에는 PWM 2·3이 1500 µs로 고정이다 |
| 릴레이 기판 검증 1–7단계 기록 | [01_relay_board.md](../../03_validation/03_relay_board/01_relay_board.md) | `bdc1677` (11/28) | 튐 기준을 "전환 1번, 튐 0"에서 "20 ms 안에 끝남, 누른 채·뗀 채 전환 0"으로 바꿨다 `[POLICY]`. 기계식 접점은 늘 튀어서 원래 기준은 정상 버튼도 지킬 수 없었다 |
| PWM 신호 경로 그림 (Teensy → 신호 MUX → MDDS30 → 모터, 두 채널) | `docs/02_guide/01_firmware/images/gen_pwm_signal_path.py`, `pwm_signal_path.svg`, Teensy 가이드 §3.2 | `401944b` (11/29) | 원본에는 조향 채널 그림만 있었다. 생성 스크립트를 다시 돌리면 SVG가 바이트 단위로 같게 나온다 |
| 조향 가변저항 장착·배선과 벤치 스케치 `pot_check` | `firmware/bench/src/pot_check.cpp` (브랜치 `firmware/steer-pot`), 신호 기판 R2 절단 | `9f42e42` (12/19) | AS5600 케이블을 그대로 쓴다: VCC → STRP 3.3 V, GND → STRP GND, OUT(와이퍼) → STRS SDA → 핀 18. `Wire`를 시작하지 않아 핀 18이 와이퍼와 맞붙지 않는다 |

가변저항을 본 펌웨어(`mitt_dbw`)에 넣은 것은 YouigkiKim이다(`77f87e6`, `bffc9c4`, `8e76e33`, 브랜치 `firmware/steer-pot`).
32회 읽기와 가운데 16개 평균(`core/input/pot_sample`), 호스트 테스트 `test_steer_pot.cpp`(12개 시험, 50개 검사)가 들어갔다.
판단 코드(`AngleCheck`, `ZeroGate`, `StatusBuilder`)는 고치지 않았다. 가변저항 raw도 AS5600과 같은 0..4095 범위라서다.

### Chassis & Measurement

[TODO(C)] 실측값은 `ros2_ws/src/mitt_description/config/vehicles/vehicle2.yaml`에 있다:
휠베이스 0.535 m, 윤거 0.44 m, 바퀴 반지름 0.102 m, 최소 회전반경 2.15 m(좌 2.150 / 우 2.085),
조향 한계 15.52°(앞 오른쪽 바퀴, 왼쪽 끝 = 바깥 바퀴).

### Simulation & Validation

SeokJaeKim이 만들었다. 팀 PR #2, #4, #5, #6, #7, #8, #9, #11 (모두 `main`에 병합, 머지 커밋 유지).

| 만든 것 | 위치 | 설계 문서와 다른 점 |
|---|---|---|
| 차량 2 트윈: 실측 치수 오버레이 | `config/vehicles/vehicle2.yaml` | 조향 한계를 값 하나로만 받아서 안쪽 바퀴(실측 20.46°)를 표현하지 못한다 |
| 루프 코스 월드 (36.1 m 복도 고리) | `ros2_ws/src/mitt_sim/worlds/`, `config/courses/` | 원본 depot 월드는 30 m 루프를 닫을 수 없어 파라메트릭 코스를 새로 만듦. 한 바퀴 주행 결과 [02_course_world.md](../../03_validation/04_simulation/02_course_world.md) |
| 측정 도구 `mitt_bench` | `ros2_ws/src/mitt_bench/` | 원본에 없던 패키지. `sim_vs_real`, `make_course`, `drive_course`, `twin_launch_check`, `launch_inventory`, `record_course`, `map_quality`, `slam_rehearsal`, `odometry_rehearsal`, `nav2_rehearsal`. 측정 도구는 모두 `summary.yaml`에 그때의 커밋 해시를 남긴다 |
| 기능 테스트 + CI | `ros2_ws/src/mitt_bench/test/` (59개), `.github/workflows/workspace.yml`의 `functional tests (mitt_bench)` 단계 | 전체 `colcon test` 대신 린터가 아닌 테스트만 CI 관문으로 씀 (§3 첫 행) |
| 실차 LiDAR·카메라 bring-up (PR #7) | `ros2_ws/src/rplidar_ros` 소스 빌드, udev `/dev/mitt_lidar` | apt의 `rplidar_ros` 2.1.4가 우리 LiDAR(펌웨어 1.20)에서 죽어 소스 빌드로 바꿈. [01_lidar_camera_bringup.md](../../03_validation/05_sensors/01_lidar_camera_bringup.md) |
| 조립된 그대로의 트윈 (PR #11) | `vehicle2.yaml`: 차체 0.90 × 0.51 m, 타이어 6.5 cm, LiDAR 스캔면 0.415 m (12/20 실측) | 트윈 LiDAR도 실차처럼 차체 일부를 본다. 실차 설정을 트윈에 그대로 거는 옵션을 넣음: `slam.launch.py slam_params`, `ekf.launch.py ekf_params`, `slam_rehearsal --speed`, `nav2_rehearsal --nav-speed` |
| 실제 장소의 트윈 (PR #11) | `mitt_bench make_map_world`, `mitt_sim/config/courses/basement_demo*`, `nav2_rehearsal --world` | 원본에 없음. 실차 SLAM 지도의 막힌 칸을 벽 상자 634개로 바꾼 지하 월드. 월드 좌표 = 지도 좌표. [07_basement_twin.md](../../03_validation/04_simulation/07_basement_twin.md) |
| 실차 관문 체크리스트와 bag 분석 | [01_vehicle2_gates.md](../../03_validation/07_acceptance_gates/01_vehicle2_gates.md), `tools/gate_tools.py`(`usb`, `rollout`, `straight`, `joy`, `loop`) | 원본에 없음. 차에서 실험 순서·기록표를 한 문서로 만들고, bag에서 관문 숫자를 바로 냄. 실차 측정은 YouigkiKim(12/20 밤), 트윈 재기록과 비교는 S |
| 실차 자율주행 bag 대 지하 트윈 | [08_bag_vs_twin.md](../../03_validation/04_simulation/08_bag_vs_twin.md) | 12/20 실차 bag 두 개의 출발점·목표를 트윈에서 그대로 재생. 실차 대비 트윈: 도달 시간 −7 / +4%, 경로 길이 −1 / +6%, 후진 거리 +5 / +11%. run 2의 두 번째 목표는 실차가 링크 끊김(5.56 s)으로 ESTOP, 트윈은 도달 |
| 문서 | `docs/01_development/04_simulation/`, `docs/02_guide/04_simulation/`, `docs/03_validation/04_simulation/` | |

### Software & Autonomy

[TODO(W)] 참고: `mitt_hardware`와 실차 스택은 2026-12-20 PR #10(`ros/real-car`)으로 `main`에 들어왔다. 검증은
[mitt_hardware 검증](../../03_validation/06_ros_stack/01_mitt_hardware.md).

## 3. Results

**실차 관문과 시뮬레이션 리허설을 섞지 않는다.** "트윈" 표시가 붙은 값은 Gazebo에서 잰 값이고 실차 관문의 통과가 아니다.

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| `colcon build && colcon test` | clean, non-linter tests | build 통과. **린터가 아닌 테스트는 모두 통과:** `mitt_bench` 59/59, `mitt_hardware` gtest 40/40. **Clean은 아님:** 전체 234개 중 실패 66개 = 린터 59개 + 그 묶음 결과 7개. 린터 59개 중 57개는 교수님 원본 파일 4개의 스타일 검사(→ 아래 "린터 57개 실패"), 2개는 팀이 12/20에 넣은 `mitt_control/scripts/zero_sign_filter.py`(copyright, pep257). 모두 동작과 무관 | 2026-12-20 `67e39d9`(`main`)에서 1회. CI는 PR마다 | `colcon build && colcon test && colcon test-result --all` (Humble, `gz_ros2_control`·`rplidar_ros` 제외). CI는 `functional tests (mitt_bench)` 단계 | `ros2_ws/build/*/test_results/`, CI 로그. [TODO: 제출 커밋이 `67e39d9`와 다르면 다시 실행] |
| `/mitt/dbw/status` rate | ≥ 50 Hz | **208.3 Hz 통과** (30.3분 평균, 1 s 창 중앙값 211 Hz, p5 202 Hz). 12/19 `bffc9c4`에서도 208.2 Hz | 30분 기록 1회 | 실차, 스택(`mitt_hardware`·컨트롤러·LiDAR·F710)만, status bag, 2026-12-20 23:48–12-21 00:19, 펌웨어 `96db352`(`firmware/steer-drive`) | [01_vehicle2_gates.md](../../03_validation/07_acceptance_gates/01_vehicle2_gates.md) C-5, `data/2026-12-20_vehicle2/gate3_usb30_run2.txt` |
| USB session dropouts | 0 over ≥ 30 min | **미달:** 30.3분에 0.25 s 넘는 끊김 **28회**(모두 0.57–0.82 s, 1 s 넘는 것 0회), 약 **33 s 주기**. 1차 27분 기록은 usbipd가 장치 3개를 모두 떼어 끝남. 끊김 앞뒤 펌웨어 stamp가 이어지고 `drive_ticks`가 리셋되지 않아 워치독 리셋은 아님. 원인 미확정 | 27분 1회 + 30.3분 1회 | 위와 같음, 노트북 load 0.2–1.3. 판정: `gate_tools.py usb`(끊김 = 0.25 s, 플러그인의 `status_timeout`) | 같음, `gate3_usb30_run1.txt`·`_run2.txt` |
| Joystick to wheel latency | ≤ 100 ms p95 | **미달: 구동 p95 198 ms**(중앙값 132, n 16). 그중 노트북 구간(스틱 → `/mitt/dbw/command`)은 p95 9 ms, 나머지는 펌웨어 가속 제한 `kDriveAccelMax` 0.5 m/s². 시연 전 구동 특성은 바꾸지 않기로 함(팀 결정). 조향(참고) 중앙값 85 / p95 232 ms | 가운데 → 밀기 16회 | 바퀴 띄움, AUTO 구간, LB 누름, 2026-12-20 23:12–23:14, 펌웨어 `96db352`. 판정: 스틱이 가운데를 떠난 순간 → 2틱 또는 0.05 m/s | 같음 C-3, `gate4_joy_rest_to_push.txt` |
| Same launch, sim and hardware | plugin only | **통과:** 실차와 트윈 launch 목록의 차이 15개가 모두 허용된 4종류(하드웨어 플러그인, 시계, ROS 도메인, 센서 데이터 출처), 예상 밖 0. 두 쪽 모두 `check` 통과(컨트롤러 2개 active, 하드웨어 active, 토픽 있음). 트윈은 화면 없이 21 s에 뜸 | 실차 1회, 트윈 1회 | 실차: 스택만, 2026-12-21 00:24, `launch_inventory record`. 트윈: `twin_launch_check`, `5311c41`(= `main` `67e39d9` + 시뮬 설정), 2026-12-21. 비교: `launch_inventory compare`, `9070c7f` | [01_vehicle2_gates.md](../../03_validation/07_acceptance_gates/01_vehicle2_gates.md) C-4, `data/2026-12-21_twin_main/`, `data/2026-12-20_vehicle2/gate5_real_inventory.yaml` |
| Twin vs vehicle | within 10% | 휠베이스 0% 통과. 회전반경 −3.5% / −0.4% 통과. 조향 바깥 0% 통과, **안쪽 −24% 실패**. 조향 속도 **제한**은 1.0 대 1.0 rad/s로 0% 통과. 실제로 따라간 속도는 실차 0.76 rad/s(중앙값) 대 트윈 1.0으로 **10% 밖**. 조향 출발 지연은 실차 228 ms(중앙값, 134–254) 대 트윈 20 ms로 **10% 밖** (§4.5) | 트윈: 원 주행 좌우 각 1회, 조향 12회. 실차 조향: 6구간 | 트윈 `sim_vs_real`, 커밋 `535cbfa`, 2026-11-29. 실차 조향: 주행 bag 분석, 2026-12-20, 펌웨어 커밋 미기록 | [01_sim_vs_real.md](../../03_validation/04_simulation/01_sim_vs_real.md) |
| Odometry drift, 20 m straight | ≤ 2% | **실차 미달: 3회 중 1회 통과**(끝 위치 오차 4.17 / 1.30 / 3.96%). 거리 성분은 3회 모두 1.2% 안(실제보다 0.8–1.2% 김), 미달은 옆 방향(출발 정렬 또는 EKF heading의 바퀴 yaw, 분리 못 함). `meters_per_tick` 손으로 밀어 실측 0.017884(8 m × 3회, 임시값과 +0.13%). 트윈: 바퀴 0.13%, EKF 0.02% | 실차 3회(+ 밀기 3회), 트윈 1회 | 실차: 지하 복도, RC 주행, EKF(yaw = IMU 자이로), 줄자 20 m, 2026-12-21 00:03–00:14, 펌웨어 `96db352`. 트윈: `odometry_rehearsal` `20357e7` | 실차: [01_vehicle2_gates.md](../../03_validation/07_acceptance_gates/01_vehicle2_gates.md) C-1·C-2. 트윈: [05_odometry_rehearsal.md](../../03_validation/04_simulation/05_odometry_rehearsal.md) |
| Heading after 20 m figure-8 | ≤ 5° | 실차 미측정(시간). 트윈: 끝 0.004°이지만 도중 최대 7.1°. **차량 2는 최소 회전반경 2.15 m 때문에 20 m 8자를 돌 수 없어** 큰 8자로 대신함 | 트윈 1회 | 같음 | 같음 |
| SLAM loop | ≥ 30 m, walls within 10 cm | **실차:** 지하 맵핑 성공(`maps/demo_20261220`, 복도와 방, 고리 없음, 벽 일치 미측정). **1층 로비 3회 실패**(고리가 닫히지 않음, 출발점을 19 m 밖으로 봄) → ≥ 30 m 고리는 실차에서 미달. 12-21 00:20 관문 측정을 시작했다가 시간 때문에 중단. **트윈:** 12/07 마스트 LiDAR 100% · 12/20 조립된 그대로 **91.8%**(미달) · 실차 설정(0.25 m/s, EKF 자이로) **61.1%**(미달) | 실차 지하 1회, 1층 3회. 트윈 각 1회 | 실차: `ros/real-car` 검증·개발 기록. 트윈: `slam_rehearsal`, 커밋 `75b0b23` / `febb44e` / `75dffaa` | 실차: [mitt_hardware 검증](../../03_validation/06_ros_stack/01_mitt_hardware.md). 트윈: [04_slam_rehearsal.md](../../03_validation/04_simulation/04_slam_rehearsal.md) |

Nav2 목표 (관문 아님, 시연 3단계 리허설, 트윈): 저장한 지도에서 목표 5개 모두 도달, 허용오차 0.6 m에서 목표 38–52 cm 앞에 정지,
벽까지 최소 23 cm. 커밋 `2db8dc7`, [06_nav2_rehearsal.md](../../03_validation/04_simulation/06_nav2_rehearsal.md).
조립된 그대로의 트윈도 5/5 (`febb44e`).

**실차 대 트윈, 같은 장소 같은 목표** ([07_basement_twin.md](../../03_validation/04_simulation/07_basement_twin.md)): 실차는 지하 지도에서 AMCL (5.65, 0.02) → (14.27, 2.19)
약 9 m 목표에 도달하고 끝에서 약 1.9 m 후진했다(12/20). 같은 지도로 만든 트윈에서 같은 목표를 보내면 기본 설정은 후진 없이
도달(`b56eff5`), **실차와 같은 속도 제한 0.25 m/s·EKF를 걸면 1.28 m 후진하며 도달**(`75dffaa`)했다. 실차 후진은 속도 제한과
함께 나타나는 Nav2 동작일 가능성이 크다. 실차의 출발·목표 heading은 기록되지 않아 트윈은 0°로 가정했다.

**조향각의 원천:** 트윈과 실차가 쓰는 조향 끝각 15.52° / −20.46°는 모두 2026-11-28 선 긋기 측정 하나에서 나왔다. 가변저항의
배율 `k`도 이 값으로 계산했으므로 가변저항이 읽는 끝각은 새 측정이 아니다. 각도계 측정(`calibration.md` §1.2)은 하지 않았다.

센서 (관문 아님, 트윈 대 실차): 실차 LiDAR `/scan` 11.1–11.4 Hz, `range_max` 16 m, 720점 / 트윈 10 Hz, 12 m, 720점.
실차 카메라 10.0–14.5 Hz / 트윈 30 Hz. 2026-12-11, `3c41bae`,
[01_lidar_camera_bringup.md](../../03_validation/05_sensors/01_lidar_camera_bringup.md).

E 트랙 벤치·실차 검증 (관문 아님, bring-up 전제):

| 항목 | 기준 | 측정 | 횟수 | 절차와 조건 | 원자료 |
|---|---|---|---|---|---|
| 릴레이 기판 + E-stop 감지 | 검증 문서 1–7단계 | 1–4, 6, 7단계 통과. 5단계 생략(7단계에서 Teensy로 대신 확인). 감지 2.7 V(< 3.3 V). E-stop을 누르면 첫 LOW와 같은 ms에 STOCK으로 떨어짐. 감지 선을 뽑으면 LOW. 튐: 누를 때 9번, 뗄 때 11번, 모두 1 ms 안. 릴레이 10번 전환 동안 감지 변화 0. **미확인:** 전원 직후 STOCK, 코일 전류 | 1회 | `estop_relay_check` `4ac7652`, 바퀴 들고, 2026-11-28 | [01_relay_board.md](../../03_validation/03_relay_board/01_relay_board.md) |
| 조향 가변저항 읽기 | 정지 잡음 ≤ 4 counts, 끝에서 끝까지 끊김 없음 `[POLICY]` | 전 범위 0..4093, 정지 잡음 2–4 counts, R2 절단 뒤 고른 단계 | 1회 | `pot_check` `9f42e42`, 2호차, 2026-12-19 | 커밋 `9f42e42` 메시지 |
| 조향각 (가변저항, 본 펌웨어, 재보정 후) | 직진 0 ± 0.5°, 양끝 예상 ± 0.5°, `FAULT_ENCODER` 0 `[POLICY]` | 직진 0.00°, 왼쪽 끝 +15.60°(예상 +15.89°), 오른쪽 끝 −20.09°(예상 −20.09°). 79초 16,521개 메시지에서 `FAULT_ENCODER` 0, 한 틱 최대 0.66°. 21분 255,808개 메시지에서 1° 넘는 튐 0. **미확인:** 각도계로 잰 바퀴 실제 각도(±1°) | 스윕 1회 + 21분 기록 | `8e76e33` 상수(빌드 `2161fa7`), 영점 `c0` = 3503, E-stop 누른 채 손 스윕, 2026-12-20 | `docs/03_validation/01_firmware/04_steer_pot.md` §3.2 (브랜치 `firmware/steer-pot`) |

Merge ladder, as it happened:

| Merge | Date | Shown | Not shown, and why |
|---|---|---|---|
| 1 — Electrical + Chassis | 11/23 | [TODO(E/C)] | [TODO] |
| 2 — Simulation + Software | 11/30 | S: 트윈 대 실차 비교(회전반경·조향 범위 실측과 비교, 영상) | S: 조향 속도·명령 지연 — DBW가 아직 안 돌아 실차 측정 불가. W: [TODO] |
| 3 — the ADR-SW4 gate | 12/07 | S: 트윈에서 같은 launch 검사 통과, 실차 기록과 비교하는 도구 준비 | 실차 쪽 비교 — `mitt_hardware` 없음 |
| 4 — full integration | 12/14 | S: 트윈에서 SLAM·오도메트리·Nav2 리허설(PR #6, #8, #9). [TODO: 실차로 보인 것] | [TODO] |

## 4. Failure analysis

### 4.1 순정 제어박스(ECU) 손상, 구동 팩 충전 중

- **Observed:** 2026-12-13, 구동 팩(`Aroma 6-FM-4.5`, 12 V 4.5 Ah VRLA)을 충전하던 중 순정 ECU(`JR1630RX`) 회로가 녹았다.
  보드의 두 릴레이(JK1, JK2) 윗면 같은 자리에 녹은 자국이 있다.
- **Subsystem:** 트랙션 전원 (Electrical). 순정 ECU는 릴레이 MUX의 STOCK 쪽 목적지다.
- **Evidence:** 원인은 작업자 실수로 확인됐다. **배터리를 컨버터를 거쳐 연결해야 했는데 직결했다.**
  교수님도 알고 계시며, 교체품 주문은 국내 재고가 없어(최소 10일) 취소됐다(교수님 공지).
- **Change:** 없음. 교체품을 구할 수 없어 ECU 없이 진행한다.
- **Outcome:** **고치지 못함.** 남은 영향은 §4.3.
- **교훈:** 연결 경로가 정해진 전원 선은 꽂기 전에 문서의 배선표와 대조한다. 한 번의 잘못 연결로 복구할 수 없는 부품이 망가진다.

### 4.2 조향각 센서 AS5600이 값을 내지 않음 → 가변저항으로 교체

- **Observed:** 2026-12-19 19:20, E-stop을 누른 채 영점 서비스(`/mitt/dbw/zero_steering`)를 부르자
  `rejected: no AS5600 reading (I2C or magnet)`이 돌아왔다. 영점을 저장할 수 없어 `angle_ok`가 늘 false였다.
  `angle_ok`는 arm 조건이라 릴레이 게이트(핀 21)가 HIGH가 되지 않았고, 게이트 뒤는 아무것도 시험할 수 없었다.
- **Subsystem:** 조향각 센싱(킹핀 장착 + I²C). 펌웨어 판단 코드가 아니다.
  같은 판단 코드가 센서만 바꾼 뒤 고치지 않고 통과했다.
- **Evidence:**
  - 거부 문구가 I²C 또는 자석을 가리켰다. 둘 중 무엇인지는 기록이 없다.
  - **2호차 AS5600은 장착 검증 기록이 없다.** 자석 간격을 보는 `as5600_check`의 결과 칸(`GAP OK`, AGC 40–90)이
    [test_bench.md](../../03_validation/01_firmware/test_bench.md) 결과 기록과 [03_signal_board.md](../../03_validation/01_firmware/03_signal_board.md) 5행에서 모두 비어 있다(`AGC = `, `거리 = mm`).
    트윈 대 실차 비교의 조향 속도도 "Merge 1 이후 AS5600으로 측정 예정"에서 멈춰 있다([01_sim_vs_real.md](../../03_validation/04_simulation/01_sim_vs_real.md)).
    벤치 검증 결과가 기록되지 않은 상태로 통합 단계에 들어갔고, 그래서 문제가 통합 당일 처음 드러났다.
- **Change:**
  1. 원본이 정해 둔 대안(`dbw.md` §6 "single-turn conductive-plastic potentiometer", `calibration.md` §1)으로 바꿨다.
     가변저항 모듈을 오른쪽 앞 킹핀에 임시로 달고, AS5600 케이블을 그대로 썼다(와이퍼 → 핀 18). (Leem1nwon)
  2. 신호 기판 R2(SDA 4.7 kΩ 풀업)를 잘랐다. 남겨 두면 와이퍼를 3.3 V 쪽으로 끌어 곡선이 휜다(10 kΩ 가변저항 가운데에서 2048 대신 약 2750).
  3. 벤치 스케치 `pot_check`(`9f42e42`, 같은 날 22:13)로 배선과 읽기를 확인했다: 전 범위 0..4093, 정지 잡음 2–4 counts. (Leem1nwon)
  4. 본 펌웨어에 넣었다(`bffc9c4`). 각도 센서가 검증될 때까지는 센서 없이 arm하게 했다(`77f87e6`, `kSteerSensorUsed = false`).
     effort 상한이 0인 stage 3에서만 안전하다. (YouigkiKim)

  ![가변저항 근접: 회전 센서 모듈을 3D 프린트 브래킷에 고정하고, 커플러로 킹핀 윗끝에 물림](images/vehicle2_steer_pot_closeup.jpg)

  ![오른쪽 앞 킹핀과 가변저항 마운트 전체 (차량을 들어 올린 상태)](images/vehicle2_steer_pot_kingpin.jpg)

  *2호차 오른쪽 앞 킹핀의 가변저항 (2026-12-20). 선 3가닥(VCC·GND·OUT)은 AS5600 케이블을 그대로 쓴다. 마운트는 임시다.*
- **Outcome:** 같은 날 센서를 바꿨다. 첫 보정은 좌우 `k` 차이 20.2%로 실패했고, 12/20 재보정(`8e76e33`) 뒤
  좌우 차이 2.6%, 직진 0.00°, 양끝이 예상과 0.3° 이내, `FAULT_ENCODER` 0이 됐다(§3 E 트랙 표). **남은 것:**
  - 각도계로 바퀴 실제 각도 확인(±1°)
  - 와이퍼 선을 뽑았을 때 `FAULT_ENCODER`가 뜨는지 확인
  - 12/19의 E-stop 해제 직후 튐 재확인(약 9초 `FAULT_ENCODER`, 한 틱 +4.1°)
  - 12/20 펌웨어가 `pot_check`보다 약 50 counts 크게 읽은 원인
  - `kSteerSensorUsed`를 `true`로 되돌리기
- **교훈:**
  - 센서는 통합 전에 벤치 검증 결과를 문서 칸에 채운다. 빈 칸은 "검증 안 됨"이다.
  - 원본 ADR에 대안이 있었고 센서 선택을 빌드 스위치로 남겨서, 하루 안에 바꾸고도 원래 경로를 잃지 않았다.
  - 보정 도구가 좌우 `k` 차이를 경고하면 그 자리에서 다시 잰다. 넘겼다가 하루 뒤 재보정했다.

### 4.3 순정 ECU 없이: 매뉴얼 대비 구현하지 못하는 것

원본 설계에서 릴레이 MUX의 기본 위치(코일 꺼짐)는 **STOCK = 순정 ECU**다
([safety.md §1.1](../../design/safety.md#11-relay-mux-stock-vs-dbw-selection)). ECU가 없으면 코일이 떨어졌을 때
모터가 **아무 데도 연결되지 않는다**(구동은 관성으로 굴러가고, 조향은 자유롭게 돈다).

| 매뉴얼 항목 | 출처 | 매뉴얼이 기대하는 것 | ECU 없이 지금 | 대신 보이는 것 |
|---|---|---|---|---|
| 고장 시 STOCK 복귀 | safety.md §1.1, §2 행 4·5, FMEA 8·9 | 로직 전원 상실, E-stop, 중단, 저전압 → 코일이 떨어지고 모터가 순정 차로 돌아감 | 코일은 똑같이 떨어지지만 모터가 열린 회로에 연결됨. "순정 차로 돌아간 상태"가 없다 | 릴레이가 STOCK 위치로 떨어지는 것(소리·상태 표시)과 모터가 구동되지 않는 것 |
| 부모용 순정 리모컨으로 조종 | safety.md §1 계층 1 | 순정 2.4 GHz 리모컨으로 몰 수 있음 | **불가** | 없음. FS-i6 RC override(Layer A·B)는 ECU와 무관하게 동작해야 함 [TODO(E): 실차 확인] |
| 시연 1단계 "E-stop이 동력을 끊고 STOCK으로 복귀" | [공지 §4](../announcements/2026-12-21-final-demo.md#4-the-demo-15-minutes-at-the-vehicle) | 동력 차단 + 순정 차로 복귀 | 동력 차단은 됨. 복귀 대상이 없음 | 동력 차단과 릴레이 STOCK 위치 |
| 각 주행 사이 "Vehicle to STOCK" | 공지 §4 | 순정 차 상태로 둠 | 릴레이를 STOCK에 둘 수는 있으나 차는 움직이지 않는 상태 | 같음. 오히려 순정 리모컨으로 움직일 위험이 없다 |
| Stage 3 "모든 전원 투입·고장 때 기본값 STOCK" | [safety.md §6](../../design/safety.md#6-bring-up-protocol-staged-wheels-off-first) | 릴레이 위치와 순정 동작 | 릴레이 위치만 확인 가능 | 릴레이 위치 |
| 순정 상태로 되돌리기 | [02-mechanical §2.8](../../build/02-mechanical.md#28-confirm-reversibility) | 커넥터만 다시 꽂으면 공장 상태 | **불가** (ECU 재구매 필요) | 없음 |

**안전 측면 판단 (확인 필요):**

- E-stop의 경우 실제 결과는 원본과 거의 같다. 원본에서도 25 A 퓨즈와 E-stop 컨택터가 순정 ECU보다 앞에 있어
  ([03-electrical §3.1](../../build/03-electrical.md#31-the-two-rails)), E-stop을 누르면 ECU도 전원이 끊긴 채 모터에 물린다.
- 달라지는 것은 **E-stop이 아닌 이유로 코일이 떨어질 때**(로직 전원 상실, 펌웨어 중단, 저전압)다. 원본에서는 전원이 살아 있는
  ECU가 모터를 잡지만, 지금은 모터가 풀려 차가 관성으로 멈출 때까지 굴러간다. 걸음 속도에서는 관성 정지 거리 안이다
  [TODO(C): 측정한 coast-down 거리].
- 판단: 구동력을 끊는 방향은 유지되므로 걸음 속도 시연은 가능하다고 본다. **교수님 확인을 받을 사항이다.**

### 4.4 Nav2 목표가 전부 거부됨: AMCL lifecycle 멈춤 (트윈)

- **Observed:** Nav2 리허설 첫 공식 실행에서 목표 5개가 모두 `REJECTED`. 로그에
  `failed to send response to /amcl/change_state (timeout)`. 이 경우 lifecycle manager가 계속 기다리고 `map` 프레임이 생기지 않는다.
  7번 실행 중 2번.
- **Subsystem:** localization (AMCL lifecycle, FastRTPS DDS). Nav2 자체가 아니다.
- **Evidence:** 공식 0.6 m 실행의 로그 `docs/03_validation/04_simulation/data/2026-12-12_nav2_rehearsal/tol_0.6/run.log.gz`에
  같은 timeout 줄과 다시 띄운 기록이 있다. 전부 거부된 첫 실행의 데이터는 무효라 지우고 다시 쟀다. 경과는
  [05_nav2_rehearsal_development.md](../../01_development/04_simulation/05_nav2_rehearsal_development.md).
- **Change:** `nav2_rehearsal`이 `/amcl`이 active인지 확인하고, 아니면 localization을 최대 3번 다시 띄운다(`2db8dc7`).
- **Outcome:** 목표 도달 **0/5 → 5/5** (다시 띄움 1번). **근본 원인은 고치지 못함.**
  실차 시연에서도 2D Pose Estimate 전에 `ros2 lifecycle get /amcl`이 `active`인지 확인해야 한다.

### 4.5 조향이 목표값보다 약 0.2초 늦게 출발함 (트윈 대 실차)

- **Observed:** 목표값이 1 rad/s로 움직이기 시작한 뒤 측정각이 0.5° 움직일 때까지 중앙값 228 ms(134–254 ms, 6구간).
  그 뒤 순간 최대 1.17 rad/s로 따라잡아서, 10–90% 평균 속도는 0.76 rad/s다. 트윈은 출발 지연 20 ms, 속도 1.0 rad/s.
- **Subsystem:** Teensy 조향 위치 루프(데드밴드 0.5°, 0.75°부터 다시 움직임)와 조향 구동계의 정지마찰.
  자율주행 모드와 RC 모드가 같은 루프를 쓰므로 자율주행 때도 같다. 트윈의 조향 관절 모델에는 둘 다 없다.
- **Evidence:** 실차 주행 bag `floor1_slam_odomtrust_*`(2026-12-20, MANUAL_RC 모드로 기록)의 `steering_setpoint`와
  `steering_angle`(가변저항, 207 Hz). 출발 effort 0.12–0.17. 데드밴드와 정지마찰 중 무엇이 주원인인지는 이 데이터로 가르지 못한다.
  [01_sim_vs_real.md](../../03_validation/04_simulation/01_sim_vs_real.md) "실차 측정".
- **Change:** 없음.
- **Outcome:** 고치지 않음. 트윈 대 실차 관문의 조향 속도·지연은 10% 밖이다. 이 차이를 줄이려면 트윈 조향 관절에 지연이나
  데드밴드를 넣거나, 펌웨어 데드밴드를 줄여 다시 재야 한다. 측정 당시 펌웨어 커밋은 bag에 남지 않아 적지 못했다.

### 4.6 트윈 SLAM이 조립된 그대로·실차 설정에서 관문 미달

- **Observed:** 같은 트윈 루프 코스에서 벽 10 cm 이내 비율이 12/07(마스트 LiDAR) 100% → 12/20 조립된 그대로 91.8% →
  실차 설정(0.25 m/s, EKF 자이로) 61.1%. SLAM 위치 오차 중앙값 1.4 → 10.1 → 32.3 cm.
- **Subsystem:** SLAM(slam_toolbox)과 LiDAR 장착 위치, 주행 속도. 트윈 안의 일이다.
- **Evidence:** [04_slam_rehearsal.md](../../03_validation/04_simulation/04_slam_rehearsal.md) 12/20 절. 하나씩 바꾼 실행:
  - LiDAR가 차체를 봐서 생기는 가짜 벽: 기본 SLAM 설정에서 벽까지 최대 113.5 cm. 실차와 같은 0.6 m 근거리 제거로 14.1 cm.
  - EKF만 기본, 속도만 0.25 m/s로 바꾸면 61.1%로 실차 설정 전체와 같다 → **떨어진 원인은 EKF가 아니라 속도**.
- **Change:** 트윈이 실차 설정을 쓸 수 있게 함(근거리 제거, EKF, 속도). SLAM 파라미터는 바꾸지 않았다.
- **Outcome:** 고치지 못함. 느린 속도에서 나빠지는 원인은 모른다(후보: 같은 거리를 두 배 시간 동안 가며 쌓이는 오도메트리
  오차, 스캔을 넣는 간격). 실차도 1층에서 "천천히" 다시 맵핑했다가 실패했지만 같은 현상인지는 가르지 않았다.

### 4.7 [TODO: 다른 실차 실패 — C/W]

- **Observed:**
- **Subsystem:**
- **Evidence:**
- **Change:**
- **Outcome:**

### Failures we did not fix

**릴레이 기판: 전원 직후 STOCK과 코일 전류 미확인 (E)**

- 12 V를 넣을 때 릴레이가 붙지 않았는지(STOCK) 기록하지 않았고, 코일 전류를 재는 5단계는 생략했다
  ([01_relay_board.md](../../03_validation/03_relay_board/01_relay_board.md) 결과 기록).
  게이트 핀은 `setup()` 첫 줄에서 LOW로 두지만, Teensy가 부팅하기 전의 상태는 R1 풀다운에만 기대고 있다.

**`colcon test`의 린터 57개 실패 (관문 "Clean" 미달)**

- **Observed:** `colcon test` 184개 중 린터 57개 실패. flake8 E402 20개, pep257 37개. 린터가 아닌 테스트(`mitt_bench` 59개)는 모두 통과.
- **Subsystem:** 교수님 원본 파일 4개(`mitt_bringup/launch/sim.launch.py`, `real.launch.py`,
  `mitt_navigation/launch/nav2.launch.py`, `mitt_description/config/vehicle_config.py`)의 코드 스타일.
  `git log`상 네 파일 모두 upstream 커밋(2026-11-17–29, 차량별 오버레이 도입)에서 왔다. 우리 코드에서 나온 실패는 없다.
- **Evidence:** `ros2_ws/build/*/test_results/*/{flake8,pep257}.xunit.xml` (2026-12-19, `34d19be`). 원인은 셋이다.
  - E402 20개: `sys.path`를 바꾼 뒤 `vehicle_config`를 import하는 구조라, 그 줄에만 `# noqa: E402`가 있고 아래 `from launch ...` 줄들에는 없다.
  - pep257 21개: PEP 257 권고(명령형 첫 줄, 마침표, 빈 줄 등)를 따르지 않은 docstring. `--convention pep257`로 돌려도 21개가 나온다.
  - pep257 16개: D213. 요약을 docstring 둘째 줄부터 쓰라는 ament만의 규칙이다. PEP 257은 첫 줄도 허용한다.
  - upstream CI(`workspace.yml`)는 `colcon build`까지만 하고 `colcon test`를 돌리지 않아 드러나지 않았다.
    우리 fork CI에 테스트 단계를 넣으면서 발견했다.
- **Change:** 없음. 원본 파일을 고치지 않고 맞출 수 있는지 확인만 했다.
  flake8은 빌드 옵션(`ament_cmake_flake8_CONFIG_FILE`)으로 E402를 끌 수 있었다(20 → 0, 임시 빌드에서 확인).
  pep257은 ament hook이 설정을 받지 않고 `setup.cfg`·`.pydocstyle`도 읽지 않아, 원본 `CMakeLists.txt`를 고치거나 검사를 끄는 방법뿐이다.
  검사를 끄는 것은 관문을 맞추는 것이 아니라서 하지 않았다.
- **Outcome:** 고치지 않음, 57개 실패 유지. 고친다면 fork가 아니라 upstream에 PR로 보낼 일이다.

## 5. Reproduction

**트윈 (S 트랙 결과):** 모든 명령은 저장소 루트에서, `vehicle 2`가 기본값이다. 시뮬레이터 시간이라 `use_sim_time`은 자동이다.

1. Clone https://github.com/YouigkiKim/mrider_space0 at [TODO: 제출 커밋].
2. `cd ros2_ws && colcon build && cd ..`, 그리고 터미널마다 `source ros2_ws/setup_env.sh` (RMW를 FastRTPS로 고정. 빠뜨리면 토픽이 안 보인다).
3. 관문별 명령. `D`는 결과 폴더다. 결과는 `D/summary.yaml`에 그때의 커밋과 함께 남는다.

| 무엇 | 명령 |
|---|---|
| 기능 테스트 | `cd ros2_ws && colcon test --packages-select mitt_bench && colcon test-result --all` |
| 트윈 대 실차 | 터미널 1: `ros2 launch mitt_bringup sim.launch.py vehicle:=2` · 터미널 2: `ros2 run mitt_bench sim_vs_real --ros-args -p label:=vehicle2 -p out_dir:=$PWD/$D -p real_wheelbase:=0.535 -p real_radius_left:=2.15 -p real_radius_right:=2.085 -p real_steer_deg:=15.52` |
| 같은 launch | 트윈: `ros2 run mitt_bench twin_launch_check --vehicle 2 --out $D/twin_inventory.yaml && ros2 run mitt_bench launch_inventory check $D/twin_inventory.yaml` · 실차(스택이 떠 있을 때): `ros2 run mitt_bench launch_inventory record real_inventory.yaml` · 비교: `ros2 run mitt_bench launch_inventory compare $D/twin_inventory.yaml real_inventory.yaml` |
| 실차 관문 (bag) | `python3 docs/03_validation/07_acceptance_gates/tools/gate_tools.py {usb,rollout,straight,joy,loop} <bag> …` — 실험 순서와 옵션은 [01_vehicle2_gates.md](../../03_validation/07_acceptance_gates/01_vehicle2_gates.md) |
| SLAM | `ros2 run mitt_bench slam_rehearsal --out $D` |
| 오도메트리 | `ros2 run mitt_bench odometry_rehearsal --out $D` |
| Nav2 목표 | `ros2 run mitt_bench nav2_rehearsal --map docs/03_validation/04_simulation/data/2026-12-07_slam_rehearsal/map.yaml --out $D` |
| 실차 설정 (SLAM) | `ros2 run mitt_bench slam_rehearsal --out $D --slam-params ros2_ws/tools/real_car/slam_near_range.yaml --ekf-params ros2_ws/tools/real_car/ekf_gyro_yaw.yaml --speed 0.25` |
| 지하 트윈 (Nav2) | `C=ros2_ws/src/mitt_sim/config/courses; ros2 run mitt_bench nav2_rehearsal --world $C/basement_demo.yaml --map $C/basement_demo_map.yaml --goals $C/basement_demo_goals.yaml --out $D --nav-speed 0.25 --ekf-params ros2_ws/tools/real_car/ekf_gyro_yaw.yaml` |

각 명령의 설명과 그림 만드는 법은 `docs/03_validation/04_simulation/`의 검증 문서 §1에 있다.

**실차:** [TODO(E/W): `MITT_VEHICLE=2`, `vehicle:=2`, `use_sim_time:=false`를 적은 명령 전체, 지도 파일, 지도에 차를 놓은 방법]

**E 트랙 벤치 (Teensy 4.1, PlatformIO, 바퀴 들고):**

1. 가변저항: 신호 기판 R2 절단, 와이퍼 → STRS SDA(핀 18). 브랜치 `firmware/steer-pot`에서
   `cd firmware/bench && pio run -e pot_check -t upload -t monitor`. `c`/`l`/`r` 키로 직진·왼쪽 끝·오른쪽 끝 raw를 기록한다.
2. E-stop·릴레이: `pio run -e estop_relay_check -t upload -t monitor`. `g` = DBW, `x` = STOCK.
   기대 결과는 [01_relay_board.md](../../03_validation/03_relay_board/01_relay_board.md) 7단계 표.
3. 본 펌웨어, 영점, 스윕: `docs/02_guide/01_firmware/05_steer_pot_guide.md` 6–7단계와 `docs/03_validation/01_firmware/04_steer_pot.md` §1 (브랜치 `firmware/steer-pot`).

What is set outside the repository (udev rules, exported variables, firmware build options):

- LiDAR udev 규칙 `/dev/mitt_lidar`, `rplidar_ros` 소스 빌드 (`docs/02_guide/05_sensors/01_lidar_camera_guide.md`)
- micro-ROS agent 소스 빌드 (`docs/build/04-firmware.md` §4.2)
- 팀 PC 한 대에서 `~/.local`에 설치된 `anyio`의 pytest 플러그인이 시스템 pytest와 맞지 않아 `mitt_bench` 테스트가 시작도 못 했다.
  그 PC에서는 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`을 붙여 실행한다. CI와 깨끗한 환경에서는 필요 없다.
- **차량 상태: 순정 ECU 없음** (§4.3). 다른 팀이 따라 할 때 이 차이를 알아야 한다.
- **실차의 Nav2 속도 제한 0.25 m/s는 파라미터 파일이 아니라 `ros2_ws/tools/real_car/mitt_real.sh`(role `limits`)의 `ros2 param set`이다.**
  표준 `nav2.launch.py vehicle:=2`로 띄우면 걸리지 않는다. 트윈에서는 `nav2_rehearsal --nav-speed 0.25`가 같은 값을 건다.
- [TODO]

What a reader outside the track got stuck on when they followed this: [TODO]

## AI assistance

- **Track S:** Claude Code (Anthropic) — `mitt_bench` 도구와 테스트 코드 작성 보조, 결과 분석 스크립트.
- **Track E (Leem1nwon):** Claude Code (Anthropic) — `estop_relay_check`·`pot_check` 스케치, PWM 신호 경로 그림 생성 스크립트, 검증 문서와 이 리포트의 E 부분 정리 보조. 배선, 장착, 측정은 사람이 했다.
- [TODO: 다른 트랙]

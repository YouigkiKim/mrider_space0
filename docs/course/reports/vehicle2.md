# Vehicle 2 — Final Report

> [!WARNING]
> **작성 중 (2026-12-19 초안).** `[TODO: …]`로 표시한 칸은 해당 트랙이 채운다.
> 제출 마감은 **12/21 13:00 KST**, 그 시점의 fork 상태가 채점된다
> ([공지 §5](../announcements/2026-12-21-final-demo.md#5-deliverables-and-deadlines)).

| | |
|---|---|
| Team | Team 2 |
| Members and tracks | SeokJaeKim — Simulation & Validation (S) · [TODO: 나머지 팀원 — 트랙] |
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
| **Electrical & Firmware (E)** | Teensy 4.1 DBW 펌웨어(`firmware/`) · `DbwCommand`/`DbwStatus`를 micro-ROS로 실제 주고받기 · failsafe matrix를 바퀴를 띄운 채 시연 · Teensy에서 IMU `/imu/data` ≥ 100 Hz · [build step 4](../../build/04-firmware.md) 검증 | `/mitt/dbw/status` ≥ 50 Hz · 30분 USB 끊김 0 · RC override 두 층(Layer A·B) 시연 | 순정 ECU 손상으로 STOCK 복귀 경로를 잃음 (§4.3). [TODO(E)] |
| **Chassis & Measurement (C)** | 차체 분해, 조향 기어모터 마운트, 조향각 센서, 구동 엔코더, 장비판, 센서 마스트 · **실측한 `vehicle2.yaml`** · 검증 V1–V3 · [build step 2](../../build/02-mechanical.md) 검증 · 보정 상수 기록 | 다른 트랙이 쓰는 실측값(트윈 대 실차 10%의 입력) | `vehicle2.yaml` 실측 완료(휠베이스, 윤거, 바퀴 반지름, 최소 회전반경, 조향 한계). [TODO(C)] |
| **Simulation & Validation (S)** | 실제 시험 장소에 맞춘 파라메트릭 월드 · 관문 측정 도구 `mitt_bench` · 린터가 아닌 기능·launch 테스트 · CI에서 ROS 빌드와 테스트 · 실차와 트윈 10% 이내 | `colcon build && colcon test`(린터 아닌 테스트) · 트윈 대 실차 10% · 같은 launch | 시험 장소를 미리 알 수 없어 루프 코스를 파라메트릭으로 만듦. 실차 쪽 `mitt_hardware`가 없어 같은 도구로 실차를 재는 절반은 하지 못함 |
| **Software & Autonomy (W)** | **`mitt_hardware`** (실차 `ros2_control` 플러그인) · `DbwStatus`로 오도메트리 노드(자전거 모델) · 인식 패키지 · RViz 설정 · 실측 기하로 Nav2 재조정 | 같은 launch(플러그인만 다름) · 조이스틱→바퀴 지연 ≤ 100 ms p95 · 오도메트리(20 m 직선 ≤ 2%, 8자 ≤ 5°) · SLAM(≥ 30 m 루프, 벽 10 cm) | `mitt_hardware`는 2026-12-19 현재 fork에 없음. [TODO(W)] |

## 2. Implementation

### Electrical & Firmware

[TODO(E): fork에 있는 것, 만든 사람, 설계와 다른 점. 참고: `firmware/mitt_dbw`(현재 Stage 0 센싱), `firmware/bench`,
`firmware/closedloop` 브랜치(아직 `main`에 병합 안 됨), 신호 기판·릴레이 기판 문서
`docs/01_development/01_firmware/`, `docs/01_development/03_relay_board/`]

**설계와 다른 점 (확정된 것):**

- **순정 ECU가 없다.** 충전 중 손상되어 떼어 냈고 교체품을 구하지 못했다. 릴레이 MUX의 STOCK 쪽(`87a`)이
  아무 데도 연결되지 않는다. 영향은 §4.3.

### Chassis & Measurement

[TODO(C)] 실측값은 `ros2_ws/src/mitt_description/config/vehicles/vehicle2.yaml`에 있다:
휠베이스 0.535 m, 윤거 0.44 m, 바퀴 반지름 0.102 m, 최소 회전반경 2.15 m(좌 2.150 / 우 2.085),
조향 한계 15.52°(앞 오른쪽 바퀴, 왼쪽 끝 = 바깥 바퀴).

### Simulation & Validation

SeokJaeKim이 만들었다. 팀 PR #2, #4, #5, #6, #7, #8, #9 (모두 `main`에 병합, 머지 커밋 유지).

| 만든 것 | 위치 | 설계 문서와 다른 점 |
|---|---|---|
| 차량 2 트윈: 실측 치수 오버레이 | `config/vehicles/vehicle2.yaml` | 조향 한계를 값 하나로만 받아서 안쪽 바퀴(실측 20.46°)를 표현하지 못한다 |
| 루프 코스 월드 (36.1 m 복도 고리) | `ros2_ws/src/mitt_sim/worlds/`, `config/courses/` | 원본 depot 월드는 30 m 루프를 닫을 수 없어 파라메트릭 코스를 새로 만듦. 한 바퀴 주행 결과 [02_course_world.md](../../03_validation/04_simulation/02_course_world.md) |
| 측정 도구 `mitt_bench` | `ros2_ws/src/mitt_bench/` | 원본에 없던 패키지. `sim_vs_real`, `make_course`, `drive_course`, `twin_launch_check`, `launch_inventory`, `record_course`, `map_quality`, `slam_rehearsal`, `odometry_rehearsal`, `nav2_rehearsal`. 측정 도구는 모두 `summary.yaml`에 그때의 커밋 해시를 남긴다 |
| 기능 테스트 + CI | `ros2_ws/src/mitt_bench/test/` (59개), `.github/workflows/workspace.yml`의 `functional tests (mitt_bench)` 단계 | 전체 `colcon test` 대신 린터가 아닌 테스트만 CI 관문으로 씀 (§3 첫 행) |
| 실차 LiDAR·카메라 bring-up (PR #7) | `ros2_ws/src/rplidar_ros` 소스 빌드, udev `/dev/mitt_lidar` | apt의 `rplidar_ros` 2.1.4가 우리 LiDAR(펌웨어 1.20)에서 죽어 소스 빌드로 바꿈. [01_lidar_camera_bringup.md](../../03_validation/05_sensors/01_lidar_camera_bringup.md) |
| 문서 | `docs/01_development/04_simulation/`, `docs/02_guide/04_simulation/`, `docs/03_validation/04_simulation/` | |

### Software & Autonomy

[TODO(W)] 참고: `mitt_hardware` 패키지는 fork의 어느 브랜치에도 없다(2026-12-19 확인). 그래서
`real.launch.py`가 실차에서 뜨지 않는다.

## 3. Results

**실차 관문과 시뮬레이션 리허설을 섞지 않는다.** "트윈" 표시가 붙은 값은 Gazebo에서 잰 값이고 실차 관문의 통과가 아니다.

| Gate | Target | Measured | Trials | Procedure and conditions | Raw data |
|---|---|---|---|---|---|
| `colcon build && colcon test` | clean, non-linter tests | build 통과. **린터가 아닌 테스트: `mitt_bench` 59/59 통과.** **Clean은 아님:** 전체 184개 중 린터 57개 실패(`mitt_bringup` flake8 16·pep257 8, `mitt_description` pep257 28, `mitt_navigation` flake8 4·pep257 1)와 그 묶음 결과 5개. 모두 교수님 원본 파일 4개의 스타일 검사이고 동작과 무관하다(→ 아래 실패 분석 "린터 57개 실패") | 2026-12-19 `34d19be`에서 1회. CI는 PR마다 | `colcon build && colcon test && colcon test-result --all` (Humble). CI는 `functional tests (mitt_bench)` 단계 | `ros2_ws/build/*/test_results/`, CI 로그 (PR #2–#9). [TODO: 제출 커밋이 `34d19be`와 다르면 다시 실행] |
| `/mitt/dbw/status` rate | ≥ 50 Hz | [TODO(E)] | | | |
| USB session dropouts | 0 over ≥ 30 min | [TODO(E)] | | | |
| Joystick to wheel latency | ≤ 100 ms p95 | [TODO(E/W)] | | | |
| Same launch, sim and hardware | plugin only | **트윈 쪽만 통과**: 화면 없이 21 s에 뜸, 컨트롤러 2개 active, 필요한 토픽 모두 있음. 실차 쪽 미측정: `mitt_hardware` 없음. 가짜 실차 기록으로 비교 도구는 시험함(차이 11개가 모두 허용된 4종류로 분류) | 트윈 1회 | `twin_launch_check` → `launch_inventory check`, 커밋 `0ce7fa6` | [03_twin_launch_check.md](../../03_validation/04_simulation/03_twin_launch_check.md) |
| Twin vs vehicle | within 10% | 휠베이스 0% 통과. 회전반경 −3.5% / −0.4% 통과. 조향 바깥 0% 통과, **안쪽 −24% 실패**. 조향 속도(트윈 1.0 rad/s)·명령 지연(트윈 p95 20 ms)은 **실차 미측정**: 실차에서 ROS 명령으로 조향을 움직일 수 없음(`mitt_hardware` 없음) | 원 주행 좌우 각 1회, 조향 12회 | `sim_vs_real`, 커밋 `535cbfa`, 2026-11-29 | [01_sim_vs_real.md](../../03_validation/04_simulation/01_sim_vs_real.md) |
| Odometry drift, 20 m straight | ≤ 2% | 실차 [TODO]. 트윈: 바퀴 0.13%, EKF 0.02% | 트윈 1회 | `odometry_rehearsal`, 커밋 `20357e7` | [05_odometry_rehearsal.md](../../03_validation/04_simulation/05_odometry_rehearsal.md) |
| Heading after 20 m figure-8 | ≤ 5° | 실차 [TODO]. 트윈: 끝 0.004°이지만 도중 최대 7.1°. **차량 2는 최소 회전반경 2.15 m 때문에 20 m 8자를 돌 수 없어** 큰 8자로 대신함 | 트윈 1회 | 같음 | 같음 |
| SLAM loop | ≥ 30 m, walls within 10 cm | 실차 [TODO: 로비 구역, 루프 길이, 벽 일치]. 트윈: 36.1 m 루프, 벽 칸 100%가 10 cm 이내(95% 6.5 cm), 수정 없이 Nav2 로드 | 트윈 1회 | `slam_rehearsal`, 커밋 `75b0b23` | [04_slam_rehearsal.md](../../03_validation/04_simulation/04_slam_rehearsal.md) |

Nav2 목표 (관문 아님, 시연 3단계 리허설, 트윈): 저장한 지도에서 목표 5개 모두 도달, 허용오차 0.6 m에서 목표 38–52 cm 앞에 정지,
벽까지 최소 23 cm. 커밋 `2db8dc7`, [06_nav2_rehearsal.md](../../03_validation/04_simulation/06_nav2_rehearsal.md).
실차 [TODO].

센서 (관문 아님, 트윈 대 실차): 실차 LiDAR `/scan` 11.1–11.4 Hz, `range_max` 16 m, 720점 / 트윈 10 Hz, 12 m, 720점.
실차 카메라 10.0–14.5 Hz / 트윈 30 Hz. 2026-12-11, `3c41bae`,
[01_lidar_camera_bringup.md](../../03_validation/05_sensors/01_lidar_camera_bringup.md).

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

### 4.2 [TODO: 다른 실차 실패 — E/C/W]

- **Observed:**
- **Subsystem:**
- **Evidence:**
- **Change:**
- **Outcome:**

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

### Failures we did not fix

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
| 같은 launch | `ros2 run mitt_bench twin_launch_check --vehicle 2 --out $D/twin_inventory.yaml && ros2 run mitt_bench launch_inventory check $D/twin_inventory.yaml` |
| SLAM | `ros2 run mitt_bench slam_rehearsal --out $D` |
| 오도메트리 | `ros2 run mitt_bench odometry_rehearsal --out $D` |
| Nav2 목표 | `ros2 run mitt_bench nav2_rehearsal --map docs/03_validation/04_simulation/data/2026-12-07_slam_rehearsal/map.yaml --out $D` |

각 명령의 설명과 그림 만드는 법은 `docs/03_validation/04_simulation/`의 검증 문서 §1에 있다.

**실차:** [TODO(E/W): `MITT_VEHICLE=2`, `vehicle:=2`, `use_sim_time:=false`를 적은 명령 전체, 지도 파일, 지도에 차를 놓은 방법]

What is set outside the repository (udev rules, exported variables, firmware build options):

- LiDAR udev 규칙 `/dev/mitt_lidar`, `rplidar_ros` 소스 빌드 (`docs/02_guide/05_sensors/01_lidar_camera_guide.md`)
- micro-ROS agent 소스 빌드 (`docs/build/04-firmware.md` §4.2)
- 팀 PC 한 대에서 `~/.local`에 설치된 `anyio`의 pytest 플러그인이 시스템 pytest와 맞지 않아 `mitt_bench` 테스트가 시작도 못 했다.
  그 PC에서는 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`을 붙여 실행한다. CI와 깨끗한 환경에서는 필요 없다.
- **차량 상태: 순정 ECU 없음** (§4.3). 다른 팀이 따라 할 때 이 차이를 알아야 한다.
- [TODO]

What a reader outside the track got stuck on when they followed this: [TODO]

## AI assistance

- **Track S:** Claude Code (Anthropic) — `mitt_bench` 도구와 테스트 코드 작성 보조, 결과 분석 스크립트.
- [TODO: 다른 트랙]

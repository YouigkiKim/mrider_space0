# 펌웨어 개발 문서 — `firmware/mitt_dbw`

MRider DBW 펌웨어(Teensy 4.1)의 **현재 구조, 개발 환경, 개발 과정과 결정 이유**를 기록한다.
팀원이 이 문서만 읽고도 "지금 무엇이 있고, 왜 이렇게 되어 있고, 다음에 무엇을 하면 되는지"를 알 수 있게 쓴다.

- **대상 독자:** Track E 팀원, 이 펌웨어를 이어받거나 검토할 사람
- **개념 설명**(마이크로컨트롤러, PWM, PID, 워치독 등)과 **실험 절차**는 가이드 문서
  `docs/02_guide/01_firmware/01_teensy_guide.md`에 있다. 이 문서는 그 내용을 반복하지 않는다.
- **설계의 원본:** `docs/design/dbw.md` §9–12, `docs/design/safety.md`. **절차의 원본:** `docs/build/04-firmware.md`.
  이 문서와 원본이 다르면 원본이 맞다.
- **마지막 갱신:** 2026-12-20 · 브랜치 `firmware/imu` · `2161fa7` (현재 상태 1.1절, 브랜치·커밋 8절, 팀 결정 대기 9절, 알려진 문제 10절)
  - 그 전 갱신: 2026-11-24 · 브랜치 `firmware/steering` · `pwm_effort_check` `71c236e` (Teensy → 모터 구동 확인, 7.9·7.10)
- **경로 표기:** 모든 경로는 **저장소 루트** 기준이다. 저장소 밖 경로는 출처(공식 문서의 설치 위치, 도구 기본값)를 함께 적었다.

---

## 1. 한눈에 보기

### 1.1 현재 상태 (2026-12-20)

펌웨어는 [통합 펌웨어 설계](04_integrated_firmware_design.md)와 [코드 구조](06_firmware_code_structure.md)대로
다시 만들었다. 아래 단계 번호 ①–⑤는 코드 구조 문서 8절의 **구현 단계**다(`docs/design/safety.md`의 Stage 0–5와 다르다).
4–5절의 구조 설명은 Stage 0 시점(2026-11-24) 기록이다.

| 항목 | 상태 | 자세히 |
|---|---|---|
| 구현 단계 ①–③ | **끝.** ③ 정지·재허가: 2호차에서 arm → `MANUAL_RC`, SwC KILL 뒤 재허가를 확인했다(2026-12-19). 그때 빌드는 커밋 전 작업 트리였다(바탕 `ee9369e`에 `kSteerSensorUsed`와 Z1 부팅 조건 끔을 더한 상태로, 같은 소스의 커밋은 없다). 확인 내용은 `77f87e6`·`b0d8229` 커밋 메시지에 있다 | [코드 구조](06_firmware_code_structure.md) 8절 |
| 출력 | 상한 `kSteerEffortCeiling`·`kDriveEffortCeiling`이 **0**이다(`firmware/mitt_dbw/include/config/mitt_config.h`, `[POLICY]` 구현 단계 ③). arm해도 두 펄스는 1500 µs라서 **Teensy는 아직 차를 움직이지 않는다** | 9.1절 |
| 2호차 조향각 | AS5600 대신 **핀 18 가변저항**으로 읽는다. `kSteerSensorUsed = false`라서 각도 이상은 arm·정지 조건이 아니다(`FAULT_ENCODER`는 그대로 보고) | 조향 가변저항 개발 기록(브랜치 `firmware/steer-pot`의 `07_steer_pot_development.md`) |
| IMU | BNO085(Wire1)를 읽어 `/imu/data`로 보낸다. 2호차에서 119.8–127.1 /s(2026-12-20, `2161fa7`[^fw1220]). 축 방향 시험은 아직 안 했다 | IMU 개발 기록(`08_imu_development.md`) |
| 구동 엔코더 | 값이 잘 들어오는 것을 팀이 확인했다(2026-12-20). `meters_per_tick`은 아직 임시값이다(10절) | — |
| ④ 조향 루프·⑤ 구동 | **진행 중** — 브랜치 `firmware/steer-drive` | 8절 |
| 노트북 쪽 | 조이스틱 직접 조종 `ros/joy-direct`(`856ff19`, 기록은 [`10_joy_direct_development.md`](10_joy_direct_development.md), 그 브랜치에서는 `09_…`), 실차 스택 `ros/real-car` 진행 중 | 8절 |

[^fw1220]: 2026-12-20 측정은 커밋 전 작업 트리로 했고, 측정한 소스는 고치지 않은 채 01:58–01:59에 커밋했다.
    IMU 측정(01:20–01:39)의 원래 해시는 `addd21a`(브랜치 재구성 전 해시, `2161fa7`과는 가변저항 상수와 그 테스트만 다르다),
    01:50 이후 측정의 원래 해시는 `e717ee4`(브랜치 재구성 전 해시, 소스 트리 동일)다.

### 1.2 Stage 0 시점 기록 (2026-11-24)

- **현재 단계:** Stage 0 — **센싱만** 한다. 아무것도 구동하지 않는다.
  - 조향각 센서(AS5600)와 구동 엔코더를 200 Hz로 읽어 ROS 2로 보낸다.
  - 모터 펄스 두 줄은 1500 µs(정지), 릴레이는 LOW(STOCK)로 고정되어 있다.
- **검증 상태**
  - PC 단위 테스트 21개 통과
  - Teensy 4.1 실기 확인(센서 미연결 상태): 안정 동작, `/mitt/dbw/status` 200 Hz, 고장 비트·서비스 거부 정상
  - **책상 위 테스트 벤치 검증 완료 (2026-11-14):** 홀센서 래치·카운트, AS5600 I²C·공극·각도 (7.7절)
  - **차량 장착 후 확인은 아직 안 함** → 다음 작업: 장착, wrap 검사, k·c0 보정, USB 30분 안정성
  - **Teensy → MUX → MDDS30 → 조향·구동 모터 열린 루프 구동 확인 (2026-11-24, 7.10)**: bench 스케치 `pwm_effort_check`
- **개발 방식:** 기능 하나 = 브랜치 하나. 앞 브랜치 위에 쌓는다.
  `main`(교수님 원본) → `firmware/sensing`(지금) → `firmware/steering` → …
- **다음 단계:** 센서 배선·보정(Stage 0 gate) → 조향 위치 루프(Stage 1)

---

## 2. 개발 원칙

이 펌웨어는 아래 원칙으로 만든다. 코드 리뷰나 다음 단계 작업에서 판단 기준으로 쓴다.

- **문서가 원본이다.**
  - 핀 번호, 수치, 안전 규칙은 `docs/build/04-firmware.md`, `docs/design/*.md`에서 가져온다.
  - 문서에 없는 값을 정할 때는 `mitt_config.h`에 `[POLICY]`로 표시하고 팀이 확정한다.
- **한 번에 한 단계씩 늘린다.**
  - 각 단계는 그 단계의 검증 항목(gate)이 필요로 하는 기능만 넣는다.
  - 이유: 이전에 받은 "한꺼번에 다 넣은" 펌웨어는 Stage 1 시험조차 시작할 수 없는 구조였다(7.4절).
- **판단하는 코드와 핀을 만지는 코드를 나눈다.**
  - 판단 코드(`sensors.*` 등)는 Arduino에 의존하지 않아 PC에서 테스트한다.
  - 하드웨어에서 처음 발견하면 위험한 실수를 책상 위에서 먼저 잡기 위해서다.
- **루프는 절대 기다리지 않는다.**
  - 워치독(250 ms)은 루프 한 바퀴가 끝날 때만 먹이를 준다. 어떤 함수든 오래 막히면 리셋된다.
  - 통신은 확인 응답을 기다리지 않는 best-effort로 한다.
- **출력은 항상 안전한 값에서 시작한다.**
  - 부팅 직후 펄스 1500 µs, 릴레이 LOW. 모터 드라이버가 켜질 때 보는 펄스를 정지로 학습하기 때문이다.
- **버전은 고정한다.**
  - 같은 커밋이 다음 학기에도 같은 펌웨어를 만들어야 한다(`docs/design/software.md` §6.3).

---

## 3. 개발 환경과 버전

문서(`software.md` §6.3)가 요구하는 버전 기록이다. 바꿀 때는 이 표와 함께 커밋한다.
새 PC에 설치하는 순서와 확인 방법은 [개발 환경 설정 가이드](../../02_guide/01_firmware/04_setup_guide.md)에 있다.

| 구성 요소 | 버전 | 어디에 고정되어 있나 |
|---|---|---|
| OS | Ubuntu 22.04.5 (WSL2) | — |
| ROS 2 | Humble (`ros-humble-ros-base 0.10.0`) | — |
| PlatformIO Core | 6.2.0 | `get-platformio.py`로 설치 (PlatformIO 기본 위치 `~/.platformio/`) |
| PlatformIO Teensy 플랫폼 | `teensy@6.0.0` | `platformio.ini` |
| ↳ Teensyduino 코어 | 1.162 (TD 1.62) | 플랫폼이 결정 |
| ↳ 컴파일러 | arm-none-eabi-gcc 15.2.1 | 플랫폼이 결정 |
| micro-ROS 라이브러리 | `micro_ros_arduino v2.0.8-humble` (`8d527c4`) | `scripts/build_microros_lib.sh` |
| ↳ 라이브러리 빌더 | `microros/micro_ros_static_library_builder` digest `sha256:0d23908…06b0` | 같은 스크립트 |
| ↳ 빌드 설정 | 기본값 + `RMW_UXRCE_MAX_SERVICES=6` | `microros/colcon.meta` |
| 워치독 라이브러리 | `WDT_T4` (`1910b57`) | `platformio.ini` |
| micro-ROS agent (PC) | `micro_ros_setup` humble `9975772`, `micro-ROS-Agent` `c93ee76` | `docs/build/04-firmware.md` §4.2 방식으로 소스 빌드 (기본 위치 `~/uros_ws`) |
| Docker | 29.1.3 (Ubuntu `docker.io`) | 라이브러리 빌드에만 사용 |

- **micro-ROS를 이 방식으로 고른 이유**
  - `dbw.md` §9가 `micro_ros_arduino v2.0.8-humble`을 지정한다.
  - 그런데 배포본에는 우리 메시지(`mitt_msgs`)가 없다. 그래서 공식 Docker 빌더로 `mitt_msgs`를 넣어 **다시 빌드**한다.
  - 결과물(약 20 MB)은 빌드 산출물이라 git에 넣지 않고, 각자 스크립트로 만든다. 무엇으로 만들었는지는
    `lib/micro_ros_arduino/BUILD_INFO.txt`에 자동 기록된다.
- **서비스 개수를 6으로 늘린 이유**
  - Stage 1에서 PID 게인을 ROS 2 파라미터로 바꾸려면 파라미터 서버(서비스 5개)가 필요하다. 영점 서비스까지 6개.
  - 기본값(1개)으로는 불가능하다. Stage 0에는 필요 없지만, 라이브러리를 단계마다 다시 빌드하지 않으려고 미리 늘렸다.

---

## 4. 저장소 구성

```
firmware/
├── .gitignore                  빌드 산출물 제외 (.pio/, .host_build/, lib/micro_ros_arduino/)
├── bench/                      배선 단계별 검증 스케치 (스케치 하나 = 기능 하나)
│   ├── platformio.ini          upload_protocol = teensy-cli 추가
│   └── src/                    i2c_scan, as5600_check, quad_count (교수님 저장소에 이미 있음)
└── mitt_dbw/                   본 펌웨어
    ├── platformio.ini          빌드 환경: mitt_dbw, uros_echo
    ├── include/mitt_config.h   모든 숫자 (핀, 주기, 보정값, 판단 기준)
    ├── src/                    펌웨어 소스 (5장)
    ├── test/host/              PC 단위 테스트
    ├── scripts/build_microros_lib.sh   micro-ROS 라이브러리 재생성
    ├── microros/colcon.meta    라이브러리 빌드 설정
    └── COLCON_IGNORE           ROS 워크스페이스 빌드가 이 폴더를 건너뛰게 함
```

- **커밋된 것:** 위 트리 전체(산출물 제외)
  - `bench/src/ibus_monitor.cpp` — `firmware/steering`에서 커밋. 수신기로 하드웨어 검증(2026-11-14, 7.8절)
  - `bench/src/estop_relay_check.cpp` — `firmware/estop`에서 커밋(`4ac7652`). 릴레이 구동 기판으로 하드웨어 검증
    (2026-11-28, [릴레이 기판 검증](../../03_validation/03_relay_board/01_relay_board.md) §7)
- **아직 커밋하지 않은 것 (해당 단계에서 커밋 예정)**
  - `bench/src/pwm_effort_check.cpp` — Stage 1 (출력 부호, PWM 주기, hang 테스트)
  - 이전 작업에서 만들어졌고, 빌드는 확인했지만 하드웨어 검증은 안 됐다.
- **저장소 밖에 보관 중 (개발자 PC)**
  - 저장소 옆 폴더 `../mrider-wip/mitt_dbw_steer_drive_2026-11-13/` — Stage 1 조향 루프 + 구동 채널 코드
    (테스트 104개 통과). **이 PC에만 있고 다른 팀원 PC에는 없다.** 필요하면 해당 단계 브랜치로 옮겨 공유한다.
    7.5절 참고.
  - 저장소 루트의 `mitt_dbw_firmware.patch` — 이전 에이전트가 만든 전체 버전(E-stop, RC 포함). 참고용.

---

## 5. 펌웨어 구조 (Stage 0)

### 5.1 데이터 흐름

```
AS5600 (I²C, 핀 18/19) ──raw 0..4095──▶ calib::RawToRad ──θ──▶ AngleCheck ──▶ 믿을 수 있나? (faults)
                                          θ = k·(raw − c0)
구동 Hall 래치 (QDC, 핀 0/1) ──ticks──▶ × kDriveTicksSign ──▶ WheelSpeed ──▶ m/s
                                                                     │
                                       uros::Publish (200 Hz) ◀──────┘
                                         ├─ /mitt/dbw/status
                                         └─ /mitt/dbw/debug
노트북 ──/mitt/dbw/zero_steering──▶ 현재 raw를 c0로 EEPROM에 저장
```

### 5.2 파일별 역할

| 파일 | 역할 | Arduino 의존 | PC 테스트 |
|---|---|---|---|
| `include/mitt_config.h` | 모든 숫자. 태그로 출처 표시 | 없음 | — |
| `src/sensors.*` | `AngleCheck`(각도 신뢰 판단), `WheelSpeed`(속도 계산) | 없음 | ✅ |
| `src/calibration.*` | c0 EEPROM 저장·복원, raw → rad 변환 | EEPROM | — |
| `src/hal.*` | 핀 입출력: AS5600 읽기, 엔코더 읽기, 펄스 고정, 워치독 | 있음 | — |
| `src/uros_node.*` | micro-ROS: 토픽·서비스, agent 연결·재연결 | 있음 | — |
| `src/main.cpp` | 부품 연결, 200 Hz 루프 | 있음 | — |
| `src/uros_echo.cpp` | 별도 빌드 환경: 핀을 쓰지 않는 통신 테스트 | 있음 | — |

### 5.3 부팅 순서 (`setup()`)

1. **워치독 시작** — 어떤 출력보다 먼저 (`safety.md` §2 row 8)
2. **안전한 출력** — 릴레이 LOW, 펄스 두 줄 정확히 1500 µs
3. **입력 초기화** — I²C 100 kHz, 엔코더 디코더
4. **영점 불러오기** — EEPROM에 저장된 c0, 없으면 기본값
5. **micro-ROS 준비** — agent는 루프에서 찾는다 (없어도 부팅은 끝난다)

### 5.4 루프 (`loop()`, 5 ms = 200 Hz)

- 한 틱에서 하는 일
  1. AS5600 읽기 → 각도 계산 → `AngleCheck` 갱신
  2. 엔코더 읽기 → `WheelSpeed` 갱신
  3. 핀 13 토글 (오실로스코프로 루프 주기 확인용)
  4. **워치독 먹이 주기** — 모든 센서를 다 읽은 뒤에만
- 틱 사이에 micro-ROS를 돌린다. 연결 과정처럼 시간이 걸리는 작업은 단계마다 틱을 끼워 넣어(`between()`)
  루프와 워치독이 멈추지 않게 한다.
- 5 ms마다 상태를 보낸다(agent가 연결되어 있을 때만).
- **타이머 인터럽트를 쓰지 않는 이유:** 인터럽트에서 워치독을 먹이면 메인 루프가 멈춰도 계속 먹여서 워치독이
  무의미해진다.

### 5.5 인터페이스

- **`/mitt/dbw/status`** (`mitt_msgs/DbwStatus`, best-effort, 200 Hz)

  | 필드 | Stage 0 값 |
  |---|---|
  | `stamp` | agent와 시간 동기화 후 노트북 시각 기준 |
  | `steering_angle` | rad, 왼쪽 + . 센서가 대답하면 현재값(범위 밖이어도 표시), 아니면 마지막 정상값 |
  | `steering_setpoint` | 0 (명령 기능 없음) |
  | `wheel_speed` | m/s, 200 ms 창 |
  | `drive_ticks` | 엔코더 누적값 (부호 보정) |
  | `mode` | 항상 0 (ESTOP) |
  | `faults` | 각도를 믿을 수 없으면 1 (`FAULT_ENCODER`), 아니면 0 |

- **`/mitt/dbw/debug`** (`std_msgs/Float32MultiArray`, 200 Hz) — `data[]` 순서

  | 0 | 1 | 2 | 3 | 4 |
  |---|---|---|---|---|
  | AS5600 raw | I²C 응답 (0/1) | 자석 정상 (0/1) | c0 | 직전 리셋이 워치독 (0/1) |

  - 단계가 늘면 뒤에 항목을 덧붙인다. 앞 번호의 의미는 바꾸지 않는다.
- **`/mitt/dbw/zero_steering`** (`std_srvs/Trigger`)
  - 지금 raw를 c0로 EEPROM에 저장하고 `c0 이전값 -> 새값`을 돌려준다.
  - 센서가 정상이 아니면 거부한다.
  - 저장한 값은 `config/calibration/steering.yaml`에도 적는다(`calibration.md` §1).

### 5.6 센서 판단 규칙 (`AngleCheck`)

`safety.md` §2 row 9 "매 주기 타당성·범위 검사, 나쁜 각도로는 절대 루프를 돌리지 않는다"를 구현한다.
매 샘플을 아래 순서로 검사하고, 하나라도 걸리면 그 즉시 "믿을 수 없음"이 된다.

- I²C가 대답하지 않음
- 자석 상태가 정상이 아님 (없음 / 너무 약함 / 너무 강함)
- 각도가 숫자가 아님 (NaN)
- |각도| > 22.5° + 3° (물리적으로 불가능)
- 한 틱(5 ms)에 3° 넘게 변함 (600°/s, 사실상 wrap이나 잡음)
- **다시 믿으려면** 정상 샘플이 **200 ms 연속**이어야 한다. 한 번 튄 값 뒤에 바로 믿었다가 다시 놓치는
  깜빡임을 막는다.

### 5.7 설정값 (`mitt_config.h`)

- 태그
  - `[FROZEN]` 문서에서 고정 — 바꾸지 않는다 (핀 번호, ±22.5°)
  - `[SPEC]` 설계 문서 값 — 문서가 바뀔 때만 (200 Hz, 1500 µs)
  - `[MEASURE]` 차량에서 측정해 채울 값 — **지금은 자리표시자**
  - `[POLICY]` 문서에 없어 정한 값 — 팀 확정 필요
- Stage 0에서 측정해 채울 값
  - `kSteerDegPerCount` (배율 k, 부호 포함)
  - `kSteerC0Default` (영점; 실제로는 서비스로 EEPROM에 저장)
  - `kDriveTicksSign`, `kTicksPerWheelRev`, `kWheelCircumferenceM`
  - `kPwmFrameHz` (Stage 1)

### 5.8 테스트

- `./test/host/run_host_tests.sh` — `sensors.cpp`를 PC용으로 컴파일해 21개 항목을 확인한다.
  - 각도: 부팅 직후 불신, 200 ms 후 신뢰 · I²C/자석 실패 즉시 고장 · 한 번 실패 후 200 ms 재대기 ·
    범위 밖 · 3° 점프 · NaN · `micros()` 랩어라운드
  - 속도: 1 rev/s → 둘레 길이 · 역방향 부호 · 정지 시 0 · 랩어라운드
- **테스트가 실제로 잡는지 확인하는 습관 (mutation check)**
  - 규칙 하나를 일부러 지운 코드로 테스트를 돌려, 실패가 나오는지 본다.
  - 예: 3° 점프 검사를 지우면 해당 테스트가 실패한다(확인함). 실패가 안 나오면 테스트가 그 규칙을 못 지키는 것이다.

---

## 6. 빌드·검증 절차

새 기능을 커밋하기 전에 아래를 모두 통과시킨다.

1. **PC 테스트** — `./test/host/run_host_tests.sh` → `N passed, 0 failed`
2. **빌드** — `pio run -e mitt_dbw`, `pio run -e uros_echo` → `SUCCESS`, 우리 소스(`src/`)에서 경고 없음
3. **bench 빌드** — `firmware/bench`에서 `pio run` (CI가 이 프로젝트를 빌드한다)
4. **업로드** — `pio run -e mitt_dbw -t upload` (첫 시도 실패 시 한 번 더)
5. **실기 확인** — agent를 켜고
   - agent 없이 30초 이상 재부팅 없음 (`lsusb`로 확인)
   - `ros2 topic hz /mitt/dbw/status` ≈ 200 Hz
   - status/debug 값이 그 단계에서 기대하는 값인지
6. **커밋** — 검증 결과를 커밋 메시지에 적는다

- 새 PC에서 처음이면 먼저 `./scripts/build_microros_lib.sh`로 라이브러리를 만든다(Docker 필요).

---

## 7. 개발 과정 기록

### 7.1 출발점 (2026-11-12)

- 교수님 저장소에는 펌웨어가 없었다(`docs/course/teams.md`: "firmware/ — Does not exist").
- 이전 AI 에이전트가 만든 `firmware/mitt_dbw`가 git 밖에 있었다. 상태는 다음과 같았다.
  - E-stop, RC, 조향, 구동, 워치독까지 **한 번에 전부** 들어 있음
  - micro-ROS를 문서가 정한 `micro_ros_arduino` 대신 `micro_ros_platformio`(소스 빌드)로 바꿔 놓음
  - 그 결과 GCC 15(teensy@6.0.0)에서 micro-ROS 빌드가 실패(`clock_gettime` 암시적 선언 오류)
  - 이를 피하려고 플랫폼을 `teensy@5.1.0`으로 내리는 우회를 시도하던 중
- **결정:** 우회를 멈추고 **문서가 정한 버전으로 돌아간다.**
  - 근거: `dbw.md` §9, `software.md` §6.3의 버전 고정 요구
  - 확인: 문서 버전 조합(`teensy@6.0.0` + `micro_ros_arduino v2.0.8-humble`)으로 최소 테스트 펌웨어를 빌드·업로드해
    agent와 10 Hz 통신 성공 → **문서 방식으로 문제없음**

### 7.2 커스텀 메시지 포함 라이브러리

- `micro_ros_arduino` 배포본에는 `mitt_msgs`가 없어 `DbwStatus`를 보낼 수 없다.
- 공식 Docker 빌더에 `ros2_ws/src/mitt_msgs`를 넣어 `teensy4` 대상으로 다시 빌드했다.
- 이 과정을 `scripts/build_microros_lib.sh`로 만들어, 누구나 같은 결과를 얻게 했다(빌더 이미지 digest 고정).

### 7.3 워치독 리셋 반복 버그

- **증상:** 이전 전체 버전을 올렸더니, 아무것도 연결하지 않은 상태에서 8~10초마다 재부팅했다.
- **처음 추정과 실제**
  - 추정: 크래시(hard fault). Teensy 4는 크래시 후 8초 뒤 재부팅하므로 주기가 맞아 보였다.
  - 진단 1: 부팅 직후 `CrashReport`를 출력하는 진단 빌드 → **CrashReport 없음**, `setup()`은 끝까지 완료.
    → 크래시가 아니다.
  - 진단 2: 루프 각 부분의 최대 소요 시간을 출력 → PC가 포트를 열어 읽고 있을 때는 정상(최대 10 ms),
    포트를 닫으면 재부팅. → **"USB는 꽂혀 있는데 아무도 포트를 안 열었을 때"** 가 조건.
- **원인**
  - `micro_ros_arduino`의 `arduino_transport_open()`이 `Serial.begin()`을 부른다.
  - Teensy 4의 `Serial.begin()`은 PC가 포트를 열 때까지 **최대 2초 기다린다.**
  - agent 확인(ping)을 500 ms마다 할 때마다 이 함수가 불려, 250 ms 워치독이 리셋했다.
  - 이전 버전은 `micro_ros_platformio` 기준이라 이 경로가 한 번도 시험되지 않았다.
- **수정:** 라이브러리가 교체용으로 열어 둔(`weak`) `arduino_transport_open()`을 "즉시 true 반환"으로 바꿨다
  (`uros_node.cpp`). Teensy의 USB 시리얼은 `begin()`이 필요 없다.
- **교훈**
  - 워치독이 있는 펌웨어에서는 라이브러리 함수도 "얼마나 오래 막힐 수 있나"를 확인해야 한다.
  - 추정이 그럴듯해도 측정으로 확인한다(이번에는 첫 추정이 틀렸다).

### 7.4 문서와 이전 펌웨어 점검 결과

| 항목 | 내용 | 처리 |
|---|---|---|
| Stage 1을 시작할 수 없음 | ESTOP을 벗어나려면 RC 수신기·E-stop 회로가 모두 필요했는데, 문서상 RC는 Stage 2 | 문서 자체의 순서 공백. 단계별로 다시 만들어 해소 |
| PID 게인이 상수 | 문서는 "게인은 ROS 2 파라미터로"(`dbw.md` §10.1) | Stage 1 코드에서 파라미터로 구현해 둠(보관 중) |
| 상태 100 Hz | 스텝 응답은 "≥ 200 Hz로 기록"(`04-firmware.md` §4.4) | 200 Hz로 변경 |
| 펌웨어가 git 밖 | 측정 기록에 "펌웨어 커밋"을 남겨야 함(`06-bench-test.md`) | 단계별 커밋 시작 |
| 정의 안 된 고장 비트 | 64/128/256을 펌웨어만 사용, `DbwStatus.msg`에 없음 | 해당 기능 단계에서 메시지 정의와 함께 추가 |
| `[POLICY]` 값 다수 | 모드 스위치(CH6), arm 방식, stall 임계 등 문서에 없는 결정 | 해당 단계에서 팀 확정 |

### 7.5 범위 축소: Stage 0부터 다시

- **결정 (2026-11-13):** 펌웨어를 **센싱만** 하는 상태로 줄이고, 단계마다 기능과 배선을 함께 늘린다.
- **이유**
  - 한꺼번에 넣은 기능은 검증 순서와 맞지 않아 오히려 시험을 막았다.
  - 배선이 아직 없으므로, 지금 확인할 수 있는 것(센서)만 코드에 있어야 확인 결과가 의미가 있다.
- **보관한 것:** Stage 1 조향 루프와 구동 채널은 이미 작성·테스트했다. 다음 단계에서 재사용하기 위해 저장소 밖에
  보관했다(4장). 내용은 다음과 같다.
  - 조향: PID(실행 중 게인 변경), `enable` 파라미터로 의도적 허가, 한계 클램프, stall, 명령 끊김 시 중앙 복귀 후 정지,
    센서 고장 시 즉시 정지
  - 구동: 속도 상한, 가감속 제한, 바퀴 속도 계산, 대기 상태에서 즉시 0
  - 테스트: 조향 81개, 구동 23개

### 7.6 Stage 0 검증 결과 (2026-11-13, 센서 미연결)

- PC 테스트 21개 통과, 규칙 하나를 지운 변형 코드는 테스트가 실패로 잡음
- `mitt_dbw`, `uros_echo` 빌드 성공, 우리 소스 경고 0
- Teensy 실기
  - agent 없이 재부팅 없음
  - `/mitt/dbw/status` 199.6 Hz
  - `mode 0`, `faults 1` (센서 없음 → 정상)
  - debug: raw 0, I²C 0, 자석 0, c0 2048, 워치독 리셋 0
  - 영점 서비스: "AS5600 not healthy"로 거부 (정상)

### 7.7 테스트 벤치 검증 (2026-11-14, 책상 위)

- **결과:** 검증 방법과 기록은 `docs/03_validation/01_firmware/test_bench.md`
  - 홀센서 A·B: 자석에 따라 OUT 0 V ↔ 3.3 V 래치 동작, `quad_count`에서 순서대로 대면 count 증가
  - AS5600: `i2c_scan` `PASS 0x36 alone.`, `as5600_check` 공극·각도 확인
- **겪은 문제와 해결**
  - **홀센서가 자석에 반응 없음, VCC–OUT 2 V:** DRV5013을 반대로 꽂아 VCC와 OUT이 바뀜.
    진짜 VCC가 10 kΩ 풀업을 거쳐서만 전원을 받아 동작 전압(2.5 V) 미만이었다. 인쇄면(TO-92 사다리꼴의 **좁은 쪽**)을
    보고 왼쪽부터 1 VCC · 2 GND · 3 OUT으로 다시 꽂아 해결(TI SLIS150N Figure 4-2·8-3).
  - **회로도 보완:** 데이터시트와 `03-electrical.md` §3.5.4가 요구하는 래치별 100 nF 바이패스(C3·C4)가 빠져 있어 추가.
  - **`i2c_scan`이 아무것도 출력하지 않고 업로드에도 무응답:** 배선 재점검(SDA·SCL 3.3 V, 18·19–GND 약 15 kΩ) 후
    USB를 다시 꽂자 정상 동작. 앞서 SDA가 0 V로 측정됐던 배선 문제와 관련된 것으로 추정(정확한 원인은 미확인).
  - **`pio device monitor`가 포트 번호를 물음:** 업로드 직후 WSL 재연결(10~15초) 전에 모니터가 시작돼서.
    `firmware/bench/platformio.ini`에 `monitor_port = /dev/ttyACM*` 추가.
- **회로도:** `docs/02_guide/01_firmware/images/stage0_bench_schematic.svg` (Teensy 실제 핀 배치 기준, 생성 스크립트 동봉)

### 7.8 RC 수신기 i-BUS 연결 (2026-11-14, firmware/steering 준비)

- **결과:** 검증 기록은 `docs/03_validation/01_firmware/02_steering_bench.md` §1·§2, 설명은 `docs/02_guide/01_firmware/02_rc_receiver_guide.md`
  - i-BUS SERVO 신호 대기 전압 **3.3 V** → 신호 기판 **R5 = 점퍼선, R6 생략**(`03-electrical.md` §3.5.4 표)
  - `ibus_monitor`: 128–132 fr/s, bad 0 — 송신기 → 수신기 → 핀 15 경로 동작
- **겪은 문제와 해결**
  - **"신호 핀이 5 V":** i-BUS 포트의 가운데 핀을 신호로 알고 잼. 서보 커넥터의 가운데는 항상 **+ 전원**이다.
    위 핀을 다시 재서 3.3 V 확인. 교훈: 전압을 재기 전에 도통 테스트로 핀 역할부터 확인한다.
  - **수신기 LED 깜빡임:** 송신기와 연결이 안 된 상태. 송신기 쪽 조치 후 연결됨(시작 경고 해제였는지 바인딩이었는지 기록 필요).
  - **모니터에 아무 줄도 안 나옴:** 업로드 직후 Claude가 출력을 직접 읽으려고 `stty`로 포트를 열다가 멈췄고, 그 뒤 USB가 다시 붙으면서
    시리얼이 이상한 상태로 남음. USB를 다시 꽂자 정상. 교훈: 시리얼 포트는 한 프로그램만 쓴다. 확인은 `pio device monitor`로 한다.
  - **`monitor_port`가 `한`으로 바뀌어 있음:** 한글 입력 중 실수. `/dev/ttyACM*`로 복구.
- **CH5가 1727(중간값):** 다이얼(VrA)에 연결된 송신기 기본 설정으로 추정. MUX SEL은 2단 스위치여야 하므로 채널 배치 확인 때 정한다(조향 설계 D1).
  → 7.9에서 정함.

### 7.9 신호 기판·MUX 연결 후 i-BUS 재확인, 송신기 채널 배정 (2026-11-23, firmware/steering)

- **연결 상태:** 수신기 → 신호 기판 i-BUS 헤더 → 핀 15. 수신기 CH1·CH2·CH5 → MUX S1·S2·SEL(3선). Teensy PWM → MUX M1·M2.
- **겪은 문제: 핀 15가 −0.64 V, 프레임 0개**
  - 진단: 신호선이 GND보다 낮다. 이 값은 Teensy 핀 보호 다이오드 하나의 전압이다. 수신기 GND가 핀 15에 물려 핀을 아래로 끌고 있다는 뜻이다.
  - 원인: 수신기 SERVO 포트 쪽 3핀 케이블을 **신호·GND가 바뀌게** 꽂음. 7.8의 −0.5 V와 같은 실수다.
  - 해결: 돌려 꽂은 뒤 핀 15가 평균 2.6 V가 됐고, `ibus_monitor`(`6e23500`)에서 128–132 fr/s, bad 0.
  - 교훈:
    - 3핀 서보 커넥터는 방향이 정해져 있지 않다. 양쪽 끝의 GND 자리에 표시한다.
    - 뒤집혔는데 0 V가 아니라 음수가 나왔다면, 그 순간 수신기 GND와 Teensy GND가 다른 경로로는 이어져 있지 않았다는 뜻이다.
      정상이라면 MUX를 거쳐 이어져야 하므로, PWM 케이블의 방향도 함께 확인한다.
- **채널 확인 (60초 기록)**
  - CH2 1002–1981, 가운데로 돌아옴. 송신기를 끄면 `NO FRAMES`가 나와 시간 초과로 RC 끊김을 감지한다.
  - CH5·CH6은 스위치를 넘겨도 1000에서 움직이지 않았다.
- **원인과 조치**
  - FS-i6 기본 배정이 CH5 = VrA, CH6 = VrB **다이얼**이었다.
  - Aux. channels에서 **CH5 = SwA(MUX SEL), CH6 = SwC(모드, D1 추천안으로 임시)**로 바꿨다.
  - 11/24 실제 동작으로 확인: SwA LOW에서는 Teensy 펄스가, HIGH에서는 송신기 스틱이 모터를 움직인다(7.10).
- **MUX SEL 극성:** Pololu 2806 기본값은 SEL이 약 1700 µs보다 길 때만 SLAVE다. 따라서 SwA LOW = MASTER(Teensy).
  - 다이얼 값 1727이 기준값 바로 위였다는 것도 스위치를 써야 하는 이유다.
  - 자세한 내용은 [조향 설계](02_steering_design.md) 4.2에 있다.

### 7.10 Teensy → 모터 구동 확인 (2026-11-23–24, firmware/steering)

- **이번 단계의 범위:** Teensy가 내보내는 펄스가 신호 MUX와 MDDS30을 거쳐 **조향·구동 모터를 각각** 움직이는지까지.
  위치 루프는 없고 effort(모터 세기)만 준다. 센서를 차량에 다는 것은 다음 단계다(9장).
- **결과:** 통과. 측정값은 [조향 벤치 검증](../../03_validation/01_firmware/02_steering_bench.md) §3,
  스케치는 `firmware/bench/src/pwm_effort_check.cpp`(`71c236e`).
  - 경로: 핀 2 → PWM 1 → MUX M1 → OUT1 → RC1 → MLA·MLB → 조향, 핀 3 → PWM 2 → M2 → OUT2 → RC2 → MRA·MRB → 구동
  - 배선 전체는 [전체 배선 가이드](../../02_guide/02_power_wire/01_system_wiring_guide.md)를 본다.
- **겪은 문제와 해결** (일어난 순서)

| # | 증상 | 원인 | 해결 | 교훈 |
|---|---|---|---|---|
| 1 | 모터가 제대로 안 돌고 드라이버가 재시작하는 듯함 | MDDS30 전원을 순정 ECU 전원선, 즉 **10 A 자동 복귀 차단기(LINE/LOAD 표시) 뒤**에서 땀 | 배터리에서 바로 25 A 퓨즈를 거쳐 `B+`·`B−` | DBW 전원은 순정 보호기 **앞**(배터리)에서 딴다(`03-electrical.md` §3.3). 그 차단기는 조향과 무관 |
| 2 | 송신기 CH1·CH2 어느 쪽이든 구동 모터가 돎 | MDDS30 DIP이 출고값(모두 0) → `SW3·4 = 00` = **MIXED** | `0 0 1 1 0 0 1 0`으로 맞추고 드라이버를 다시 켬 | "Five off, three on. Not eight off."(§3.5). 스위치를 바꾸면 전원을 다시 켜야 반영 |
| 3 | 조향만 안 돎, MLA·MLB 전압은 변함, 플러그 쪽 저항 OL | 조향 플러그를 잘못 찾음. 암 플러그 구멍에 벗긴 선이나 프로브를 넣어 접점에 안 닿음 | 원본 표(`02-mechanical.md` 2단계: `M2M3`, 작은 흰색 2핀, 갈색·파랑)로 찾아 다시 연결 | 순정 ECU로는 된다면 모터와 선은 정상. 커넥터 **위치**로 찾고 색으로 찾지 않는다 |
| 4 | Teensy가 몇 초마다 재부팅 | bench 스케치 버그 두 가지: ① 워치독을 켠 뒤 `Serial.begin()`(최대 2초 대기) ② WDT_T4가 `window = 0`을 1틱(약 31 µs) 창으로 바꿔서, 쉬지 않는 루프에서 매번 먹이면 "너무 이른 먹이기"로 즉시 리셋 | `mitt_dbw`와 같은 구조: `begin()`·포트 대기 없음, **5 ms 틱마다 한 번** 먹임 | bench 스케치도 본 펌웨어의 **검증된 구조**를 따른다. `hal.cpp` 주석에 이미 적혀 있던 함정 |
| 5 | Teensy가 PC에서 아예 사라짐(어떤 케이블·포트로도), 빨간 LED 오류 깜빡임 | 4의 재부팅 반복과 그동안 usbipd 자동 연결이 수십 번 붙였다 떼면서 **PC 쪽 USB 상태가 꼬인 것**으로 추정 | 15초 복구로 플래시 초기화, 다음 날 다시 연결하자 정상 인식 | 처음에 "Teensy USB 고장"으로 **잘못 결론 냈다.** 하드웨어 고장으로 보기 전에 PC 재시작과 다른 PC로 확인한다. 빨간 LED 표: 2번 = 메인 칩 응답 없음, 7번 = 통신 오류, 1초 간격 = USB 통신 없음(PJRC `ic_mkl02_t4`) |
| 6 | SwA LOW(Teensy)에서만 MDDS30 ERR 2번 깜빡임 | MUX 쪽 PWM 케이블 신호·GND가 반대 → **핀 2·3이 GND에 단락** | 케이블 방향 교정 | 진단: 핀을 HIGH로 내보내고 칩이 다시 읽으면 0 → 바깥에서 GND로 눌림. 이 단계에서 같은 실수(3핀 방향)가 세 번째 |
| 7 | 조향 명령에 구동 모터가 돎 | PWM 1·2 케이블이 MUX에서 **서로 바뀜**(M1↔M2) | 교정, 케이블에 라벨 | 중립에서는 두 핀 파형이 같아 측정으로 못 가린다. **채널마다 따로** 명령해서 확인한다 |
| 8 | 사인파 effort에 조향이 한쪽으로만 나갔다 돌아옴, 중간에 멈칫 | effort는 각도가 아니라 **속도**. 사인을 누적하면 한쪽으로 치우침. 작은 effort(±0.05)는 마찰·불감대로 안 움직임 | 사각파 effort(+0.15 1초 → −0.15 2초 → +0.15 1초)로 좌우 확인 | 각도를 맞추는 건 다음 단계의 위치 루프다 |

- **측정 요령 (300 Hz):** 50 Hz·1500 µs 펄스는 평균 0.25 V라 멀티미터로 보기 어렵다.
  - `f`로 300 Hz로 올리면 평균이 Teensy 쪽 약 1.5 V, MUX 출력 이후 약 2.2 V가 된다. MUX가 자기 VM(5 V)으로 다시 만들어 내보내기 때문이다.
  - 끝나면 **50 Hz로 되돌린 뒤** 드라이버를 켠다.
- **켜는 순서:** Teensy(1500 µs) → 수신기·MUX → **드라이버 마지막**. 드라이버가 켜질 때 정지가 아닌 입력을 보면 ERR 2번 깜빡이며 거부한다(`03-electrical.md` §3.5).

### 7.11 이후 기록 (2026-12-14 – 12-20)

이후 개발 과정은 주제별 문서에 따로 적었다. 여기서는 어디에 있는지만 적는다.

- **통합 펌웨어 설계·요구사항·코드 구조 (2026-12-14 – 12-17):** Stage 0 코드를 [통합 펌웨어 설계](04_integrated_firmware_design.md)대로
  다시 짜기로 했다. 공식 문서 요구사항 대조는 [요구사항 추적](05_firmware_requirements.md), 파일·클래스 배치와 구현 단계는 [코드 구조](06_firmware_code_structure.md)에 있다.
- **2호차 조향 가변저항 (2026-12-19 – 12-20):** AS5600을 쓸 수 없어 핀 18 가변저항으로 바꾼 이유, 보정, 왼쪽 끝 +21° 문제는
  브랜치 `firmware/steer-pot`의 조향 가변저항 개발 기록(`docs/01_development/01_firmware/07_steer_pot_development.md`)에 있다.
- **IMU (2026-12-19 – 12-20):** BNO085 구현, `/imu/data`가 띄엄띄엄 들어온 문제와 서보 PWM 패드 수정(`577f749`)은
  IMU 개발 기록(`docs/01_development/01_firmware/08_imu_development.md`)에 있다.
- **조이스틱 직접 조종 (2026-12-20):** 노트북 쪽 `mitt_joy_direct` 기록은 브랜치 `ros/joy-direct`의
  `docs/01_development/01_firmware/09_joy_direct_development.md`에 있고, 이 폴더에는
  [`10_joy_direct_development.md`](10_joy_direct_development.md)로 옮겨 두었다(09는 `09_tunning`이 쓴다).

---

## 8. 브랜치와 커밋 규칙

- **원격 저장소** (2026-11-24 갱신: 팀 저장소를 fork해 받은 클론 기준)
  - `origin` = 팀 저장소(`YouigkiKim/mrider_space0`). 우리 작업을 올리는 곳.
  - `upstream` = 교수님 저장소(`jrkwon/mrider`). 읽기 전용. push 차단 권장: `git remote set-url --push upstream no_push`
  - 이전 기록의 `origin`(교수님)·`team`(팀)은 fork 전 클론의 이름이다.
- **브랜치**
  - `main` = **팀 통합 브랜치.** 검증이 끝난 기능 브랜치를 PR로 합친다. 교수님 원본(`upstream/main`)과는 다르다.
  - 기능 브랜치를 앞 단계 위에 쌓는다.
    ```
    main  ← PR로 합침
     └─ firmware/sensing        Stage 0 센싱
         └─ firmware/steering   Stage 1 조향 위치 루프
             └─ firmware/drive  구동 채널 …
    ```
  - 다음 브랜치 시작: 앞 단계가 `main`에 합쳐졌으면 `git switch -c firmware/steering main`,
    아직이면 `git switch -c firmware/steering firmware/sensing`
  - 기능이 검증되면 그 브랜치를 `origin`(팀)에 push하고(`git push origin <브랜치>`) `main`으로 PR을 만든다.
- **교수님 업데이트 받기 (pull만)**
  - `git switch main && git pull upstream main && git push origin main`
  - 교수님이 우리가 고친 파일(예: `firmware/bench/platformio.ini`)을 함께 고쳤다면 충돌이 난다. 그 부분만 정리해서 커밋한다.
  - 이미 push한 `main`은 되돌리거나 다시 쓰지 않는다(`rebase`, `push --force` 금지). 팀원이 받은 기록과 어긋나기 때문이다.
  - 진행 중인 기능 브랜치는 필요하면 새 `main`을 합친다(`git merge main`).
- **커밋**
  - 한 커밋 = 검증이 끝난 기능 하나. 6장의 절차를 통과한 뒤 커밋한다.
  - 메시지에 무엇을, 왜, 어떻게 검증했는지 적는다.
  - AI 도구를 쓴 경우 메시지에 밝힌다(수업 규정 `docs/course/syllabus.md`).
  - 측정 기록(`docs/build/validation-report.md` 등)에는 그때의 커밋 해시를 적는다. 그래서 **측정 전에 커밋**한다.
- **GitHub Actions**
  - 교수님 저장소의 자동 작업(문서 배포, 빌드 검사)이 팀 저장소에서도 `main` push 때 실행되어 실패 메일이 온다.
  - 팀 저장소에서 Settings → Actions → "Disable actions"로 끄는 것을 권장.

### 8.1 지금의 브랜치와 커밋 (2026-12-20)

통합 펌웨어부터는 위 그림 대신 아래 순서로 쌓았다. 날짜는 커밋 작성 시각(KST)이다.

```
firmware/integrated   ①–③ 구현 단계, 2호차 상수
 └─ firmware/steer-pot   2호차 조향 가변저항
     └─ firmware/imu        서보 PWM 패드, IMU          ← 이 문서의 브랜치
         └─ firmware/steer-drive   ④ 조향 루프·⑤ 구동 (진행 중)
```

| 브랜치 | 커밋 | 내용 | 원격 |
|---|---|---|---|
| `firmware/integrated` | `4b9af0f`·`6ddf050` (12-17), `4fbcf25` (12-18), `ee9369e` (12-19), `77f87e6`·`b0d8229` (12-20) | ① 뼈대, ② Stage 0 동등, ③ 정지·재허가, 2호차 상수, `kSteerSensorUsed`, Z1 래치 제거 | `origin`에 `b0d8229`까지 있음 |
| `firmware/steer-pot` | `bffc9c4` (12-20 00:07), `8e76e33` (12-20 01:59) | 핀 18 가변저항으로 조향각 읽기, 2호차 재보정. 그 전에 bench `pot_check`(`9f42e42`)와 `firmware/integrated` merge(`8311204`)가 있다 | `origin`은 `bffc9c4`까지. `8e76e33`은 push 전 |
| `firmware/imu` | `577f749`, `2161fa7` (12-20 01:58) | 서보 PWM 핀 2·3 패드를 약한 출력·느린 엣지로, BNO085 → `/imu/data` | push 전 |
| `firmware/steer-drive` | `2161fa7` 위에 `2f6abe6`·`4b0b719` (12-20 04:10), 진행 중 | bench `pwm_effort_check_pot`, ④ 조향 위치 루프, ⑤ 구동·자율. 출력 상한은 아직 0 | push 전 |
| `ros/joy-direct` | `856ff19` (12-20 03:03) | 노트북: 게임패드 스틱 → `/mitt/dbw/command` | push 전 |
| `ros/real-car` | `75acbe3` (12-20 03:29), 진행 중 | 노트북: `mitt_hardware` 플러그인과 실차 launch | push 전 |

- `e717ee4`는 브랜치를 다시 쌓기 전의 커밋이다(그 전 순서: 패드 `b72b754` → IMU `addd21a` → 재보정 `e717ee4`).
  다시 쌓은 순서는 재보정 `8e76e33` → 패드 `577f749` → IMU `2161fa7`이고, `e717ee4`와 `2161fa7`은 소스 트리가 같다.
- `firmware/imu`, `firmware/steer-pot`의 차이와 측정 때 쓴 해시는 각 개발 기록(7.11절)의 커밋 표에 있다.

---

## 9. 다음 단계 로드맵

### 9.1 지금 위치 (2026-12-20)

- 구현 단계 ①–③이 끝났고 ④ 조향 루프·⑤ 구동을 `firmware/steer-drive`에서 하고 있다(1.1절).
- 그 전에 남은 일
  - IMU 축 부호 시험 → `firmware/imu`를 `firmware/integrated`에 합침(IMU 개발 기록 `08_imu_development.md` 7장)
  - 가변저항 한 틱 튐 확인 → `kSteerSensorUsed = true`를 따로 커밋(브랜치 `firmware/steer-pot`의 `07_steer_pot_development.md` 7장).
    그 전에는 조향 위치 루프를 차에서 돌리지 않는다
  - 출력 상한(지금 0)을 올리는 것은 ④·⑤ 단계에서 한다

### 9.2 팀 결정 대기 (2026-12-20)

한 줄씩만 적는다. 선택지와 이유는 [통합 펌웨어 설계](04_integrated_firmware_design.md) 11절(X20은 12절)과 각 개발 기록에 있다.

| 항목 | 지금 코드 | 정할 것 |
|---|---|---|
| **X20** | IMU 가속도 간격 18 ms, 최대 나이 30 ms(구현 쪽 선택, `firmware/mitt_dbw/include/config/mitt_config.h`) | 이 값을 원본 요구(세 값 ≥ 100 Hz)와 다른 점으로 받아들일지, 최대 나이를 설계값 20 ms로 돌릴지 |
| **T1** | `Wire1` 100 kHz | 400 kHz로 올릴지(풀업 측정 뒤) |
| **V1** | 조향 목표 한계 = 끝각 − 1.5°. 끝각은 k·(c_L − c0), k·(c_R − c0)로 계산해 지금 c0 3503에서 +15.89° / −20.09°, 목표 한계 +14.39° / −18.59°다. k는 자리표시자 끝각(+15.52° / −20.46°)으로 정했다 | 소프트 한계로 자를지, 기구를 고칠지. 끝각 실측 |
| **V2** | `steering_angle` = 앞 오른쪽 바퀴 각(2호차 가변저항도 앞 오른쪽 킹핀) | 그대로 둘지, 자전거 모델 각으로 바꿀지(시뮬레이션 팀과) |
| **S1** | 부팅 뒤 한 번도 연결 안 됐으면 arm 허용, 연결 뒤 끊기면 막음(설계 v3 기본안, `firmware/mitt_dbw/src/core/supervisor.cpp`) | 기본안 확정 |
| **핀 18 `[POLICY]`** | 2호차 가변저항을 핀 18(A4) 아날로그로 읽음(팀 2026-12-19). 원본 핀 표(`docs/build/04-firmware.md` §4.1)에서 핀 18은 I²C SDA | 원본과 다른 것을 확정하고 이유를 남김 |
| **`kSteerSensorUsed`** | `false`: 각도 이상이 arm·정지 조건이 아님 | `true`로 바꿀 시점(9.1절 조건) |
| **Layer B 안 B** | 소프트웨어 정지는 게이트를 유지(G1). Layer B가 끝나도 게이트가 그대로 | Layer B가 끝날 때 게이트를 내릴지(10절) |

- **Z1은 결정됐다:** 드라이버 영점 래치를 통째로 뺐다(팀 2026-12-19, `b0d8229`).
  통합 설계 11절 Z1 행의 "부팅 조건만 뺌"은 그 전 판이다.

### 9.3 Stage 0 시점 로드맵 (2026-11-24 기록)

- **지금 위치 (2026-11-24):** 수신기 → Teensy(i-BUS), Teensy → 모터(열린 루프) 확인 완료.
- **바로 다음 단계: 센서를 차량에 장착** — AS5600(킹핀), 홀센서(구동 허브), IMU. 그 뒤에 아래를 한다.
  - Stage 0 gate(차량): wrap 검사, k·c0 보정, USB 30분 안정성
  - `pwm_effort_check`로 effort 부호 확인(반대면 배선을 고친다. 부호 상수는 두지 않는다 — [통합 펌웨어 설계](04_integrated_firmware_design.md) 6절),
    펄스 끊김 시 정지(리셋 버튼), hang 시험(`H`), 프레임 속도 측정
  - 조향 위치 루프(아래 `firmware/steering` 행)

| 브랜치 | 추가할 것 | 함께 할 배선 | 통과 기준 (gate) |
|---|---|---|---|
| `firmware/sensing` (지금) | — | AS5600, Hall 래치 2개, 풀업 | wrap 없음, k·c0 측정, 센서 뽑으면 고장 비트, 엔코더 방향, USB 30분 끊김 0 |
| `firmware/steering` | **1차: RC 조향**(i-BUS 해석, RC arm, MANUAL_RC, 스틱 = 조향각) → **2차: 컴퓨터 조향**(명령 수신, AUTONOMOUS). 공통: 조향 PID, 게인 파라미터, 한계·stall·끊김 규칙, hang 테스트 빌드 | MDDS30(RC1), 조향 모터, 전류 제한 전원, 신호 MUX, RC 수신기(전압 확인 후) | 1차: RC arm·override·RC 상실 → ESTOP, Layer B는 Teensy 정지 상태로 시험. 2차: 정상상태 오차 ≤ 1° 등 6가지 측정 → **Merge 1 (11/23)** |
| `firmware/drive` | 구동 채널(속도 상한·가감속 제한), 바퀴 속도 활용, 스로틀 스틱(CH2) | RC2, 후륜 모터 (바퀴 띄움) | 명령 속도 추종, 끊김 시 즉시 정지 |
| `firmware/estop` | E-stop 감지, hold-off, 재허가 규칙, 릴레이 | E-stop 분압 회로, 릴레이 MUX | 눌림/해제/선 빠짐 동작, 해제 시 움직임 없음 (`06-bench-test.md` row 5a) |

- **조향 설계와 결정 대기 항목:** `02_steering_design.md` (모드 스위치·arm 동작, 송신기 failsafe, debug 토픽, Layer B 처리, 수치 기준값 등)
- **단계별로 결정이 필요한 것 (그 밖)**
  - estop: 릴레이를 DBW로 붙이는 조건, `DbwStatus.msg`에 E-stop 비트 추가 여부

---

## 10. 알려진 문제와 주의

- **업로드 첫 시도 실패**: WSL에서 program 모드로 바뀌는 순간 usbipd 재연결 때문. 다시 실행하면 된다.
- **usbipd auto-attach가 `Failed to attach`를 반복**: 실행 중인 attach를 멈추고 다시 실행.
  - `--auto-attach`는 시작할 때 장치가 없으면 바로 끝난다("no device with busid"). 장치가 보일 때 시작한다.
  - 장치가 몇 초마다 끊겼다 붙으면(재부팅 반복) 먼저 그 원인을 고친다. 그대로 두면 PC 쪽 USB 상태가 꼬일 수 있다(7.10 #5).
- **bench 스케치의 워치독**: 쉬지 않는 루프에서 매번 먹이면 즉시 리셋된다(WDT_T4 창 모드). 5 ms 틱마다 한 번만 먹인다(7.10 #4).
- **`VUSB`–`VIN` 분리 후**: USB만으로는 Teensy가 켜지지 않는다. UBEC 5 V를 `VIN`에 넣어야 한다.
- **bench 스케치의 보정값 복사본**: `pwm_effort_check.cpp`는 `kSteerDegPerCount`를 따로 들고 있다. 측정값을 바꾸면
  두 곳을 같이 바꾼다.
- **`[MEASURE]` 값은 아직 전부 자리표시자다.** 측정 전에는 각도·속도의 절대값을 믿지 않는다.

### 10.1 2026-12-20 추가

| 문제 | 내용 | 지금 할 일 | 자세히 |
|---|---|---|---|
| **Layer B → A 복귀 때 뒤로 구름** (2026-12-19) | 2호차에서 SwC 가운데로 둔 채 SwA를 오가자 차가 뒤로 굴렀다. 원인 미확정 | 임시 절차: Layer B에서 나올 때 **SwC KILL → SwA 위 → SwC 가운데**. 펌웨어가 Layer B 끝에서 게이트를 내릴지는 팀 결정(9.2절 안 B) | 브랜치 `firmware/steer-pot`의 조향 벤치 검증(`docs/03_validation/01_firmware/02_steering_bench.md`) 4절 |
| **왼쪽 끝 +21°** (2026-12-20) | 펌웨어가 같은 자리를 `pot_check`보다 약 50 counts 크게 읽었다. 원인 미확인 | 다시 나오면 그 자리에서 `pot_check` 값과 비교 | `07_steer_pot_development.md`(브랜치 `firmware/steer-pot`) 6장 |
| **IMU 축 부호 시험 안 함** | 반시계 90° → yaw +90°인지 아직 안 봤다 | URDF `base_link → imu_link` 회전을 정하기 전에 시험 | IMU 개발 기록(`08_imu_development.md`) 6장 |
| **IMU 한 단계가 틱을 넘음** | 패드 수정 뒤에도 IMU 한 단계 최대 5.26 ms(틱 4.8 ms), 1초 구간 91개 중 3개에서 4 ms 넘음(2026-12-20, 저장소 밖 진단 빌드, 바탕 `bffc9c4`). 30초당 5.3 ms 넘은 틱은 IMU 빌드(`2161fa7`과 IMU 코드가 같은 빌드, 1.1절 각주) 11–20개, IMU 없는 `bffc9c4` 13–14개 | 여유값을 늘리거나 T1(400 kHz) | IMU 개발 기록(`08_imu_development.md`) 6장, IMU 검증(`docs/03_validation/01_firmware/05_imu.md`) |
| **`meters_per_tick` 임시값** | `kMetersPerTick = 0.643f / 36.0f`(약 17.9 mm/틱, 굴림 둘레와 계산한 36 counts/rev). `kDriveTicksSign = +1`도 아직 확인 전 | 10 m 굴림 측정(`docs/design/calibration.md` §2.1), 앞으로 밀어 부호 확인 | `firmware/mitt_dbw/include/config/vehicle_config.h` |
| **노트북 쪽 1.14 s 멈춤** | `/mitt/dbw/status`·`/imu/data`가 함께 약 1.14 s 멈췄다가 몰려 왔다(70 s 기록에서 두 번, 33.4 s 간격). 약 290 s `/imu/data` 기록에서도 1.1–1.2 s 끊김이 약 33초마다 되풀이됐다(2026-12-20, `2161fa7`과 IMU 코드가 같은 빌드, 1.1절 각주). 펌웨어 문제는 아닌 것으로 추정 | agent·노트북 쪽에서 따로 조사 | IMU 개발 기록(`08_imu_development.md`) 6장 |
| **Teensy 토픽이 안 보임** | `ros2_ws/setup_env.sh`가 `ROS_LOCALHOST_ONLY=1`을 내보낸다. micro-ROS agent는 이 값을 무시해서, 1인 채로 띄운 CLI·노드는 Teensy 토픽을 못 본다 | `source setup_env.sh` 뒤 `export ROS_LOCALHOST_ONLY=0`. 설정 가이드 갱신은 `ros/joy-direct` 브랜치에 있다 | — |

---

## 11. 참고 문서

- 설계: `docs/design/dbw.md` §9–12 (펌웨어 플랫폼, 인터페이스, 상태 머신, 수치 계약)
- 안전: `docs/design/safety.md` §1 (권한 우선순위), §2 (failsafe 표), §6 (단계별 bring-up)
- 절차: `docs/build/04-firmware.md` (핀 표, Stage 0–2), `docs/build/03-electrical.md` §3.5 (신호 배선, 브레드보드)
- 보정: `docs/design/calibration.md` §1 (조향 영점·배율), §2 (주행거리)
- 일정: `docs/course/teams.md` (Merge 일정)
- 가이드: `docs/02_guide/01_firmware/01_teensy_guide.md`

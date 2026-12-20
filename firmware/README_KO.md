# MRider Teensy 4.1 펌웨어: 업로드하는 코드 종류와 예제

기준 자료: `jrkwon/mrider` 저장소의 `docs/build/04-firmware.md`, `docs/design/dbw.md`, `docs/design/safety.md`, `firmware/` (2026-11-11 커밋 `343f09a`).
핀 번호와 메시지 정의는 저장소에 있는 값을 그대로 썼습니다.

> **⚠ 실차 검증 전 코드입니다.** 호스트 단위 테스트 79개를 통과했고, Teensy 코어와 micro-ROS humble 라이브러리에 대해 ARM 크로스컴파일과 링크까지 확인했습니다. 하지만 **하드웨어에서 돌려본 적은 없습니다.** 문서의 Stage 0 → 1 → 2 순서대로, 모터를 떼어낸 상태부터 시작하세요.

---

## 1. Teensy에 올리는 코드는 3종류

| 종류 | 위치 | 언제 | 하는 일 |
|---|---|---|---|
| **① 벤치 브링업 스케치** (6개) | `firmware/bench/` | Stage 0~3, 배선 단계마다 | 센서 하나, 신호 하나만 따로 검증합니다. 파일 하나가 PlatformIO env 하나입니다. |
| **② micro-ROS 스모크 테스트** | `firmware/mitt_dbw/` env `uros_echo` | 펌웨어보다 먼저 | 핀을 하나도 건드리지 않습니다. 툴체인, agent, `mitt_msgs` 빌드만 확인합니다. |
| **③ 차량 펌웨어 `mitt_dbw`** | `firmware/mitt_dbw/` env `mitt_dbw` | Stage 0부터 계속 | 조향 위치 루프(200 Hz), 스로틀 shaping, i-BUS, 안전 상태머신, 워치독, micro-ROS를 담당합니다. |
| ③-b 행(hang) 테스트 빌드 | env `mitt_dbw_hangtest` | Stage 1에서 한 번 | 일부러 루프를 멈춰서 워치독이 동작하는지 확인합니다. **확인이 끝나면 일반 빌드로 다시 올리세요.** |

### 업로드 순서와 각 단계에서 확인할 것

| # | env | 배선 상태 | 합격 기준 |
|---|---|---|---|
| 1 | `bench: i2c_scan` *(기존)* | AS5600만 | 버스에 `0x36` **하나만** 응답 |
| 2 | `bench: as5600_check` *(기존)* | AS5600 + 자석 | AGC 약 64(3.3 V 기준), 전체 조향 범위에서 **wrap 없음** |
| 3 | `bench: quad_count` *(기존)* | Hall 2개 | 정방향 회전 시 카운트 증가, 1회전 ±36 |
| 4 | `bench: estop_relay_check` **(신규)** | E-stop sense(20), 릴레이 게이트(21) | 버튼을 놓으면 HIGH, 누르거나 선을 빼면 LOW, 바운스 없음. `g`를 누르면 DBW, E-stop을 누르면 STOCK |
| 5 | `uros_echo` **(신규)** | USB만 | `/mitt/dbw/status` 약 50 Hz. `DbwCommand`를 보내면 그 값이 되돌아옴 |
| 6 | `mitt_dbw` | Stage 0: 센서, E-stop sense, USB | 30분간 status ≥ 50 Hz, 드롭아웃 0회. 센서를 뽑으면 `FAULT_ENCODER`가 켜지고 ESTOP |
| 7 | `bench: pwm_effort_check` **(신규)** | Stage 1: 조향 모터, **전류 제한 전원** | ① +effort일 때 각도가 증가하는지(`kSteerEffortSign` 결정) ② 프레임 레이트 확인 ③ 리셋 버튼을 누르면 모터 정지 ④ `H` 행 테스트 |
| 8 | `mitt_dbw_hangtest` | Stage 1 | `ros2 topic pub --once /mitt/dbw/hang_test std_msgs/msg/Empty {}` 후 모터가 **약 250 ms + 100 ms 안에** 정지 |
| 9 | `bench: ibus_monitor` **(신규)** | Stage 2: 수신기 i-BUS → 핀 15 (**먼저 idle 전압 측정**) | 약 130 fr/s, bad checksum 0, 채널 맵 확인, TX를 껐을 때의 동작 확인(§5-3) |
| 10 | `mitt_dbw` | Stage 2: 양 채널 + RC | Layer A 오버라이드 ≤ 200 ms, Teensy를 정지시킨 상태에서 Layer B 동작 |

---

## 2. 펌웨어 업로드 방법

### 어디서 빌드하나

| | Ubuntu 22.04 (네이티브) | Windows |
|---|---|---|
| 벤치 스케치 (`firmware/bench`) | ✅ | ✅ (VS Code PlatformIO 확장 또는 `pio`) |
| `mitt_dbw`, `uros_echo` (micro-ROS) | ✅ | ❌ micro_ros_platformio의 라이브러리 빌더가 POSIX 셸 명령(`. setup.sh`, 백틱)을 써서 Windows에서는 빌드되지 않음 |
| micro-ROS agent, ROS 2 | ✅ | ❌ |

수업 환경도 네이티브 Ubuntu 22.04를 요구합니다(`docs/course/environment.md`: "Not WSL"). **Ubuntu에서 하는 것을 기준으로 하세요.**

### 1회 준비 (Ubuntu)

```bash
pip install --user platformio                 # 04-firmware §4.2. ~/.local/bin이 PATH에 있어야 함
sudo apt install -y git cmake python3-pip python3-venv   # micro-ROS 라이브러리 소스 빌드용

# Teensy USB 권한 (PJRC 공식 udev 규칙)
curl -fsSL https://www.pjrc.com/teensy/00-teensy.rules | sudo tee /etc/udev/rules.d/00-teensy.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
# /dev/mitt_dbw 심볼릭 링크 규칙은 05-software §5.6
```

**전원 주의.** `VUSB`–`VIN` 패드를 잘랐다면(04-firmware §4 CAUTION) **USB만으로는 Teensy에 전원이 들어오지 않습니다.** 로직 레일(UBEC A → VIN)을 켠 상태에서 USB를 연결해야 업로드됩니다. 연결해도 아무 반응이 없으면 고장이 아니라 전원이 없는 것입니다.

### 업로드

```bash
# 벤치 스케치: env 이름만 바꿔가며
cd ~/mrider/firmware/bench
pio run -e i2c_scan -t upload -t monitor          # 시리얼 모니터 종료: Ctrl+C

# micro-ROS 펌웨어
cd ~/mrider/firmware/mitt_dbw
./test/host/run_host_tests.sh                     # Teensy 없이 로직 검증: "79 passed, 0 failed"
pio run -e uros_echo -t upload                    # 먼저 스모크 테스트 (env마다 첫 빌드 10~20분)
pio run -e mitt_dbw  -t upload                    # 본 펌웨어
```

- `upload_protocol = teensy-cli`라서 PlatformIO가 USB로 Teensy를 부트로더로 재부팅시킨 뒤 씁니다. **진행이 멈추면 Teensy 위의 흰색 PROGRAM 버튼을 한 번 누르세요.** 처음 올릴 때나, 실행 중인 프로그램이 USB에 응답하지 않을 때(행 테스트 후 등) 필요합니다.
- **업로드 전에 `micro_ros_agent`와 시리얼 모니터를 끄세요.** 포트를 잡고 있으면 재부팅 요청이 안 갑니다.
- `mitt_dbw`에는 시리얼 모니터 출력이 없습니다. USB Serial은 micro-ROS가 쓰기 때문입니다. 상태는 `/mitt/dbw/status`로 봅니다.
- 다른 방법도 있습니다. 빌드 결과 `.pio/build/<env>/firmware.hex`를 PJRC **Teensy Loader** 앱(Windows/Ubuntu)에서 열고 PROGRAM 버튼을 눌러도 됩니다.

### 업로드 후 확인 (노트북)

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/mitt_dbw -b 115200   # udev 전이면 /dev/ttyACM0
ros2 topic hz   /mitt/dbw/status                    # 약 100 Hz (uros_echo는 약 50 Hz)
ros2 topic echo /mitt/dbw/status --once
ros2 topic pub -r 50 /mitt/dbw/command mitt_msgs/msg/DbwCommand "{steering_angle: 0.1, speed: 0.0}"
ros2 service call /mitt/dbw/zero_steering std_srvs/srv/Trigger {}   # 바퀴를 직진으로 맞춘 뒤, ESTOP에서만
```

### mitt_msgs 사본 관리

`firmware/mitt_dbw/extra_packages/mitt_msgs`는 `ros2_ws/src/mitt_msgs`의 **사본**입니다(Windows에서도 체크아웃이 깨지지 않도록 심볼릭 링크 대신 사본). `run_host_tests.sh`가 두 폴더가 같은지 검사하고, 다르면 실패합니다. 메시지를 바꿨다면 다시 복사하고 `pio run -e mitt_dbw -t clean_microros` 후 재빌드하세요. `firmware/mitt_dbw/COLCON_IGNORE`는 루트에서 `colcon build`를 할 때 이 사본이 중복 패키지로 잡히지 않게 합니다.

---

## 3. `mitt_dbw` 구조

```
firmware/mitt_dbw/
├── platformio.ini            env: mitt_dbw / mitt_dbw_hangtest / uros_echo
├── include/mitt_config.h     ★ 모든 수치: 핀, 주기, 게인, 한계, 채널 맵, 부호 ([FROZEN]/[SPEC]/[TUNE]/[MEASURE]/[POLICY] 표기)
├── src/
│   ├── dbw_core.h/.cpp       판단 담당: 상태머신, 안전 감시, PID, 스로틀 shaping (Arduino 의존성 없음 → 호스트에서 테스트 가능)
│   ├── ibus.h/.cpp           i-BUS 파서 (이것도 호스트에서 테스트)
│   ├── hal.h/.cpp            핀 담당: AS5600, QuadEncoder, FlexPWM 서보 펄스, E-stop sense, 릴레이, WDT3, Serial3
│   ├── calibration.h/.cpp    c0를 EEPROM에 저장, θ = k·(raw − c0)
│   ├── uros_node.h/.cpp      micro-ROS 노드 (재연결, 시간 동기화)
│   ├── main.cpp              setup()/loop() 스케줄링
│   └── uros_echo.cpp         스모크 테스트 (별도 env)
├── extra_packages/mitt_msgs  micro-ROS 라이브러리 안에 같이 빌드되는 커스텀 메시지
└── test/host/                g++ 단위 테스트
```

**루프 구조.** 스레드 하나로 폴링합니다. `loop()`가 `micros()` 스케줄에 맞춰 200 Hz 제어 틱을 직접 실행합니다. 매 틱은 *센서 읽기 → `DbwCore::Tick()` → PWM과 릴레이 쓰기 → 워치독 feed* 순서입니다. 타이머 인터럽트를 일부러 쓰지 않았습니다. safety.md §2 row 8은 워치독을 *"센서를 읽고 출력을 쓴 루프 반복 뒤에만"* feed하라고 요구합니다. ISR에서 feed하면 프로그램 어딘가가 멈춰도 계속 feed되므로 행을 잡지 못합니다. micro-ROS 재연결처럼 오래 걸리는 단계 사이에서도 제어 틱을 계속 돌리도록 했습니다.

**부팅 순서.** ① 릴레이 게이트 LOW(STOCK) ② 워치독 활성화 ③ 두 펄스 라인 모두 정확히 1500 µs. MDDS30은 SW6=0일 때 전원이 들어오는 순간 보이는 펄스를 중심값으로 잡기 때문입니다.

### 상태머신 (dbw.md §10.3)

| 전이 | 조건 |
|---|---|
| → **ESTOP** (모든 상태에서) | E-stop sense LOW 또는 hold-off 중 · RC kill(CH6=KILL) · RC loss(100 ms) · 각도 센서 이상 · Layer B 선택 |
| AUTONOMOUS → ESTOP | 위 조건 + `DbwCommand`가 500 ms 이상 끊김 |
| **ESTOP → MANUAL_RC** (RC arm) | sense HIGH이고 hold-off(1 s) 종료 + RC 정상 + 센서 정상 + **CH6를 KILL→MANUAL로 옮기는 순간** 스틱이 중앙(±10%). hold-off 중의 arm 시도는 무시합니다(대기열에 쌓지 않음) |
| MANUAL_RC → AUTONOMOUS | CH6 MANUAL→AUTO 에지 + 명령 스트림이 살아 있음 |
| AUTONOMOUS → MANUAL_RC | CH6=MANUAL, 또는 스틱을 30% 이상 움직임. 다시 AUTO로 가려면 MANUAL→AUTO 에지가 새로 필요 |

ESTOP에 들어갈 때 출력:

- **모터 전원이 있는 경우**(RC loss, 명령 끊김, RC kill): 스로틀은 즉시 0, 조향은 중앙으로 되돌린 뒤 정확히 1500 µs. 중앙 복귀는 최대 1.5 s입니다.
- **E-stop sense LOW, 센서 이상, Layer B인 경우**: 둘 다 즉시 정확히 1500 µs. 루프와 적분기는 리셋합니다(04-firmware §4.3의 2026-11-10 수정 사항).

### `DbwStatus.faults` 비트

| 비트 | 이름 | 비고 |
|---|---|---|
| 1 | ENCODER | I²C NAK, 자석 이상, 범위 초과, 한 틱에 3° 이상 점프. 200 ms 연속 정상이면 해제 |
| 2 | SETPOINT_STALE | 명령 없음. MANUAL_RC에서는 정보용이라 ESTOP을 일으키지 않음 |
| 4 | AT_LIMIT | 한계에서 0.5° 이내. effort는 중앙 방향만 허용 |
| 8 | STALL | effort ≥ 0.25인데 각속도 < 2°/s, 오차 > 2°가 0.5 s 지속 → effort 0.15로 제한, 중앙 방향만 |
| 16 | RC_LOSS | |
| 32 | OVER_CURRENT | MDDS30은 이 정보를 보내지 않으므로 항상 0 |
| **64** | ESTOP_SENSE | **msg에 없는 펌웨어 정의 비트.** sense LOW 또는 hold-off 중 |
| **128** | LAYER_B | **msg에 없음.** CH5가 하드웨어 MUX를 수신기 직결로 돌린 상태 |
| **256** | WDT_RESET | **msg에 없음.** 직전 리셋이 워치독 때문. 다음 arm 때 해제 |

04-firmware §4.3은 *"E-stop을 `/mitt/dbw/status`에 publish하라"*고 하지만 현재 `DbwStatus.msg`에는 그 비트가 없습니다. `DbwStatus.msg`에 다음 상수 3줄을 추가하기를 권합니다. 상수만 추가하므로 메시지 형식은 바뀌지 않습니다.

```
uint16 FAULT_ESTOP_SENSE=64   # E-stop sense low, or the post-release hold-off is running
uint16 FAULT_LAYER_B=128      # CH5 routes the receiver straight to the driver
uint16 FAULT_WDT_RESET=256    # last reset was the watchdog
```

`FAULT_RC_LOSS` 주석의 "SBUS frame timeout"도 이제 i-BUS가 맞습니다.

---

## 4. 반드시 직접 채워야 하는 값 (`mitt_config.h`)

| 값 | 기본값 | 정하는 방법 |
|---|---|---|
| `kSteerC0Default` / `kSteerDegPerCount` | 2048 / 360/4096 | calibration.md §1의 2점 측정. c0는 zero 서비스로 EEPROM에도 저장됨 |
| `kSteerEffortSign` | +1 | `pwm_effort_check`에서 `2`를 눌러 각도가 늘어나는지 확인 |
| `kDriveEffortSign`, `kDriveTicksSign` | +1 | 정방향으로 굴렸을 때 tick이 증가해야 함. 모터 방향이 틀리면 **부호를 바꾸지 말고 배선을 고칠 것**(07-manual-drive) |
| `kMetersPerTick` | 0.8 m / 36 | 10 m를 굴려 측정(odom.yaml) |
| `kSpeedAtFullEffort` | 2.0 m/s | 바퀴를 띄운 상태에서 effort를 고정하고 측정. 피드포워드에 사용 |
| `kPwmFrameHz` | 50 | Stage 1에서 MDDS30이 따라오는 최대 주기를 측정 |
| `kSteerKp/Ki/Kd` | 2.0/0/0 | P → D → I 순서로 튜닝. 목표: 정상상태 오차 ≤ 1°, 10° 스텝 90% ≤ 400 ms. 못 맞추면 E4 |
| `kMuxSelDirectWhenHigh` | true | Stage 2에서 CH5의 어느 쪽이 수신기 직결인지 확인 |
| `kRcSteerSign`, `kRcThrottleSign` | +1 | `ibus_monitor`로 확인 |

---

## 5. 문서와 다른 점, 그리고 문서에 없어서 제가 정한 것 (팀에서 확정 필요)

1. **micro-ROS 빌드 방식.** dbw.md §9는 미리 컴파일된 `micro_ros_arduino v2.0.8-humble`을 지정합니다. 이 태그가 존재하는 것은 확인했습니다. 하지만 이 라이브러리에는 커스텀 패키지인 `mitt_msgs`가 **들어 있지 않고**, 상류 README도 PlatformIO 지원을 `micro_ros_platformio`로 넘겼다고 적고 있습니다. 그래서 기본 빌드는 `micro_ros_platformio`(humble, 커밋 고정) + `extra_packages/mitt_msgs`로 했습니다.
   **방법 B: 문서대로 micro_ros_arduino 태그를 쓰고 싶다면** 라이브러리를 직접 다시 빌드해야 합니다.
   ```bash
   git clone -b v2.0.8-humble https://github.com/micro-ROS/micro_ros_arduino && cd micro_ros_arduino
   cp -r ~/mrider/ros2_ws/src/mitt_msgs extras/library_generation/extra_packages/
   docker pull microros/micro_ros_static_library_builder:humble
   docker run -it --rm -v $(pwd):/project --env MICROROS_LIBRARY_FOLDER=extras \
       microros/micro_ros_static_library_builder:humble -p teensy4
   ```
   소스 코드는 두 방식 모두에서 컴파일되도록 `#if`로 나눠두었습니다.
2. **QoS는 best-effort.** micro-ROS의 RELIABLE publisher는 `rcl_publish` 안에서 ack를 최대 1000 ms까지 기다립니다. 그동안 200 Hz 루프가 멈추고 워치독(250 ms)이 리셋을 일으킵니다. 그래서 **노트북 쪽 `mitt_hardware`는 `/mitt/dbw/status`를 best-effort(`rclcpp::SensorDataQoS()`)로 구독해야** 합니다. RELIABLE 구독자는 best-effort 발행자와 연결되지 않습니다. `ros2 topic echo`와 `hz`는 자동으로 맞춥니다.
3. **CH6 = KILL / MANUAL / AUTO (3단 SwC).** order-log에는 CH1 조향, CH2 스로틀, CH5 MUX SEL까지만 정해져 있고, arm/mode 채널과 arm 절차는 어디에도 없습니다. 그래서 위 상태머신 표처럼 정했습니다. **FS-i6의 failsafe에서 CH6를 KILL 위치로 반드시 설정하세요.** FlySky 수신기는 링크가 끊겨도 i-BUS 프레임(failsafe 값이나 마지막 값)을 계속 보낼 수 있습니다. 그러면 프레임 타임아웃만으로는 RC loss를 잡지 못합니다. `ibus_monitor`에서 TX를 꺼보고 어느 쪽인지 확인하세요.
4. **릴레이 게이트 정책.** 부팅 시 LOW(STOCK)입니다. 첫 arm에서 HIGH로 올리고, 50 ms 동안 neutral을 유지한 뒤 effort를 냅니다. 소프트웨어 원인의 ESTOP에서는 HIGH를 유지합니다(중앙 복귀를 하려면 필요). E-stop sense가 LOW가 되면 LOW로 내리고, 다음 arm까지 STOCK을 유지합니다.
5. **Layer B 감지 → ESTOP.** CH5가 수신기 직결 쪽이면 Teensy를 ESTOP(neutral)으로 둡니다. Layer B를 끄고 마스터로 돌아왔을 때 Teensy가 예전 명령으로 갑자기 움직이지 않게 하기 위해서입니다. 다시 움직이려면 arm이 필요합니다.
6. **stall 감지.** 현재 빌드에는 모터 축 엔코더가 없어서(dbw.md §2.1) load-side AS5600 각속도로 판단합니다.
7. **RC 타임아웃 100 ms, 워치독 250 ms (RTWDOG/WDT3).** 문서는 "정해서 기록하라"고만 합니다. 행 테스트 결과 옆에 기록하세요.
8. **PID 게인은 아직 ROS 파라미터가 아닙니다.** micro-ROS 기본 설정은 서비스를 1개(`RMW_UXRCE_MAX_SERVICES=1`)만 허용하고, 그 하나를 zero 서비스에 썼습니다. 게인을 런타임에 바꾸려면 custom meta로 서비스 한도를 늘리고 `rclc_parameter` 서버를 붙이면 됩니다(다음 단계).

---

## 6. 검증 상태

| 확인 항목 | 결과 |
|---|---|
| 호스트 단위 테스트 (부팅 안전, arm 규칙, E-stop hold-off, 명령 끊김→중앙 복귀, RC loss 후 재연결, 오버라이드, 센서 이상, 한계 clamp, stall, ramp/cap/역전 금지, Layer B, micros() wrap, i-BUS 파서) | **79 / 79 통과** |
| ARM 크로스컴파일 (`arm-none-eabi-g++` 13.2, Teensy cores, Wire/EEPROM/QuadEncoder/WDT_T4, micro_ros humble 헤더; micro_ros_platformio 방식과 micro_ros_arduino 방식 모두) | 전부 통과, 우리 코드의 경고 0 |
| 링크 (`imxrt1062_t41.ld` + `micro_ros_arduino v2.0.8-humble` `libmicroros.a`) | `mitt_dbw`, `mitt_dbw_hangtest`, `uros_echo`, 벤치 6개 모두 링크 성공 (`mitt_dbw` 약 112 KB text, 약 52 KB RAM) |
| 확인하지 **못한** 것 | 실제 `pio run` (이 작업 환경에서는 PlatformIO 레지스트리에 접근할 수 없었음), 실제 `mitt_msgs` typesupport (스텁으로 링크함), **하드웨어 동작 전부** |

테스트 중에 고친 문제가 하나 있습니다. 36 tick/rev에 100 ms 창이면 속도 해상도가 약 0.22 m/s밖에 되지 않아서, 역전 금지(direction interlock) 판정이 깜빡거렸습니다. 창을 200 ms로 늘리고, 속도가 0.15 m/s 아래로 **200 ms 동안 유지된 뒤에만** 역전을 허용하도록 바꿨습니다. 실차에서는 tick 간격 기반 속도 추정으로 바꾸는 것도 고려해 보세요.

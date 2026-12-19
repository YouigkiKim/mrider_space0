# 개발 환경 설정 가이드 — 새 PC에서 Teensy 펌웨어를 올리기까지

새 PC(Windows + WSL2)에 Teensy 펌웨어 개발 환경을 처음부터 갖추는 순서다.
각 단계마다 **명령**, **확인 방법(기대 출력)**, **왜 필요한가**를 적었다.

- **대상 독자:** 이 저장소의 펌웨어를 처음 빌드·업로드하는 팀원, 새 PC로 옮기는 사람
- **한 번만 한다.** 설치가 끝난 뒤 매일 쓰는 조작(연결, 업로드, 모니터, agent)은
  [Teensy 가이드](01_teensy_guide.md) §7.1에 있다.
- **고정한 버전과 이 PC에서 확인한 버전**은 [펌웨어 개발 문서](../../01_development/01_firmware/01_firmware_development.md) §3에 있다.
  이 문서는 버전 값을 반복하지 않는다.
- **원본:** `docs/build/04-firmware.md` §4.2(PlatformIO, micro-ROS agent), `docs/build/05-software.md` §5.2(ROS 2 패키지)·§5.4(agent).
  원본은 Ubuntu PC를 가정한다. 팀은 Windows + WSL2를 쓰므로 1·2단계(WSL, usbipd)와 6단계(udev 규칙)를 더했다(16절).
  12단계(차량 노트북 장치)는 `docs/build/05-software.md` §5.6(고정 이름)과 `docs/build/07-manual-drive.md` §7.6(F710)을 WSL에 맞춘 것이다.
- **마지막 확인:** 1–11단계 2026-11-27, 브랜치 `firmware/steering`. 12단계 2026-12-20, 브랜치 `ros/joy-direct`
- **경로 표기:** 저장소 안 경로는 저장소 루트 기준이다. `~/uros_ws`, `~/.platformio`처럼 저장소 밖 경로는 공식 문서나
  도구의 기본 설치 위치이며, 그때마다 출처를 적었다.

---

## 0. 전체 그림과 순서

```
Windows 11
 ├─ usbipd-win ─────────── Teensy(·LiDAR·F710) USB를 WSL로 넘겨준다 (2·12단계)
 ├─ VS Code + WSL 확장 ─── 편집기와 터미널                       (3단계)
 └─ WSL2: Ubuntu 22.04                                          (1단계)
     ├─ git, 저장소 ──────── 팀 fork를 clone                      (4단계)
     ├─ PlatformIO ──────── 컴파일·업로드. Teensy 도구는 첫 빌드 때 자동 설치 (5단계)
     ├─ udev 규칙 ───────── 업로드할 권한                          (6단계)
     ├─ ROS 2 Humble ────── 노트북 쪽 ROS                          (8단계)
     ├─ micro-ROS agent ─── 노트북 ↔ Teensy 다리                  (9단계)
     ├─ Docker ──────────── micro-ROS 라이브러리 빌드               (10단계)
     └─ 차량 장치 ───────── LiDAR·F710·고정 이름                    (12단계)
```

| 단계 | 하는 일 | bench 스케치만 쓸 때 | 본 펌웨어(`mitt_dbw`)까지 쓸 때 |
|---|---|---|---|
| 1 | WSL2와 Ubuntu 22.04 | 필요 | 필요 |
| 2 | usbipd-win (Windows) | 필요 | 필요 |
| 3 | VS Code | 권장 | 권장 |
| 4 | 기본 패키지, 저장소, git 설정 | 필요 | 필요 |
| 5 | PlatformIO | 필요 | 필요 |
| 6 | Teensy udev 규칙 | 필요 | 필요 |
| 7 | **확인 1:** bench 스케치 업로드 | **여기까지** | 필요 |
| 8 | ROS 2 Humble | — | 필요 |
| 9 | micro-ROS agent | — | 필요 |
| 10 | Docker, micro-ROS 라이브러리 | — | 필요 |
| 11 | **확인 2:** `uros_echo` + agent | — | **여기까지** |
| 12 | 노트북 장치: LiDAR·F710·고정 이름, `ROS_LOCALHOST_ONLY` | — | 차량 스택이나 조종기 도구를 쓸 때 |
| 13 | 문서 도구 | 문서를 고칠 때 | 문서를 고칠 때 |

- **명령을 어디에 치는지**를 단계마다 적었다.
  - **PowerShell**: Windows 시작 메뉴의 PowerShell. "(관리자)"는 마우스 오른쪽 → 관리자 권한으로 실행.
  - **WSL**: Ubuntu 터미널 또는 VS Code 터미널(프롬프트가 `사용자이름@컴퓨터이름:…$`).

---

## 1. WSL2와 Ubuntu 22.04 (Windows)

**왜:** ROS 2 Humble은 Ubuntu 22.04용으로 배포된다(ROS 2 Humble 설치 문서). 원본 문서의 명령도 모두 Ubuntu 기준이다.

**PowerShell (관리자)**
```powershell
wsl --install -d Ubuntu-22.04
```
- 끝나면 PC를 다시 시작하고, 열리는 Ubuntu 창에서 사용자 이름과 암호를 정한다.

**systemd가 켜져 있는지 확인 (WSL)**
```bash
ps -p 1 -o comm=          # 기대: systemd
```
- `systemd`가 아니면 `/etc/wsl.conf`에 아래 두 줄을 넣고, PowerShell에서 `wsl --shutdown` 뒤 Ubuntu를 다시 연다.
  ```ini
  [boot]
  systemd=true
  ```
- **왜:** 6단계의 udev 규칙은 systemd가 띄우는 `systemd-udevd`가 적용하고, 10단계의 Docker도 systemd 서비스로 돈다.

**확인**

| 명령 | 어디서 | 기대 |
|---|---|---|
| `wsl -l -v` | PowerShell | `Ubuntu-22.04 … VERSION 2` |
| `head -1 /etc/os-release` | WSL | `PRETTY_NAME="Ubuntu 22.04.x LTS"` |

---

## 2. usbipd-win — Teensy를 WSL에 연결 (Windows)

**왜:** WSL은 USB 장치를 직접 보지 못한다. Windows의 usbipd-win이 USB 장치를 WSL로 넘겨준다
(Microsoft Learn "Connect USB devices" 문서). 개념은 [Teensy 가이드](01_teensy_guide.md) §2.2에 있다.

**설치 (PowerShell)**
```powershell
winget install --interactive --exact dorssel.usbipd-win
```
- 기본 설치 위치는 `C:\Program Files\usbipd-win\`이다. WSL에서는 `/mnt/c/Program Files/usbipd-win/usbipd.exe`로 보인다.
- 확인: PowerShell을 새로 열고 `usbipd --version` → 버전이 나오면 된다.

**공유 허용 (bind) — 장치마다 처음 한 번**
1. Teensy를 USB로 꽂는다. 신호 기판에 꽂혀 있으면 로직 전원도 켠다(아래 주의).
2. PowerShell에서 `usbipd list` → `16c0:0483`(USB Serial) 줄의 **BUSID**(예: `2-3`)를 확인한다.
3. **PowerShell (관리자)**: `usbipd bind --busid 2-3`
4. Teensy의 **PROGRAM 버튼**을 눌러 program 모드로 바꾸고, `usbipd list`에 `16c0:0478`이 보이면 같은 방법으로 bind한다.
   - 실행 모드와 program 모드는 USB ID가 달라 **다른 장치로 취급**된다. 둘 다 bind해야 업로드할 때 끊기지 않는다.
   - 업로드하면 Teensy가 실행 모드로 돌아온다.
- **다른 USB 포트에 꽂으면 BUSID가 바뀐다.** 그 번호로 bind부터 다시 한다.

**연결 (attach) — 작업할 때마다 (WSL)**
```bash
"/mnt/c/Program Files/usbipd-win/usbipd.exe" attach --wsl --busid 2-3 --auto-attach
```
- 이 터미널은 **켜 둔 채로** 작업한다. Teensy가 재부팅하거나 program 모드로 바뀔 때마다 다시 붙여 준다.
- 확인: 다른 WSL 터미널에서 `lsusb | grep 16c0` → `16c0:0483 … Teensyduino Serial`.
- 시작할 때 Teensy가 꽂혀 있지 않으면 `--auto-attach`가 바로 끝난다. Teensy가 `usbipd list`에 보일 때 실행한다.

> [!WARNING]
> **신호 기판에 꽂은 Teensy는 USB만으로 켜지지 않는다.** 기판을 만들 때 `VUSB`–`VIN` 패드를 잘랐기 때문이다
> (`docs/build/04-firmware.md` 첫머리의 CAUTION). 로직 전원(UBEC A → `VIN`)을 켠 뒤 USB를 꽂는다.
> 꽂아도 `usbipd list`에 아무것도 안 나오면 고장보다 전원 없음을 먼저 의심한다.

---

## 3. VS Code (Windows, 권장)

**왜:** Windows 쪽 편집기로 WSL 안의 파일을 열고, 같은 창에서 WSL 터미널을 쓴다. [Teensy 가이드](01_teensy_guide.md) §7.1이 이 환경을 가정한다.

1. Windows에 VS Code를 설치하고, 확장(Extensions)에서 Microsoft의 **WSL** 확장을 설치한다.
2. 4단계에서 저장소를 받은 뒤, WSL 터미널의 저장소 폴더에서 `code .`를 실행한다.
3. 확인: 창 왼쪽 아래에 `WSL: Ubuntu-22.04`가 보이고, `` Ctrl+` ``로 연 터미널이 WSL 프롬프트다.

- PlatformIO IDE 확장은 **설치하지 않아도 된다.** 이 저장소는 터미널의 `pio` 명령을 쓴다(5단계).

---

## 4. 기본 패키지, 저장소, git 설정 (WSL)

**기본 패키지**
```bash
sudo apt update
sudo apt install -y git curl build-essential python3-pip python3-venv rsync
```

| 패키지 | 쓰는 곳 |
|---|---|
| `git`, `curl` | 저장소 받기, udev 규칙 내려받기(6단계) |
| `build-essential` | PC 단위 테스트의 `g++`(`firmware/mitt_dbw/test/host/run_host_tests.sh`) |
| `python3-pip`, `python3-venv` | PlatformIO 설치(5단계) |
| `rsync` | micro-ROS 라이브러리 빌드 스크립트(10단계) |

**저장소 받기** — WSL 홈 폴더 아래에 받는다.
```bash
cd ~
git clone https://github.com/YouigkiKim/mrider_space0.git
cd mrider_space0
```
- `/mnt/c/…`(Windows 드라이브) 아래에 받지 않는다. WSL에서 Windows 파일 시스템을 거치면 빌드가 크게 느려지고
  실행 권한이 꼬인다.

**원격 저장소** — `origin` = 팀 저장소, `upstream` = 교수님 저장소(읽기 전용).
```bash
git remote add upstream https://github.com/jrkwon/mrider.git
git remote set-url --push upstream no_push       # 교수님 저장소로 실수로 push하지 않게
git remote -v
```
- 기대 출력: `origin`은 fetch·push 모두 팀 저장소, `upstream`은 fetch가 `jrkwon/mrider`이고 push가 `no_push`.
- 브랜치 규칙은 [펌웨어 개발 문서](../../01_development/01_firmware/01_firmware_development.md) §8에 있다.

**커밋 저자** — GitHub 계정과 같은 이름·이메일로 설정한다.
```bash
git config --global user.name  "GitHub 사용자 이름"
git config --global user.email "GitHub 계정에 등록한 이메일"
git config user.email          # 확인: 위에서 넣은 이메일
```
- **왜:** 이메일이 GitHub 계정과 한 글자라도 다르면 커밋이 내 계정과 연결되지 않는다.
  2026-11-24에 전역 설정의 이메일 오타 때문에 커밋 4개의 저자가 잘못 기록되어, 히스토리를 다시 써야 했다.
- push 인증(GitHub 로그인)은 각자의 GitHub 설정(개인 액세스 토큰 또는 SSH 키)을 따른다.

---

## 5. PlatformIO (WSL)

**왜:** Teensy용 컴파일러, Teensy 코어 라이브러리, 업로더, 시리얼 모니터를 버전을 고정해 받아 주는 빌드 도구다.
개념은 [Teensy 가이드](01_teensy_guide.md) §7.7에 있다.

**설치** (`docs/build/04-firmware.md` §4.2, CI와 같은 방법)
```bash
pip install --user platformio
```
- `pio` 명령은 `~/.local/bin`(pip `--user` 설치 위치)에 생긴다. Ubuntu는 로그인할 때 이 폴더가 있으면
  PATH에 넣으므로(`~/.profile`), **터미널을 새로 열어야** `pio`가 보인다. 그래도 안 보이면 `source ~/.profile`.

**확인**
```bash
pio --version                  # 기대: PlatformIO Core, version 6.x
which -a pio                   # 기대: ~/.local/bin/pio (같은 경로가 두 번 나와도 괜찮다)
```
- `which -a pio`에 **서로 다른 경로**가 나오면 PlatformIO가 두 가지 방법으로 설치된 것이다. 하나를 지운다(16절의 설치 방법 차이 참고).
  같은 경로가 두 번 나오는 것은 PATH에 그 폴더가 두 번 들어 있을 뿐이라 문제없다.

**Teensy 플랫폼은 따로 설치하지 않는다.**
- 각 프로젝트의 `platformio.ini`가 `platform = teensy@6.0.0`으로 버전을 고정해 두었다.
- 첫 `pio run` 때 PlatformIO가 그 버전의 플랫폼, Teensy 코어, ARM 컴파일러를 `~/.platformio/`(PlatformIO 기본 위치)에
  받는다. `lib_deps`에 적힌 라이브러리(워치독 `WDT_T4`, 커밋 고정)도 이때 받는다. 인터넷이 필요하고 처음 한 번은 몇 분 걸린다.
- 업로드는 명령줄 업로더(`upload_protocol = teensy-cli`)를 쓴다. 기본값(`teensy-gui`)은 PJRC의 GUI 프로그램이 필요해 WSL에서 쓸 수 없다
  (`firmware/bench/platformio.ini` 주석).

---

## 6. Teensy udev 규칙 (WSL)

**왜:** 리눅스에서 USB 장치 파일은 기본적으로 root만 쓸 수 있다. 업로더는 Teensy 부트로더(program 모드)에 직접
써야 하므로 권한이 없으면 업로드가 실패한다. PJRC가 이 권한을 여는 규칙 파일(`00-teensy.rules`)을 배포하고,
설치 위치(`/etc/udev/rules.d/`)는 그 파일의 머리 주석에 적혀 있다. 두 `platformio.ini`의 주석도 이 파일을 요구한다.

```bash
curl -fsSL https://www.pjrc.com/teensy/00-teensy.rules | sudo tee /etc/udev/rules.d/00-teensy.rules > /dev/null
sudo udevadm control --reload-rules && sudo udevadm trigger
```

**확인** (Teensy를 2단계처럼 attach한 상태)
```bash
ls -l /dev/ttyACM0             # 기대: crw-rw-rw- … (모두 읽기·쓰기)
```
- `crw-rw----`처럼 다른 사용자 권한이 없으면 규칙이 적용되지 않은 것이다. 1단계의 systemd를 확인하고, Teensy를 다시 꽂는다.
- 차량 노트북에서 쓸 고정 이름(`/dev/mitt_dbw`)은 별도 규칙이다(`docs/build/05-software.md` §5.6). Teensy 시리얼 번호가
  필요하므로 12단계에서 만든다. 1–11단계의 명령은 `/dev/ttyACM0`을 쓴다.

---

## 7. 확인 1 — bench 스케치 올리기

여기까지 되면 `firmware/bench`의 bench 스케치를 모두 쓸 수 있다.

- 이 확인에는 `ibus_monitor`를 쓴다. 핀 15(수신기 입력)를 **읽기만** 하고 출력 핀을 움직이지 않는다.
  그래서 무엇이 배선되어 있든 안전하다.

1. 2단계의 attach 터미널을 켜 둔다.
2. 다른 WSL 터미널에서:
   ```bash
   cd firmware/bench                      # 저장소 루트에서
   pio run -e ibus_monitor -t upload
   ```
   - 처음에는 5단계의 플랫폼 다운로드 때문에 몇 분 걸린다.
   - 마지막에 `[SUCCESS]`가 나오면 성공이다. 첫 시도가 `[FAILED]`면 **같은 명령을 한 번 더** 실행한다
     (program 모드로 바뀌는 순간 WSL 연결이 잠깐 끊긴다. [Teensy 가이드](01_teensy_guide.md) §7.1).
3. 2~3초 뒤 `pio device monitor`
   - 기대 출력: `MRider bench -- i-BUS monitor (Serial3 RX = pin 15, 115200 8N1)`과
     `NO FRAMES YET -- check bind, iBUS servo port, level, ground` 반복.
     수신기가 없거나 송신기가 꺼져 있으면 이것이 정상이다.
   - 끝낼 때는 `Ctrl+C`.

---

## 8. ROS 2 Humble (WSL)

**왜:** 본 펌웨어(`mitt_dbw`)는 시리얼 모니터 대신 ROS 2 토픽으로 노트북과 대화한다.

1. **ROS 2 Humble 공식 설치 문서(Ubuntu, deb 패키지)**의 순서대로 설치한다: <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>
   - 패키지: `ros-humble-desktop`(RViz·rqt 도구 포함)과 `ros-dev-tools`(`colcon`, `rosdep` 등 빌드 도구)
   - 저장소 설정 방법은 공식 문서가 바뀔 수 있으므로 여기에 옮겨 적지 않는다.
2. rosdep 초기화 (처음 한 번):
   ```bash
   sudo rosdep init
   rosdep update
   ```
3. 시뮬레이터(Gazebo)·내비게이션 패키지는 펌웨어에는 필요 없다. 필요하면 `docs/build/05-software.md` §5.2–5.3을 따른다.

**확인**
```bash
source /opt/ros/humble/setup.bash
printenv ROS_DISTRO            # 기대: humble
which colcon rosdep            # 기대: /usr/bin/colcon, /usr/bin/rosdep
```
- `source /opt/ros/humble/setup.bash`는 **새 터미널마다** 필요하다([Teensy 가이드](01_teensy_guide.md) §7.7).

---

## 9. micro-ROS agent (WSL)

**왜:** Teensy의 micro-ROS는 혼자서 ROS 2 네트워크에 참여하지 못하고, 노트북의 agent가 USB 시리얼 너머의 Teensy를
ROS 2에 이어 준다. agent는 Humble apt 저장소에 없어서 **소스로 빌드**한다(`docs/build/05-software.md` §5.4).

원본 명령 그대로 (`docs/build/04-firmware.md` §4.2). 설치 위치 `~/uros_ws`는 원본이 정한 위치다.
```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/uros_ws/src && cd ~/uros_ws
git clone -b humble https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep install --from-paths src --ignore-src -y
colcon build && source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh && source install/local_setup.bash
```

**확인**
```bash
source /opt/ros/humble/setup.bash && source ~/uros_ws/install/local_setup.bash
ros2 pkg prefix micro_ros_agent        # 기대: …/uros_ws/install/micro_ros_agent
git -C ~/uros_ws/src/micro_ros_setup log --oneline -1   # 빌드한 커밋. 개발 문서 §3과 비교
```

---

## 10. Docker와 micro-ROS 라이브러리 (WSL)

**왜:** 펌웨어가 쓰는 micro-ROS 라이브러리 배포본(`micro_ros_arduino v2.0.8-humble`)에는 우리 메시지(`mitt_msgs`)가 없다.
그래서 공식 Docker 빌더로 `mitt_msgs`를 넣어 다시 빌드한다. 결과물(`firmware/mitt_dbw/lib/`)은 빌드 산출물이라 git에
없으므로 **PC마다 한 번** 만든다. 결정 이유는 [펌웨어 개발 문서](../../01_development/01_firmware/01_firmware_development.md) §3에 있다.

**Docker 설치** (Ubuntu의 `docker.io` 패키지. Docker Desktop은 필요 없다)
```bash
sudo apt install -y docker.io
sudo usermod -aG docker $USER          # sudo 없이 docker를 쓰도록 docker 그룹에 추가
```
- 그룹 추가는 **다시 로그인해야** 적용된다. PowerShell에서 `wsl --shutdown` 뒤 Ubuntu를 다시 연다.
- 확인: `docker run --rm hello-world` → `Hello from Docker!`

**라이브러리 빌드** (인터넷 필요, 약 5분)
```bash
cd firmware/mitt_dbw                   # 저장소 루트에서
./scripts/build_microros_lib.sh
cat lib/micro_ros_arduino/BUILD_INFO.txt
```
- 기대: 첫 줄이 `micro_ros_arduino v2.0.8-humble @ 8d527c4…, target teensy4`. 나머지 줄에 빌더 이미지, 넣은 `mitt_msgs`의 커밋이 기록된다.
- **다시 빌드할 때:** `ros2_ws/src/mitt_msgs`나 `firmware/mitt_dbw/microros/colcon.meta`가 바뀌었을 때. 메시지를 바꾸면
  노트북 쪽 `colcon build`도 함께 다시 한다(11단계 (1)).

---

## 11. 확인 2 — 노트북과 Teensy가 ROS 2로 대화하는가

여기까지 되면 본 펌웨어(`mitt_dbw`)를 다룰 수 있다. 이 확인은 `uros_echo`를 쓴다.
`uros_echo`는 **핀을 하나도 쓰지 않는** 통신 시험 펌웨어로, "도구·agent·메시지 빌드 문제"와 "DBW 펌웨어 문제"를
나누어 본다(`firmware/mitt_dbw/src/uros_echo.cpp` 머리 주석).

**(1) 노트북 쪽 `mitt_msgs`** (저장소 루트에서)
```bash
cd ros2_ws && source /opt/ros/humble/setup.bash && colcon build --packages-select mitt_msgs
```
- 기대: `Summary: 1 package finished`

**(2) PC 단위 테스트** (Teensy 불필요)
```bash
cd firmware/mitt_dbw && ./test/host/run_host_tests.sh
```
- 기대: `N passed, 0 failed`

**(3) `uros_echo` + agent**
1. 시리얼 모니터가 켜져 있으면 끈다. 포트는 한 번에 한 프로그램만 쓸 수 있다.
2. 업로드 (`firmware/mitt_dbw`에서): `pio run -e uros_echo -t upload` (첫 시도가 실패하면 한 번 더)
3. **터미널 A — agent** (켜 둔다)
   ```bash
   source /opt/ros/humble/setup.bash && source ~/uros_ws/install/local_setup.bash
   ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
   ```
   - 기대: `session established`
4. **터미널 B — 확인** (저장소 루트에서)
   ```bash
   source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash
   ros2 topic hz /mitt/dbw/status
   ```
   - 기대: 약 50 Hz
5. 끝나면 agent를 `Ctrl+C`로 끈다. 다음에 업로드할 때 포트를 비워 두기 위해서다.

다음은 [Teensy 가이드](01_teensy_guide.md) §7.3(Stage 0)부터 단계별로 진행한다.

---

## 12. 노트북 장치 — LiDAR·조종기·고정 이름 (차량 스택, WSL)

차량 스택(LiDAR, F710 조종기, `/dev/mitt_*` 고정 이름)을 이 노트북에서 쓸 때 한다. 펌웨어만 다룰 때는 필요 없다.
[조종기 직접 제어 가이드](07_joy_direct_guide.md)가 이 단계를 전제로 한다.

- **확인한 환경:** 2026-12-20, WSL 커널 `6.6.87.2-microsoft-standard-WSL2`, 2호차 Teensy.
- 막혔던 과정(진단과 원인)은 [조종기 직접 제어 개발 기록](../../01_development/01_firmware/09_joy_direct_development.md) §6.1에 있다.
- 순서: 12.1–12.4는 **처음 한 번**, 12.5–12.6은 **작업할 때마다**, 12.7은 LiDAR가 느릴 때.

### 12.1 장치 확인과 공유 (PowerShell)

`usbipd list`에서 장치를 찾는다. BUSID는 꽂은 포트마다 다르다(2단계). 아래 BUSID는 이 PC의 예다.

| 장치 | VID:PID | `usbipd list`의 이름 | BUSID 예 |
|---|---|---|---|
| Teensy 4.1 | `16c0:0483` | USB 직렬 장치, USB Serial | `2-2` |
| LiDAR (USB 변환 칩 CP2102) | `10c4:ea60` | CP2102 USB to UART Bridge Controller | `4-4` |
| F710 동글, 뒷면 스위치 X | `046d:c21f` | Windows용 Xbox 360 컨트롤러 | `4-3` |
| F710 동글, 스위치 D, 패드 연결 전 | `046d:c22f` | USB 입력 장치 | `4-3` |
| F710 동글, 스위치 D, 패드 연결 후 | `046d:c219` | USB 입력 장치 | `4-3` |

- **LiDAR 공유 (관리자 PowerShell, 처음 한 번):** `usbipd bind --busid 4-4`
- Teensy는 2단계에서 이미 공유했다. F710은 12.2를 따른다.
- 이 PC의 usbipd는 `Unknown USB filter 'nxusbf' … 'bind --force' may be required` 경고를 냈다.
  LiDAR는 이 경고가 있어도 일반 `bind`로 공유됐다.

### 12.2 F710을 D 모드로 (처음 한 번)

**왜 X가 아니라 D인가**
- 스위치 X(XInput)에서는 Windows가 동글을 "Windows용 Xbox 360 컨트롤러"로 잡는다. 공유(bind)해도 attach가
  `Device busy (exported)`로 실패했다. Steam과 Xbox 위젯을 꺼도 같았다.
- 붙는다 해도 이 WSL 커널은 `CONFIG_INPUT_JOYSTICK`이 꺼져 있다. X 모드 패드를 읽는 리눅스 드라이버(`xpad`)가 이 설정 아래에 있어서 읽을 수 없다.
- 스위치 D(DirectInput)에서는 패드가 일반 USB HID 게임패드로 보여, 리눅스 기본 드라이버 `hid-generic`으로 읽을 수 있다(12.3).
- **대가:** 축 배치가 X와 다르다. 축 표는 [조종기 직접 제어 가이드](07_joy_direct_guide.md) §4에 있다.
  정식 teleop(`ros2 launch mitt_control teleop.launch.py`)은 X 모드 기준이라 D 모드에서는 `axis_angular:=2`가 필요하다.

**방법**
1. 패드 뒷면 스위치를 **D**로 둔다. 동글이 `046d:c22f`로 다시 잡히고, 패드가 연결되면 `046d:c219`가 된다.
2. **관리자 PowerShell:** X 모드 때 걸어 둔 공유가 남아 있으면 지우고, D 모드 장치를 `--force`로 공유한다.
   GUID는 `usbipd list` 아래쪽 `Persisted:` 목록에서 `Windows용 Xbox 360 컨트롤러` 줄의 값이다.
   ```powershell
   usbipd unbind --guid <Persisted에 남은 Xbox 360 컨트롤러의 GUID>
   usbipd bind --force --busid 4-3
   ```
3. 확인: `usbipd list`에서 그 BUSID의 상태가 `Shared (forced)`다. 패드가 연결되어 `c219`로 바뀐 뒤에도 공유가 유지됐다.

- X 모드 공유를 지우지 않고 D 모드로 attach하면 `Device is not shared`가 나왔다.
- D 모드에서 `--force` 없이 `bind`해도 되는지는 확인하지 않았다.

### 12.3 F710을 읽게 하는 HID 설정 (WSL, 처음 한 번)

**왜:**
- D 모드 패드를 붙이면 커널은 Logitech 전용 드라이버 `hid_logitech`에 맡긴다. 이 커널에서는 그 초기화가 실패하고
  (dmesg `logitech: probe of 0003:046D:C219.… failed with error -1`), `/dev/input`이 생기지 않는다.
  이 커널에 `CONFIG_LOGITECH_FF`(Logitech 진동)가 빠져 있는 것이 원인으로 추정되지만 확인하지는 않았다.
- `hid_logitech`를 막아도 HID 코어가 이 장치를 "전용 드라이버 몫"으로 표시해 두어서 `hid-generic`이 맡지 않는다.
  그래서 그 표시를 무시하게 한다(`ignore_special_drivers`).

```bash
# hid_logitech를 막고, HID 코어가 전용 드라이버 표시를 무시하게 한다 (부팅 때 읽는 설정 파일)
printf 'blacklist hid_logitech\noptions hid ignore_special_drivers=1\n' \
  | sudo tee /etc/modprobe.d/mrider-no-hid-logitech.conf
sudo rmmod hid_logitech 2>/dev/null || true
# 지금 바로 적용 (이 파일은 root만 읽고 쓴다)
echo 1 | sudo tee /sys/module/hid/parameters/ignore_special_drivers
```

- `wsl --shutdown` 뒤에도 설정 파일의 `options`가 적용되는지는 **확인하지 않았다.** 다시 열었을 때 12.5에서
  `/dev/input`이 안 생기면 `sudo cat /sys/module/hid/parameters/ignore_special_drivers`를 보고, 1이 아니면 마지막 줄을 다시 실행한다.

### 12.4 udev 규칙 — 고정 이름과 권한 (WSL, 처음 한 번)

**왜:**
- `/dev/ttyACM0`, `/dev/ttyUSB0`의 번호는 꽂는 순서에 따라 바뀐다. 차량 launch(`ros2_ws/src/mitt_bringup/launch/real.launch.py`)는
  `/dev/mitt_dbw`와 `/dev/mitt_lidar`를 기본값으로 쓴다(`docs/build/05-software.md` §5.6).
- 조종기의 `/dev/input/event*`는 기본으로 `input` 그룹만 읽을 수 있다. 조종기 노드가 그 그룹 없이 읽도록 권한을 연다.

1. Teensy 시리얼 번호를 읽는다(Teensy를 attach한 상태, 원본 §5.6과 같은 명령).
   ```bash
   udevadm info -a -n /dev/ttyACM0 | grep -E "idVendor|idProduct|serial" | head
   ```
   - `ATTRS{idVendor}=="16c0"` 근처의 `ATTRS{serial}`이 그 Teensy의 번호다. 2호차 Teensy는 `20542640`이었다.
2. 규칙 파일을 쓴다. 시리얼 번호는 자기 차의 값으로 바꾼다.
   ```bash
   sudo tee /etc/udev/rules.d/99-mrider.rules > /dev/null <<'EOF'
   # Teensy 4.1, vehicle 2 (serial from udevadm info)
   SUBSYSTEM=="tty", ATTRS{idVendor}=="16c0", ATTRS{serial}=="20542640", SYMLINK+="mitt_dbw"
   # LiDAR (CP2102 10c4:ea60). Serial reads "0001", so VID/PID only.
   SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="mitt_lidar", MODE="0666"
   # F710 gamepad, DirectInput mode: readable by the joy node without the input group
   SUBSYSTEM=="input", KERNEL=="event*", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="c219", MODE="0666"
   EOF
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ls -l /dev/mitt_dbw /dev/mitt_lidar     # 기대: -> ttyACM0, -> ttyUSB0
   ```
   - 이 파일은 [라이다·카메라 가이드](../05_sensors/01_lidar_camera_guide.md) §2가 만드는 같은 이름의 파일(LiDAR 줄만)을 덮어쓴다. LiDAR 줄은 같다.
3. 조종기 권한 줄은 `event*`가 새로 생길 때 적용된다. 조종기를 detach → attach한다(12.5).

> [!WARNING]
> 원본 §5.6의 CAUTION대로 `/dev/mitt_dbw`(Teensy)는 허브가 아니라 노트북 포트에 직접 꽂는다. 이 선이 끊기면 조향 명령이 끊겨
> 차가 `ESTOP`으로 떨어진다.

### 12.5 붙이기와 확인 (WSL, 작업할 때마다)

```bash
USBIPD="/mnt/c/Program Files/usbipd-win/usbipd.exe"
"$USBIPD" attach --wsl --busid 4-4      # LiDAR
"$USBIPD" attach --wsl --busid 4-3      # F710 동글
```
- Teensy는 2단계의 `--auto-attach` 터미널로 붙인다.

**F710 드라이버가 비어 있으면** (`/dev/input`이 없음) 12.3을 한 뒤 패드를 `hid-generic`에 직접 연결한다.
```bash
for d in /sys/bus/hid/devices/*:046D:C219.*; do
  [ -e "$d" ] || continue
  [ -e "$d/driver" ] || basename "$d" | sudo tee /sys/bus/hid/drivers/hid-generic/bind
done
```

**확인**

| 명령 | 기대 |
|---|---|
| `lsusb` | `16c0:0483`(Teensy), `10c4:ea60`(LiDAR), `046d:c219 … F710 Gamepad [DirectInput Mode]` |
| `ls -l /dev/mitt_dbw /dev/mitt_lidar` | `-> ttyACM0`, `-> ttyUSB0` |
| `ls -l /dev/input/` | `event0` 등, `crw-rw-rw- … root input` |
| `ros2 run joy joy_node` (12.6의 설정 뒤) | `Opened joystick: Logitech Cordless RumblePad 2.  deadzone: 0.050000` |
| 다른 터미널에서 `ros2 topic echo /joy` | 스틱을 움직이면 `axes`가 바뀐다 |

- **스틱 축 4개가 모두 1.0으로 멈춰 있으면** 패드 가운데의 Logitech 버튼을 누른다. 이 PC에서는 처음에 축이 모두 1.0이었고
  (LB 누름은 보고됨), Logitech 버튼을 누른 뒤 0이 됐다. 패드가 깨어 있지 않았던 것으로 추정하지만 원인은 확인하지 않았다.

### 12.6 `ROS_LOCALHOST_ONLY=0` (차량 스택 터미널마다)

**왜:**
- `ros2_ws/setup_env.sh`는 `ROS_LOCALHOST_ONLY=1`을 켠다(86행). 수업 네트워크에서 시뮬레이터 트래픽이 PC 밖으로 나가지 않게 하는
  설정이다(같은 파일 4a절).
- 2026-12-20 이 PC에서 micro-ROS agent, `joy_node`, `joy_direct`를 모두 이 설정(=1)으로 띄웠다.
  - =1인 셸에서는 두 조종기 노드만 보이고 Teensy 노드(`/mitt_dbw`)는 보이지 않았다.
  - =0인 셸에서는 `/mitt_dbw`만 보였다.
  - 그래서 `joy_direct`는 `/mitt/dbw/status`를 받지 못해 규칙대로 정지만 보냈다(로그 끝 `status --`).
- 원본 `setup_env.sh`는 "차량에서도 1을 유지한다"(134행)고 적었지만, 이 PC에서는 0이어야 Teensy가 보였다.
- 차량끼리는 도메인으로 나뉜다: `MITT_VEHICLE=N` → `ROS_DOMAIN_ID=10+N`(2호차 = 12, `setup_env.sh` 5절).

```bash
cd ros2_ws && MITT_VEHICLE=2 source setup_env.sh
export ROS_LOCALHOST_ONLY=0
ros2 node list        # 기대: agent가 돌고 있으면 /mitt_dbw가 보인다
```
- Teensy 토픽을 봐야 하는 **모든 터미널**(조종기 노드, `ros2 topic`·`ros2 node` 확인)에서 쓴다.
  agent는 =1로 띄워도 =0인 셸에서만 보였다(위 관찰). agent 터미널의 값이 결과를 바꾸는지는 확인하지 않았다.
- =0이면 ROS 통신이 PC 밖 네트워크로도 나간다(`setup_env.sh` 4a절의 실측 주석). 같은 도메인을 쓰는 다른 PC와 섞이지 않게 차량 번호를 지킨다.

### 12.7 LiDAR가 느릴 때 (약 1 Hz)

- **증상:** 이 PC에서 처음 붙였을 때 `/scan`이 약 1 Hz였다(15 s에 13개). 포트를 열면 `Input/output error`가 나고,
  dmesg에 `cp210x_open - Unable to enable UART`가 있었다.
- **해결:** LiDAR를 다시 붙인다(`USBIPD`는 12.5에서 정한 변수).
  ```bash
  "$USBIPD" detach --busid 4-4
  "$USBIPD" attach --wsl --busid 4-4
  ```
  다시 붙인 뒤 15 s에 174개(11.6 Hz)가 들어왔고, 드라이버 로그는
  `current scan mode: Express, sample rate: 4 Khz, max_distance: 16.0 m, scan frequency:10.0 Hz`였다.
- 이 LiDAR(펌웨어 1.20, 하드웨어 Rev 2)에 `scan_mode:=Standard`를 주면 ``scan mode `Standard' is not supported by lidar``로 시작하지 않는다.
  `scan_mode`를 지정하지 않으면 Express로 돈다.
- 드라이버 소스 빌드(apt 드라이버 대신 커밋을 고정한 `rplidar_ros`)와 띄우는 방법은
  [라이다·카메라 가이드](../05_sensors/01_lidar_camera_guide.md) §3·§4에 있다. 여기서 반복하지 않는다.

---

## 13. 문서 도구 (선택, WSL)

`docs/` 아래 문서를 고쳐 push하기 전에 검사한다(`CLAUDE.md`).
```bash
pip install --user -r requirements-docs.txt
bash scripts/check_docs.sh             # mkdocs --strict, 깨진 앵커, 그림 최신 여부 등
```

---

## 14. 버전 기록

설치를 마치면 실제로 받은 버전을 확인한다. 고정 버전이 바뀌었으면
[펌웨어 개발 문서](../../01_development/01_firmware/01_firmware_development.md) §3의 표를 함께 고쳐 커밋한다
(`docs/design/software.md` §6.3, `docs/build/04-firmware.md` §4.2).

| 무엇 | 명령 | 어디서 |
|---|---|---|
| usbipd-win | `usbipd --version` | PowerShell |
| PlatformIO, Teensy 플랫폼 | `pio --version`, `cd firmware/mitt_dbw && pio pkg list` | WSL |
| Docker | `docker --version` | WSL |
| micro-ROS 라이브러리 | `cat firmware/mitt_dbw/lib/micro_ros_arduino/BUILD_INFO.txt` | WSL |
| micro-ROS agent | `git -C ~/uros_ws/src/micro_ros_setup log --oneline -1` | WSL |
| ROS 2 | `dpkg -l ros-humble-desktop` | WSL |

---

## 15. 막혔을 때 (설치 단계)

매일 작업 중에 생기는 문제(첫 업로드 실패, 재부팅 반복 등)는 [Teensy 가이드](01_teensy_guide.md) §7.1 (6)에 있다.
조종기 도구를 실행할 때의 문제는 [조종기 직접 제어 가이드](07_joy_direct_guide.md) §7에 있다.

| 증상 | 원인 | 해결 |
|---|---|---|
| `pio: command not found` | 설치 직후라 `~/.local/bin`이 아직 PATH에 없음 | 터미널을 새로 연다(또는 `source ~/.profile`) |
| `usbipd list`에 Teensy가 없음 | 전원 없음(`VUSB`–`VIN` 절단), 데이터선이 아닌 충전 전용 케이블 | 로직 전원을 켠다. 업로드가 되던 케이블로 바꾼다 |
| attach할 때 장치가 공유되지 않았다는 오류 | bind를 안 함 | 2단계 bind (관리자 PowerShell). 포트를 바꿨으면 새 BUSID로 |
| attach가 `no device with busid`로 바로 끝남 | 시작할 때 Teensy가 꽂혀 있지 않음 | Teensy가 `usbipd list`에 보일 때 다시 실행 |
| 업로드가 권한 오류(`Permission denied`, 장치를 열 수 없음)로 실패 | udev 규칙이 없거나 적용 안 됨 | 6단계. systemd 확인(1단계) 후 Teensy를 다시 꽂는다 |
| `pio run`이 플랫폼을 받다가 실패 | 인터넷 연결 | 연결을 확인하고 다시 실행 |
| `micro_ros_arduino.h: No such file or directory` | micro-ROS 라이브러리를 아직 안 만듦 | 10단계 |
| `docker not usable: is your user in the docker group?` | 그룹 추가가 아직 적용 안 됨 | `wsl --shutdown` 뒤 다시 열기 |
| `rosdep install`이 초기화되지 않았다고 실패 | rosdep 초기화 안 함 | 8단계 2번 |
| `Package 'micro_ros_agent' not found` | agent 설정을 source하지 않음 | `source ~/uros_ws/install/local_setup.bash` |
| agent는 연결됐는데 `/mitt/dbw/status`를 못 읽음 | 확인 터미널이 `mitt_msgs`를 모름 | `source ros2_ws/install/setup.bash` (11단계 (1)을 먼저) |
| F710 attach가 `Device busy (exported)` | 스위치 X라 Windows Xbox 드라이버가 잡고 있음 | 12.2 (D 모드, `bind --force`) |
| D 모드로 바꾼 뒤 attach가 `Device is not shared` | 공유가 X 모드 장치(GUID)에 남아 있음 | 12.2 (`unbind --guid` 뒤 `bind --force`) |
| F710을 붙였는데 `/dev/input`이 없음, dmesg `probe … failed with error -1` | `hid_logitech` 초기화 실패, `hid-generic`이 맡지 않음 | 12.3, 12.5의 bind |
| `/dev/mitt_dbw`·`/dev/mitt_lidar`가 없음 | udev 규칙 없음, Teensy 시리얼 번호가 다름 | 12.4 (`udevadm info`로 번호 확인) |
| `/joy`의 스틱 축 4개가 모두 1.0 | 패드가 깨어 있지 않음(추정) | Logitech 버튼을 누른다 (12.5) |
| `ros2 node list`에 `/mitt_dbw`가 없음, `joy_direct` 로그 끝이 `status --` | 이 터미널이 `ROS_LOCALHOST_ONLY=1` | 12.6 |
| LiDAR `/scan`이 약 1 Hz, dmesg `Unable to enable UART` | USB 변환 칩(CP2102) 이상 상태(추정) | 12.7 (detach → attach) |
| LiDAR ``scan mode `Standard' is not supported by lidar`` | 이 LiDAR는 Standard 모드를 지원하지 않음 | `scan_mode`를 지정하지 않는다 (12.7) |

---

## 16. 원본과 다른 점

| 항목 | 원본 | 이 문서 | 이유 |
|---|---|---|---|
| 운영체제 | Ubuntu PC 가정 | Windows + WSL2 (1·2단계 추가) | 팀 노트북이 Windows다. WSL은 USB를 직접 못 봐서 usbipd-win이 필요하다 |
| Teensy udev 규칙 | 없음. `05-software.md` §5.6은 고정 이름(`/dev/mitt_dbw`) 규칙만 | PJRC `00-teensy.rules` 추가 (6단계) | 명령줄 업로더(`teensy-cli`)가 부트로더에 쓰려면 필요하다. 두 `platformio.ini` 주석이 요구한다 |
| PlatformIO 설치 | `pip install --user platformio` | 같음 | — 다만 개발 문서 §3의 PC는 PlatformIO 공식 설치 스크립트(`get-platformio.py`)로 설치해 `~/.platformio/penv`에 있고, `~/.local/bin`에 링크가 있다. 어느 쪽이든 `pio`가 `~/.local/bin`에서 실행되면 같다. 두 가지를 함께 설치하지는 않는다 |
| micro-ROS 라이브러리 | 배포본 `micro_ros_arduino v2.0.8-humble` | 같은 버전을 Docker로 `mitt_msgs`를 넣어 다시 빌드 (10단계) | 배포본에 우리 메시지가 없다. 결정 기록은 개발 문서 §3, §7 |
| F710 뒷면 스위치 | `07-manual-drive.md` §7.6: X | D (12.2) | WSL에서 X 모드는 attach가 안 되고, 붙여도 읽을 드라이버가 없다. 축 배치가 달라 teleop은 `axis_angular:=2` |
| 고정 이름 udev 규칙 | `05-software.md` §5.6: Teensy·LiDAR 이름만 | LiDAR `MODE="0666"`, F710 `event*` 권한 줄 추가 (12.4) | LiDAR 드라이버와 조종기 노드를 `dialout`·`input` 그룹 없이 쓴다 |
| `ROS_LOCALHOST_ONLY` | `ros2_ws/setup_env.sh`: 1, 차량에서도 1 (86·134행) | 차량 스택 터미널에서 0 (12.6) | 1이면 이 PC에서 Teensy 노드(`/mitt_dbw`)가 보이지 않았다 |

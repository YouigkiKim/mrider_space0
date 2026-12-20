# 차량 2 수용 관문: 남은 실험과 기록표

차에서 이 문서를 위에서부터 따라 하며 관문을 채운다. 실험마다 **bag을 남기고**, 바로 아래 분석 명령을 돌려 숫자를 표에 적는다.

- 관문 출처: 공지 [§6](../../course/announcements/2026-12-21-final-demo.md#6-evidence-to-bring), [Week 14](../../course/weeks/w14.md#the-acceptance-gates)
  (`docs/design/software.md` §8). 관문마다 **수치, 시행 횟수, 절차, 조건, 원시 데이터 위치**를 적는다.
  **못 재면 빈칸이 아니라 "미측정 — 이유"**를 적는다(공지 §3, "A blank is not").
- 분석 도구: [`tools/gate_tools.py`](tools/gate_tools.py). bag을 바로 읽어 관문 판정까지 출력한다.
- 마감: **월 12/21 13:00**. 채운 숫자는 보고서 `docs/course/reports/vehicle2.md` §3에 옮긴다.

## 0. 지금 상태 (2026-12-20 밤)

| # | 관문 | 기준 | 지금 | 남은 실험 |
|---|---|---|---|---|
| 1 | `colcon build && colcon test` | clean, 린터 아닌 테스트 | ⚠️ 린터 아닌 테스트 99개 통과, 린터 59개 실패 | 없음 (제출 커밋에서 한 번 더) |
| 2 | `/mitt/dbw/status` 주기 | ≥ 50 Hz | ✅ 211 Hz (bag 12-20, 펌웨어 `5475088`) | 없음 (C-5에서 같이 확인) |
| 3 | USB 끊김 | 30분 이상 0회 | ❌ 4분 bag 두 개에서 0.25 s 넘는 끊김 6·7회 | **C-5** |
| 4 | F710 → 바퀴 움직임 지연 | p95 ≤ 100 ms | ❌ 미측정 (bag에 `/joy` 없음) | **C-3** |
| 5 | 같은 launch, sim과 실차 | 플러그인만 다름 | ⚠️ 트윈 쪽만 | **C-4** |
| 6 | 트윈 대 실차 | 조향 범위·속도 제한·휠베이스·지연 10% | ⚠️ 휠베이스·속도 제한 통과, 안쪽 조향 −24%, 지연 295 ms 대 20 ms | 선택 **C-7** (각도계) |
| 7 | 오도메트리 20 m 직선 | ≤ 2% | ❌ 미측정, `meters_per_tick`도 임시값 | **C-1 → C-2** |
| 8 | 20 m 8자 뒤 heading | ≤ 5° | ❌ 미측정. 차량 2는 20 m 8자를 못 돎(회전반경) | 선택 **C-8** |
| 9 | SLAM 고리 | ≥ 30 m, 닫힘 | ❌ 1층 로비 3회 실패, 지하 지도는 고리 없음 | 선택 **C-6** |
| 10 | 같은 벽 | ≤ 10 cm | ❌ 실차 미측정 | 선택 **C-6** |
| 11 | 지도가 수정 없이 Nav2에 로드 | — | ✅ 지하 지도로 AMCL + Nav2 도달 | 없음 |

**권장 순서 (약 1시간):** 준비 → C-5 시작(30분 동안 켜 둠) → C-4 → C-3 → C-1 → C-2 → (시간 되면 C-6, C-7, C-8)

## 준비 (모든 실험 공통, 5분)

```bash
cd <repo> && MITT_VEHICLE=2 source ros2_ws/setup_env.sh
export ROS_LOCALHOST_ONLY=0
T=docs/03_validation/07_acceptance_gates/tools/gate_tools.py
mkdir -p ~/gate_bags && cd ~/gate_bags
git -C <repo> rev-parse --short HEAD        # → 표의 "ROS 커밋"
```

- **펌웨어 커밋**을 적는다(Teensy에 올린 브랜치의 `git rev-parse --short HEAD`, 또는 업로드 기록).
- bag 이름은 `gate<번호>_<내용>_<시각>`으로 한다. 끝나면 bag을 노트북 밖에 복사한다(공지 §4 Teardown).
- 차 스택: `ros2_ws/tools/real_car/mitt_real.sh up` (또는 팀이 쓰는 방식).
- **분석 명령은 bag 기록을 Ctrl-C로 끝낸 뒤** 돌린다.

---

## C-1. 바퀴 거리 보정 (rollout) → `meters_per_tick` (10분)

관문 7의 전제다. 지금 `config/calibration/odom.yaml`은 `source: placeholder`다(0.643 m ÷ 36 틱).

1. 바닥에 줄자로 **10.00 m** 직선을 표시한다. 차 뒤축을 출발선에 맞춘다.
2. 차를 **E-stop 누른 상태로 손으로** 직선을 따라 끝선까지 민다(모터 안 씀, 구동 엔코더만 센다).
3. 3번 반복한다.

```bash
ros2 bag record -s sqlite3 -o gate7_rollout_1 /mitt/dbw/status      # 밀기 전에 시작, 끝선에서 Ctrl-C
python3 $T rollout gate7_rollout_1 --length 10.0
```

| 회 | Δticks | meters_per_tick | bag |
|---|---|---|---|
| 1 | | | |
| 2 | | | |
| 3 | | | |
| **평균** | | | |

- 평균을 `config/calibration/odom.yaml`의 `meters_per_tick`에 쓰고 `source: rollout`, `runs: [...]`를 채운다
  (`docs/design/calibration.md` §2.1). 스택을 다시 띄워야 반영된다.
- 참고: 오늘 bag에서 실차는 순 이동 약 35 m에 1,916틱을 셌다. 지금 값(0.0179)과 크게 다르면 엔코더 배율을 의심한다.

## C-2. 오도메트리 20 m 직선 → 관문 7 (10분)

C-1의 값을 반영해 스택을 다시 띄운 뒤에 한다.

1. 지하 복도(약 22 m)에 줄자로 **20.00 m** 직선과 출발선을 표시한다.
2. 뒤축 중심을 출발선 위에 두고, 차를 직선 방향으로 맞춘다.
3. bag을 시작하고 **게임패드로 걸음 속도로 직진**한다. 끝선 근처에서 멈춘다.
4. 줄자로 **실제로 간 거리(출발 방향으로)**와 **옆으로 벗어난 거리(왼쪽 +)**를 잰다.
5. 3번 반복한다.

```bash
ros2 bag record -s sqlite3 -o gate7_straight_1 /odometry/filtered /mitt/dbw/status /imu/data
python3 $T straight gate7_straight_1 --length <줄자 거리> --lateral <옆 거리>
```

| 회 | 줄자 거리 / 옆 | 오도메트리 거리 / 옆 | 끝 위치 오차 | % | bag |
|---|---|---|---|---|---|
| 1 | | | | | |
| 2 | | | | | |
| 3 | | | | | |

판정: 세 번 모두 ≤ 2%면 통과. 평균과 최대를 함께 적는다.

## C-3. F710 → 바퀴 움직임 지연 → 관문 4 (5분)

1. **바퀴를 띄운다.** 스택을 teleop으로 띄운다(MANUAL에서 게임패드가 명령하는 상태).
2. bag을 시작한다.
3. LB(enable)를 누른 채 **구동 스틱을 가만히 두었다가 툭 미는 것**을 10번 이상 한다(사이에 1초 이상 쉰다).
4. 같은 방법으로 조향 스틱도 10번 한다.

```bash
ros2 bag record -s sqlite3 -o gate4_joy_1 /joy /cmd_vel_joy /cmd_vel /mitt/dbw/command /mitt/dbw/status
python3 $T joy gate4_joy_1                       # 축이 다르면 --linear 1 --angular 2 --enable 4
```

| 축 | 스틱 동작 수 | 움직임 있음 | 지연 중앙값 | p95 | bag |
|---|---|---|---|---|---|
| 구동 (관문) | | | | | |
| 조향 (참고) | | | | | |

- 지연 = 스틱이 바뀐 순간(노트북 수신)부터 엔코더가 2틱 움직이거나 바퀴 속도 > 0.05 m/s가 될 때까지.
- 참고: 자율주행 bag의 명령 → 조향 지연은 중앙값 295 ms였다(`../04_simulation/08_bag_vs_twin.md`).
  관문 100 ms에 못 미칠 가능성이 크다. 그래도 숫자로 남긴다.

## C-4. 같은 launch: 실차 launch 목록 → 관문 5 (3분)

실차 스택(`mitt_hardware` 포함)이 떠 있는 상태에서:

```bash
ros2 run mitt_bench launch_inventory record gate5_real_inventory.yaml
ros2 run mitt_bench launch_inventory check  gate5_real_inventory.yaml
ros2 run mitt_bench launch_inventory compare \
  <repo>/docs/03_validation/04_simulation/data/2026-12-07_twin_launch_check/twin_inventory.yaml gate5_real_inventory.yaml
```

- `compare`가 모든 차이를 허용된 네 가지(하드웨어 플러그인, 시계, ROS 도메인, 센서 데이터 출처)와 `UNEXPECTED`로 나눈다.
  `UNEXPECTED`가 0이면 통과.
- `gate5_real_inventory.yaml`과 출력을 저장소 `docs/03_validation/04_simulation/data/`에 넣는다(S가 정리).

| 항목 | 결과 |
|---|---|
| check | |
| 차이 개수 (허용 / UNEXPECTED) | |
| UNEXPECTED 내용 | |

## C-5. USB 30분 → 관문 3 (30분, 켜 두기)

1. 스택을 평소처럼 띄운다(차는 세워 두고, E-stop은 누르지 않은 상태로 링크만 살아 있으면 된다).
2. **bag을 30분 넘게** 기록한다. 그동안 C-4, C-3을 해도 된다(같은 bag에 들어가도 상관없음).

```bash
ros2 bag record -s sqlite3 -o gate3_usb30 /mitt/dbw/status          # 30분 넘게, Ctrl-C
python3 $T usb gate3_usb30
```

| 항목 | 결과 |
|---|---|
| 길이 | |
| 주기 (1 s 창 중앙값 / 최소) | |
| 0.25 s 넘는 끊김 | |
| 노트북 부하 (그때 켜 둔 것: RViz, bag, 다른 창) | |

- 오늘 bag은 **약 33초마다 0.5–1.3 s** 끊겼다. 원인을 가르려면 RViz와 다른 bag을 끄고 한 번, 켜고 한 번 비교한다.
- 이 끊김은 시연 중 ESTOP의 원인이 된다(run 2: 5.56 s → ESTOP).

## C-6. (선택) SLAM 고리 ≥ 30 m와 같은 벽 → 관문 9, 10 (15분)

1. `mitt_real.sh up`(SLAM 역할)으로, 지하에서 **출발점으로 돌아오는 30 m 넘는 고리**를 게임패드로 천천히 돈다.
   이미 지나간 길로 돌아와 고리를 닫는다(공지 §4 2단계).
2. 출발점에 다시 왔을 때 RViz에서 지도의 같은 벽이 한 줄인지(두 줄로 갈라지지 않았는지) 본다.
3. 지도를 저장한다: `ros2 run nav2_map_server map_saver_cli -f <repo>/maps/gate9_loop_<시각>`.

```bash
ros2 bag record -s sqlite3 -o gate9_loop /scan /tf /tf_static /odometry/filtered /mitt/dbw/status /map
python3 $T loop gate9_loop                       # 고리 길이(오도메트리)
```

| 항목 | 결과 |
|---|---|
| 고리 길이 (오도메트리) | |
| 출발점 복귀 시 `map → odom` 점프 | |
| 같은 벽이 두 줄인가 / 간격 | |
| 지도 파일 | |

S가 저장한 지도와 bag으로 벽 일치(같은 벽 두 관측의 간격)를 계산한다.

## C-7. (선택) 조향 끝각 각도계 → 관문 6 조향 범위 (10분)

지금 끝각 15.52° / −20.46°는 2026-11-28 선 긋기 측정이고, 가변저항 배율도 이 값에서 계산했다(각도계 측정 없음).

1. 바퀴를 띄우고 RC로 왼쪽 끝까지 민 상태에서 **오른쪽 앞바퀴** 각도를 각도계로 잰다. 오른쪽 끝도 같이.
2. 가능하면 **왼쪽 앞바퀴**도 양쪽 끝에서 잰다(지금 한 번도 안 잼).

| 바퀴 | 왼쪽 끝 | 오른쪽 끝 | 그때 `/mitt/dbw/status` 각도 |
|---|---|---|---|
| 오른쪽 앞 | | | |
| 왼쪽 앞 | | | |

## C-8. (선택) 8자 heading → 관문 8 (10분)

20 m 8자는 기하적으로 불가능하다(원 둘레 10 m면 반지름 1.6 m, 차량 2는 2.15 m). 대신 **돌 수 있는 가장 작은 8자**를
게임패드로 한 번 돌아 출발점·출발 방향으로 돌아온다.

```bash
ros2 bag record -s sqlite3 -o gate8_fig8 /odometry/filtered /imu/data /mitt/dbw/status
python3 $T straight gate8_fig8 --length 0 --lateral 0   # heading change 줄이 끝 heading 오차
```

- 출발 방향을 바닥 테이프로 표시하고, 끝에서 차가 그 방향과 몇 도 다른지 각도계·줄자로 잰다.

| 항목 | 결과 |
|---|---|
| 돈 거리 | |
| 실제 끝 heading 차이 (테이프) | |
| 오도메트리 heading 변화 | |

---

## 시연 전 확인 (관문은 아니지만 위험)

- **속도 제한이 걸렸는가:** `limits` 뒤에 `ros2 param get /velocity_smoother max_velocity` → `[0.25, 0.0, 1.0]`.
  run 2(12-20)는 앞 방향 제한이 빠져 0.6 m/s 명령이 나갔다.
- **기록:** RViz 2D Pose Estimate와 2D Goal Pose 값, 시각, 결과. 트윈과 정확히 비교하려면 필요하다.

## 끝나면

1. bag을 노트북 밖에 복사한다. 저장소에는 bag 대신 **분석 출력과 표**만 넣는다(큰 bag은 위치만 적는다).
2. 이 문서의 표를 채워 커밋한다(각자 자기 이름으로).
3. S가 보고서 §3 관문 표와 `../04_simulation/` 기록에 옮긴다.

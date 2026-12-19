# mitt_joy_direct — 조종기 스틱 → `/mitt/dbw/command` (펌웨어 폐루프 벤치 도구)

F710 조종기 스틱 위치를 그대로 조향각·속도 목표로 바꿔 `/mitt/dbw/command`로 보낸다.
조향 위치 루프와 구동 속도 루프는 Teensy 펌웨어 안에서 돌고, 이 노드는 목표만 정한다.
ros2_control 스택(`mitt_hardware`, `ackermann_steering_controller`, `teleop_twist_joy`)을 거치지 않으므로,
바퀴가 하는 일은 펌웨어만의 결과다. 설계상 정식 경로는 원본 `mitt_control/launch/teleop.launch.py`이고,
이 패키지는 그 경로가 실차에서 준비되기 전의 벤치 시험용이다.

## 실행

```bash
cd ros2_ws && MITT_VEHICLE=2 source setup_env.sh
export ROS_LOCALHOST_ONLY=0   # micro-ROS agent는 =1을 따르지 않아, =1이면 status가 안 보인다
ros2 launch mitt_joy_direct joy_direct.launch.py
ros2 launch mitt_joy_direct joy_direct.launch.py speed_fwd_max:=0.0 speed_rev_max:=0.0  # 조향만
```

- agent는 따로 띄운다(시리얼 포트는 한 번에 한 프로그램).
- **실차 스택(`mitt_bringup real_stack.launch.py`, `real.launch.py`)과 함께 띄우지 않는다.** 그 스택의 `mitt_hardware`도 `/mitt/dbw/command`를
  발행하므로 명령이 섞이고, 플러그인은 다른 발행자를 보면 발행을 멈춘다.
- 로그 0.5 s마다: 보내는 명령 | 펌웨어 모드·고장 | 측정 조향각(setpoint) | 바퀴 속도.

## 스틱 배치 (F710 뒷면 스위치 D, 2026-12-20 실측)

| 입력 | `/joy` | 쓰임 |
|---|---|---|
| 오른쪽 스틱 좌우 | 축 2 (왼쪽 +) | 조향: 끝까지 왼쪽 +14.0°, 오른쪽 −18.9° |
| 왼쪽 스틱 앞뒤 | 축 1 (앞 +) | 속도: 앞 +0.3 m/s, 뒤 −0.2 m/s (기본값, 인자로 변경) |
| LB | 버튼 4 | 데드맨 |

X 모드라면 `axis_steer:=3 no_link_check:=false` (축 2가 트리거라 쉬는 값이 +1.0).

## 규칙 (`mitt_joy_direct/mapping.py`)

- 목표값은 **펌웨어가 AUTONOMOUS이고 LB를 누르고 있으며, LB를 누른 뒤 두 스틱이 가운데를 한 번 지났을 때만** 나간다.
  그 밖에는 직진·정지(0, 0)를 보낸다. 모드 전환(RC SwC)은 RC로 한다.
- `/joy`가 0.25 s 끊기면 0을 0.1 s 보낸 뒤 송신을 멈춘다 → 펌웨어가 500 ms 뒤 ESTOP.
- `/mitt/dbw/status`가 0.25 s 끊기면 0 (docs/design/safety.md failsafe 2행).
- 무선 링크 끊김: USB 동글이 꽂혀 있으면 `joy_node`가 마지막 값을 계속 다시 보내므로 `/joy`는 끊기지 않는다. 대신
  - 속도 목표가 0이 아닌데 조종기 값이 2 s 동안 전혀 바뀌지 않으면 정지하고 무장을 푼다.
    **스틱을 끝까지 밀어 붙이면 값이 1.0에 고정되어 2 s 뒤 멈춘다.** 정상상태 시험은 `speed_fwd_max`를 시험 속도로 두고 끝 직전까지만 민다.
  - 스틱 축 4개가 모두 +1.0(절전 때 관찰한 무링크 패턴)이면 정지한다.
- 노드를 끄면(Ctrl+C) 0을 보낸 뒤 종료한다.

## 벤치에서 아직 확인할 것 (바퀴를 띄우고, E-stop을 손에 쥔 채)

1. LB와 스틱(약 0.5)을 잡은 채 조종기 전지를 빼거나 전원을 끈다 → `ros2 topic echo /joy`의 `buttons[4]`와 축이 무엇으로 남는지,
   그리고 노드가 정지하는지 기록한다.
2. 스틱을 약 0.5로 10 s 손으로 잡고 있을 때 `/joy` 값이 바뀌지 않는 가장 긴 간격을 잰다 → 2 s 동결 기준이 충분한지 정한다.
3. MANUAL_RC에서 스틱을 민 채 RC로 AUTO를 올려도 바퀴가 움직이지 않고, 가운데를 지난 뒤에만 따라가는지 본다.

## 테스트

```bash
cd ros2_ws/src/mitt_joy_direct && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test -q
```

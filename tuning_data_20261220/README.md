# 2호차 조향·구동 튜닝 실험 수치 (2026-12-20)

나중에 문서 형식을 고칠 때 쓰는 원자료 모음이다. 커밋하지 않는 작업용 폴더다.
정리된 기록은 `docs/01_development/01_firmware/09_tunning/01_tuning_process.md`
(`firmware/steer-drive` 브랜치)에 있다.

## 측정 조건

- 차량·시각: 2호차, 2026-12-20 06:09–06:53 KST
- Teensy 스케치: `firmware/bench/src/tune_bench.cpp`, env `tune_bench`
  - `01_reset_pad`: 핀 패드 수정 전 판(커밋 안 함)
  - `02_wheels_up`, `03_floor`: 커밋 `0a612d5`와 같은 코드. 측정 뒤에는 주석만 고쳤다.
- 최종값을 넣은 본 펌웨어: `def42eb` (`firmware/mitt_dbw`)
- 조향각: 가변저항(핀 18), c0 3503, 0.07358°/count, + = 좌
- 구동 엔코더: 바퀴 한 바퀴 36틱, 1틱 = 0.643/36 = 0.01786 m
- effort: 펄스 폭 ±500 µs에 대한 비율(1.0 = 500 µs)
  - 조향 + = 좌. 2호차는 펄스를 펌웨어에서 미러링한다(`kSteerPulseSign -1`).
  - 구동 + = 전진
- 상한: 조향 0.30, 구동 0.30. 본 펌웨어의 구동 상한은 0.25다(`kDriveEffortCeiling`).

## 폴더

| 경로 | 내용 |
|---|---|
| `raw/00_main_firmware_status.csv` | 본 펌웨어 `/mitt/dbw/status` 전체 기록(06:09–06:17). 조향 Kp 1(`04b3316`), 06:12부터 Kp 8(미커밋). 구동 잠김(faults 8)이 포함된다. |
| `raw/01_reset_pad/` | 핀 패드 수정 전 tune_bench. effort 0.30까지 구동·조향이 모두 안 움직인 기록 |
| `raw/02_wheels_up/` | 바퀴를 든 상태: 마찰 램프, 조향 사각파 16세트, 구동 속도 스텝, 손으로 돌린 바퀴 |
| `raw/03_floor/` | 바닥: 차를 세운 채 조향 램프와 사각파(최종 게인), 짧은 구동 램프(전진·후진 각 2회) |
| `summary/ramps.csv` | 마찰 램프 결과 전부(u_start = 움직이기 시작한 effort, u_stop = 다시 멈춘 effort) |
| `summary/steer_summary.csv` | 조향 설정(게인 조합)별 요약: 최종오차, 오버슈트, 상승시간, 흔들림, 멈춤 횟수 |
| `summary/steer_metrics.csv` | 조향 사각파 스텝별 수치 |
| `summary/drive_speed_steps.csv` | 구동 속도 스텝(바퀴 든 상태)의 정상상태 속도와 effort |
| `summary/encoder_dropouts.csv` | 엔코더 한 채널 누락 구간 13개(카운트 위치와 28틱 간격) |
| `summary/hand_turn_wheels_up.csv` | 바퀴를 들고 손으로 약 한 바퀴(세 번에 나눠) 돌린 카운트 |
| `figures/` | 그래프(`wheels_up_*`, `floor_*`). `docs/.../09_tunning/images/`와 같은 그림이다. |

## 원자료 형식

- `telemetry.csv`: 테스트 중 50 Hz로 기록한다.
  - 열: `host_t,ms,mode,tgt_deg,sp_deg,theta_deg,u_s,vtgt,vref,v,u_d,ticks`
  - `host_t`: PC epoch 초. `ms`: Teensy millis.
  - `mode`: 1 조향 유지(`st`), 2 사각파(`sq`), 3 조향 램프(`rs±`), 4 구동 속도(`dv`), 5 구동 램프(`rd±`)
  - `tgt_deg`: 목표, `sp_deg`: 속도 제한된 설정점, `theta_deg`: 측정각
  - `u_s`, `u_d`: 조향·구동 effort
  - `vtgt`, `vref`, `v`: 구동 목표, 램프된 기준, 측정 속도(m/s, 200 ms 창)
  - `ticks`: 엔코더 누적 카운트
- `events.txt`: `epoch >>> 명령`(보낸 명령)과 `epoch 줄`(Teensy 출력)
  - `R,...`: 램프 결과
  - `P,...`: 파라미터
  - `I,...`: 1 Hz 대기 상태(각도, 틱, 게이트, c0)
- `00_main_firmware_status.csv`
  - mode 0 ESTOP, 1 MANUAL_RC, 2 AUTONOMOUS
  - faults 비트: 1 각도, 2 setpoint stale, 4 at limit, 8 stall, 16 RC loss, 32 과전류

## 다시 만들기

- 요약 CSV와 그래프는 `docs/01_development/01_firmware/09_tunning/tools/tune_plots.py`로 다시 만들 수 있다. 사용법은 파일 맨 위에 있다.
- `ramps.csv`는 `events.txt`의 `R,` 줄을 모은 것이다.
- `drive_speed_steps.csv`, `encoder_dropouts.csv`는 `telemetry.csv`의 mode 4·5 구간에서 계산했다.
  - 누락 구간 판정: effort 부호(|u_d| ≥ 0.06)와 반대로 틱이 움직인 경우. 0.3 s 안의 것은 한 구간으로 묶었다.

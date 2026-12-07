# SLAM 리허설 — 검증

SLAM 수용 기준을 실차보다 먼저 트윈의 루프 코스에서 잰다. 기준은
[software.md §8](../../design/software.md#8-semester-1-scope-and-software-acceptance-gates)이다.

- `slam_toolbox`가 **30 m 이상** 복도 루프를 닫는다.
- 같은 벽을 여러 번 본 결과가 **10 cm 이내**로 겹친다.
- 지도가 **고치지 않은 채로 Nav2에서 불린다.**

사용법은 [가이드](../../02_guide/04_simulation/03_slam_rehearsal_guide.md)에 있다.

## 1. 방법

**측정 전에 커밋한다.** 저장소 루트에서 실행한다.

```bash
source ros2_ws/setup_env.sh
D=docs/03_validation/04_simulation/data/$(date +%F)_slam_rehearsal
ros2 run mitt_bench slam_rehearsal --out $D --video ~/Videos/slam_loop_course_2x.mp4
python3 docs/03_validation/04_simulation/images/plot_slam_rehearsal.py \
  ros2_ws/src/mitt_sim/config/courses/loop_course.yaml $D \
  docs/03_validation/04_simulation/images/slam_rehearsal.png
```

| 항목 | 재는 방법 |
|---|---|
| 루프 | 루프 코스(36.1 m)를 1.2바퀴 돌아 출발점을 다시 지난다. 조향은 Gazebo 정답 위치로 한다 |
| 벽 일치 | 저장한 지도의 벽 칸 중심에서 코스 YAML의 실제 벽 표면까지 거리. 벽 안쪽으로 그려진 칸도 그만큼 오차로 센다 |
| 루프 닫힘 | SLAM의 `map → base_link`를 Gazebo 정답과 비교한다. 주행 내내, 그리고 출발점을 다시 지난 끝에서 |
| Nav2 로드 | `map_saver_cli`로 저장한 파일을 그대로 `map_server`에 주고, 활성화한 뒤 `/map`이 나오는지 본다 |

## 2. 통과 기준

| 항목 | 기준 |
|---|---|
| 루프 길이 | 30 m 이상, 완주 |
| 벽 일치 | 벽 칸의 95%가 실제 벽 표면에서 10 cm 이내 |
| Nav2 로드 | 고치지 않은 파일로 `map_server`가 `/map`을 냄 |
| 루프 닫힘 (참고) | 끝에서의 SLAM 위치 오차. 기준 수치는 없음 **[POLICY]** |

## 3. 결과 기록

- 측정일: 2026-12-07
- 커밋: `75b0b23` (커밋하지 않은 변경 없음)
- 데이터: `docs/03_validation/04_simulation/data/2026-12-07_slam_rehearsal/`
  - `summary.yaml`, `map.{pgm,yaml}`
  - `record/poses.csv`, `lap/`
- 영상: `~/Videos/final_slam_loop_course_2x.mp4` (2배속 45초, 저장소에는 올리지 않는다)

![SLAM 리허설](images/slam_rehearsal.png)

| 항목 | 결과 | 판정 |
|---|---|---|
| 루프 | 36.1 m 루프를 43.4 m(1.2바퀴) 주행, 완주 | 통과 |
| 벽 일치 | 벽 칸 3,141개: 표면까지 중앙값 1.5 cm, 95% 6.5 cm, 최대 6.5 cm. 100%가 10 cm 이내 | 통과 |
| Nav2 로드 | 고치지 않은 지도를 `map_server`가 불러와 `/map` 발행 (330 × 221칸, 0.05 m) | 통과 |
| 루프 닫힘 | SLAM 위치 오차 중앙값 1.4 cm, 최대 3.6 cm, 끝 2.0 cm. 방향 오차 최대 0.39° | 참고 |

- 벽 일치의 최대 6.5 cm는 대부분 격자 때문이다. 5 cm 칸의 중심은 벽 표면에서 최대 반 칸 대각선(3.5 cm)만큼 떨어져 있다.
- **트윈 결과일 뿐이다.** 트윈 LiDAR는 잡음(표준편차 1 cm)만 있고 유리나 반사가 없으며, 바닥은 미끄러지지
  않는다. 오도메트리도 실차보다 좋다. 실차에서 같은 명령으로 다시 재야 수용 기준이 닫힌다.

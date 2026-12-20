MRider 발표용 그림 (16:9, 2026-11-24 · slide_3 갱신 2026-11-29)

slide_1_signal_board        신호 기판 — Teensy 4.1 핀과 단자, 연결되는 장치
slide_2_receiver            RC 수신기 연결 — 송신기 → 수신기 → Teensy(i-BUS) · 신호 MUX · UBEC B
slide_3_system              전체 시스템 구성 — 구현한 블록은 색, 일부만 구현한 블록(센서)은 주황 '일부' 꼬리표
                            (2026-11-29 갱신: 이전 판은 이번 단계 확인 블록만 색, 나머지 회색 점선)
slide_4_teensy_mux_driver   Teensy → 신호 MUX → 모터 드라이버 (조향·구동 경로, SwA 선택)

PNG: 3840×2160 (슬라이드에 바로 붙이기) · SVG: 확대해도 선명
source/gen_slide_figures.py 로 다시 만들 수 있습니다 (python3 gen_slide_figures.py).
상세 그림(핀 좌표·설명 포함)은 저장소 docs/02_guide/ 아래에 있습니다.

docs_figures/ — 저장소 docs/02_guide/01_firmware/images/ 의 상세 그림 원본 그대로 (PNG는 2배 렌더링)
  steer_bench_schematic     조향 벤치 회로도 (핀 표, MUX 앞면 배선 포함)
  signal_board_layout_imu   신호 기판 배치도 (IMU 단자 포함)
  receiver_wiring           RC 수신기 배선도

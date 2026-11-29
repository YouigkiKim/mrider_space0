# Figure and slide generators for the bench work (2026-11-28 ~ 11-29)

These scripts made the wiring pictures and slide figures used in the team's mid-term deck. They do not
talk to the Teensy. Photos are **not** in the repository; pass them as arguments. The photo-annotation
scripts place boxes by pixel coordinates measured on the specific photos of those days (noted at the top
of each script), so a new photo needs new coordinates.

Requirements: `pillow`, `cairosvg` (for the SVG-based ones), `matplotlib`, `numpy`, and the Noto Sans CJK
fonts (`/usr/share/fonts/opentype/noto/`, Ubuntu package `fonts-noto-cjk`).

| Script | Output | Inputs |
|---|---|---|
| `make_hall_howto.py` | Hall bracket (legs: power, GND, signal) → DRVS / DRVP on the signal-board photo, with steps | signal-board photo, out.png |
| `make_harness.py` | Hall bracket → 4-wire cable → DRVS / DRVP schematic (SVG + PNG) | out.svg, out.png |
| `make_terminal_map.py` | Signal-board photo next to the repo layout, DRVS / DRVP boxed | photo, `docs/02_guide/01_firmware/images/signal_board_layout_imu.svg`, out.png |
| `make_3v3_map.py` | Where the Teensy 3.3 V goes on the signal board (layout rotated to the photo + photo) | photo, layout SVG, out.png |
| `make_bench_overall.py` | Whole bench wiring around the breadboard Teensy, with the vehicle terminal mapping | out.svg, out.png |
| `make_breadboard_receiver.py` | Breadboard photo with the four FS-iA6B receiver wires marked | breadboard photo, rendered `receiver_wiring.svg` PNG, out.png |
| `make_closed_loop_block.py` | Block diagram of the `closed_loop_check` steering loop and its protections | out.png |
| `make_sensor_slides.py` | Encoder both-directions chart, sensor check summary, AS5600 angle / AGC slides | `../sensor_report.py`, reverse / forward / AS5600 recordings |
| `wiring_3d.html` | Interactive 3D model (three.js): bench breadboard and vehicle signal board, wire groups, back-side wires 1–26 | open in a browser |

The data-driven tools (record, report, live views, step simulation) are one level up in
`firmware/bench/tools/`.

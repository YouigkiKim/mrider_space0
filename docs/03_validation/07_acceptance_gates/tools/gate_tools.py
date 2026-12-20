"""Acceptance-gate numbers straight from a rosbag2 bag (vehicle 2). One subcommand per gate.

Run on the car laptop right after the experiment, in a sourced workspace (mitt_msgs must import):

    MITT_VEHICLE=2 source ros2_ws/setup_env.sh
    T=docs/03_validation/07_acceptance_gates/tools/gate_tools.py
    python3 $T usb      <bag>                              # gate 3: status rate and link gaps
    python3 $T rollout  <bag> --length 10.0                # meters_per_tick from a pushed, taped distance
    python3 $T straight <bag> --length 20.0 --lateral 0.05 # gate 7: odometry drift over a taped straight
    python3 $T joy      <bag>                              # gate 4: F710 -> wheel motion latency, p95
    python3 $T loop     <bag>                              # gates 9/11 helper: odometry length of a SLAM lap

Every command prints the numbers the gate table in 01_vehicle2_gates.md asks for. Times are bag
(receive) times on the laptop, the same clock for every topic in one bag.
"""

import argparse
import glob
import math
import os
import sqlite3
import sys

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(bag, wanted):
    """{topic: [(t_seconds, msg), ...]} for the topics in `wanted` (bag time, sorted)."""
    dbs = sorted(glob.glob(os.path.join(bag, '*.db3')))
    if not dbs:
        sys.exit(f'{bag}: no .db3 file (an mcap bag? record with -s sqlite3)')
    out = {t: [] for t in wanted}
    for db in dbs:
        c = sqlite3.connect(db)
        topics = {i: (n, t) for i, n, t in c.execute('select id, name, type from topics')}
        types = {i: get_message(t) for i, (n, t) in topics.items() if n in wanted}
        for tid, ts, data in c.execute('select topic_id, timestamp, data from messages order by timestamp'):
            if tid in types:
                out[topics[tid][0]].append((ts / 1e9, deserialize_message(data, types[tid])))
    missing = [t for t in wanted if not out[t]]
    if missing:
        print(f'WARNING: no messages on {", ".join(missing)}')
    return out


def pct(values, q):
    v = sorted(values)
    if not v:
        return float('nan')
    k = (len(v) - 1) * q / 100.0
    f, c = math.floor(k), math.ceil(k)
    return v[f] + (v[c] - v[f]) * (k - f)


# ---------------------------------------------------------------------------------------- gate 3
def cmd_usb(a):
    s = read(a.bag, ['/mitt/dbw/status'])['/mitt/dbw/status']
    if len(s) < 2:
        sys.exit('no /mitt/dbw/status')
    t = [x[0] for x in s]
    dur = t[-1] - t[0]
    gaps = [(t[i + 1] - t[i], t[i] - t[0]) for i in range(len(t) - 1)]
    windows = {}
    for ti in t:
        windows[int(ti - t[0])] = windows.get(int(ti - t[0]), 0) + 1
    per_s = [windows.get(k, 0) for k in range(int(dur))]
    modes = {}
    for _, m in s:
        modes[m.mode] = modes.get(m.mode, 0) + 1
    print(f'bag length {dur:.1f} s ({dur / 60:.1f} min), {len(t)} status messages, mean {len(t) / dur:.1f} Hz')
    print(f'1 s windows: median {pct(per_s, 50):.0f} Hz, min {min(per_s)} Hz, p5 {pct(per_s, 5):.0f} Hz')
    for lim in (0.1, 0.25, 0.5, 1.0):
        print(f'gaps > {lim} s: {sum(g > lim for g, _ in gaps)}')
    for g, at in sorted(gaps, reverse=True)[:10]:
        if g > 0.25:
            print(f'   {g:.2f} s at +{at:.1f} s')
    names = {0: 'ESTOP', 1: 'MANUAL_RC', 2: 'AUTONOMOUS'}
    print('modes:', ', '.join(f'{names.get(k, k)} {v / len(s) * 100:.1f}%' for k, v in sorted(modes.items())))
    ok = dur >= 1800 and not any(g > 0.25 for g, _ in gaps)
    print(f'GATE 3 (>= 30 min, 0 dropouts; a dropout = a gap > 0.25 s, the plugin\'s status_timeout): '
          f'{"PASS" if ok else "NOT MET"}' + ('' if dur >= 1800 else '  (bag shorter than 30 min)'))


# ---------------------------------------------------------------------------------- rollout, gate 7
def cmd_rollout(a):
    s = read(a.bag, ['/mitt/dbw/status'])['/mitt/dbw/status']
    ticks = [m.drive_ticks for _, m in s]
    d = ticks[-1] - ticks[0]
    print(f'drive_ticks {ticks[0]} -> {ticks[-1]}: delta {d} (min {min(ticks)}, max {max(ticks)})')
    if d == 0:
        sys.exit('no ticks: did the drive encoder count? (wheels must turn)')
    print(f'meters_per_tick = {a.length} / {abs(d)} = {a.length / abs(d):.7f}   (sign of delta: {"+" if d > 0 else "-"})')
    print('Repeat 3x, average, and write it to config/calibration/odom.yaml (source: rollout, runs: [...]).')


def cmd_straight(a):
    o = read(a.bag, ['/odometry/filtered'])['/odometry/filtered']
    if len(o) < 2:
        sys.exit('no /odometry/filtered')
    p0, p1 = o[0][1].pose.pose, o[-1][1].pose.pose
    h0 = 2 * math.atan2(p0.orientation.z, p0.orientation.w)
    h1 = 2 * math.atan2(p1.orientation.z, p1.orientation.w)
    dx, dy = p1.position.x - p0.position.x, p1.position.y - p0.position.y
    along = dx * math.cos(h0) + dy * math.sin(h0)
    lateral = -dx * math.sin(h0) + dy * math.cos(h0)
    err = math.hypot(along - a.length, lateral - a.lateral)
    dh = math.degrees(math.atan2(math.sin(h1 - h0), math.cos(h1 - h0)))
    print(f'odometry: along {along:.3f} m, lateral {lateral:+.3f} m (left +), heading change {dh:+.2f} deg')
    print(f'tape:     along {a.length:.3f} m, lateral {a.lateral:+.3f} m')
    if a.length > 0:
        print(f'end position error {err:.3f} m = {err / a.length * 100:.2f} % of {a.length} m '
              f'(along {along - a.length:+.3f}, lateral {lateral - a.lateral:+.3f})')
        print(f'GATE 7 (<= 2 %): {"PASS" if err / a.length <= 0.02 else "NOT MET"}')
    else:   # a closed figure (gate 8): the car came back to its start
        print(f'closed figure: end {err:.3f} m from the start by odometry, heading change {dh:+.2f} deg '
              f'(gate 8: <= 5 deg against the taped start heading)')


def cmd_loop(a):
    o = read(a.bag, ['/odometry/filtered'])['/odometry/filtered']
    L = sum(math.hypot(o[i + 1][1].pose.pose.position.x - o[i][1].pose.pose.position.x,
                       o[i + 1][1].pose.pose.position.y - o[i][1].pose.pose.position.y) for i in range(len(o) - 1))
    p0, p1 = o[0][1].pose.pose.position, o[-1][1].pose.pose.position
    print(f'odometry path length {L:.1f} m, start-to-end {math.hypot(p1.x - p0.x, p1.y - p0.y):.2f} m '
          f'(gate 9 asks for a loop of >= 30 m that returns to its start)')


# ---------------------------------------------------------------------------------------- gate 4
def cmd_joy(a):
    d = read(a.bag, ['/joy', '/mitt/dbw/status'])
    joy, st = d['/joy'], d['/mitt/dbw/status']
    if not joy or not st:
        sys.exit('need /joy and /mitt/dbw/status in the bag')
    st_t = [x[0] for x in st]

    def status_after(t):
        lo, hi = 0, len(st_t)
        while lo < hi:
            mid = (lo + hi) // 2
            if st_t[mid] < t:
                lo = mid + 1
            else:
                hi = mid
        return lo

    def axis(m, k):
        return m.axes[k] if k < len(m.axes) else 0.0

    def held(m):
        return a.enable < 0 or (a.enable < len(m.buttons) and m.buttons[a.enable])

    results = {'drive': [], 'steer': []}
    for name, k in (('drive', a.linear), ('steer', a.angular)):
        last_event = -1e9
        for i in range(1, len(joy)):
            t, m = joy[i]
            if t - last_event < 1.0 or not held(m):
                continue
            v0 = axis(joy[i - 1][1], k)
            v1 = axis(m, k)
            if abs(v1 - v0) < a.step:
                continue
            # the stick was at rest for the 0.3 s before
            before = [axis(mm, k) for tt, mm in joy[max(0, i - 200):i] if t - 0.3 <= tt < t]
            if not before or max(before) - min(before) > 0.05:
                continue
            j0 = status_after(t)
            if j0 >= len(st):
                continue
            base_angle = st[max(j0 - 1, 0)][1].steering_angle
            base_ticks = st[max(j0 - 1, 0)][1].drive_ticks
            hit = None
            for j in range(j0, len(st)):
                tj, sj = st[j]
                if tj - t > a.window:
                    break
                if name == 'drive' and (abs(sj.drive_ticks - base_ticks) >= 2 or abs(sj.wheel_speed) > 0.05):
                    hit = tj - t
                    break
                if name == 'steer' and abs(sj.steering_angle - base_angle) > math.radians(0.5):
                    hit = tj - t
                    break
            results[name].append(hit)
            last_event = t
    for name, r in results.items():
        got = [x for x in r if x is not None]
        print(f'{name}: {len(r)} stick steps, {len(got)} with wheel motion within {a.window} s, '
              f'{len(r) - len(got)} without')
        if got:
            print(f'   latency median {pct(got, 50) * 1000:.0f} ms, p95 {pct(got, 95) * 1000:.0f} ms, '
                  f'min {min(got) * 1000:.0f}, max {max(got) * 1000:.0f} ms')
    drive = [x for x in results['drive'] if x is not None]
    if drive:
        print(f'GATE 4 (F710 -> wheel motion, p95 <= 100 ms, drive axis): '
              f'{"PASS" if pct(drive, 95) <= 0.100 else "NOT MET"}  (n {len(drive)})')
    else:
        print('GATE 4: no drive-axis step found. Check --linear / --enable, and that LB was held.')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('usb')
    p.add_argument('bag')
    p = sub.add_parser('rollout')
    p.add_argument('bag')
    p.add_argument('--length', type=float, required=True, help='taped distance the car was pushed, m')
    p = sub.add_parser('straight')
    p.add_argument('bag')
    p.add_argument('--length', type=float, required=True, help='taped distance along the start heading, m')
    p.add_argument('--lateral', type=float, default=0.0, help='taped sideways offset at the end, m (left +)')
    p = sub.add_parser('loop')
    p.add_argument('bag')
    p = sub.add_parser('joy')
    p.add_argument('bag')
    p.add_argument('--linear', type=int, default=1, help='drive axis (mitt_real.sh PAD_AXIS_LINEAR, 1)')
    p.add_argument('--angular', type=int, default=2, help='steer axis (PAD_AXIS_ANGULAR, 2)')
    p.add_argument('--enable', type=int, default=4, help='enable button (PAD_ENABLE, 4); -1 = not needed')
    p.add_argument('--step', type=float, default=0.3, help='axis change that counts as a stick step')
    p.add_argument('--window', type=float, default=1.0, help='seconds to wait for wheel motion')
    a = ap.parse_args(argv)
    {'usb': cmd_usb, 'rollout': cmd_rollout, 'straight': cmd_straight, 'loop': cmd_loop, 'joy': cmd_joy}[a.cmd](a)


if __name__ == '__main__':
    main()

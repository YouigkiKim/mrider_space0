"""Usage: python3 plots.py DATA_DIR OUT_DIR
Figures for the EKF slides from bag1.npz (extract_bag.py) and ekf_{wheel,imu,gyro}.csv (replay_ekf.sh).
Bag: ~/mitt_bags/floor1_slam_odomtrust_20261220_165021 (vehicle 2, 1st floor, 2026-12-20 16:50-16:54)."""
import sys, os, json, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from common import load, imu_gap, max_step_deg, C, LABEL

D = load(sys.argv[1]); OUT = sys.argv[2]; os.makedirs(OUT, exist_ok=True); t0 = D['t0']
b = D['bag']; imu = b['imu']; wh = b['wheel']; live = D['live']; gy = D['replay_gyro']
g0, g1, gjump = imu_gap(D)
rel = lambda t: t - t0
summary = {}

# 02 yaw timeline -----------------------------------------------------------------------------------------------
fig, ax = plt.subplots(2, 1, figsize=(13, 7.2), sharex=True, gridspec_kw={'height_ratios': [2.2, 1]})
def yawdeg(a, col=3): y = np.degrees(np.unwrap(a[:, col])); return y - y[0]
a = ax[0]
a.axvspan(rel(g0), rel(g1), color='#ffcdd2', alpha=0.6, lw=0)
a.plot(rel(imu[:, 0]), yawdeg(imu, 1), color=C['raw'], lw=1, label=LABEL['raw'])
a.plot(rel(wh[:, 0]), yawdeg(wh), color=C['wheel'], lw=1.6, label=LABEL['wheel'])
a.plot(rel(live[:, 0]), yawdeg(live), color=C['imu'], lw=2.2, label=LABEL['imu'])
a.plot(rel(gy[:, 0]), yawdeg(gy), color=C['gyro'], lw=2.2, label=LABEL['gyro'])
st, stt = max_step_deg(live)
y_live = yawdeg(live); k = np.searchsorted(live[:, 0], stt)
a.annotate(f'EKF yaw {st:+.0f}° 한 번에 점프', xy=(rel(stt), y_live[k]), xytext=(rel(stt) + 12, y_live[k] - 40),
           fontsize=13, color=C['imu'], weight='bold', arrowprops=dict(arrowstyle='->', color=C['imu'], lw=1.5))
a.text(rel(g0) + 0.5, a.get_ylim()[1] if False else 0, '', fontsize=1)
a.text((rel(g0) + rel(g1)) / 2, 0.97, f'IMU {g1 - g0:.1f} s 끊김\n→ 재초기화 (절대 yaw {gjump:+.0f}°)', transform=a.get_xaxis_transform(),
       ha='center', va='top', fontsize=11, color='#b71c1c')
a.set_ylabel('yaw (°, 시작 = 0)', fontsize=12); a.grid(alpha=0.3); a.legend(loc='lower left', fontsize=10.5)
a.set_title('1층 주행 bag (2026-12-20 16:50) — yaw 추정 비교', fontsize=15)
a = ax[1]
a.axvspan(rel(g0), rel(g1), color='#ffcdd2', alpha=0.6, lw=0)
a.plot(rel(wh[:, 0]), np.degrees(wh[:, 5]), color=C['wheel'], lw=1, label='바퀴(가변저항) yaw rate  ω = v·tanφ/L')
a.plot(rel(imu[:, 0]), np.degrees(imu[:, 2]), color=C['gyro'], lw=1, alpha=0.85, label='IMU 자이로 yaw rate')
a.set_ylabel('yaw rate (°/s)', fontsize=12); a.set_xlabel('시간 (s, bag 시작부터)', fontsize=12); a.grid(alpha=0.3); a.legend(loc='lower left', fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(OUT, '02_yaw_timeline.png'), dpi=150); plt.close(fig)
summary['imu_gap_s'] = round(g1 - g0, 1); summary['imu_gap_start_s'] = round(rel(g0), 1); summary['imu_abs_yaw_jump_deg'] = round(gjump, 1)
summary['live_ekf_max_step_deg'] = round(st, 1); summary['live_ekf_max_step_at_s'] = round(rel(stt), 1)
i0, i1 = np.searchsorted(live[:, 0], [stt - 1, stt + 1]); summary['live_ekf_change_pm1s_deg'] = round(float(y_live[i1] - y_live[i0]), 1)

# 03 trajectory ---------------------------------------------------------------------------------------------------
fig, ax = plt.subplots(figsize=(13, 5.2))
for name, arr, lw in (('wheel', wh, 1.6), ('imu', live, 2.2), ('gyro', gy, 2.2)):
    p = arr[:, 1:3] - arr[0, 1:3]; c, s_ = np.cos(-arr[0, 3]), np.sin(-arr[0, 3])   # start at the origin facing +x
    p = np.c_[c * p[:, 0] - s_ * p[:, 1], s_ * p[:, 0] + c * p[:, 1]]
    ax.plot(p[:, 0], p[:, 1], color=C[name], lw=lw, label=LABEL[name])
    j = np.searchsorted(arr[:, 0], g1); ax.plot(*p[j], 'o', color=C[name], ms=9, mec='k')
    ax.plot(*p[-1], 's', color=C[name], ms=9, mec='k')
ax.plot(0, 0, '*', color='k', ms=16, label='출발')
ax.plot([], [], 'o', color='w', mec='k', label='IMU 재초기화 시점'); ax.plot([], [], 's', color='w', mec='k', label='bag 끝')
ax.set_aspect('equal'); ax.grid(alpha=0.3); ax.legend(fontsize=10, loc='upper left', bbox_to_anchor=(1.01, 1))
ax.set_xlabel('x (m, 출발 방향 = +x)', fontsize=12); ax.set_ylabel('y (m)', fontsize=12)
ax.set_title('같은 주행, yaw 소스만 다를 때 궤적 (출발점·출발 방향을 맞춤)', fontsize=15)
fig.tight_layout(); fig.savefig(os.path.join(OUT, '03_trajectory.png'), dpi=150, bbox_inches='tight'); plt.close(fig)

# 04 largest single-step yaw jump per configuration -----------------------------------------------------------
rows = [('바퀴 yaw rate\n+ IMU 절대 yaw\n(원본 ekf_indoor)', D['replay_wheel'], '#9e9e9e'),
        ('IMU 절대 yaw\n(ekf_imu_yaw)', D['replay_imu'], C['imu']),
        ('IMU 자이로 각속도\n+ 바퀴 보조\n(ekf_gyro_yaw, 데모)', gy, C['gyro'])]
fig, ax = plt.subplots(figsize=(10, 5.6))
vals = [abs(max_step_deg(r)[0]) for _, r, _ in rows]
bars = ax.bar([r[0] for r in rows], vals, color=[r[2] for r in rows])
for bb, v in zip(bars, vals): ax.text(bb.get_x() + bb.get_width() / 2, v + 2, f'{v:.1f}°', ha='center', fontsize=15, weight='bold')
ax.set_ylabel('가장 큰 한 스텝 yaw 변화 (°, 50 Hz)', fontsize=12); ax.set_ylim(0, max(vals) * 1.2); ax.grid(axis='y', alpha=0.3)
ax.set_title('같은 bag을 세 EKF 설정으로 재생 — IMU 재초기화 때 yaw 점프', fontsize=14)
fig.tight_layout(); fig.savefig(os.path.join(OUT, '04_yaw_step_by_config.png'), dpi=150); plt.close(fig)
for (n, _, _), v, key in zip(rows, vals, ('wheel', 'imu', 'gyro')): summary[f'replay_max_step_deg_{key}'] = round(v, 1)
summary['live_vs_replay_imu_max_step_diff_deg'] = round(abs(abs(st) - vals[1]), 1)

# 05 pot yaw rate vs gyro: total turning, left and right (integrated over the bag, re-init gap excluded) ----------
gz = np.interp(wh[:, 0], imu[:, 0], imu[:, 2]); ww = wh[:, 5]; dt = np.r_[np.diff(wh[:, 0]), 0.0]
ok = (dt < 0.1) & ~((wh[:, 0] > g0) & (wh[:, 0] < g1 + 1))
L = ok & (gz > np.radians(1)); R = ok & (gz < -np.radians(1))
tot = {k: np.degrees([np.sum(gz[m] * dt[m]), np.sum(ww[m] * dt[m])]) for k, m in (('L', L), ('R', R))}
kL = tot['L'][1] / tot['L'][0]; kR = tot['R'][1] / tot['R'][0]
fig, ax = plt.subplots(figsize=(9, 5.8)); x = np.arange(2); w = 0.36
g = [abs(tot['L'][0]), abs(tot['R'][0])]; p = [abs(tot['L'][1]), abs(tot['R'][1])]
b1 = ax.bar(x - w / 2, g, w, color=C['gyro'], label='IMU 자이로 (기준)'); b2 = ax.bar(x + w / 2, p, w, color=C['wheel'], label='조향각(가변저항) → ω = v·tanφ/L')
for bb, v in list(zip(b1, g)) + list(zip(b2, p)): ax.text(bb.get_x() + bb.get_width() / 2, v + 3, f'{v:.0f}°', ha='center', fontsize=13, weight='bold')
for xi, k in zip(x, (kL, kR)): ax.text(xi, max(max(g), max(p)) * 1.12, f'× {k:.2f}', ha='center', fontsize=16, weight='bold', color='#6a1b9a')
ax.set_xticks(x); ax.set_xticklabels(['왼쪽 회전 누적', '오른쪽 회전 누적'], fontsize=13); ax.set_ylim(0, max(max(g), max(p)) * 1.25)
ax.set_ylabel('회전량 (°)', fontsize=12); ax.grid(axis='y', alpha=0.3); ax.legend(fontsize=11, loc='center left')
ax.set_title('조향각 기반 yaw rate는 방향마다 다르게 틀린다 (1층 bag, 재초기화 구간 제외)', fontsize=13)
fig.tight_layout(); fig.savefig(os.path.join(OUT, '05_pot_yaw_rate_bias.png'), dpi=150); plt.close(fig)
summary['pot_turn_left_deg_gyro_vs_pot'] = [round(float(v), 1) for v in tot['L']]; summary['pot_turn_right_deg_gyro_vs_pot'] = [round(float(v), 1) for v in tot['R']]
summary['pot_rate_gain_left'] = round(float(kL), 2); summary['pot_rate_gain_right'] = round(float(kR), 2)
summary['wheel_only_yaw_end_deg'] = round(float(yawdeg(wh)[-1]), 1); summary['gyro_ekf_yaw_end_deg'] = round(float(yawdeg(gy)[-1]), 1)
summary['bag_duration_s'] = round(float(rel(imu[-1, 0])), 1)
json.dump(summary, open(os.path.join(OUT, 'numbers.json'), 'w'), indent=1, ensure_ascii=False); print(json.dumps(summary, indent=1, ensure_ascii=False))

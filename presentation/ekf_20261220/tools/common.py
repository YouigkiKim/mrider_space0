"""Shared loading for plots.py and video.py: bag arrays (extract_bag.py) and replayed EKF CSVs (replay_ekf.sh)."""
import os, numpy as np, matplotlib
from matplotlib import font_manager
for f in ('/mnt/c/Windows/Fonts/malgun.ttf', '/mnt/c/Windows/Fonts/malgunbd.ttf'):
    if os.path.exists(f): font_manager.fontManager.addfont(f)
matplotlib.rcParams['font.family'] = ['Malgun Gothic', 'DejaVu Sans']
matplotlib.rcParams['axes.unicode_minus'] = False

LIDAR_X, LIDAR_YAW, NEAR_CUT = 0.57, np.pi, 0.6   # vehicle2.yaml, slam_near_range.yaml
C = {'imu': '#d62728', 'gyro': '#1f77b4', 'wheel': '#ff7f0e', 'raw': '#7f7f7f'}
LABEL = {'imu': 'IMU 절대 yaw 설정 (실제 주행 기록)', 'gyro': 'IMU 자이로 각속도 설정 (같은 데이터 재생)',
         'wheel': '바퀴(가변저항) 오도메트리만', 'raw': 'IMU 절대 yaw 원본 (/imu/data)'}

def load(data_dir):
    d = dict(np.load(os.path.join(data_dir, 'bag1.npz'), allow_pickle=True))
    t0 = d['imu'][0, 0]
    out = {'t0': t0, 'bag': d}
    out['live'] = d['ekf_live'][:, :4].copy()
    for k in ('wheel', 'imu', 'gyro'):
        f = os.path.join(data_dir, f'ekf_{k}.csv')
        if os.path.exists(f): out['replay_' + k] = np.loadtxt(f, delimiter=',', skiprows=1)
    return out

def imu_gap(d):
    imu = d['bag']['imu']; dt = np.diff(imu[:, 0]); i = int(np.argmax(dt))
    return imu[i, 0], imu[i + 1, 0], np.degrees(np.angle(np.exp(1j * (imu[i + 1, 1] - imu[i, 1]))))

def max_step_deg(a):
    y = np.unwrap(a[:, 3]); s = np.degrees(np.diff(y)); i = int(np.argmax(np.abs(s))); return s[i], a[i + 1, 0]

def scan_points(d, pose, every=1):
    """Scan hits in the odom frame, using pose rows (t, x, y, yaw) interpolated at each scan time.
    Returns list of (t, xy array)."""
    b = d['bag']; amin, ainc, rmin, rmax = b['scan_meta']; R = b['scan_r']; ts = b['scan_t']
    ang = amin + ainc * np.arange(R.shape[1])
    yaw_u = np.unwrap(pose[:, 3]); out = []
    for k in range(0, len(ts), every):
        t = ts[k]
        if t < pose[0, 0] or t > pose[-1, 0]: continue
        x = np.interp(t, pose[:, 0], pose[:, 1]); y = np.interp(t, pose[:, 0], pose[:, 2]); th = np.interp(t, pose[:, 0], yaw_u)
        r = R[k]; ok = np.isfinite(r) & (r > max(rmin, NEAR_CUT)) & (r < rmax)
        a = ang[ok] + LIDAR_YAW; bx = LIDAR_X + r[ok] * np.cos(a); by = r[ok] * np.sin(a)
        out.append((t, np.c_[x + bx * np.cos(th) - by * np.sin(th), y + bx * np.sin(th) + by * np.cos(th)]))
    return out

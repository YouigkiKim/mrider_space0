"""Usage: python3 video.py DATA_DIR OUT_DIR
MP4 (H.264, 1280x720, 30 fps) for the EKF slides, from bag1.npz and ekf_gyro.csv:
  06_before_imu_abs_yaw.mp4   LiDAR scans placed with the EKF that was running (IMU absolute yaw, recorded live)
  07_after_imu_gyro.mp4       the same scans placed with the EKF replayed on IMU gyro rate (ekf_gyro_yaw.yaml)
  08_before_after.mp4         both side by side
Playback: 8x real time, 2x around the IMU re-init (shown on screen)."""
import sys, os, numpy as np, cv2, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.backends.backend_agg import FigureCanvasAgg
from common import load, imu_gap, scan_points, C

D = load(sys.argv[1]); OUT = sys.argv[2]; os.makedirs(OUT, exist_ok=True); t0 = D['t0']
g0, g1, gjump = imu_gap(D)
CFG = {'before': (D['live'], C['imu'], 'BEFORE  IMU 절대 yaw 사용 (실제 주행 기록)'),
       'after': (D['replay_gyro'], C['gyro'], 'AFTER  IMU 자이로 각속도 사용 (같은 데이터로 EKF 재생)')}
RES = 0.1; FPS = 30

# playback clock: 8x, 2x from 3 s before the gap to 8 s after it
T0 = max(D['live'][0, 0], D['replay_gyro'][0, 0]); T1 = min(D['live'][-1, 0], D['replay_gyro'][-1, 0])
times = []; t = T0
while t < T1:
    sp = 2.0 if g0 - 3 <= t <= g1 + 8 else 8.0
    times.append((t, sp)); t += sp / FPS

def align(pose):
    """Start at the origin facing +x, so both EKFs draw the same picture until the IMU re-init
    (the live EKF started before the bag, with another initial heading)."""
    p = pose.copy(); c, s = np.cos(-pose[0, 3]), np.sin(-pose[0, 3]); d = pose[:, 1:3] - pose[0, 1:3]
    p[:, 1] = c * d[:, 0] - s * d[:, 1]; p[:, 2] = s * d[:, 0] + c * d[:, 1]; p[:, 3] = pose[:, 3] - pose[0, 3]
    return p

def prep(name):
    pose, col, title = CFG[name]; pose = align(pose)
    pts = scan_points(D, pose)
    allp = np.vstack([p for _, p in pts])
    return dict(pose=pose, col=col, title=title, pts=pts, lo=np.percentile(allp, 0.5, axis=0) - 2, hi=np.percentile(allp, 99.5, axis=0) + 2)
P = {k: prep(k) for k in CFG}

def yaw_series(pose): y = np.degrees(np.unwrap(pose[:, 3])); return pose[:, 0] - t0, y - y[0]

class MapPanel:
    def __init__(s, ax, p, lo, hi):
        s.p = p; s.ax = ax; s.lo = lo; s.n = np.ceil((hi - lo) / RES).astype(int)
        s.H = np.zeros((s.n[1], s.n[0])); s.k = 0
        s.im = ax.imshow(s.H, origin='lower', extent=[lo[0], lo[0] + s.n[0] * RES, lo[1], lo[1] + s.n[1] * RES], cmap='gray_r', vmin=0, vmax=2.5)
        s.tr, = ax.plot([], [], color=p['col'], lw=2); s.sc, = ax.plot([], [], '.', color='#e53935', ms=2.5)
        s.car, = ax.plot([], [], marker=(3, 0, 0), color=p['col'], ms=16, mec='k')
        ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
        s.yu = np.unwrap(p['pose'][:, 3])
    def update(s, t):
        pts = s.p['pts']; last = None
        while s.k < len(pts) and pts[s.k][0] <= t:
            q = ((pts[s.k][1] - s.lo) / RES).astype(int); ok = (q[:, 0] >= 0) & (q[:, 1] >= 0) & (q[:, 0] < s.n[0]) & (q[:, 1] < s.n[1])
            np.add.at(s.H, (q[ok, 1], q[ok, 0]), 1); last = pts[s.k][1]; s.k += 1
        s.im.set_data(np.log1p(s.H))
        if last is not None: s.sc.set_data(last[:, 0], last[:, 1])
        pose = s.p['pose']; j = np.searchsorted(pose[:, 0], t)
        s.tr.set_data(pose[:j, 1], pose[:j, 2])
        if j > 0:
            s.car.set_data([pose[j - 1, 1]], [pose[j - 1, 2]]); s.car.set_marker((3, 0, np.degrees(s.yu[j - 1]) - 90))

def yaw_panel(ax, names):
    ax.axvspan(g0 - t0, g1 - t0, color='#ffcdd2', alpha=0.7, lw=0)
    curs = []
    for n in names:
        x, y = yaw_series(P[n]['pose']); ax.plot(x, y, color=P[n]['col'], lw=0.8, alpha=0.25)
        l, = ax.plot([], [], color=P[n]['col'], lw=2.2, label=P[n]['title'].split('  ')[1]); curs.append((l, x, y))
    ax.set_xlim(T0 - t0, T1 - t0); ax.grid(alpha=0.3); ax.set_xlabel('시간 (s)'); ax.set_ylabel('EKF yaw (°)')
    if len(names) > 1: ax.legend(loc='lower left', fontsize=9)
    v = ax.axvline(0, color='k', lw=1)
    def upd(t):
        for l, x, y in curs: j = np.searchsorted(x, t - t0); l.set_data(x[:j], y[:j])
        v.set_xdata([t - t0, t - t0])
    return upd

def status(t):
    if t < g0: return 'IMU 정상', '#2e7d32'
    if t < g1: return f'IMU 끊김 {t - g0:4.1f} s', '#c62828'
    if t < g1 + 4: return f'IMU 재초기화: 절대 yaw {gjump:+.0f}°', '#c62828'
    return 'IMU 정상 (재초기화 뒤)', '#2e7d32'

def render(fname, names):
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100); cv = FigureCanvasAgg(fig)
    lo = np.minimum.reduce([P[n]['lo'] for n in names]); hi = np.maximum.reduce([P[n]['hi'] for n in names])
    if len(names) == 1:
        fig.suptitle(P[names[0]]['title'], fontsize=18, color=P[names[0]]['col'], weight='bold')
        maps = [MapPanel(fig.add_axes([0.01, 0.02, 0.58, 0.88]), P[names[0]], lo, hi)]
        yu = yaw_panel(fig.add_axes([0.66, 0.45, 0.32, 0.42]), names)
        txt = fig.text(0.66, 0.30, '', fontsize=15, weight='bold'); clk = fig.text(0.66, 0.20, '', fontsize=13)
        fig.text(0.66, 0.06, '회색 = 누적된 LiDAR 점 (EKF 자세로 배치)\n빨강 = 현재 스캔,  선 = EKF 궤적', fontsize=11, color='#555555')
    else:
        fig.suptitle('같은 1층 주행 데이터, EKF yaw 소스만 다름', fontsize=18, weight='bold')
        maps = []
        for i, n in enumerate(names):
            ax = fig.add_axes([0.01 + 0.5 * i, 0.30, 0.48, 0.58]); ax.set_title(P[n]['title'], fontsize=12, color=P[n]['col'], weight='bold')
            maps.append(MapPanel(ax, P[n], lo, hi))
        yu = yaw_panel(fig.add_axes([0.07, 0.07, 0.62, 0.18]), names)
        txt = fig.text(0.73, 0.17, '', fontsize=14, weight='bold'); clk = fig.text(0.73, 0.09, '', fontsize=12)
    w = cv2.VideoWriter(os.path.join(OUT, fname), cv2.VideoWriter_fourcc(*'avc1'), FPS, (1280, 720))
    assert w.isOpened()
    for t, sp in times:
        for m in maps: m.update(t)
        yu(t); s, col = status(t); txt.set_text(s); txt.set_color(col)
        clk.set_text(f't = {t - t0:6.1f} s   재생 ×{sp:.0f}')
        cv.draw(); img = np.asarray(cv.buffer_rgba())[:, :, :3]
        w.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    # hold the last frame 2 s
    for _ in range(2 * FPS): w.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    cv2.imwrite(os.path.join(OUT, fname.replace('.mp4', '_last.png')), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    w.release(); plt.close(fig); print(fname, len(times), 'frames')

which = sys.argv[3:] or ['before', 'after', 'both']
if 'before' in which: render('06_before_imu_abs_yaw.mp4', ['before'])
if 'after' in which: render('07_after_imu_gyro.mp4', ['after'])
if 'both' in which: render('08_before_after.mp4', ['before', 'after'])

import sys, numpy as np
import task_FR16 as T
from FR16_probe import *
# replay the failing trial of probe2 (seed 5, 3.6 -3.6, K=10, sigma 0.01) and show the rank of the cell nearest the truth
px, py, K, sigma, N = 3.6, -3.6, 10, 0.01, 30
rng = np.random.default_rng(5); sid = T.imu_sid(m)
for i in range(N):
    yaw = rng.uniform(-np.pi, np.pi); place(px, py, yaw)
    o = d.site_xpos[sid].copy(); Rt = d.site_xmat[sid].reshape(3, 3); Rl = T.Rz(-T.yaw_of(Rt)) @ Rt
    scans = [T.lidar(m, d, rng) for _ in range(K)]; r = np.mean([s[1] for s in scans], 0)
    src, dirs, rr = T.leveled(scans[0][0], r, Rl)
    if len(src) < 15: continue
    x0 = np.array([o[0] + rng.normal(0, 1), o[1] + rng.normal(0, 1), yaw + rng.normal(0, np.radians(5))])
    P0 = np.diag([1, 1, np.radians(5) ** 2]); x, cov, info = T.match(src, dirs[::3], rr[::3], x0, P0, sigma=sigma)
    if np.hypot(*(x[:2] - o[:2])) > 0.1:
        print('trial', i, 'x0 off', np.round(x0[:2] - o[:2], 2), 'yaw off deg', np.round(np.degrees(T.wrap(x0[2] - yaw)), 1), 'returned', np.round(x - [o[0], o[1], yaw], 3), 'n src', len(src))
        Pi = np.linalg.inv(P0); xt = np.array([o[0], o[1], T.yaw_of(Rt)])
        for sg0 in (0.1, 0.05):
            xs = T._gn(src, xt + [0.1, 0.1, 0.05], x0, Pi, sg0, 0.2, 10)[0]; print('GN from truth+offset at sg', sg0, np.round(xs - xt, 3))

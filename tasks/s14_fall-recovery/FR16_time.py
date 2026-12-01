import time, numpy as np
import task_FR16 as T
from FR16_probe import *
rng = np.random.default_rng(3); sid = T.imu_sid(m)
for px, py, sp in [(3.6, -3.6, 1.0), (3.6, -3.6, 3.0), (2, 4.2, 6.0)]:
    yaw = 0.7; place(px, py, yaw); o = d.site_xpos[sid].copy(); Rt = d.site_xmat[sid].reshape(3, 3); Rl = T.Rz(-T.yaw_of(Rt)) @ Rt
    scans = [T.lidar(m, d, rng) for _ in range(10)]; r = np.mean([s[1] for s in scans], 0)
    src, dirs, rr = T.leveled(scans[0][0], r, Rl)
    sg = 1.0 + 0.5 * sp
    x0 = np.array([o[0] + 0.5, o[1] - 0.5, yaw + 0.05]); P0 = np.diag([sg ** 2, sg ** 2, np.radians(5) ** 2])
    t = time.process_time(); w = time.time(); T.match(src, dirs[::3], rr[::3], x0, P0, sigma=0.01, nk=10); print('prior sd %.1f m: cpu %.2f s wall %.2f s' % (sg, time.process_time() - t, time.time() - w))
import cProfile, pstats
cProfile.run("T.match(src, dirs[::3], rr[::3], x0, P0, sigma=0.01, nk=10)", '/tmp/fr16_prof')
pstats.Stats('/tmp/fr16_prof').sort_stats('cumtime').print_stats(8)

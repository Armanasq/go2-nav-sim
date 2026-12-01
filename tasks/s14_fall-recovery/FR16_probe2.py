"""Failure analysis of the matcher: cost of the returned pose against the cost of the GN solution started at the true pose. read-only probe."""
import sys, numpy as np
import task_FR16 as T
from FR16_probe import *
def run(px, py, K, sigma, N, seed=5, sp=1.0):
    rng = np.random.default_rng(seed); sid = T.imu_sid(m); out = []
    for _ in range(N):
        yaw = rng.uniform(-np.pi, np.pi); place(px, py, yaw)
        o = d.site_xpos[sid].copy(); Rt = d.site_xmat[sid].reshape(3, 3); Rl = T.Rz(-T.yaw_of(Rt)) @ Rt
        scans = [T.lidar(m, d, rng) for _ in range(K)]
        r = np.mean([s[1] for s in scans], 0)
        src, dirs, rr = T.leveled(scans[0][0], r, Rl)
        if len(src) < 15: continue
        x0 = np.array([o[0] + rng.normal(0, sp), o[1] + rng.normal(0, sp), yaw + rng.normal(0, np.radians(5))])
        P0 = np.diag([sp ** 2, sp ** 2, np.radians(5) ** 2]); Pi = np.linalg.inv(P0)
        x, cov, info = T.match(src, dirs[::3], rr[::3], x0, P0, sigma=sigma)
        xt = np.array([o[0], o[1], T.yaw_of(Rt)])
        xg, H, c, dist = T._gn(src, xt.copy(), x0, Pi, sigma, 0.2, 25); c += T.free_cost(xg, dirs[::3], rr[::3], sigma, 0.2)
        out.append((np.hypot(*(x[:2] - o[:2])), info['cost'], c, np.hypot(*(xg[:2] - o[:2])), np.degrees(T.wrap(xg[2] - xt[2]))))
    return np.array(out)
if __name__ == '__main__':
    px, py, K, sg, N = float(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4]), int(sys.argv[5])
    o = run(px, py, K, sg, N)
    bad = o[:, 0] > 0.1
    print('n', len(o), 'bad', bad.sum(), ' search failures (cost returned > cost of GN from truth + 1):', ((o[:, 1] > o[:, 2] + 1) & bad).sum())
    print('GN-from-truth error pos rms %.3f max %.3f yaw max %.2f' % (np.sqrt((o[:, 3] ** 2).mean()), o[:, 3].max(), np.abs(o[:, 4]).max()))
    for r in o[bad][:8]: print(np.round(r, 3))

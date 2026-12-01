"""Matcher accuracy of a standing robot placed at known poses (no fall): error of the fix against range, tilt and scan averaging. read-only probe."""
import sys, json, numpy as np, mujoco
import task_FR16 as T
entry = json.loads((T.HERE / 'acceptance.json').read_text())['FR16']
m, d, _ = T.build(0, entry.get('conditions'))
import sim
Q = sim.Q_STAND if hasattr(sim, 'Q_STAND') else None
def place(x, y, yaw, roll=0.0, pitch=0.0, z=0.33):
    d.qpos[:] = 0; d.qpos[7:] = Q
    Rm = T.Rz(yaw) @ T.Ry(pitch) @ T.Rx(roll)
    q = np.zeros(4); mujoco.mju_mat2Quat(q, Rm.ravel())
    d.qpos[0:3] = [x, y, z]; d.qpos[3:7] = q
    mujoco.mj_forward(m, d)
def fix_once(rng, x0, P0, Rl, nscan=1, sigma=0.03):
    ub, r = T.lidar(m, d, rng)
    src, dirs, rr = T.leveled(ub, r, Rl)
    x, cov, info = T.match(src, dirs[::3], rr[::3], x0, P0, sigma=sigma, nk=K)
    return x, cov, info

def trial(rng, px, py, K=1, sigma=0.03, roll=0.0, pitch=0.0, sp=1.0):
    sid = T.imu_sid(m)
    yaw = rng.uniform(-np.pi, np.pi)
    place(px, py, yaw, roll, pitch)
    o = d.site_xpos[sid].copy(); Rt = d.site_xmat[sid].reshape(3, 3)
    Rl = T.Rz(-T.yaw_of(Rt)) @ Rt
    scans = [T.lidar(m, d, rng) for _ in range(K)]
    ub = scans[0][0]; r = np.mean([s[1] for s in scans], 0)
    src, dirs, rr = T.leveled(ub, r, Rl)
    if len(src) < 15: return None
    x0 = np.array([o[0] + rng.normal(0, sp), o[1] + rng.normal(0, sp), yaw + rng.normal(0, np.radians(5))])
    P0 = np.diag([sp ** 2, sp ** 2, np.radians(5) ** 2])
    x, cov, info = T.match(src, dirs[::3], rr[::3], x0, P0, sigma=sigma, nk=K)
    e = x[:2] - o[:2]; ey = np.degrees(T.wrap(x[2] - T.yaw_of(Rt)))
    return np.hypot(*e), ey, info['n_in'], np.sqrt(np.diag(cov))
if __name__ == '__main__':
    N = int(sys.argv[1]); cfgs = [(10, 0.01)]
    for (px, py) in [(3.6, -3.6), (2, 4.2), (-1.5, -2.5), (4.5, 2.5)]:
        for K, sg in cfgs:
            rng = np.random.default_rng(7)
            R = [trial(rng, px, py, K, sg) for _ in range(N)]; R = [r for r in R if r]
            pe = np.array([r[0] for r in R]); ye = np.array([r[1] for r in R])
            print('(%.1f,%.1f) K=%d sigma=%.2f n=%d pos rms %.3f max %.3f | yaw rms %.2f max %.2f | claimed sd %s hits %d' % (px, py, K, sg, len(R), np.sqrt((pe ** 2).mean()), pe.max(), np.sqrt((ye ** 2).mean()), np.abs(ye).max(), np.round(np.mean([r[3] for r in R], 0), 3), np.mean([r[2] for r in R])), flush=True)

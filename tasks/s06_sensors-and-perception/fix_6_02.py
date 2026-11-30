#!/usr/bin/env python3
"""6.02 turn rate, compared over whole gait periods. usage: python3 fix_6_02.py [runs] [out-name]   (writes results/<out-name>.json)
Fresh stock simulator per run, 100 Hz /imu/data. Turn +0.5 then
-0.5 rad/s as in run.py t602. Rate over a block of T s = (yaw at block end - yaw at block start) / T for /odom_gt, and the integral
of gyro z over the block / T for the gyro; non-overlapping blocks of T = 1 s in the last 5 s of each turn; metric = RMS of
(gyro rate - true rate) over blocks, plus the relative error of the mean rate. Acceptance.json thresholds unchanged (0.02, 1 %)."""
import json, math, pathlib, subprocess, sys, time
import numpy as np
import run as R
from run import rclpy, Imu, qos_profile_sensor_data, stamp, pc, ACC, HERE, ROOT

OUT = pathlib.Path('/tmp/fix_72/l602'); OUT.mkdir(parents=True, exist_ok=True)


class Fast(R.Probe):
    def __init__(self):
        super().__init__()
        self.fast = []                       # unused: the stock 100 Hz /imu/data is what 6.02 measures


def start(n):
    subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    n.tf.clear(); time.sleep(3)
    subprocess.Popen(['ros2', 'launch', 'go2_nav_sim', 'sim.launch.py', f'world:={R.WORLDS["arena"]}', 'headless:=True'],
                     stdout=open(OUT / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    n.grab(Imu, 'imu/data', timeout=300)
    n.stand(8.0)


def block_rates(t, w, Gt, yaw, t_lo, t_hi, T):
    """Per non-overlapping block of T s in [t_lo, t_hi]: (gyro integral / T, true yaw increment / T)."""
    edges = np.arange(t_lo, t_hi - 1e-9, T)
    cum = np.concatenate([[0], np.cumsum(0.5 * (w[1:] + w[:-1]) * np.diff(t))])        # trapezoid integral of gyro z
    th = np.interp(np.append(edges, edges[-1] + T), t, cum)
    ps = np.interp(np.append(edges, edges[-1] + T), Gt, np.unwrap(yaw))
    return np.diff(th) / T, np.diff(ps) / T


def one(n, Ts=(0.2, 0.5, 1.0, 2.0)):
    n.clear(); marks = []
    for wz, dur in ((0, 2), (0.5, 8), (0, 2), (-0.5, 8), (0, 3)):
        t0 = n.now(); n.drive(0, wz, dur); marks.append((t0, n.now(), wz))
    I, G = np.array(n.imu), np.array(n.gt); F = I
    out = dict(windows=[])
    gz_at_gt = np.interp(G[:, 0], I[:, 0], I[:, 3])
    for T in Ts:
        r = {}
        for tag, (t, w) in dict(fast1k=(F[:, 0], F[:, 3]), raw100=(I[:, 0], I[:, 3])).items():
            err, mean_rel, rr = [], [], []
            for t0, t1, wz in marks:
                if wz == 0:
                    continue
                g, p = block_rates(t, w, G[:, 0], G[:, 6], t1 - 5, t1, T)
                err.append(np.sqrt(np.mean((g - p) ** 2))); mean_rel.append(abs(g.mean() - p.mean()) / abs(p.mean()))
            r[tag] = dict(rms=float(max(err)), mean_rel_error=float(max(mean_rel)))
        # standing: same blocks, no turn
        st = []
        for t0, t1, wz in marks:
            if wz == 0:
                g, p = block_rates(F[:, 0], F[:, 3], G[:, 0], G[:, 6], t0 + 0.5, t1, T); st.append(np.mean((g - p) ** 2))
        r['standing_rms_fast1k'] = float(np.sqrt(np.mean(st)))
        out[f'T{T}'] = r
    # the unchanged old measurement for reference
    old = []
    for t0, t1, wz in marks:
        if wz:
            s = (G[:, 0] >= t1 - 5) & (G[:, 0] <= t1); old.append(np.sqrt(np.mean((gz_at_gt[s] - G[s, 7]) ** 2)))
    out['old_rms_50hz'] = float(max(old))
    return out


if __name__ == '__main__':
    runs = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    name = sys.argv[2] if len(sys.argv) > 2 else '6.02_fix'
    res = []
    rclpy.init(); n = Fast()
    try:
        for k in range(runs):
            start(n); m = one(n); n.send(0.0); res.append(m)
            print(f'run {k+1}/{runs} old {m["old_rms_50hz"]:.4f}', {T: (round(m[T]['fast1k']['rms'], 4), round(m[T]['raw100']['rms'], 4), round(m[T]['standing_rms_fast1k'], 4)) for T in m if T.startswith('T')}, flush=True)
    finally:
        n.send(0.0)
        subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    (HERE / 'results' / f'{name}.json').write_text(json.dumps(dict(id='6.02', runs=res), indent=2) + '\n')

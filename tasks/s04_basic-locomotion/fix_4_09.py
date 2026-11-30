"""4.09 turn 45 deg with heading feedback from the on-board gyro.
Open loop (wz = 0.5 rad/s for 1.571 s) loses about 6 deg: CHAMP starts to rotate ~0.3 s after the command. Here the command is
held until the integrated gyro heading reaches target - LEAD (the angle that is still gained after the command is removed).
  python3 fix_4_09.py [--keep] [--lead DEG] [--n N] [--tag T]"""
import argparse
import math
import sys
import threading
import time

import numpy as np
from sensor_msgs.msg import Imu

import gait as g

R = sys.modules['__main__'] if hasattr(sys.modules['__main__'], 'drive') else __import__('run')   # one module, one ROS node
import matplotlib.pyplot as plt  # noqa: E402

W = 0.5            # rad/s, commanded turn rate
LEAD_DEG = 3.5     # deg still gained after the stop command: mean 2.5 deg coast plus 0.05 s command tick, from 14 calibration runs
STAND = 1.0        # s standing before the turn: also used to estimate the gyro bias


class Gyro:
    """Heading by integrating gyro z on the IMU stamps; bias = mean of the standing phase."""

    def __init__(self, n):
        self.rows, self.lock = [], threading.Lock()
        n.create_subscription(Imu, 'imu/data', self.cb, 200)

    def cb(self, m):
        with self.lock:
            self.rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z))

    def heading(self, t_from, bias):
        with self.lock:
            a = np.array([r for r in self.rows if r[0] >= t_from])
        if len(a) < 2:
            return 0.0
        return float(np.sum((a[1:, 1] - bias) * np.diff(a[:, 0])))

    def bias(self, t_from, t_to):
        with self.lock:
            a = np.array([r for r in self.rows if t_from <= r[0] <= t_to])
        return float(a[:, 1].mean()) if len(a) else 0.0


GYRO = []


def feedback_turn(name, deg, lead_deg=LEAD_DEG, tail=2.0):
    """Stand STAND s, turn at W until gyro heading >= deg - lead_deg (or 2.5x the nominal time), then zeros for tail s.
    Same npz layout as run.drive. Returns (run, log) with log = the gyro estimate at the stop."""
    n = R.node()
    if not GYRO:
        GYRO.append(Gyro(n))
    n.spin_until(lambda: n.now() > 0 and n.gt and n.feet)
    n.gt.clear(); n.feet.clear(); GYRO[0].rows.clear()
    th, t_nom = math.radians(deg), math.radians(deg) / W
    t0, tick, t_stop, est = n.now(), 0.0, None, 0.0
    cmd, bias = [], 0.0
    while True:
        time.sleep(0.002)
        t = n.now() - t0
        if t >= tick:
            tick += 0.05
            if t < STAND:
                w = 0.0
            else:
                if t_stop is None:
                    if t - STAND < 0.05:
                        bias = GYRO[0].bias(t0 + 0.2, t0 + STAND)
                    est = GYRO[0].heading(t0 + STAND, bias)
                    if est >= th - math.radians(lead_deg) or t - STAND > 2.5 * t_nom:
                        t_stop = t
                w = W if t_stop is None else 0.0
            n.send(0, 0, w); cmd.append((t, 0, 0, w))
        if t_stop is not None and t >= t_stop + tail:
            break
    for _ in range(3):
        n.send()
    gt, feet = np.array(n.gt), np.array(n.feet)
    gt[:, 0] -= t0; feet[:, 0] -= t0
    i0 = int(np.searchsorted(gt[:, 0], STAND))
    x0, y0, yaw0 = gt[i0, 1], gt[i0, 2], gt[i0, 4]
    pose = np.array([g.to_start(x, y, yaw, x0, y0, yaw0) for x, y, yaw in gt[:, [1, 2, 4]]])
    stand = feet[:, 0] < STAND
    clear = np.stack([feet[:, 3 + 3 * k] - np.median(feet[stand, 3 + 3 * k]) for k in range(4)], axis=1)
    run = dict(t=gt[:, 0], x=pose[:, 0], y=pose[:, 1], yaw=np.unwrap(pose[:, 2]), z=gt[:, 3], ft=feet[:, 0], feet=feet[:, 1:],
               clear=clear, cmd=np.array(cmd), pre=STAND, t_end=float(t_stop), gait=R.STATE['gait'] or 'default')
    R.RES.mkdir(exist_ok=True)
    np.savez_compressed(R.RES / f'{name}.npz', **run)
    return run, dict(stop_t=t_stop - STAND, gyro_deg=math.degrees(est), bias=bias)


def turn_4_09(lead_deg=LEAD_DEG):
    """Same metrics and figure as run.turn('4.09'), the turn itself closed on the gyro."""
    deg = R.TURNS['4.09']
    runs = []
    for name in R.rep_names('4.09'):
        run, lg = feedback_turn(name, deg, lead_deg)
        runs.append(dict(final_heading_deg=math.degrees(run['yaw'][-1]), heading_error_deg=math.degrees(run['yaw'][-1]) - deg,
                         position_drift_m=float(np.max(np.hypot(run['x'], run['y']))), **lg))
    e, d = R.spread(runs, 'heading_error_deg'), R.spread(runs, 'position_drift_m')
    met = dict(runs=runs, heading_error=e, drift=d, heading_error_deg=e['worst'], position_drift_m=d['max'],
               scored='worst of the repeats', method='gyro heading feedback', lead_deg=lead_deg)
    return met, figure(deg)


def figure(deg):
    fig, ax = plt.subplots(figsize=(6.0, 3.4))
    for lab, names, col in (('open loop, 1.571 s at 0.5 rad/s', [f'4.09_openloop{s}' for s in ('', '_r1', '_r2')], 'C1'),
                            ('gyro feedback', R.rep_names('4.09'), 'C0')):
        for i, nm in enumerate(names):
            r = R.load(nm)
            ax.plot(r['t'] - r['pre'], np.degrees(r['yaw']), color=col, lw=1.2, label=lab if i == 0 else None)
    ax.axhline(deg, color='k', ls=':', lw=1); ax.axhspan(deg - 5, deg + 5, color='k', alpha=0.06)
    ax.set_xlim(-0.2, 4); ax.set_xlabel('time since the turn command [s]'); ax.set_ylabel('heading [deg]')
    ax.set_title('4.09 turn 45 deg, three runs each (band: +-5 deg)'); ax.legend(fontsize=7.5)
    return R.save(fig, '4-09_turn_feedback')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--keep', action='store_true')
    ap.add_argument('--lead', type=float, default=LEAD_DEG)
    ap.add_argument('--n', type=int, default=3, help='free runs: names 4.09_fb<k>, not scored')
    ap.add_argument('--score', action='store_true', help='3 scored runs as 4.09, 4.09_r1, 4.09_r2')
    a = ap.parse_args()
    if a.keep:
        R.STATE['gait'] = 'default'
    else:
        R.bring_up()
    if a.score:
        met, _ = turn_4_09(a.lead)
        print(met['heading_error'], met['drift'], [(round(r['heading_error_deg'], 2), round(r['gyro_deg'], 2)) for r in met['runs']])
    else:
        for k in range(a.n):
            run, lg = feedback_turn(f'4.09_fb{k}', 45, a.lead)
            print(f"lead {a.lead} run {k}: final {math.degrees(run['yaw'][-1]):.2f} deg, {lg}", flush=True)
    R.node().send(); R.EXEC.shutdown(); R.SPIN[0].join(timeout=10); R.NODE.destroy_node(); R.rclpy.try_shutdown()

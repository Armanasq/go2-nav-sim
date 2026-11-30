#!/usr/bin/env python3
"""6.04 heading from the gyro, integrated from an anti-aliased stream. usage: python3 fix_6_04.py [runs] [out-name]  (-> results/<out-name>.json)
Each run starts a fresh simulator (launch/fix_6_04.launch.py: the course simulator plus /imu_fast/data, the same IMU sampled at the
1 kHz physics rate). The protocol is run.py t604 (turn to +90 deg by the integrated gyro, stand 3 s, back to 0, stand 3 s, stand 30 s).
Two heading estimates are integrated side by side from the same run: the stock 100 Hz /imu/data (before) and the 1 kHz stream
(after: the trapezoid sum of every 1 ms sample, i.e. a boxcar low-pass over each 10 ms before decimation, and finer). The turn control
and the checks use the 'after' estimate. Acceptance.json thresholds unchanged."""
import json, math, os, pathlib, subprocess, sys, time
import numpy as np
import run as R
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy
from run import rclpy, Imu, stamp, pc, ACC, HERE, ROOT

OUT = pathlib.Path('/tmp/fix_75/l604'); OUT.mkdir(parents=True, exist_ok=True)


class Fast(R.Probe):
    def __init__(self):
        super().__init__()
        self.fast = []; self.hf = 0.0; self._last = None; self.od = []
        self.create_subscription(Odometry, 'odom_fast', self.on_od, QoSProfile(depth=50000, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Imu, 'imu_fast/data', self.on_fast, QoSProfile(depth=50000, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_od(self, m):                                          # 1 kHz pose and twist of base_link (launch/fix_6_04.xacro)
        q, w = m.pose.pose.orientation, m.twist.twist.angular
        self.od.append((stamp(m), q.x, q.y, q.z, q.w, w.x, w.y, w.z))

    def on_fast(self, m):
        t, wz = stamp(m), m.angular_velocity.z
        self.fast.append((t, m.angular_velocity.x, m.angular_velocity.y, wz))
        if self._last is not None:
            self.hf += 0.5 * (wz + self._last[1]) * (t - self._last[0])       # running trapezoid: heading of the fast gyro
        self._last = (t, wz)


def start(n):
    subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    n.tf.clear(); time.sleep(3)
    subprocess.Popen(['ros2', 'launch', str(HERE / 'launch/fix_6_04.launch.py'), f'world:={R.WORLDS["arena"]}', 'headless:=True'],
                     stdout=open(OUT / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    n.grab(Imu, 'imu_fast/data', timeout=300)
    n.stand(8.0)


def one(n):
    n.clear(); n.fast.clear(); n.od.clear(); n.hf = 0.0; n._last = None; n.stand(2.0)
    n.hf = 0.0                                                  # heading starts at 0 here
    marks = []
    for target, wz in ((math.pi / 2, 0.5), (0.0, -0.5)):
        while not ((wz > 0 and n.hf >= target) or (wz < 0 and n.hf <= target)):
            n.send(0, wz); n.spin_for(0.02, sync=False)
        n.stand(3.0); marks.append(n.now())
    t_stand0 = n.now(); n.stand(30.0)
    I, F, G, O = np.array(n.imu), np.array(n.fast), np.array(n.gt), np.array(n.od)
    np.savez(OUT / f'raw_{int(time.time())}.npz', I=I, F=F, G=G, marks=marks, t_stand0=t_stand0, O=O)
    h_gt = np.unwrap(G[:, 6]) - G[0, 6]
    def err(T, w):                                              # integrated gyro minus true yaw, deg, zero at the first sample
        h = pc.integrate(T, w); g = np.interp(T, G[:, 0], h_gt)
        e = np.degrees(h - g - (h[0] - g[0]))
        return lambda t: float(np.interp(t, T, e)), e
    out = {}
    for tag, T, w in (('fast', F[:, 0], F[:, 3]), ('raw100', I[:, 0], I[:, 3])):
        at, e = err(T, w); t_end = T[-1]
        out[tag] = dict(turn_errors_deg=[at(t) for t in marks], standing_drift_deg=abs(at(t_end) - at(t_stand0)),
                        standing_signed_deg=at(t_end) - at(t_stand0),
                        standing_rate_mean_rads=float(w[T >= t_stand0].mean()), n=len(T),
                        rate_hz=(len(T) - 1) / (T[-1] - T[0]))
    f = out['fast']
    # zero-velocity update: bias = mean gyro z over the first 15 s of the stand, removed from the last 15 s
    T, w = F[:, 0], F[:, 3]; tm = t_stand0 + 15.0
    at_f, _ = err(T, w); bz = float(w[(T >= t_stand0) & (T < tm)].mean() - (np.interp(tm, G[:, 0], h_gt) - np.interp(t_stand0, G[:, 0], h_gt)) / 15.0)
    zupt = abs(at_f(T[-1]) - at_f(tm) - math.degrees(bz * (T[-1] - tm)))
    # simulator check: over the stand, does the integral of the simulator's own angular velocity equal the change of its pose?
    Os = O[O[:, 0] >= t_stand0]; x, y, z, wq = Os[:, 1:5].T
    pose = np.degrees([np.arctan2(2 * (wq * x + y * z), 1 - 2 * (x * x + y * y))[[0, -1]], np.arcsin(2 * (wq * y - z * x))[[0, -1]],
                       np.unwrap(np.arctan2(2 * (wq * z + x * y), 1 - 2 * (y * y + z * z)))[[0, -1]]])
    vel = np.degrees(np.trapz(Os[:, 5:8], Os[:, 0], axis=0))
    sim_check = dict(pose_change_rpy_deg=(pose[:, 1] - pose[:, 0]).tolist(), twist_integral_xyz_deg=vel.tolist())
    gt_stand = math.degrees(np.interp(F[-1, 0], G[:, 0], h_gt) - np.interp(t_stand0, G[:, 0], h_gt))
    return dict(turn_heading_error_deg=max(abs(e) for e in f['turn_errors_deg']), standing_drift_deg=f['standing_drift_deg'],
                true_turns_deg=[float(np.degrees(np.interp(t, G[:, 0], h_gt))) for t in marks],
                gt_yaw_change_standing_deg=gt_stand, zupt_last15s_drift_deg=zupt, sim_check=sim_check, fast=f, raw100=out['raw100'],
                raw100_turn_heading_error_deg=max(abs(e) for e in out['raw100']['turn_errors_deg']),
                raw100_standing_drift_deg=out['raw100']['standing_drift_deg'])


if __name__ == '__main__':
    runs = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    name = sys.argv[2] if len(sys.argv) > 2 else '6.04_fix'
    acc = ACC['6.04']; res = []
    rclpy.init(); n = Fast()
    try:
        for k in range(runs):
            start(n)
            m = one(n); n.send(0.0)
            ok = {c: bool(m[c] <= r['max']) for c, r in acc['checks'].items()}
            res.append(dict(metrics=m, checks=ok, passed=all(ok.values())))
            print(f'run {k+1}/{runs}', 'passed' if res[-1]['passed'] else 'failed',
                  {c: round(m[c], 4) for c in acc['checks']}, 'before(100Hz): turn', round(m['raw100_turn_heading_error_deg'], 3),
                  'drift', round(m['raw100_standing_drift_deg'], 3), 'zupt', round(m['zupt_last15s_drift_deg'], 3), 'twist/pose z', round(m['sim_check']['twist_integral_xyz_deg'][2], 2), round(m['sim_check']['pose_change_rpy_deg'][2], 2), flush=True)
    finally:
        n.send(0.0)
        subprocess.run(['bash', str(ROOT / 'scripts/stop.sh')], check=False)
    (HERE / 'results' / f'{name}.json').write_text(json.dumps(dict(
        id='6.04', method='heading integrated from the 1 kHz IMU stream (trapezoid over every sample)', thresholds=acc['checks'],
        runs_passed=sum(r['passed'] for r in res), runs_total=runs, runs=res), indent=2) + '\n')
    print(f'{sum(r["passed"] for r in res)} of {runs} passed')

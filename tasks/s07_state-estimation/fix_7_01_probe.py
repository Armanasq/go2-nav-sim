"""7.01 support: the simulator with the 1 kHz IMU (launch/go2_s07_sim.launch.py), a recorder for the three gyro streams and the
scoring of the two turns. Used by t701 in run.py and, for exploration, by `python3 fix_7_01.py` (one run, prints the errors)."""
import math
import os
import pathlib
import subprocess
import sys
import time

import numpy as np
import rclpy
from sensor_msgs.msg import Imu

import run as R  # exploration probe for 7.01: records the three IMU streams on the 1 kHz-IMU simulator and scores them
import estimation as es

LOG = pathlib.Path(os.environ.get('FIX71_LOGS', '/tmp/fix_71'))
LAUNCH = R.HERE / 'launch/go2_s07_sim.launch.py'
STREAMS = {'inst': 'imu/data', 'avg': 'imu/avg', 'fast': 'imu_fast/data'}      # 100 Hz sample, 100 Hz 10 ms mean, 1 kHz


def start_s07(n):
    """Fresh simulator with the 1 kHz IMU, robot on marker A. The estimation launch is not needed for a gyro test."""
    subprocess.run(['bash', str(R.ROOT / 'scripts/stop.sh')], check=False)
    time.sleep(3); n.tf.clear(); LOG.mkdir(exist_ok=True)
    subprocess.Popen(['ros2', 'launch', str(LAUNCH), f'world:={R.WORLDS["arena"]}', 'headless:=True'],
                     stdout=open(LOG / 'sim.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    for topic in STREAMS.values():
        n.grab(Imu, topic, timeout=300)
    (R.LOGS / 'world.txt').write_text('s07_imu')       # no other task's `ensure` reuses this stack: it restarts for another world name
    n.tf.clear(); n.stand(5.0)


def watch(n):
    """Record all three IMU streams under 'inst', 'avg', 'fast' (rows t, wx, wy, wz, roll, pitch). Subscribes once."""
    if getattr(n, '_fix71', False):
        return
    n._fix71 = True
    row = lambda m: (R.stamp(m), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z, *R.roll_pitch(m.orientation), R.yaw_of(m.orientation))
    for key, topic in STREAMS.items():
        n.create_subscription(Imu, topic, lambda m, k=key: n.rec(k, row, m), R.BE)


def record(n):
    """The protocol of acceptance.json: stand 5 s, +0.5 rad/s 6 s, stand 3 s, -0.5 rad/s 6 s, stand 3 s."""
    watch(n)
    n.start('inst', 'avg', 'fast', 'gt')
    s0 = n.stand(5.0); turns = []
    for wz in (0.5, -0.5):
        a, _ = n.drive(0.0, wz, 6.0); _, b = n.stand(3.0); turns.append((a, b, wz))
    s1 = n.stand(30.0) if os.environ.get('FIX71_LONGSTAND') else None
    return s0, turns, n.stop()


from fix_7_01 import zero_rate_update


def score(d, s0, turns, key, zupt=False):
    """Worst turn error [deg] of stream `key`, bias = mean z over the first standing window, plus the pieces."""
    I, G = d[key], d['gt']
    bias = float(I[(I[:, 0] >= s0[0]) & (I[:, 0] <= s0[1]), 3].mean())
    cor = es.integrate(I[:, 0], zero_rate_update(I[:, 0], I[:, 3]) if zupt else I[:, 3] - bias); gyaw = np.unwrap(G[:, 3]); errs = []
    for a, b, wz in turns:
        true = np.interp(b, G[:, 0], gyaw) - np.interp(a, G[:, 0], gyaw)
        errs.append(math.degrees(np.interp(b, I[:, 0], cor) - np.interp(a, I[:, 0], cor) - true))
    return dict(bias=bias, errors_deg=errs, worst_deg=max(abs(e) for e in errs))


if __name__ == '__main__':
    rclpy.init(); n = R.Probe()
    if '--no-start' not in sys.argv:
        start_s07(n)
    s0, turns, d = record(n)
    np.savez(LOG / f'rec_{int(time.time())}.npz', s0=s0, turns=np.array([t for t in turns]), **d)
    for k in STREAMS:
        s = score(d, s0, turns, k, zupt=True)
        print(f'{k:5s} n={len(d[k])} bias={s["bias"]:+.5f} errors={[round(e, 2) for e in s["errors_deg"]]} worst={s["worst_deg"]:.2f}')

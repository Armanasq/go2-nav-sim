"""7.10 support. `python3 fix_7_10.py rec TAG...` starts a fresh simulator per tag (logs in /tmp/fix_74/logs), stands 2 s, walks 10 s at
0.25 m/s and saves the raw base_link clouds, IMU, ground truth and commands to /tmp/fix_74/walk_TAG.npz, so the measurement and
the filter can be developed offline. `python3 fix_7_10.py run` runs task 7.10 of run.py (3 fresh simulators) with the private log folder."""
import pathlib
import sys

import numpy as np
import rclpy
from sensor_msgs.msg import Imu

import run as R

R.LOGS = pathlib.Path('/tmp/fix_74/logs'); R.LOGS.mkdir(parents=True, exist_ok=True)


def record(n, tag):
    R.ensure(n, 'arena', True)
    acc = []
    sub = n.create_subscription(Imu, 'imu/data', lambda m: acc.append((R.stamp(m), m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)), R.BE)
    n.start('scan', 'gt', 'cloud', 'imu'); s0, s1 = n.stand(2.0); w0, w1 = n.drive(0.25, 0.0, 10.0); n.stand(0.5)
    d = n.stop(); n.destroy_subscription(sub)
    C = np.empty(len(d['cloud']), object); ts = np.array([R.stamp(m) for m in d['cloud']])
    for i, m in enumerate(d['cloud']):
        C[i] = n.to_base(m, 'base_link')
    np.savez(f'/tmp/fix_74/walk_{tag}.npz', C=C, ts=ts, imu=d['imu'], acc=np.array(acc), gt=d['gt'], scan=d['scan'], win=np.array([s0, s1, w0, w1]))
    print('saved', tag, len(C), flush=True)


if __name__ == '__main__':
    rclpy.init(); n = R.Probe()
    try:
        if sys.argv[1] == 'rec':
            for tag in sys.argv[2:]:
                R.start_stack(n, 'arena'); record(n, tag)
        else:
            R.run(n, '7.10')
    finally:
        n.send(0.0)

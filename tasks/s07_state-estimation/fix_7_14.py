"""7.14 support: two laps of the square with the p03 Follower on lidar_odom_se2 (yaw solved from the scans, lidar_odom.py
fix_yaw:=false) instead of the EKF /odom whose yaw is the integrated gyro. Every source is scored against /odom_gt."""
import math
import pathlib
import sys
import time

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent


def run_laps(n, R, laps, topic, keys):
    """R.square with the follower on `topic` instead of 'odom'."""
    x0, y0, a0 = n.latest(topic)
    pts = [(x0 + c * math.cos(a0) - s * math.sin(a0), y0 + c * math.sin(a0) + s * math.cos(a0))
           for _ in range(laps) for c, s in R.shapes.square_corners(R.SIDE)]
    f = R.shapes.Follower(pts, final_yaw=a0)
    cur = {}
    sub = n.create_subscription(R.Odometry, topic, lambda m: cur.update(p=(m.pose.pose.position.x, m.pose.pose.position.y,
                                R.yaw_of(m.pose.pose.orientation))), R.BE)
    n.start(*keys); n.stand(1.0); t0, wall0 = n.now(), time.time()
    while n.now() - t0 < 200.0 * laps:
        cmd = f.step(n.now(), *cur['p'])
        if cmd is None:
            break
        n.send(cmd[0], cmd[1]); n.spin_for(0.05)
    n.stand(2.0)
    n.destroy_subscription(sub)
    d = n.stop(); d['rtf'] = (n.now() - t0) / (time.time() - wall0); d['finished'] = cmd is None
    return d


def t714(n, R, topic='lidar_odom_se2'):
    p = R.node_proc('lidar_odom_se2', 'lidar_odom_se2', fix_yaw='false')
    n.watch('lidar_odom_se2', 'se2')
    n.grab(R.Odometry, 'lidar_odom_se2', timeout=60)
    try:
        d = run_laps(n, R, 2, topic, ('gt', 'odom', 'lo', 'imu', 'se2'))
    finally:
        R.stop_group(p)
    G = d['gt']; out = {}
    for key in ('se2', 'odom', 'lo'):
        e, g, err, yerr = R.scored(d[key], G)
        out[key] = (e, dict(final_error_m=float(err[-1]), final_error_pct_of_path=100 * float(err[-1]) / R.es.path_length(g[:, 1:3]),
                            final_yaw_error_deg=float(yerr[-1]), max_error_m=float(err.max())))
    path = R.es.path_length(R.es.anchored(d['se2'][:, :4], G[:, :4])[1][:, 1:3])
    home = float(np.hypot(*(G[-1, 1:3] - G[0, 1:3])))
    fig = R.path_fig(G, [(out['se2'][0], 'lidar odometry, yaw from scans', R.fs.C['est']), (out['odom'][0], 'stack EKF /odom', R.fs.C['muted'])],
                     f'7.14 two laps: {100 * out["se2"][1]["final_error_m"]:.1f} cm, {out["se2"][1]["final_yaw_error_deg"]:.1f} deg off at the end',
                     '7.14_return')
    m = dict(out['se2'][1], path_m=path, true_distance_from_start_m=home,
             true_yaw_change_deg=math.degrees(R.es.wrap(G[-1, 3] - G[0, 3])), rtf=d['rtf'], follower_finished=d['finished'])
    for k in ('odom', 'lo'):
        for a, b in out[k][1].items():
            m[f'{k}_{a}'] = b
    return m, [fig]


if __name__ == '__main__':       # python3 fix_7_14.py [one]: task 7.14 of run.py with private logs; 'one' = a single run
    import rclpy
    import run as R
    R.LOGS = pathlib.Path('/tmp/fix_73/logs'); R.LOGS.mkdir(parents=True, exist_ok=True)
    if sys.argv[1:] == ['one']:
        R.ACC['7.14']['runs'] = 1
    rclpy.init(); n = R.Probe()
    try:
        R.run(n, '7.14')
    finally:
        n.send(0.0)

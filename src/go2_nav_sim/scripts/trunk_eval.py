#!/usr/bin/env python3
"""base_footprint -> base_link and /scan quality from a recorded run, against simulator ground truth.   usage: trunk_eval.py BAG_DIR [--json OUT]

  height     : z of TF base_footprint -> base_link against /odom_gt z (the floor is at world z = 0), at each TF stamp
  roll, pitch: of the same TF against those of /odom_gt (with CHAMP's constant TF they are 0, so the error is the true tilt)
  scan       : every /scan endpoint placed with the ground-truth pose at its stamp; the share within 0.10 m of an occupied cell
               of the arena map. Floor hits and tilt-displaced returns land in free space and lower it.
  gyro bias  : last value of lidar_odom's /diagnostics status, and the still time it came from."""
import argparse, json, math, os
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.ndimage import distance_transform_edt

A = (-4.5, -3.5)
MAP = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'maps', 'arena.pgm')   # resolution 0.05, origin (-6.5, -5.5): arena.yaml
RES, ORIGIN = 0.05, (-6.5, -5.5)
stamp = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def rpy(q):
    return (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)), math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def read_pgm(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        w, h = map(int, f.readline().split()); f.readline()
        return np.frombuffer(f.read(w * h), np.uint8).reshape(h, w)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('bag'); ap.add_argument('--json'); a = ap.parse_args()
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    tf, gt, scans, diag = [], [], [], None
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic not in ('/tf', '/odom_gt', '/scan', '/diagnostics'):
            continue
        m = deserialize_message(data, types[topic])
        if topic == '/tf':
            tf += [(stamp(t.header), t.transform.translation.z, *rpy(t.transform.rotation)[:2]) for t in m.transforms
                   if t.header.frame_id == 'base_footprint' and t.child_frame_id == 'base_link']
        elif topic == '/odom_gt':
            p = m.pose.pose; gt.append((stamp(m.header), p.position.x + A[0], p.position.y + A[1], p.position.z, *rpy(p.orientation)))
        elif topic == '/scan':
            scans.append((stamp(m.header), m.angle_min, m.angle_increment, np.array(m.ranges, np.float32), m.range_max))
        else:
            diag = next(([kv.value for kv in s.values] for s in m.status if s.name == 'lidar_odom: gyro z bias'), diag)
    g = np.array(sorted(gt)); T = np.array(sorted(tf)); T = T[(T[:, 0] >= g[0, 0]) & (T[:, 0] <= g[-1, 0])]
    gi = lambda t, k: np.interp(t, g[:, 0], np.unwrap(g[:, k]) if k >= 4 else g[:, k])
    dz = T[:, 1] - gi(T[:, 0], 3); dr = np.degrees(T[:, 2] - gi(T[:, 0], 4)); dp = np.degrees(T[:, 3] - gi(T[:, 0], 5))
    occ = read_pgm(MAP) < 0.35 * 255; dist = distance_transform_edt(~occ) * RES; H, W = occ.shape
    hit = n = 0
    for t, a0, da, rg, rmax in scans:
        if not g[0, 0] <= t <= g[-1, 0]:
            continue
        ok = np.isfinite(rg) & (rg < rmax); ang = a0 + da * np.nonzero(ok)[0]; x, y, yaw = gi(t, 1), gi(t, 2), gi(t, 6)
        px, py = x + rg[ok] * np.cos(yaw + ang), y + rg[ok] * np.sin(yaw + ang)
        c = ((px - ORIGIN[0]) / RES).astype(int); rw = (H - 1 - (py - ORIGIN[1]) / RES).astype(int)
        inside = (c >= 0) & (c < W) & (rw >= 0) & (rw < H)
        hit += int((dist[rw[inside], c[inside]] < 0.10).sum()); n += len(px)
    rms = lambda e: round(float(np.sqrt(np.mean(np.square(e)))), 2)
    res = dict(tf_samples=int(len(T)), height_tf_mean_m=round(float(T[:, 1].mean()), 3), height_gt_mean_m=round(float(g[:, 3].mean()), 3),
               height_err_mean_cm=round(100 * float(dz.mean()), 1), height_err_rmse_cm=round(100 * float(np.sqrt((dz ** 2).mean())), 1),
               roll_err_rmse_deg=rms(dr), pitch_err_rmse_deg=rms(dp), gt_tilt_rms_deg=rms(np.hypot(np.degrees(g[:, 4]), np.degrees(g[:, 5]))),
               scan_on_map_pct=round(100 * hit / max(n, 1), 2), scan_points=n,
               gyro_bias_rad_s=float(diag[0]) if diag else None, gyro_bias_still_s=float(diag[1]) if diag else None)
    print(json.dumps(res, indent=2))
    if a.json:
        open(a.json, 'w').write(json.dumps(res, indent=2) + '\n')


if __name__ == '__main__':
    main()

"""7.03 support: stance-leg velocity with the foot modelled as a rolling sphere (the contact point is at rest, not the sphere's
centre), and the measurement of the 7.03 walk. t703 in run.py calls walk_metrics(n, run_module).
Exploration: `python3 fix_7_03.py rec a b` (simulator logs in /tmp/fix_72, walks saved to /tmp/fix_72/walk_*.npz),
`python3 fix_7_03.py run` (task 7.03 with the same private log folder)."""
import math
import os
import pathlib
import re
import sys

import numpy as np


def foot_radius(urdf, leg='lf'):
    """Radius [m] of the collision sphere of <leg>_foot_link, read from the URDF string."""
    link = re.search(rf'<link name="{leg}_foot_link">.*?</link>', urdf, re.S).group(0)
    return float(re.search(r'<collision>.*?<sphere radius="([^"]+)"', link, re.S).group(1))


def leg_velocity_rolling(legs, chains, t, q, rp, w, radius):
    """Base velocity in base_link from the stance feet when the foot is a sphere of the given radius that rolls without slipping.
    q: dict leg -> (N, 3) joint angles; rp: (N, 2) roll, pitch from the IMU; w: (N, 3) gyro. Same stance guess as
    estimation.leg_velocity (the trot diagonal whose feet are lower). Returns (v rolling (N, 3), v centre-at-rest (N, 3))."""
    N = len(t); P = np.zeros((N, 4, 3)); Wf = np.zeros((N, 4, 3))
    for k, leg in enumerate(legs.LEGS):
        qd = np.gradient(q[leg], t, axis=0)
        for i in range(N):
            P[i, k] = legs.foot_and_jacobian(chains[leg], q[leg][i])[0]
            R, ax = np.eye(3), []
            for (off, axis), qi in zip(chains[leg][0], q[leg][i]):
                ax.append(R @ axis); R = R @ legs.rot(axis, qi)
            Wf[i, k] = w[i] + np.stack(ax, 1) @ qd[i]               # absolute angular velocity of the foot link, in base_link
    roll, pitch = rp[:, 0], rp[:, 1]
    up = np.stack([-np.sin(pitch), np.sin(roll) * np.cos(pitch), np.cos(roll) * np.cos(pitch)], 1)    # world z in base_link
    vfeet = -np.cross(w[:, None, :], P) - np.gradient(P, t, axis=0)       # velocity of the base if the sphere centre were at rest
    vrol = vfeet + np.cross(Wf, radius * up[:, None, :])                  # centre moves at omega_foot x (r up)
    first = (P[:, 0, 2] + P[:, 3, 2]) < (P[:, 1, 2] + P[:, 2, 2])
    pick = lambda v: np.where(first[:, None], v[:, [0, 3]].mean(1), v[:, [1, 2]].mean(1))
    return pick(vrol), pick(vfeet), P


def walk_metrics(n, R):
    """Stand 3 s, walk 10 s at 0.25 m/s, stand 1 s (as leg_walk of run.py) with the rolling-foot velocity; the old centre-at-rest
    estimate of the same walk is reported next to it. R is the run module (Probe, helpers)."""
    import estimation as es
    from std_msgs.msg import String
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    legs = es.legs()
    urdf = n.grab(String, 'robot_description', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                          reliability=ReliabilityPolicy.RELIABLE)).data
    chains = legs.leg_chains(urdf); radius = foot_radius(urdf)
    n.start('js', 'imu', 'gt', 'raw')
    s = n.stand(3.0); w0, w1 = n.drive(0.25, 0.0, 10.0); n.stand(1.0)
    d = n.stop(); I, G = d['imu'], d['gt']
    js = [r for r in d['js'] if I[0, 0] <= r[0] <= I[-1, 0]]
    t = np.array([r[0] for r in js])
    q = {leg: np.array([[r[1][f'{leg}_{p}_joint'] for p in ('hip', 'upper_leg', 'lower_leg')] for r in js]) for leg in legs.LEGS}
    w = np.stack([np.interp(t, I[:, 0], I[:, k]) for k in (1, 2, 3)], 1)
    rp = np.stack([np.interp(t, I[:, 0], I[:, k]) for k in (4, 5)], 1)
    m, curves = score(es, R, t, q, rp, w, G, s, w0, w1, legs, chains, radius)
    raw = d.get('raw', np.empty((0, 6)))
    m.update(champ_odom_raw_messages=len(raw), champ_odom_raw_path_m=es.path_length(raw[:, 1:3]) if len(raw) > 1 else 0.0,
             foot_contacts_publishers=n.count_publishers('/foot_contacts'))
    return m, curves


def score(es, R, t, q, rp, w, G, s, w0, w1, legs, chains, radius):
    v, v0, P = leg_velocity_rolling(legs, chains, t, q, rp, w, radius)
    vb = np.array([R.quat_R(*g[8:12]).T @ g[5:8] for g in G])
    edges = np.arange(t[0], t[-1], 0.1); mid = edges[:-1] + 0.05
    leg_f, leg_l = es.bin_mean(t, v[:, 0], edges), es.bin_mean(t, v[:, 1], edges)
    old_f = es.bin_mean(t, v0[:, 0], edges)
    true_f, true_l = np.interp(mid, G[:, 0], vb[:, 0]), np.interp(mid, G[:, 0], vb[:, 1])
    walk = (true_f > 0.1) & np.isfinite(leg_f)
    standing = float(np.abs(np.gradient(P, t, axis=0)[(t >= s[0]) & (t <= s[1])]).mean())
    inw = (t >= w0) & (t <= w1 + 1.0)
    dist = lambda x: float(np.sum(x[inw][:-1] * np.diff(t[inw])))
    gw = G[(G[:, 0] >= w0) & (G[:, 0] <= w1 + 1.0)]
    true_dist = float(np.dot(gw[-1, 1:3] - gw[0, 1:3], [math.cos(gw[0, 3]), math.sin(gw[0, 3])]))
    slip = np.hypot(true_f - leg_f, true_l - leg_l)[walk]
    pct = lambda a, b: 100 * float(a / b - 1)
    m = dict(foot_radius_m=radius, leg_speed_ms=float(leg_f[walk].mean()), true_speed_ms=float(true_f[walk].mean()),
             leg_speed_error_pct=pct(leg_f[walk].mean(), true_f[walk].mean()),
             centre_model_speed_error_pct=pct(old_f[walk].mean(), true_f[walk].mean()),
             standing_leg_speed_ms=standing, leg_distance_m=dist(v[:, 0]), true_distance_m=true_dist,
             leg_distance_error_pct=pct(dist(v[:, 0]), true_dist), centre_model_distance_error_pct=pct(dist(v0[:, 0]), true_dist),
             velocity_rmse_ms=float(np.sqrt(np.mean((leg_f - true_f)[walk] ** 2))), slip_speed_rms_ms=float(np.sqrt(np.mean(slip ** 2))),
             min_base_height_m=float(G[:, 4].min()), joint_state_rate_hz=len(t) / (t[-1] - t[0]))
    return m, (mid - mid[0], true_f, leg_f, walk, old_f)


if __name__ == '__main__':
    import rclpy
    import run as R
    R.LOGS = pathlib.Path(os.environ.get('FIX72_LOGS', '/tmp/fix_72')); R.LOGS.mkdir(exist_ok=True)
    rclpy.init(); n = R.Probe()
    try:
        if sys.argv[1] == 'rec':
            for tag in sys.argv[2:]:
                R.start_stack(n, 'arena'); n.start('js', 'imu', 'gt')
                n.stand(3.0); n.drive(0.25, 0.0, 10.0); n.stand(1.0)
                d = n.stop(); js = d['js']; names = sorted(js[0][1])
                np.savez(R.LOGS / f'walk_{tag}.npz', imu=d['imu'], gt=d['gt'], tj=np.array([r[0] for r in js]),
                         q=np.array([[r[1][k] for k in names] for r in js]), names=np.array(names), cmd=np.array(d['cmd']))
        else:
            R.run(n, '7.03')
    finally:
        n.send(0.0)

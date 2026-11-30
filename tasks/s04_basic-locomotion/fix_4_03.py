"""4.03 walk in place with feedback on the trunk x. Open loop, CHAMP creeps backwards at a constant 0.041 m/s whatever small vx is
commanded (v = vx - creep). Command  vx = creep - kp * x  (x = trunk x from /odom_gt in the start frame), clipped to
[-vmax, vmax] and never closer to 0 than vmin, because exactly 0 stops the stepping.  Theory and numbers: README 4.03."""
import pathlib

import numpy as np
import yaml

import gait as g

P = yaml.safe_load((pathlib.Path(__file__).resolve().parent / 'params/4.03_walk_in_place.yaml').read_text())


def command(x, p=P):
    """vx [m/s] from the trunk x error [m]: bias feedforward plus proportional feedback."""
    v = float(np.clip(p['creep'] - p['kp'] * x, -p['vmax'], p['vmax']))
    return v if abs(v) >= p['vmin'] else p['vmin'] * (1.0 if v >= 0 else -1.0)


def yaw_rate(yaw, p=P):
    """wz [rad/s] that turns the trunk back to the start heading (yaw in rad, start frame)."""
    return float(np.clip(-p['kyaw'] * yaw, -p['wmax'], p['wmax']))


def drive_in_place(r, name, seconds=10.0, pre=1.0, tail=2.0):
    """r.drive (r is the run.py module, passed in so that one ROS context is used) with vx from command(x) every 0.05 s of simulated time; same return dict, saved to results/<name>.npz."""
    n = r.node()
    n.spin_until(lambda: n.now() > 0 and n.gt and n.feet)
    n.gt.clear(); n.feet.clear()
    t0, tick, cmd, ref = n.now(), 0.0, [], None
    while True:
        r.time.sleep(0.002)
        t = n.now() - t0
        if t >= pre + seconds + tail:
            break
        if t >= tick:
            vx = wz = 0.0
            if pre <= t < pre + seconds:
                if ref is None:
                    ref = (n.gt[-1][1], n.gt[-1][2], n.gt[-1][4])
                x, _, yaw = g.to_start(n.gt[-1][1], n.gt[-1][2], n.gt[-1][4], *ref)
                vx, wz = command(x), yaw_rate(yaw)
            n.send(vx, 0, wz); cmd.append((t, vx, 0.0, wz))
            tick += 0.05
    for _ in range(3):
        n.send()
    gt, feet = np.array(n.gt), np.array(n.feet)
    gt[:, 0] -= t0; feet[:, 0] -= t0
    i0 = int(np.searchsorted(gt[:, 0], pre))
    x0, y0, yaw0 = gt[i0, 1], gt[i0, 2], gt[i0, 4]
    pose = np.array([g.to_start(x, y, yaw, x0, y0, yaw0) for x, y, yaw in gt[:, [1, 2, 4]]])
    stand = feet[:, 0] < pre
    clear = np.stack([feet[:, 3 + 3 * k] - np.median(feet[stand, 3 + 3 * k]) for k in range(4)], axis=1)
    run = dict(t=gt[:, 0], x=pose[:, 0], y=pose[:, 1], yaw=np.unwrap(pose[:, 2]), z=gt[:, 3], ft=feet[:, 0], feet=feet[:, 1:],
               clear=clear, cmd=np.array(cmd), pre=pre, t_end=float(pre + seconds), gait=r.STATE['gait'] or 'default')
    r.RES.mkdir(exist_ok=True)
    np.savez_compressed(r.RES / f'{name}.npz', **run)
    return run


if __name__ == '__main__':       # self-check of the control law, no ROS needed
    assert abs(command(0.0) - P['creep']) < 1e-9
    assert command(P['creep'] / P['kp']) == P['vmin']                    # zero command is lifted to vmin
    assert command(1.0) == -P['vmax']                                    # far ahead: back up at the limit
    assert command(-5.0) == P['vmax']
    assert yaw_rate(0.1) < 0 and abs(yaw_rate(9)) == P['wmax']
    print('ok')

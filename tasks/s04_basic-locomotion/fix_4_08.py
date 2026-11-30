"""4.08 walk diagonally with feedback on the ground-truth pose: the commanded velocity is the line velocity plus a P term on the
cross-track error and on the along-track lag, rotated into the body frame. Scored with run.py's metrics and acceptance."""
import json, math, sys, time
import numpy as np
sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parent))
import gait as g

V, T = 0.2, 2.5
U = (math.sqrt(.5), math.sqrt(.5))
N = (-U[1], U[0])
D = V * T
LIM = 0.12                       # largest feedback velocity per axis, m/s


KP, KA = 1.5, 1.0                # 1/s: cross-track and along-track gains


def drive_cl(n, res, name, kp=KP, ka=KA, pre=1.0, tail=2.0):
    """n: run.Rec node, res: results folder."""
    n.spin_until(lambda: n.now() > 0 and n.gt and n.feet)
    n.gt.clear(); n.feet.clear()
    t0, tick, cmd, ref = n.now(), 0.0, [], None
    while True:
        time.sleep(0.002)
        t = n.now() - t0
        if t >= pre + T + tail:
            break
        if t < tick:
            continue
        tick += 0.05
        if t < pre or t >= pre + T:
            n.send(); cmd.append((t, 0, 0, 0)); continue
        if ref is None:
            ref = (n.gt[-1][1], n.gt[-1][2], n.gt[-1][4])
        _, x, y, _, yaw = n.gt[-1]
        px, py = g.to_start(x, y, yaw, *ref)[:2]
        cy = g.to_start(x, y, yaw, *ref)[2]
        along, e = px * U[0] + py * U[1], px * N[0] + py * N[1]
        s = t - pre
        va = V + ka * (V * s - along)
        vn = -kp * e
        vn = max(-LIM, min(LIM, vn)); va = max(0.0, min(V + LIM, va))
        wx, wy = va * U[0] + vn * N[0], va * U[1] + vn * N[1]
        bx, by = math.cos(cy) * wx + math.sin(cy) * wy, -math.sin(cy) * wx + math.cos(cy) * wy
        n.send(bx, by, 0); cmd.append((t, bx, by, 0))
    for _ in range(3):
        n.send()
    gt, feet = np.array(n.gt), np.array(n.feet)
    gt[:, 0] -= t0; feet[:, 0] -= t0
    i0 = int(np.searchsorted(gt[:, 0], pre))
    x0, y0, yaw0 = gt[i0, 1], gt[i0, 2], gt[i0, 4]
    pose = np.array([g.to_start(x, y, yw, x0, y0, yaw0) for x, y, yw in gt[:, [1, 2, 4]]])
    r = dict(t=gt[:, 0], x=pose[:, 0], y=pose[:, 1], yaw=np.unwrap(pose[:, 2]), cmd=np.array(cmd), pre=pre)
    np.savez_compressed(res / f'{name}.npz', **r)
    return r


def metrics(r):
    along, cross = g.line_errors(r['x'], r['y'], *U)
    return dict(target_m=D, along_m=along, distance_ratio=along / D, max_cross_track_m=cross,
                cross_track_over_distance=cross / D, heading_change_deg=math.degrees(r['yaw'][-1]))


if __name__ == '__main__':
    import run
    kp, ka, reps = float(sys.argv[1]), float(sys.argv[2]), int(sys.argv[3])
    tag = sys.argv[4] if len(sys.argv) > 4 else 'cl'
    run.STATE['gait'] = 'default'
    out = []
    for k in range(reps):
        m = metrics(drive_cl(run.node(), run.RES, f'4.08_{tag}_r{k}', kp, ka)); out.append(m)
        print(f"kp={kp} ka={ka} run{k}: along={m['along_m']:.3f} ratio={m['distance_ratio']:.2f} cross={m['max_cross_track_m']:.3f} "
              f"c/d={m['cross_track_over_distance']:.3f} head={m['heading_change_deg']:.2f}", flush=True)
    (run.RES / f'4.08_{tag}_kp{kp}_ka{ka}.json').write_text(json.dumps(out, indent=1))
    run.EXEC.shutdown(); run.SPIN[0].join(timeout=10); run.NODE.destroy_node(); run.rclpy.try_shutdown()

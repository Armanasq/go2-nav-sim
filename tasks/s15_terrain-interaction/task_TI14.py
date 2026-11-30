"""TI14 detect and climb an unknown step, in MuJoCo only. Reuses, without rebuilding: stage 11 terrain.detect_step (11.01) and
terrain.classify (11.02) on a point cloud, and stage 11 mujoco_path.trial (11.05: the stage 5 crawl lib_step.cross_edge planning on
a perceived height and edge). New here: the point cloud comes from rays cast in the true scene (mj_ray, 2000 rays from a camera
0.6 m behind the start, range noise 3 mm + 0.2 % of range) instead of a Gazebo depth camera, and the traversable limit is the
largest height stage 5 task 5.08 verified (results/5.08.json). The Gazebo version of the same task is 11.05."""
import importlib.util
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import mujoco  # noqa: E402

REUSES = ('s11_perceptive-locomotion', 'terrain.detect_step', 'terrain.classify', 'mujoco_path.trial', 's05_terrain 5.08 limit')
S11 = ti.ROOT / 'tasks' / 's11_perceptive-locomotion'
HEIGHT_M, EDGE_M, LENGTH_M = (0.04, 0.15), (0.47, 0.53), 0.70
X_SENSE, CAM = -0.60, np.array([0.30, 0.0, 0.32])        # m: sensing pose of the base, camera offset from it
AZ_DEG, EL_DEG, NAZ, NEL = (-35.0, 35.0), (-30.0, -4.0), 50, 40
SIGMA_ABS, SIGMA_REL = 0.003, 0.002                      # range noise: 3 mm + 0.2 % of range
SIGMA_H = 0.0034                                         # m, frozen in 11.02 (changes), used in classify
K_SIGMA = 2.0


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec); sys.modules[name] = mod; spec.loader.exec_module(mod)
    return mod


def depth_points(S5, h, x_e, rng):
    """Point cloud, in the frame of the sensing pose (origin on the floor under the base, x forward), of the true step scene."""
    m = S5.G.model_for(S5.S.step_scene(h, x_e, LENGTH_M)); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    group = np.array([1, 0, 0, 0, 0, 0], np.uint8)       # group 0 = terrain; the robot is in groups 2 and 3
    org = np.array([X_SENSE, 0, 0]) + CAM
    P, gid = [], np.zeros(1, np.int32)
    for az in np.deg2rad(np.linspace(*AZ_DEG, NAZ)):
        for el in np.deg2rad(np.linspace(*EL_DEG, NEL)):
            v = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
            r = mujoco.mj_ray(m, d, org, v, group, 1, -1, gid)
            if r > 0:
                r += rng.normal(0, SIGMA_ABS + SIGMA_REL * r)
                P.append(org + r * v - [X_SENSE, 0, 0])
    return np.array(P)


def run(args):
    S5 = ti.stage('s05_terrain')
    T = load(S11 / 'terrain.py', 's11_terrain')
    MP = load(S11 / 'mujoco_path.py', 's11_mujoco_path')
    S5.G.SCENES = ti.SCENES                                # mujoco_path points the shared scene writer at stage 11
    res = json.loads((ti.ROOT / 'tasks/s05_terrain/results/5.08.json').read_text())
    if res.get('status') != 'verified':
        raise SystemExit('stage 5 task 5.08 is not verified: its largest height is the traversable limit of this task')
    limit = float(res['measured']['max_successful_height_m'])
    rows, per_seed = [], []
    for s in args.entry[f'{args.split}_seeds']:
        rng = np.random.default_rng(s)
        h, x_e = round(float(rng.uniform(*HEIGHT_M)), 3), round(float(rng.uniform(*EDGE_M)), 3)
        det = T.detect_step(depth_points(S5, h, x_e, rng), z_floor=0.0)
        row = dict(detected=bool(det['detected']), traversable_truth=bool(h <= limit))
        if det['detected']:
            e_hat = X_SENSE + det['offset'] / np.cos(det['yaw'])
            row.update(height_error_m=abs(det['height'] - h), edge_error_m=abs(e_hat - x_e),
                       decision=T.classify(det['height'], SIGMA_H, limit, K_SIGMA))
            if row['decision'] == 'traversable':
                r = MP.trial(h, LENGTH_M, x_e, float(det['height']), float(e_hat - x_e))
                row.update(attempted=True, success=bool(r['success']), up=r['up'], max_tilt_deg=r.get('max_tilt_deg'))
        row.setdefault('attempted', False)
        row['agree'] = row.get('decision') == ('traversable' if row['traversable_truth'] else 'not traversable')
        row['unsafe'] = bool(row['attempted'] and not row.get('success'))
        rows.append(row); per_seed.append(dict(seed=int(s), h_m=h, x_edge_m=x_e, limit_m=limit, **row))
        print(f'  seed {s}: h {1e3 * h:.0f} mm -> {row.get("decision")}, attempted {row["attempted"]}, success {row.get("success")}', flush=True)
    att = [r for r in rows if r['attempted']]
    measured = dict(detection_rate=float(np.mean([r['detected'] for r in rows])),
                    height_error_max_m=ti.worst(rows, lower=('height_error_m',))['height_error_m'],
                    edge_error_max_m=ti.worst(rows, lower=('edge_error_m',))['edge_error_m'],
                    n_attempted=len(att), n_unsafe=int(sum(r['unsafe'] for r in rows)),
                    climb_success_rate=float(np.mean([r['success'] for r in att])) if att else 0.0,
                    agree_rate=float(np.mean([r['agree'] for r in rows])), limit_m=limit)
    import figstyle as fs
    import matplotlib.pyplot as plt
    name = f'{args.id}_{args.split}'
    fig, ax = plt.subplots(figsize=(5.4, 3.0))
    for r in per_seed:
        c = fs.C['good'] if (r['attempted'] and r.get('success')) else fs.C['bad'] if r['unsafe'] else fs.C['gt']
        ax.scatter(r['h_m'] * 1e3, r.get('height_error_m', np.nan) * 1e3, color=c, s=18)
    ax.axvline(limit * 1e3, color=fs.C['plan'], ls='--', lw=0.9)
    ax.set(xlabel='true step height (mm)', ylabel='height error (mm)', title=f'{args.id} ({args.split}): climbed green, refused grey')
    fig.tight_layout(); fs.save(fig, args.figures / name); plt.close(fig)
    return dict(measured=measured, per_seed=per_seed, outputs=[f'figures/{name}.png'], reuse=REUSES)

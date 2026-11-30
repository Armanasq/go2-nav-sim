"""TI14 demonstration: one held-out seed. Figure = the point cloud the robot sees (side view) with the fitted step and the decision
limit; video = the crawl up the perceived step at 5x (only if the seed is classified traversable).
usage under the render lock: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI14_video.py SEED [novideo]
(MUJOCO_GL=glfw, DISPLAY set)."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import task_TI14 as t14  # noqa: E402

SEED = int(sys.argv[1])
S5 = ti.stage('s05_terrain')
T = t14.load(t14.S11 / 'terrain.py', 's11_terrain')
MP = t14.load(t14.S11 / 'mujoco_path.py', 's11_mujoco_path')
S5.G.SCENES = ti.SCENES
limit = float(json.loads((ti.ROOT / 'tasks/s05_terrain/results/5.08.json').read_text())['measured']['max_successful_height_m'])
rng = np.random.default_rng(SEED)
h, x_e = round(float(rng.uniform(*t14.HEIGHT_M)), 3), round(float(rng.uniform(*t14.EDGE_M)), 3)
P = t14.depth_points(S5, h, x_e, rng)
det = T.detect_step(P, z_floor=0.0)
e_hat = t14.X_SENSE + det['offset'] / np.cos(det['yaw'])
dec = T.classify(det['height'], t14.SIGMA_H, limit, t14.K_SIGMA)
print(f'seed {SEED}: h {h}, edge {x_e}, hat h {det["height"]:.4f}, hat edge {e_hat:.4f}, {dec}, n points {len(P)}', flush=True)

import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
fig, ax = plt.subplots(figsize=(5.6, 3.0))
sel = np.abs(P[:, 1]) < 0.05                                   # slice near the mid-line for the side view
ax.scatter(P[sel, 0] + t14.X_SENSE, P[sel, 2] * 1e3, s=4, color=fs.C['gt'], label=f'points ($|y|<5$ cm, {int(sel.sum())} of {len(P)})')
xs = np.array([-0.2, e_hat, e_hat, e_hat + 0.25])
ax.plot(xs, np.array([0, 0, det['height'], det['height']]) * 1e3,
        color=fs.C['plan'], lw=1.2, label=f'fit: {det["height"] * 1e3:.1f} mm at {e_hat:.3f} m')
ax.axhline(limit * 1e3, color=fs.C['bad'], ls='--', lw=0.8, label='5.08 limit 110 mm')
ax.axhline((limit - 2 * t14.SIGMA_H) * 1e3, color=fs.C['bad'], ls=':', lw=0.8, label='decision limit 103.2 mm')
ax.set(xlabel='x from the start (m)', ylabel='height (mm)', xlim=(-0.2, 0.9),
       title=f'seed {SEED}: true {h * 1e3:.0f} mm at {x_e:.3f} m, decision {dec}')
ax.legend(fontsize=6, loc='upper left'); fig.tight_layout(); fs.save(fig, HERE / 'figures' / f'TI14_cloud_s{SEED}'); plt.close(fig)

if dec == 'traversable' and 'novideo' not in sys.argv:
    mp4 = HERE / 'media' / f'TI14_climb_s{SEED}.mp4'
    mp4.parent.mkdir(exist_ok=True)
    rec = S5.G.Lapse(S5.G.model_for(S5.S.step_scene(h, x_e, t14.LENGTH_M)), mp4, speed=5.0, t_skip=S5.SPAWN_S, distance=1.5, azimuth=90, elevation=-8)
    spawn = MP.G.spawn
    MP.G.spawn = lambda scene, **kw: spawn(scene, rec=rec, **kw)
    r = MP.trial(h, t14.LENGTH_M, x_e, float(det['height']), float(e_hat - x_e))
    S5.G.finish(rec, None, None, HERE, {})
    print('climb', r['up'], r['success'], 'tilt', r['max_tilt_deg'], flush=True)

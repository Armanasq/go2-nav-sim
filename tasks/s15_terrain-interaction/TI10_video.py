"""TI10 demonstration: seed 1000 trotting onto the ice (video, 0.5x) and the detector signal of the ice run against the dry control.
usage under the render lock: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI10_video.py [seed]
(MUJOCO_GL=glfw, DISPLAY set)."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402
import task_TI10 as t10  # noqa: E402

SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
S5 = ti.stage('s05_terrain')
entry = json.load(open(HERE / 'acceptance.json'))['TI10']
mu = round(float(np.random.default_rng(SEED).uniform(*t10.MU_ICE)), 3)
ice_scene, dry_scene = t10.lane_scene(mu, f'TI10_ice_s{SEED}'), t10.lane_scene(None)

trace = {}
orig = t10.Detector.__call__


def logged(self, m, d, name, t):                      # same detector, plus the signal it thresholds
    out = orig(self, m, d, name, t)
    st = np.flatnonzero(self.age > t10.T_LOAD)
    q, qd, w = d.qpos[7:19], d.qvel[6:18], d.qvel[3:6]
    u = [self.legs[i].jacobian(q[3 * i:3 * i + 3]) @ qd[3 * i:3 * i + 3] + np.cross(w, self.legs[i].fk(q[3 * i:3 * i + 3])) for i in range(4)]
    diff = max((np.linalg.norm(u[a] - u[b]) for a in st for b in st if a < b), default=0.0) if len(st) >= 2 else 0.0
    trace.setdefault(self.tag, []).append((t, diff, d.qpos[0], d.qvel[0]))
    return out


t10.Detector.__call__ = logged
rows = {}
mp4 = HERE / 'media' / 'TI10_slip.mp4'
mp4.parent.mkdir(exist_ok=True)
for tag, scene in (('ice', ice_scene), ('dry', dry_scene)):
    t10.Detector.tag = tag
    rec = S5.G.Lapse(S5.G.model_for(scene), mp4, speed=0.5, t_skip=0.0, distance=1.6, azimuth=60, elevation=-15) if tag == 'ice' else None
    rows[tag] = t10.trial(scene, SEED, entry, rec)
    if rec is not None:
        S5.G.finish(rec, None, None, HERE, {})
    print(tag, {k: rows[tag][k] for k in ('flagged', 't_flag_s', 't_truth_s', 'mu_hat', 'max_tilt_deg', 'stop_distance_m')
                if k in rows[tag]}, flush=True)

import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
fig, ax = plt.subplots(1, 2, figsize=(7.0, 3.0), sharey=True)
for a, tag in zip(ax, ('ice', 'dry')):
    T = np.array(trace[tag])
    a.plot(T[:, 0], T[:, 1], lw=0.9, label='$\\max_{i,j}\\|u_i-u_j\\|$')
    a.axhline(t10.V_SLIP, color='k', ls='--', lw=0.7, label='threshold 0.10 m/s')
    a.axvspan(*[T[np.searchsorted(T[:, 2], x), 0] for x in t10.X_ICE if T[:, 2].max() > x] or (0, 0), color='0.9') if tag == 'ice' else None
    r = rows[tag]
    if r['t_truth_s'] is not None:
        a.axvline(r['t_truth_s'], color='C3', lw=0.8, label='true onset')
    if r['t_flag_s'] is not None:
        a.axvline(r['t_flag_s'], color='C2', lw=0.8, ls=':', label='flag')
    a.set(title=f'{tag} lane, seed {SEED}' + (f' ($\\mu$ = {mu})' if tag == 'ice' else ''), xlabel='time (s)')
ax[0].set_ylabel('stance-foot velocity difference (m/s)')
ax[0].legend(fontsize=6, loc='upper left')
fig.tight_layout(); fs.save(fig, HERE / 'figures' / 'TI10_signal'); plt.close(fig)
json.dump(dict(seed=SEED, mu_ice=mu, ice=rows['ice'], dry=rows['dry'],
               base_speed_at_flag_m_s=float(trace['ice'][int(np.searchsorted([r[0] for r in trace['ice']], rows['ice']['t_flag_s']))][3])),
          open(HERE / 'results' / 'TI10_trace.json', 'w'), indent=1)

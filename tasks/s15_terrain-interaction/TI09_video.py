"""TI09 demonstration: one 40 mm rough-patch crossing (video) and the top view of where the feet landed on the box heights from the
same run, with the displacement of each foothold from the nominal one (previous foothold of that foot + L along x).
usage under the render lock: flock /tmp/go2_render.lock .venv-modules/bin/python tasks/s15_terrain-interaction/TI09_video.py [seed] [speed]
(MUJOCO_GL=glfw, DISPLAY set)."""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

SEED = int(sys.argv[1]) if len(sys.argv) > 1 else 1000
SPEED = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
H_MAX = 0.04
S5 = ti.stage('s05_terrain')
mp4 = HERE / 'media' / 'TI09_uneven.mp4'
mp4.parent.mkdir(exist_ok=True)
scene, H = S5.G.rough_scene(SEED, H_MAX)
rec = S5.G.Lapse(S5.G.model_for(scene), mp4, speed=SPEED, t_skip=S5.SPAWN_S, distance=1.5, azimuth=120, elevation=-22)
r, log, ev, pose = S5.FX.walk(scene, S5.ROUGH['x_goal'], S5.GAIT, S5.walk_metrics, rec=rec)
S5.G.finish(rec, pose.d, HERE / 'media' / 'TI09_uneven.png', HERE, {})
print({k: r[k] for k in ('outcome', 'completed', 'duration_s', 'max_roll_error_deg', 'max_pitch_error_deg')}, flush=True)

LEGS = ('FL', 'FR', 'RL', 'RR')
t, feet = log['t'], log['feet']
land = {leg: [] for leg in LEGS}                       # foot xy at the end of each swing
for leg, kind, t0, t1 in ev:
    if kind == 'swing':
        k = int(np.searchsorted(t, t1) - 1); land[leg].append(feet[min(max(k, 0), len(t) - 1), LEGS.index(leg)])
x0, cell, y0 = 0.35, 0.10, -0.35


def under(xy):
    i, j = int((xy[0] - x0) // cell), int((xy[1] - y0) // cell)
    return H[i, j] if 0 <= i < H.shape[0] and 0 <= j < H.shape[1] else 0.0


disp = []
for leg in LEGS:
    pts = [feet[0, LEGS.index(leg), :2]] + [p[:2] for p in land[leg]]
    for a, b in zip(pts[:-1], pts[1:]):
        disp.append(np.hypot(*(b - (a + [0.12, 0.0]))))
disp = np.array(disp)
print(f'steps {len(disp)}, foothold shift from nominal: median {1e3 * np.median(disp):.0f} mm, max {1e3 * disp.max():.0f} mm', flush=True)
json.dump(dict(seed=SEED, h_max_m=H_MAX, heights=H.tolist(), landings={k: [p[:2].tolist() for p in v] for k, v in land.items()},
               shift_m=disp.tolist(), duration_s=r['duration_s']), open(HERE / 'results' / 'TI09_trace.json', 'w'), indent=1)

import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
fig, ax = plt.subplots(figsize=(7.0, 3.4))
cm = plt.cm.Greys
for i in range(H.shape[0]):
    for j in range(H.shape[1]):
        ax.add_patch(Rectangle((x0 + i * cell, y0 + j * cell), cell, cell, fc=cm(0.15 + 0.6 * H[i, j] / H_MAX), ec='0.5', lw=0.5))
        ax.text(x0 + (i + 0.5) * cell, y0 + (j + 0.5) * cell, f'{1e3 * H[i, j]:.0f}', ha='center', va='center', fontsize=5.5, color='0.2')
for k, leg in enumerate(LEGS):
    p = np.array(land[leg])
    ax.plot(p[:, 0], p[:, 1], 'o-', ms=3, lw=0.6, label=leg)
ax.set(xlim=(0.0, 1.5), ylim=(-0.4, 0.4), aspect='equal', xlabel='x (m)', ylabel='y (m)',
       title=f'TI09 seed {SEED}, h = 40 mm: footholds on the box heights (mm)')
ax.legend(fontsize=7, ncol=4, loc='upper left')
fig.tight_layout(); fs.save(fig, HERE / 'figures' / 'TI09_footholds'); plt.close(fig)

"""PB12 figure: why the rear calves and not the rump. Left: side view of the held posture (tuning seed 0, planned pose, rear calves
on the floor). Middle: top view of its support polygon and CoM. Right: top view of the best rump sit found by PB12_rump_scan.py
(CoM outside the polygon). python PB12_geometry_figure.py -> figures/PB12_support_geometry.png"""
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)]
import task_PB12 as P  # noqa: E402  (puts skills/ and modules/ on sys.path)
import PB12_rump_scan as RS  # noqa: E402
import balance as B  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import motionlab as ml  # noqa: E402
import sim  # noqa: E402
from dynamics import Tree  # noqa: E402

m, d, _ = ml.perturbed_start(0)
tr, info = P.plan(m, d)
t = 5.0
p, R = info['base_at'](t)
qpos = np.r_[p, P.mat2quat(R), tr.q[int(round(t / 0.002))]]
d2 = mujoco.MjData(m); d2.qpos[:] = qpos; mujoco.mj_fwdPosition(m, d2)
com = B.com(Tree(m), qpos)
pts = [(n, x) for g, n, x in P.floor_points(m, d2)]
rear = np.array([x[:2] for n, x in pts if n in ('RL_calf', 'RR_calf')])
hull = B.hull(rear)
body = lambda n: d2.xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)]  # noqa: E731
foot = lambda leg: d2.geom_xpos[sim.index(m).feet[sim.LEGS.index(leg)]]  # noqa: E731

fig, ax = plt.subplots(1, 3, figsize=(13.5, 3.7), gridspec_kw=dict(width_ratios=[1.35, 1, 1]))
a = ax[0]                                                          # side view, left legs
for hip, knee, ft_, col in ((f'FL_hip', 'FL_calf', foot('FL'), fs.C['est']), ('RL_hip', 'RL_calf', foot('RL'), fs.C['plan'])):
    leg = hip[:2]
    th, ca = body(f'{leg}_thigh'), body(f'{leg}_calf')
    a.plot([th[0], ca[0], ft_[0]], [th[2], ca[2], ft_[2]], '-o', color=col, lw=2, ms=4, label=f'{leg} hip, knee, foot')
box = np.array([[-0.188, -0.057], [0.188, -0.057], [0.188, 0.057], [-0.188, 0.057], [-0.188, -0.057]])
W_ = np.array([[x * R[0, 0] + z * R[0, 2] + p[0], x * R[2, 0] + z * R[2, 2] + p[2]] for x, z in box])
a.plot(W_[:, 0], W_[:, 1], color=fs.C['gt'], lw=1.5); a.axhline(0, color=fs.C['ink'], lw=1)
a.plot(com[0], com[2], 'o', color=fs.C['bad'], ms=7, label='CoM'); a.plot([com[0], com[0]], [com[2], 0], ':', color=fs.C['bad'])
a.set(xlabel='x (m)', ylabel='z (m)', title='Held posture, side view (seed 0, t = 5 s)', aspect='equal'); a.legend(fontsize=7, loc='upper right')
b = ax[1]
cl = np.vstack([hull, hull[:1]])
b.fill(hull[:, 0], hull[:, 1], color=fs.C['fill']); b.plot(cl[:, 0], cl[:, 1], color=fs.C['good'], lw=1.2)
b.plot(rear[:, 0], rear[:, 1], 's', color=fs.C['good'], ms=5, label='rear calf and foot contacts')
b.plot(com[0], com[1], 'o', color=fs.C['bad'], ms=7, label=f'CoM, margin {B.margin(com, hull) * 1e3:.0f} mm')
b.set(xlabel='x (m)', ylabel='y (m)', title='Support polygon, top view', aspect='equal'); b.legend(fontsize=7, loc='lower right')
rt, rc = 2.5, -0.9
q = np.array([0, 3.0, -2.7, 0, 3.0, -2.7, 0, rt, rc, 0, rt, rc]); al = RS.tie_pitches(q)[0]
mg, names, P2, c2 = RS.margin(al, q)
h2 = B.hull(P2); c = fig.axes[2]; hc = np.vstack([h2, h2[:1]])
c.fill(h2[:, 0], h2[:, 1], color=fs.C['fill']); c.plot(hc[:, 0], hc[:, 1], color=fs.C['bad'], lw=1.2)
c.plot(P2[:, 0], P2[:, 1], 's', color=fs.C['bad'], ms=5, label='rump, rear hips and calves')
c.plot(c2[0], c2[1], 'o', color=fs.C['bad'], ms=7, mfc='none', label=f'CoM, {mg * 1e3:.0f} mm (outside)')
c.set(xlabel='x (m)', ylabel='y (m)', title=f'Best rump sit found (pitch {np.degrees(al):.0f} deg)', aspect='equal'); c.legend(fontsize=7, loc='lower right')
fig.tight_layout(); fs.save(fig, str(HERE / 'figures' / 'PB12_support_geometry'))
print(len(pts), B.margin(com, hull), mg)

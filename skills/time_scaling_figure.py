"""Figure for README.md: the three time scalings s(tau) and their derivatives, scaled to the Go2 knee in the crouch of task
EX01 (dq = -0.544 rad in T = 1.2 s, measured in the plan of seed 0). usage: python skills/time_scaling_figure.py"""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import motionlab as ml  # noqa: E402
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

DQ, T = -0.5444, 1.2
t = np.linspace(-0.1, T + 0.1, 2001)
fig, ax = plt.subplots(1, 4, figsize=(13, 3.1))
style = dict(linear=(fs.C['gt'], ':'), cubic=(fs.C['est'], '--'), quintic=(fs.C['plan'], '-'))
for kind, (c, ls) in style.items():
    s = ml.scaling(kind, t / T)
    for k, (y, unit) in enumerate(zip((DQ * s[0], DQ * s[1] / T, DQ * s[2] / T ** 2, DQ * s[3] / T ** 3),
                                      ('rad', 'rad/s', 'rad/s$^2$', 'rad/s$^3$'))):
        ax[k].plot(t, y, color=c, ls=ls, lw=1.3, label=kind)
        ax[k].set(xlabel='time (s)', ylabel=f'knee {("angle", "velocity", "acceleration", "jerk")[k]} ({unit})')
ax[0].legend(loc='upper right')
ax[2].set_ylim(-3.5, 3.5); ax[3].set_ylim(-22, 22)
ax[2].set_title('cubic: steps at the ends', fontsize=9); ax[3].set_title('linear, cubic: impulses not drawn', fontsize=9)
fig.tight_layout()
fs.save(fig, HERE / 'figures' / 'time_scaling')

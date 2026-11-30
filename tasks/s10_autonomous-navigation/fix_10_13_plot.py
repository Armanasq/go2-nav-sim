#!/usr/bin/env python3
"""figures/10.13_amcl_error.png: |AMCL - true| over the patrol, filled map (10.13f_fill*) vs outline map (10.13f_outA)."""
import glob, numpy as np, matplotlib
matplotlib.use('Agg'); import matplotlib.pyplot as plt
fig, ax = plt.subplots(1, 2, figsize=(10, 3.4), sharey=True)
for a, pat, title in ((ax[0], 'results/runs/10.13f_fill*_track.csv', 'filled arena map'), (ax[1], 'results/runs/10.13f_outA_*_track.csv', 'outline arena map')):
    fs = sorted(glob.glob(pat)); mx = []
    for f in fs:
        d = np.loadtxt(f, delimiter=',', skiprows=1); a.plot(d[:, 0] - d[0, 0], d[:, 5], lw=.7, alpha=.7); mx.append(d[:, 5].max())
    a.set_title(f'{title}: {len(fs)} patrols, worst {max(mx):.2f} m'); a.set_xlabel('simulated time (s)'); a.grid(alpha=.3)
ax[0].set_ylabel('AMCL error against the true pose (m)')
plt.tight_layout(); plt.savefig('figures/10.13_amcl_error.png', dpi=130)

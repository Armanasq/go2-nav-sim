"""FR04 summary figure from the saved results: latency of every not-standing trial, v1 held-out and v2 dev, limit 0.40 s drawn."""
import json, pathlib, sys
import numpy as np
HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(ROOT / 'modules'))
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

v1 = json.loads((HERE / 'results' / 'FR04.json').read_text())['per_seed']
v2 = json.loads((HERE / 'results' / 'FR04_v2-dev.json').read_text())['per_seed']
v2f = json.loads((HERE / 'results' / 'FR04_v2-seeds2000-2009.json').read_text())['per_seed']
fig, ax = plt.subplots(1, 3, figsize=(13.5, 3.6), sharey=True)
for a, rows, title in ((ax[0], v1, 'v1, held-out seeds 1000-1009'), (ax[1], v2, 'v2, tuning 0-2 and dev 100-109'), (ax[2], v2f, 'v2, unseen seeds 2000-2009')):
    fall = [r for r in rows if r['fallen']]
    for i, r in enumerate(fall):
        c = fs.C['est'] if r['kind'] == 'fall' else fs.C['est2']
        if r['latency'] is None:
            a.scatter(i, 0.6, marker='x', color=fs.C['bad'], s=36, zorder=3)
        else:
            a.scatter(i, min(max(r['latency'], -0.1), 0.6), color=c if r['latency'] >= 0 else fs.C['bad'], marker='o' if r['latency'] >= 0 else 'v', s=16, zorder=3)
    a.axhline(0.40, color=fs.C['bad'], lw=0.9, ls='--'); a.axhline(0.20, color=fs.C['gt'], lw=0.8, ls=':')
    a.set(xlabel='not-standing trial (x: missed, red v: premature, 0.6 = clipped)', title=title, ylim=(-0.12, 0.66))
    a.text(0.01, 0.405, 'limit 0.40 s', transform=a.get_yaxis_transform(), fontsize=7, color=fs.C['bad'], va='bottom')
ax[0].set_ylabel('detection - true rest (s)')
fs.save(fig, HERE / 'figures' / 'FR04_latency_v1_v2')

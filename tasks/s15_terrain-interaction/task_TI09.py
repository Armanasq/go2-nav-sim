"""TI09 traverse uneven ground. Reuses stage 5 task 5.12 (run._rough_trial: crawl with flat-footprint footholds, fix_5_12.walk, on
lib.rough_scene, a patch of 0.1 m boxes with heights uniform in [0.2 h, h], geometry known). This file only supplies the box seeds
(5.12 used seeds 0 to 4) and the two heights h = 20 and 40 mm; 60 mm (3 of 5 in 5.12) is not an acceptance height."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ti_common as ti  # noqa: E402

REUSES = ('s05_terrain', 'run._rough_trial', 'fix_5_12.walk', 'lib.rough_scene')
HEIGHTS_M = (0.02, 0.04)


def run(args):
    S5 = ti.stage('s05_terrain')
    import multiprocessing as mp
    jobs = [(h, int(s)) for s in args.entry[f'{args.split}_seeds'] for h in HEIGHTS_M]
    with mp.get_context('fork').Pool(min(len(jobs), 10)) as pool:     # the trials are independent, as in 5.12
        rs = pool.starmap(S5._rough_trial, jobs)
    per_seed = []
    for (h, s), r in zip(jobs, rs):
        per_seed.append(dict(seed=s, **{k: r.get(k) for k in ('h_max_m', 'completed', 'outcome', 'max_roll_error_deg', 'max_pitch_error_deg',
                                                              'box_min_m', 'box_max_m')}))
        print(f'  seed {s} h {1e3 * h:.0f} mm: {r["outcome"]}', flush=True)
    measured = {}
    for h in HEIGHTS_M:
        rs = [r for r in per_seed if r['h_max_m'] == h]
        measured[f'completion_rate_{1e3 * h:.0f}mm'] = float(np.mean([r['completed'] for r in rs]))
    done = [r for r in per_seed if r['completed']]
    for k in ('max_roll_error_deg', 'max_pitch_error_deg'):
        measured[f'{k}_completed'] = float(max(r[k] for r in done)) if done else None
    name = f'{args.id}_{args.split}'
    import figstyle as fs
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(7.0, 2.8))
    for i, h in enumerate(HEIGHTS_M):
        ok = [r['completed'] for r in per_seed if r['h_max_m'] == h]
        ax[0].bar(i, np.mean(ok), color=fs.C['est']); ax[0].text(i, np.mean(ok) + 0.02, f'{sum(ok)}/{len(ok)}', ha='center')
    ax[0].set_xticks(range(len(HEIGHTS_M)), [f'{1e3 * h:.0f} mm' for h in HEIGHTS_M])
    ax[0].set(ylim=(0, 1.15), ylabel='completion rate', title=f'{args.id} ({args.split})')
    for axi, k in ((ax[1], 'max_roll_error_deg'), (ax[2], 'max_pitch_error_deg')):
        for r in per_seed:
            axi.plot(f'{1e3 * r["h_max_m"]:.0f}', r[k] if r[k] is not None else np.nan, 'o', ms=4, color=fs.C['good'] if r['completed'] else fs.C['bad'])
        axi.axhline(8.0, color='0.4', ls='--', lw=0.8)
        axi.set(xlabel='box height max [mm]', ylabel=k.replace('_', ' ').replace('deg', '[deg]'), ylim=(0, 9))
    fig.tight_layout(); fs.save(fig, args.figures / name); plt.close(fig)
    return dict(measured=measured, per_seed=per_seed, outputs=[f'figures/{name}.png'], reuse=REUSES)

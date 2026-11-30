"""FR14 figure and demonstration video (not part of the frozen task file)."""
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills')); sys.path.insert(0, str(HERE))
import FR14_exec as X  # noqa: E402


def figure(res, per_start, path):
    import matplotlib.pyplot as plt
    import figstyle as fs
    cols = [fs.C['gt'], fs.C['est'], fs.C['est2'], fs.C['plan'], fs.C['bad']]
    fig, ax = plt.subplots(1, 3, figsize=(12.5, 3.8))
    seeds = [p['seed'] for p in per_start]
    for i, (s, p) in enumerate(zip(seeds, per_start)):
        R = [r for r in res if r['start_seed'] == s]
        ok = [r for r in R if r['success']]; bad = [r for r in R if not r['success']]
        ax[0].scatter([r['t_push'] for r in ok], [r['recovery_s'] for r in ok], s=16, color=cols[i % 5], label=f"{p['posture']} (seed {s})")
        ax[0].scatter([r['t_push'] for r in bad], [0.5] * len(bad), s=26, marker='x', color=cols[i % 5])
        ax[1].bar(i, p['t_sd_s'] if np.isfinite(p['t_sd_s']) else 0, color=cols[i % 5])
        ax[2].bar(i, p['success_rate'], color=cols[i % 5])
    ax[0].set(xlabel='push onset (s)', ylabel='recovery time (s)', title='recovery time against push onset (x = failure)')
    ax[0].set_ylim(2.4, 7.9); ax[0].legend(fontsize=6.5, loc='upper center', ncol=3, frameon=False)
    ax[1].axhline(1.0, color=fs.C['bad'], ls=':', lw=1); ax[1].set(xticks=range(len(seeds)), xticklabels=[p['posture'] for p in per_start],
                                                                  ylabel='time sd (s)', title='sd of the recovery time per start')
    ax[2].axhline(0.9, color=fs.C['bad'], ls=':', lw=1); ax[2].set(xticks=range(len(seeds)), xticklabels=[p['posture'] for p in per_start],
                                                                  ylabel='success rate', ylim=(0, 1.05), title='10 repeats per start')
    for a in ax[1:]:
        a.tick_params(axis='x', labelsize=7)
    fig.tight_layout(); fs.save(fig, path); plt.close(fig)


def video(args, res, cond, name):
    """One repeat rendered: the earliest push among the side and back starts (the push lands during the roll)."""
    r0 = min([r for r in res if r['posture'] != 'prone'], key=lambda r: r['t_push'])
    return video_one(args.media, r0['start_seed'], r0['posture'], r0['repeat'], cond, name)


def video_one(media, seed, posture, repeat, cond, name):
    import sim
    import scenes as S
    m0, _, _ = S.scene(seed)
    rec = sim.Recorder(m0, pathlib.Path(media) / f'{name}.mp4', width=960, height=540, distance=1.9, azimuth=150, elevation=-18, contacts=True)
    o, A, (m, d) = X.recover_with_push(seed, posture, repeat, cond, rec_hook=rec)
    rec.close(); rec.still(d, pathlib.Path(media) / f'{name}.png'); rec.__exit__()
    return [f'media/{name}.mp4', f'media/{name}.png']

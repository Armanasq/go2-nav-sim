"""PB16 diagnosis figure (tuning and non-split seeds only). Left: load of FL through the CoM shift of the lift (seeds 0, 15, 128), the
12 N line of `four_down` and the end of the shift piece. Right: module 08 margin around the end of the heart, old stand-up time factor
(one factor 0.43) against the per-phase factors, on seeds 23 and 163, margin from the feet above 12 N and from module 06 hysteresis.
Usage: PB16_diagnosis.py <out.png> -> also prints the numbers quoted in notes/PB16.md."""
import json
import pathlib
import sys

import numpy as np
import matplotlib.pyplot as plt

import task_PB16 as T
import figstyle as fs

ml, sim, B = T.ml, T.sim, T.B
entry = json.loads((T.HERE / 'acceptance.json').read_text())['PB16']


def trace(seed, steps=None, hk=None):
    if hk:
        T.HEART_K = hk
    T.STEPS = steps or ('bow', 'lift', 'wave', 'sit', 'heart', 'ret')
    m, d, _ = ml.perturbed_start(seed, entry['conditions'])
    store = []

    def runner(m, d, ctrl, Tt, on_step=None):
        def step(m, d):
            store.append(np.r_[d.time, d.qpos, sim.foot_positions(m, d).ravel(), sim.foot_forces(m, d)[:, 2]])
            return on_step(m, d)
        return sim.run(m, d, ctrl, Tt, on_step=step)
    t0 = float(d.time)
    st, _ = T.dance(m, d, runner=runner)
    S = np.array(store); S[:, 0] -= t0
    return m, S, st


def margin_series(m, S, hyst):
    Tr = T.Tree(m); t = S[:, 0]
    on = ml.skill.detect_contact(S[:, 32:36], ml.skill.F_ON, ml.skill.F_OFF) if hyst else S[:, 32:36] > ml.skill.F_ON
    out = np.full(len(t), np.nan)
    for j in range(0, len(t), 5):
        if on[j].sum() >= 3:
            P = S[j, 20:32].reshape(4, 3)[on[j]].copy(); P[:, 2] = 0
            out[j] = B.margin(B.com(Tr, S[j, 1:20]), B.hull(P))
    return t, out


fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
for seed, col in ((0, fs.C['gt']), (15, '#cc7722'), (128, '#aa3377')):
    m, S, st = trace(seed, ('bow', 'lift'))
    end = [x for x in st if x['name'] == 'lift'][0]['t_end']
    k = np.argmin(abs(S[:, 0] - end)); sel = (S[:, 0] > 1.9) & (S[:, 0] < 3.0)
    ax[0].plot(S[sel, 0], S[sel, 32], color=col, lw=1, label=f'seed {seed}')
    ax[0].plot(end, S[k, 32], 'o', color=col, ms=4)
    print('seed', seed, 'FL at the end of the shift piece %.1f N' % S[k, 32], 'end %.3f s' % end)
ax[0].axhline(12, color=fs.C['bad'], ls=':'); ax[0].set(xlabel='time (s)', ylabel='FL normal force (N)', title='FL load through the CoM shift (dot: end of the piece)')
ax[0].legend(fontsize=7, frameon=False)
for seed, ls in ((23, '-'), (163, '--')):
    for hk, hyst, lab, col in (((0.43,) * 3, False, 'one factor, 12 N set', fs.C['bad']), ((0.43,) * 3, True, 'one factor, hysteresis', '#cc7722'),
                               ((0.36, 0.36, 0.62), True, 'per phase, hysteresis', fs.C['gt'])):
        m, S, st = trace(seed, hk=hk)
        t, mg = margin_series(m, S, hyst)
        h = [x for x in st if x['name'] == 'heart'][0]
        mg[(t >= h['t_start']) & (t <= h['t_end'])] = np.nan          # the heart window is not measured (rump and knee support)
        sel = (t > h['t_end'] - 0.6) & (t < h['t_end'] + 0.8)
        ok = sel & np.isfinite(mg); ax[1].plot(t[ok], mg[ok] * 1e3, ls, color=col, lw=1, label=f'{lab}' if seed == 23 else None)
        print('seed', seed, lab, 'min margin after 15.8 s %.4f m' % np.nanmin(mg[sel]), 'RL/RR min force from 0.1 s before the end of the heart to 0.5 s after %.1f N' % S[(S[:, 0] > h['t_end'] - 0.1) & (S[:, 0] < h['t_end'] + 0.5), 34:36].min())
ax[1].axhline(20, color=fs.C['bad'], ls=':'); ax[1].set(xlabel='time (s)', ylabel='CoM margin (mm)', title='margin at the end of the heart (solid 23, dashed 163)')
ax[1].legend(fontsize=7, frameon=False)
fig.tight_layout(); fs.save(fig, pathlib.Path(sys.argv[1]))

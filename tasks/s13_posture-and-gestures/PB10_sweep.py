"""PB10 diagnostic (tuning seed 0 only, not an acceptance run): the steady force against the push depth delta for the pure impedance
law (no force trim, no force feedback), against the series-spring prediction F = K_c k_h delta / (K_c + k_h), and the force trace
of the adopted law (ki, kf). Writes figures/PB10_delta_sweep.png and results/PB10_delta_sweep.json.
usage: python PB10_sweep.py"""
import concurrent.futures as cf
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_PB10 as T  # noqa: E402  (also puts the motion lab and the modules on sys.path)
import figstyle as fs  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import scenes  # noqa: E402

COND = json.loads((HERE / 'acceptance.json').read_text())['PB10']['conditions']
DELTAS = [0.01, 0.02, 0.03, 0.04, 0.05, 0.06]


def one(kw):
    res, aux, hs, _ = T.run_one(0, COND, True, **kw)
    an = T.analyse(res, aux, hs, True)
    t = np.array(aux['t']); F = np.linalg.norm(np.array(aux['Ffoot']), axis=1)
    hold = (t >= hs.t_a + T.T_APP) & (t < hs.t_a + T.T_APP + T.T_HOLD)
    foot = (np.array(aux['pfoot'])[:, 0] - hs.touch_w[0])[hold]; hx = np.array(aux['hand'])[hold, 0]
    last = (t[hold] >= hs.t_a + T.T_APP + T.T_HOLD - 1.0)
    return dict(kw=kw, steady_force_N=an['steady_force_N'], peak_force_N=an['peak_force_N'],
                foot_beyond_touch_m=float(foot[last].mean()), hand_x_m=float(hx[last].mean()),
                penetration_m=float((foot - hx)[last].mean()),
                trace=dict(t=(t[::25] - hs.t_a).tolist(), F=F[::25].tolist()))


if __name__ == '__main__':
    jobs = [dict(ki=0.0, kf=0.0, delta=x) for x in DELTAS] + [dict(ki=T.KI, kf=T.KF)]
    with cf.ProcessPoolExecutor(4) as ex:
        out = list(ex.map(one, jobs))
    pure, trim = out[:-1], out[-1]
    k_h, K = scenes.HAND_K, T.K_C
    fig, ax = plt.subplots(1, 3, figsize=(11, 3.4))
    d = np.array(DELTAS) * 1e3
    ax[0].plot(d, K * k_h / (K + k_h) * np.array(DELTAS), color=fs.C['plan'], ls='--', label='two springs in series')
    ax[0].plot(d, [r['steady_force_N'] for r in pure], 'o-', color=fs.C['est'], ms=4, label='measured, impedance only')
    ax[0].plot([30], [trim['steady_force_N']], 's', color=fs.C['good'], label='with force trim, start 30 mm')
    ax[0].set(xlabel='push beyond touching, delta (mm)', ylabel='steady force (N)', title='force against push depth'); ax[0].legend(fontsize=7)
    ax[1].plot(d, [r['penetration_m'] * 1e3 for r in pure], 'o-', color=fs.C['est2'], ms=4)
    ax[1].set(xlabel='push beyond touching, delta (mm)', ylabel='contact penetration (mm)', title='foot-hand penetration')
    tp = [r for r in pure if abs(r['kw']['delta'] - 0.03) < 1e-9][0]['trace']
    ax[2].plot(tp['t'], tp['F'], color=fs.C['est'], label='impedance only, delta 30 mm')
    ax[2].plot(trim['trace']['t'], trim['trace']['F'], color=fs.C['good'], label='with force trim')
    ax[2].axhline(T.F_REF, color=fs.C['plan'], ls='--', lw=0.8)
    ax[2].set(xlabel='time since the reach began (s)', ylabel='force on the foot (N)', title='force over the gesture', xlim=(-0.2, 3.6), ylim=(0, 5)); ax[2].legend(fontsize=7)
    fs.save(fig, HERE / 'figures' / 'PB10_delta_sweep'); plt.close(fig)
    (HERE / 'results' / 'PB10_delta_sweep.json').write_text(json.dumps(
        dict(note='tuning seed 0 only; diagnostic, not an acceptance run', deltas_m=DELTAS, pure=pure, trim=trim), indent=1) + '\n')
    for r in pure:
        print(r['kw'], {k: round(v, 4) for k, v in r.items() if isinstance(v, float)})
    print('trim', {k: round(v, 4) for k, v in trim.items() if isinstance(v, float)})

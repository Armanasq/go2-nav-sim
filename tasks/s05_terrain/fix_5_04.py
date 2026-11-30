"""5.04 fix experiments: lateral slope with a slower shift; per-phase slip diagnosis. Own file, writes results/5.04-*.json only."""
import json, sys, time
import numpy as np
import run as R
import lib as G
from lib import DT, LEGS

def phase_slip(log, events):
    """mean/max over loaded feet of the contact-point displacement during each phase kind, downhill component (-y) and norm."""
    out = {}
    t = log['t']
    for leg, ph, a, b in events:
        i0, i1 = np.searchsorted(t, a), np.searchsorted(t, b)
        w = log['ref_w'][i0:i1] > 1 - 1e-9
        v = log['vcp'][i0:i1, :, :2] * w[:, :, None]
        disp = v.sum(0) * DT                        # (4,2)
        for k in range(4):
            if w[:, k].all():
                out.setdefault(ph, []).append((float(np.linalg.norm(disp[k])), float(disp[k, 1])))
    return {ph: dict(n=len(v), mean_mm=1e3 * np.mean([x[0] for x in v]), max_mm=1e3 * np.max([x[0] for x in v]),
                     mean_y_mm=1e3 * np.mean([x[1] for x in v])) for ph, v in out.items()}

def trial(deg, **kw):
    t0 = time.time()
    r, log, ev, pose = R.walk(G.side_scene(deg), 0.6, **kw)
    d = {k: v for k, v in R.slim(r).items()}
    if log is not None:
        d['phase_slip'] = phase_slip(log, ev)
    d['wall_s'] = time.time() - t0
    return d

if __name__ == '__main__':
    deg = float(sys.argv[1]); tag = sys.argv[2]
    kw = json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}
    if 'T' in kw: kw['T'] = tuple(kw['T'])
    r = trial(deg, **kw)
    r['kw'] = kw; r['deg'] = deg
    json.dump(r, open(f'results/5.04-{tag}.json', 'w'), indent=1)
    print(tag, {k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items() if k not in ('phase_slip', 'kw')})
    print({p: {k: round(x, 2) for k, x in s.items()} for p, s in r.get('phase_slip', {}).items()})

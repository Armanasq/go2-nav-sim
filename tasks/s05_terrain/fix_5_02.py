"""5.02 fix experiments: crawl uphill with a slower CoM shift / load; slip by phase. usage: fix_5_02.py <deg> <tag> [T0 T1 T2 T3]"""
import json, sys, time
import numpy as np
import run as R
from run import G, DT, LEGS

def slip_by_phase(log, events):
    """Horizontal contact-point travel of each foot summed per event phase name (shift/unload/swing/load), foot in stance."""
    out = {}
    for leg, ph, a, b in events:
        j0, j1 = np.searchsorted(log['t'], a), np.searchsorted(log['t'], b)
        for i in range(4):
            if log['ref_w'][j0:j1, i].min() > 1 - 1e-9:
                v = log['vcp'][j0:j1, i, :2].sum(0) * DT
                out.setdefault(ph, []).append(float(np.linalg.norm(v)))
    return {k: dict(sum_mm=1e3 * float(np.sum(v)), max_mm=1e3 * float(np.max(v))) for k, v in out.items()}

if __name__ == '__main__':
    deg, tag = float(sys.argv[1]), sys.argv[2]
    kw = {k: float(v) for k, v in (a.split('=') for a in sys.argv[3:])}
    T = [R.GAIT['T'][0], *R.GAIT['T'][1:]]
    for j in range(4):
        T[j] = kw.pop(f'T{j}', T[j])
    T, settle, reanchor = tuple(T), kw.pop('settle', 0.0), kw.pop('reanchor', 0.0)
    if reanchor:
        _cs0 = G.crawl_step
        def crawl_step(pose, leg, L, **k):
            ev = _cs0(pose, leg, L, **k)
            pose.anchor(); return ev
        G.crawl_step = crawl_step
    if settle:
        _cs = G.crawl_step
        def crawl_step(pose, leg, L, **k):
            ev = _cs(pose, leg, L, **k)
            t = pose.d.time; pose.hold(settle); ev.append((leg, 'settle', t, pose.d.time)); return ev
        G.crawl_step = crawl_step
    t0 = time.time()
    x0 = kw.pop('x0', 0.30)
    r, log, ev, _ = R.walk(G.ramp_scene(deg, x0=x0, name=f'fix502_{deg:g}_{x0:g}'), 0.9, T=T, **kw)
    sl = R.stance_slip(log) if log is not None else []
    res = dict(tag=tag, deg=deg, T=T, kw=kw, **R.slim(r), by_phase=slip_by_phase(log, ev) if log is not None else None, wall_s=time.time() - t0)
    print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in res.items()}), flush=True)
    json.dump(res, open(f'/tmp/claude-1000/-home-arman-project-slam-paper/3afa93a3-7b29-42b2-9ac5-335af634d1d1/scratchpad/f502_{tag}.json', 'w'))

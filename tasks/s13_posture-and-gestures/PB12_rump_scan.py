"""PB12 evidence: can the front legs be unloaded with the rump on the floor (the PB04 sit)? Kinematic scan, no controller.
For every rear thigh and calf angle in the joint limits and every nose-up pitch alpha from 0 to 50 deg, find the pitch at which the
rump (base geom, rear half) and the lowest rear-leg or hip geom reach the floor together, put the base there, and measure the
distance by which the CoM (module 08) lies outside the support polygon of those contacts (negative = outside). Front legs folded up
(thigh 3.0, calf -2.7). python PB12_rump_scan.py -> results/PB12_rump_scan.json"""
import json
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(ROOT / 'skills'), str(ROOT / 'modules')]
import motionlab  # noqa: E402,F401
import balance as B  # noqa: E402
import sim  # noqa: E402
from dynamics import Tree  # noqa: E402

m, _ = sim.load(); T = Tree(m); d2 = mujoco.MjData(m)
name = lambda g: mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])  # noqa: E731


def Ry(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def quat(R):
    q = np.empty(4); mujoco.mju_mat2Quat(q, np.ascontiguousarray(R).ravel()); return q


def groups(alpha, q):
    R = Ry(-alpha); d2.qpos[:] = np.r_[0, 0, 0.0, quat(R), q]; mujoco.mj_fwdPosition(m, d2)
    out = dict(rump=[], rear=[], front=[])
    for c in d2.contact[:d2.ncon]:
        if 0 not in (c.geom1, c.geom2):
            continue
        g = int(c.geom1 if c.geom2 == 0 else c.geom2); n = name(g)
        if n == 'base':
            out['rump' if (R.T @ c.pos)[0] < 0 else 'front'].append((c.dist, c.pos[:2].copy(), n))
        elif n[:2] in ('RL', 'RR'):
            out['rear'].append((c.dist, c.pos[:2].copy(), n))
        else:
            out['front'].append((c.dist, c.pos[:2].copy(), n))
    return out


def gap(alpha, q):
    g = groups(alpha, q)
    return None if not g['rump'] or not g['rear'] else min(x[0] for x in g['rump']) - min(x[0] for x in g['rear'])


def tie_pitches(q):
    al = np.radians(np.arange(0, 50, 1.0)); v = [gap(a, q) for a in al]; out = []
    for i in range(len(al) - 1):
        if v[i] is None or v[i + 1] is None or v[i] * v[i + 1] > 0:
            continue
        lo, hi = al[i], al[i + 1]
        for _ in range(25):
            mid = (lo + hi) / 2; gm = gap(mid, q)
            if gm is None:
                break
            lo, hi = (lo, mid) if (gap(lo, q) or 0) * gm <= 0 else (mid, hi)
        out.append((lo + hi) / 2)
    return out


def margin(alpha, q, tol=0.003):
    g = groups(alpha, q); allc = g['rump'] + g['rear'] + g['front']
    lift = -min(c[0] for c in allc)
    sup = [c for c in allc if c[0] + lift <= tol]
    qp = np.r_[0, 0, lift, quat(Ry(-alpha)), q]; c = B.com(T, qp)
    pts = np.array([s[1] for s in sup]); h = B.hull(pts) if len(pts) >= 3 else None
    return (B.margin(c, h) if h is not None and len(h) >= 3 else -1.0), sorted({s[2] for s in sup}), pts, c


def main():
    rows = []
    for rt in np.arange(0.0, 4.6, 0.25):
        for rc in np.arange(-2.7, -0.8, 0.2):
            q = np.array([0, 3.0, -2.7, 0, 3.0, -2.7, 0, rt, rc, 0, rt, rc])
            for a in tie_pitches(q):
                mg, names, _, _ = margin(a, q)
                rows.append(dict(margin_m=float(mg), pitch_deg=float(np.degrees(a)), rear_thigh=float(rt), rear_calf=float(rc), contacts=names))
    rows.sort(key=lambda r: -r['margin_m'])
    out = dict(n_postures=len(rows), best=rows[:5], note='margin_m < 0: the CoM is outside the polygon of the rear support, so the front legs must carry load')
    (HERE / 'results').mkdir(exist_ok=True)
    (HERE / 'results' / 'PB12_rump_scan.json').write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out['best'][:2]), out['n_postures'])


if __name__ == '__main__':
    main()

"""FR13 search harness: evaluate a parameter set (roll keyframes, flip) on dev seeds (never the tuning or held-out seeds) in a pool.
cost per start = 2.0 if it does not stand, else the base slide in m; the objective is mean(cost) + 0.5 max(cost)."""
import concurrent.futures as cf
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parents[1] / 'skills'))
import FR13_slope as W  # noqa: E402


def one(args):
    P, seed, slope = args
    W.set_params(P)
    o = W.trial(seed, None, slope_deg=slope, search=True)
    return dict(seed=seed, ok=o['success'], slide=o['max_slide_m'], t=o['recovery_s'], att=[a[1] for a in o['attempts']], start=o['start'])


def cost(rs):
    c = np.array([2.0 if not r['ok'] else r['slide'] for r in rs])
    return float(c.mean() + 0.5 * c.max())


def evaluate(ex, Ps, seeds, slope=10.0):
    futs = [[ex.submit(one, (P, s, slope)) for s in seeds] for P in Ps]
    out = [[f.result() for f in fs] for fs in futs]
    return [(cost(rs), rs) for rs in out]

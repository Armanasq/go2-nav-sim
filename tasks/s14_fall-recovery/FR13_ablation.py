"""FR13 ablation on the held-out seeds (a comparison for the notes, not the verdict): the same starts with the stock FR08 roll and
FR11 flip keyframes, the new roll with the stock flip, and the new roll and flip with the flip direction fixed (no accelerometer).
usage: python FR13_ablation.py"""
import concurrent.futures as cf
import copy
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parents[1] / 'skills'))
import FR13_slope as W  # noqa: E402


def job(a):
    name, P, seed = a
    W.set_params(P)
    o = W.trial(seed, None)
    return name, seed, o['posture'], o['success'], o['max_slide_m'], o['recovery_s']


if __name__ == '__main__':
    new = copy.deepcopy(W.PARAMS)
    stock = W.default_params()
    variants = {'stock': stock,
                'new_roll_stock_flip': dict(roll=new['roll'], flip=stock['flip'], flip_mirror='none'),
                'new_both_fixed_direction': dict(roll=new['roll'], flip=new['flip'], flip_mirror='none'),
                'new': new}
    seeds = list(range(1000, 1050))
    jobs = [(n, P, s) for n, P in variants.items() for s in seeds]
    with cf.ProcessPoolExecutor(24) as ex:
        res = list(ex.map(job, jobs))
    out = {}
    for n in variants:
        r = [x for x in res if x[0] == n]
        for post in ('prone', 'left', 'right', 'inverted', 'all'):
            q = [x for x in r if post == 'all' or x[2] == post]
            if q:
                out[f'{n}/{post}'] = dict(n=len(q), success=float(np.mean([x[3] for x in q])), slide_max=float(max(x[4] for x in q)),
                                          slide_mean=float(np.mean([x[4] for x in q])), n_over_0p5=int(sum(x[4] > 0.5 for x in q)))
    json.dump(out, open(HERE / 'results' / 'FR13_ablation.json', 'w'), indent=1)
    for k, v in out.items():
        print(k, v)

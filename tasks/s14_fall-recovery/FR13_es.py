"""FR13 (1+lambda) evolution strategy over the roll keyframes or the flip. usage: FR13_es.py roll|flip gens [lam] [K] [sigma]
Dev seeds only: posture left (roll) or inverted (flip), seeds 4000 upward; slope 10 deg with the azimuth drawn per seed."""
import concurrent.futures as cf
import json
import sys

import numpy as np

import FR13_search as SE
import FR13_slope as W
import scenes as S

what, gens = sys.argv[1], int(sys.argv[2])
lam = int(sys.argv[3]) if len(sys.argv) > 3 else 24
K = int(sys.argv[4]) if len(sys.argv) > 4 else 10
sigma = float(sys.argv[5]) if len(sys.argv) > 5 else 0.12
key = 'roll' if what == 'roll' else 'flip'
want = 1 if what == 'roll' else 3
SEEDS = [s for s in range(4000, 4400) if s % 4 == want][:K]
m, d, _ = S.scene(1)
lo, hi = S._limits(m)
L = np.minimum(lo[:3], lo[6:9]); H = np.minimum(hi[:3], hi[6:9])     # front and rear leg ranges both hold
LO = np.concatenate([np.tile(L, 4), [0.3, 0.3]]) if key == 'roll' else np.concatenate([np.tile(L, 4), [0.3, 0.3]])
HI = np.concatenate([np.tile(H, 4), [1.6, 1.6]])
P0 = W.PARAMS
if __name__ == '__main__':
    x = np.array(P0[key], float)
    if what == 'flip':
        P0['flip_mirror'] = 'auto'
    with cf.ProcessPoolExecutor(32) as ex:
        def ev(xs):
            Ps = []
            for xx in xs:
                P = json.loads(json.dumps(P0)); P[key] = [float(v) for v in xx]; Ps.append(P)
            return SE.evaluate(ex, Ps, SEEDS)
        best, rs = ev([x])[0]
        print('start', round(best, 3), 'succ', np.mean([r['ok'] for r in rs]), 'slide', [round(r['slide'], 2) for r in rs], flush=True)
        sg = sigma
        for g in range(gens):
            cand = [np.clip(x + sg * np.random.default_rng(g * 1000 + i).normal(size=x.size) * (HI - LO) / 3, LO, HI) for i in range(lam)]
            out = ev(cand)
            j = int(np.argmin([o[0] for o in out]))
            imp = out[j][0] < best - 1e-6
            if imp:
                best, rs, x = out[j][0], out[j][1], cand[j]
                P = json.loads(json.dumps(P0)); P[key] = [float(v) for v in x]
                json.dump(P, open(f'/tmp/claude-1000/-home-arman-project-slam-paper/7cb5e33f-9fe9-469b-8cb5-2ecc66553abc/scratchpad/best_{what}.json', 'w'))
            sg = sg * (1.15 if imp else 0.9)
            print(f'gen {g} best {best:.3f} cand-best {out[j][0]:.3f} sigma {sg:.3f} succ {np.mean([r["ok"] for r in rs]):.2f} slide max {max(r["slide"] for r in rs):.2f} mean {np.mean([r["slide"] for r in rs]):.2f}', flush=True)

"""FR04 development driver: runs the five trial kinds of task_FR04 on any seeds (none of the held-out seeds) and writes one JSON.
usage: python FR04_dev.py OUT.json seed [seed ...]"""
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR04 as T  # noqa: E402

if __name__ == '__main__':
    out, seeds = pathlib.Path(sys.argv[1]), [int(x) for x in sys.argv[2:]]
    cond = json.loads((HERE / 'acceptance.json').read_text())['FR04']['conditions']
    runs = []
    for s in seeds:
        assert s not in json.loads((HERE / 'acceptance.json').read_text())['FR04']['heldout_seeds'], 'held-out seed'
        for k in T.KINDS:
            r = T.one(s, k, cond); runs.append(r)
            print(f"  seed {s} {k:8s} final {r['posture']:8s} fallen {r['fallen']!s:5} t_rest {r['t_rest']} det {r['t_detect']} lat {r['latency']}", flush=True)
    out.write_text(json.dumps(dict(seeds=seeds, measured=T.summarise(runs), per_seed=[
        dict(seed=r['seed'], kind=r['kind'], posture=r['posture'], fallen=r['fallen'], t_rest=r['t_rest'], t_detect=r['t_detect'], latency=r['latency'],
             t_rest_old=r['t_rest_old'], latency_old=r['latency_old'], t_first=r['t_first'], latency_first=r['latency_first'], n_runs=r['n_runs']) for r in runs]), indent=1, default=float) + '\n')
    print(json.dumps(T.summarise(runs), default=float))

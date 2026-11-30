"""FR10 held-out driver: motionlab.stage_main for one task without the library save.
`run.py FR10 --split heldout` ran all ten seeds and then stopped in save_skill (the spec kind 'fr10' is not one motionlab.build
rebuilds), before results/FR10.json was written. The evaluation is deterministic (same seeds, code and frozen hash), so this driver
repeats it with stage_main's own freeze and judge and writes the same result file. usage: python FR10_heldout.py"""
import argparse
import datetime
import json
import os
import pathlib
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
ROOT = next(p for p in HERE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(HERE))
import mujoco  # noqa: E402
import motionlab.protocol as P  # noqa: E402
import task_FR10 as T  # noqa: E402

if __name__ == '__main__':
    acc = json.loads((HERE / 'acceptance.json').read_text()); entry = acc['FR10']
    h = P.freeze(HERE, 'FR10', entry, acc.get('changes', []))
    t0 = time.time()
    out = T.run(argparse.Namespace(id='FR10', split='heldout', video=False, entry=entry, stage=HERE,
                                   figures=HERE / 'figures', media=HERE / 'media'))
    checks, ok = P.judge(entry['checks'], out['measured'])
    st = 'verified' if ok else 'failed'
    res = dict(id='FR10', stage=HERE.name, title=entry.get('title'), split='heldout', status=st, checks=checks, measured=out['measured'],
               seeds=entry['heldout_seeds'], acceptance_hash=h, outputs=out['outputs'], per_seed=out['per_seed'],
               details={}, command='python s14_fall-recovery/FR10_heldout.py (stage_main without the library save)',
               mujoco=mujoco.__version__, wall_s=round(time.time() - t0, 1), load_avg_1min=round(os.getloadavg()[0], 1),
               date=datetime.date.today().isoformat())
    (HERE / 'results' / 'FR10.json').write_text(json.dumps(res, indent=1, default=float) + '\n')
    print(f'FR10 {st}: ' + ', '.join(f'{k}={v["value"]:.4g}' if isinstance(v['value'], float) else f'{k}={v["value"]}'
                                    for k, v in checks.items()), flush=True)

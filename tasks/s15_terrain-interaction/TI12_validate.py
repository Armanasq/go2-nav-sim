"""TI12 development check on seeds that are neither tuning (0 to 2) nor held-out (1000 to 1009): 2000 to 2009, same conditions and
thresholds, through the task's own run(). Writes results/TI12-validation.json. Usage: python tasks/s15_terrain-interaction/TI12_validate.py"""
import argparse
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_TI12 as T  # noqa: E402
import motionlab as ml  # noqa: E402

entry = dict(json.load(open(HERE / 'acceptance.json'))['TI12'], validation_seeds=list(range(2000, 2010)))
args = argparse.Namespace(id='TI12', split='validation', video=False, entry=entry, media=HERE / 'media', figures=HERE / 'figures')
out = T.run(args)
checks, ok = ml.judge(entry['checks'], out['measured'])
res = dict(split='validation', seeds=entry['validation_seeds'], status='validation-pass' if ok else 'validation-fail', measured=out['measured'], per_seed=out['per_seed'])
(HERE / 'results' / 'TI12-validation.json').write_text(json.dumps(res, indent=1, default=float) + '\n')
print(res['status'], {k: round(v, 5) if isinstance(v, float) else v for k, v in out['measured'].items()})

"""FR07 confirmation on fresh seeds 2000-2009 (not tuning, not held-out), final controller, acceptance checks as written. Writes results/FR07_dev.json."""
import json, pathlib, sys
HERE = pathlib.Path(__file__).resolve().parent; sys.path.insert(0, str(HERE))
import task_FR07 as T  # noqa: E402
import motionlab as ml  # noqa: E402
acc = json.loads((HERE / 'acceptance.json').read_text())['FR07']
acc = dict(acc, tuning_seeds=list(range(2000, 2010)))
out = T.run(__import__('argparse').Namespace(id='FR07', split='tuning', video=False, entry=acc, figures=HERE / 'figures', media=HERE / 'media'))
checks, ok = ml.judge(acc['checks'], out['measured'])
(HERE / 'results' / 'FR07_dev.json').write_text(json.dumps(dict(seeds=acc['tuning_seeds'], passed=ok, measured=out['measured'], per_seed=out['per_seed']), indent=1, default=float))
print(ok, out['measured'])

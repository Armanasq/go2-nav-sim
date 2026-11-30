"""FR06 dev run on seeds outside both splits (default 200-205): the acceptance entry's checks against fresh seeds, no freezing, no held-out use."""
import argparse, json, pathlib, sys
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import task_FR06 as T  # noqa: E402
import motionlab as ml  # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument('--seeds', type=int, nargs='+', default=list(range(200, 206))); a = ap.parse_args()
entry = dict(json.loads((HERE / 'acceptance.json').read_text())['FR06'], dev_seeds=a.seeds)
assert not set(a.seeds) & (set(entry['tuning_seeds']) | set(entry['heldout_seeds']))
args = argparse.Namespace(id='FR06dev', split='dev', video=False, entry=entry, figures=pathlib.Path('/tmp/fr06dev'), media=pathlib.Path('/tmp/fr06dev'))
args.figures.mkdir(exist_ok=True)
out = T.run(args)
checks, _ = ml.judge(entry['checks'], out['measured'])
(HERE / 'results' / 'FR06_dev.json').write_text(json.dumps(dict(measured=out['measured'], checks={k: v['passed'] for k, v in checks.items()}, per_seed=out['per_seed']), indent=1, default=float))
print(json.dumps(out['measured'], default=float)); print([k for k, v in checks.items() if not v['passed']])

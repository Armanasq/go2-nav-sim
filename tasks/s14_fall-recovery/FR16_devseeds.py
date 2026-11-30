"""Dev scan of the shove protocol on seeds that are in neither split (200 + i). usage: FR16_devseeds.py n_seeds"""
import sys, json, argparse, pathlib, numpy as np
import task_FR16 as T
entry = json.loads((T.HERE / 'acceptance.json').read_text())['FR16']
n = int(sys.argv[1]); entry['tuning_seeds'] = list(range(int(sys.argv[2]) if len(sys.argv) > 2 else 200, (int(sys.argv[2]) if len(sys.argv) > 2 else 200) + n))
scratch = pathlib.Path('/tmp/claude-1000/-home-arman-project-slam-paper/7cb5e33f-9fe9-469b-8cb5-2ecc66553abc/scratchpad')
a = argparse.Namespace(id='FR16', split='tuning', video=False, entry=entry, figures=scratch, media=scratch)
out = T.run(a)
print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in out['measured'].items()})
for p in out['per_seed']:
    m = p['metrics'] or {}
    print(p['seed'], p['status'], [x['label'] for x in p['attempts']], round(p['fix'].get('err_before_p', -1), 2), p['fix'].get('n_in'),
          {k: round(v, 3) for k, v in m.items() if k in ('ate', 'naive_nees', 'nees', 'yaw_end', 'naive_ate', 'over')})

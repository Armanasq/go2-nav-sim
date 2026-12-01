"""The recorded held-out and shove batches re-judge to their stored status, and every handover in them went to a known owner."""
import json
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import mission as M  # noqa: E402


def test_batches_rejudge():
    acc = json.loads((HERE / 'acceptance.json').read_text())
    for name, key in (('heldout', 'checks'), ('shove', 'shove_checks')):
        res = json.loads((HERE / 'results' / f'{name}.json').read_text())
        checks, ok = M.judge(res['runs'], acc[key])
        assert ok and res['status'] == 'verified', (name, checks)
        for r in res['runs']:
            assert {e[2] for e in r['events']} <= {'locomotion', 'skill', 'terrain', 'recovery'}
            assert r['recoveries'] == (1 if name == 'shove' else 0)

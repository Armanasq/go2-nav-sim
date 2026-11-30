"""Fast checks of a stage (no simulation): every acceptance id has a task file with run(args); tuning and held-out seeds are
disjoint; every results file re-judges to the status it records against the current acceptance.json; a held-out result was
produced under the frozen entry and task file (acceptance.lock.json); every re-freeze cites a logged change. Copy this file
with the template."""
import importlib.util
import json
import pathlib
import sys

import pytest

STAGE = pathlib.Path(__file__).resolve().parents[1]
ROOT = next(p for p in STAGE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402

ACC = json.loads((STAGE / 'acceptance.json').read_text())
IDS = [k for k in ACC if not k.startswith('_') and k != 'changes']
LOCK = json.loads((STAGE / 'acceptance.lock.json').read_text()) if (STAGE / 'acceptance.lock.json').exists() else {}


@pytest.mark.parametrize('tid', IDS)
def test_task_file_and_seeds(tid):
    f = STAGE / f'task_{tid.replace(".", "_")}.py'
    assert f.exists(), f'{f.name} missing'
    spec = importlib.util.spec_from_file_location(f'stage_task_{tid}', f)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    assert callable(getattr(mod, 'run', None))
    ml.protocol._seeds(ACC[tid])                                   # raises if the seed sets overlap
    assert ACC[tid]['heldout_seeds'], 'no held-out seeds'


@pytest.mark.parametrize('path', sorted((STAGE / 'results').glob('*.json')), ids=lambda p: p.name)
def test_results_agree_with_acceptance(path):
    r = json.loads(path.read_text())
    checks, ok = ml.judge(ACC[r['id']]['checks'], r['measured'])
    want = ('verified' if ok else 'failed') if r['split'] == 'heldout' else ('tuning-pass' if ok else 'tuning-fail')
    assert r['status'] == want
    if r['split'] == 'heldout':
        assert r['acceptance_hash'] == LOCK[r['id']]['hash'] == ml.protocol.stage_hash(STAGE, r['id'], ACC[r['id']])


@pytest.mark.parametrize('tid', sorted(LOCK))
def test_lock_changes_are_logged(tid):
    """Every re-freeze in the lock cites an entry of acceptance.json "changes" (the task file and entry are in the hash)."""
    rec = LOCK[tid]
    while rec:
        if 'change' in rec:
            assert rec['change'] in ACC['changes'] and rec['change']['old_hash'] == rec['previous']['hash']
        rec = rec.get('previous')

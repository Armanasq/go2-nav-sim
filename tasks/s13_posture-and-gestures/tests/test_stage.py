"""Fast checks of a stage (no simulation; only results/<id>.json and results/<id>-tuning.json are task results): every acceptance id has a task file with run(args); tuning and held-out seeds are
disjoint; every results file re-judges to the status it records against the current acceptance.json; a held-out result was
produced under the frozen entry and task file (acceptance.lock.json); every re-freeze cites a logged change. Copy this file
with the template."""
import importlib.util
import json
import pathlib
import sys

import re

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


@pytest.mark.parametrize('path', sorted(p for p in (STAGE / 'results').glob('PB[0-9][0-9]*.json') if re.fullmatch(r'PB\d\d(-tuning)?\.json', p.name)), ids=lambda p: p.name)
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


def _readme():
    return (STAGE / 'README.md').read_text()


@pytest.mark.parametrize('tid', IDS)
def test_readme_status_agrees_with_result(tid):
    """The README table row, the section's Status line and results/<id>.json say the same thing; a task without a held-out
    result is `spec`."""
    f = STAGE / 'results' / f'{tid}.json'
    status = json.loads(f.read_text())['status'] if f.exists() else 'spec'
    text = _readme()
    row = re.search(rf'^\| {tid} \|.*\|\s*\**([a-z]+)\**[^|]*\|\s*$', text, re.M)
    assert row and row.group(1) == status, (tid, row and row.group(1), status)
    sec = re.search(rf'^## {tid} .*?^Status: \*\*([a-z]+)\*\*', text, re.M | re.S)
    assert sec and sec.group(1) == status


def test_run_py_dispatches_every_task():
    """run.py hands every acceptance id to motionlab.stage_main, which finds task_<id>.py with a callable run()."""
    assert 'stage_main(HERE)' in (STAGE / 'run.py').read_text()
    assert IDS == [f'PB{i:02d}' for i in range(1, 18)]
    assert all(ml.protocol.task_file(STAGE, t).exists() for t in IDS)


def test_notes_are_merged():
    assert not (STAGE / 'notes').exists()

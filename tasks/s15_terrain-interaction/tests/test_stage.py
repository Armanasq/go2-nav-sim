"""Fast checks of stage 15 (no simulation): every acceptance id has a task file with run(args); tuning and held-out seeds are
disjoint; results re-judge to the status they record; a held-out result was produced under the frozen entry and task file; every
re-freeze cites a logged change; a task that reuses stage 5 or 11 is not looser than the reused entry on a check of the same
name; every scene of the stage loads in MuJoCo; the README has the ten sections for every task."""
import importlib.util
import json
import pathlib
import re
import sys

import pytest

STAGE = pathlib.Path(__file__).resolve().parents[1]
ROOT = next(p for p in STAGE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
import motionlab as ml  # noqa: E402

ACC = json.loads((STAGE / 'acceptance.json').read_text())
IDS = [k for k in ACC if not k.startswith('_') and k != 'changes']
LOCK = json.loads((STAGE / 'acceptance.lock.json').read_text()) if (STAGE / 'acceptance.lock.json').exists() else {}
SECTIONS = ['Objective', 'Prerequisites', 'Theory', 'Implementation', 'Execution', 'Demonstration', 'Measurement', 'Acceptance',
            'Failure analysis', 'Next task']


@pytest.mark.parametrize('tid', IDS)
def test_task_file_and_seeds(tid):
    f = STAGE / f'task_{tid}.py'
    assert f.exists(), f'{f.name} missing'
    spec = importlib.util.spec_from_file_location(f'stage_task_{tid}', f)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    assert callable(getattr(mod, 'run', None))
    ml.protocol._seeds(ACC[tid])                                   # raises if the seed sets overlap
    assert ACC[tid]['heldout_seeds'] and ACC[tid]['basis'] and ACC[tid]['checks']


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
    rec = LOCK[tid]
    while rec:
        if 'change' in rec:
            assert rec['change'] in ACC['changes'] and rec['change']['old_hash'] == rec['previous']['hash']
        rec = rec.get('previous')


def _reused_entries(ref):
    """Entry of acceptance.json of stage 5 ('5.xx') or stage 11 ('11.xx')."""
    d = ROOT / 'tasks' / ('s05_terrain' if ref.startswith('5.') else 's11_perceptive-locomotion') / 'acceptance.json'
    return json.loads(d.read_text()).get(ref)


@pytest.mark.parametrize('tid', [t for t in IDS if 'reuses' in ACC[t]])
def test_reuse_not_looser(tid):
    """Where a check has the same name in a reused entry, its limit here is at least as strict."""
    for ref in ACC[tid]['reuses']:
        old = _reused_entries(ref)
        if not old:
            continue
        for name, new in ACC[tid]['checks'].items():
            o = old.get('checks', {}).get(name)
            if not o:
                continue
            if 'max' in new and 'max' in o:
                assert new['max'] <= o['max'], (tid, ref, name)
            if 'min' in new and 'min' in o:
                assert new['min'] >= o['min'], (tid, ref, name)
            if 'equals' in new and 'equals' in o:
                assert new['equals'] == o['equals'], (tid, ref, name)


@pytest.mark.parametrize('scene', sorted((STAGE / 'scenes').glob('TI*.xml')), ids=lambda p: p.name)
def test_scene_loads(scene):
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(scene))
    assert m.nbody > 10


@pytest.mark.parametrize('tid', IDS)
def test_readme_has_ten_sections(tid):
    text = (STAGE / 'README.md').read_text()
    m = re.search(rf'^## {tid} .*?(?=^## TI|\Z)', text, re.S | re.M)
    assert m, f'README has no section for {tid}'
    heads = re.findall(r'^### (.+)$', m.group(0), re.M)
    assert heads == SECTIONS, heads
    assert re.search(r'^Status: \*\*(spec|tuning-pass|tuning-fail|verified|failed)\*\*', m.group(0), re.M)

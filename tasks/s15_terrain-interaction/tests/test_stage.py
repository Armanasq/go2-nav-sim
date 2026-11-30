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


RESULTS = sorted(p for p in (STAGE / 'results').glob('TI*.json') if re.fullmatch(r'TI\d\d(-tuning)?\.json', p.name))   # the rest are diagnostics


@pytest.mark.parametrize('path', RESULTS, ids=lambda p: p.name)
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


@pytest.mark.parametrize('tid', IDS)
def test_run_dispatches_task(tid):
    """run.py hands every acceptance id to task_<id>.py, and each id has a held-out and a tuning result."""
    assert ml.protocol.task_file(STAGE, tid) == STAGE / f'task_{tid}.py'
    assert (STAGE / 'results' / f'{tid}.json').exists() and (STAGE / 'results' / f'{tid}-tuning.json').exists()
    assert 'stage_main' in (STAGE / 'run.py').read_text()


@pytest.mark.parametrize('tid', IDS)
def test_readme_status_agrees_with_results(tid):
    """The Status line of the task, its row in the Status table and results/<id>.json hold the same status and hash."""
    r = json.loads((STAGE / 'results' / f'{tid}.json').read_text())
    text = (STAGE / 'README.md').read_text()
    sec = re.search(rf'^## {tid} .*?(?=^## TI|\Z)', text, re.S | re.M).group(0)
    line = re.search(r'^Status: \*\*(\w[\w-]*)\*\*\. Held-out seeds (\d+) to (\d+).*?hash `(\w+)`', sec, re.M)
    assert line and line.group(1) == r['status'] and line.group(4) == r['acceptance_hash']
    assert (int(line.group(2)), int(line.group(3))) == (r['seeds'][0], r['seeds'][-1])
    row = re.search(rf'^\| {tid} \| .*? \| (\w+) \|$', text, re.M)
    assert row and row.group(1) == r['status']


def test_changes_are_complete():
    """Every logged change names the task, the frozen hash it replaces, a date, the old and new values and a reason."""
    for c in ACC['changes']:
        assert {'id', 'old_hash', 'date', 'change', 'reason'} <= set(c) and len(c['reason']) > 40, c.get('id')
        assert c['id'] in ACC


def test_heldout_seeds_after_a_failed_run_are_new():
    """A task whose held-out run failed was re-run on seeds that were not used to find the cause; the failed runs stay on file."""
    files = sorted((STAGE / 'results').glob('TI*-heldout-run*-failed.json'))
    assert {f.name[:4] for f in files} >= {'TI03', 'TI11', 'TI12'}
    for f in files:
        old = json.loads(f.read_text())
        assert old['status'] == 'failed' and not set(old['seeds']) & set(ACC[old['id']]['heldout_seeds']), f.name


def test_worst_aggregates_and_fails_on_missing():
    sys.path.insert(0, str(STAGE))
    import ti_common as ti
    rows = [dict(a=1.0, b=3.0, ok=True, hit=False), dict(a=2.0, b=2.0, ok=True, hit=True)]
    assert ti.worst(rows, lower=('a',), higher=('b',), all_true=('ok',), any_true=('hit',)) == dict(a=2.0, b=2.0, ok=True, hit=True)
    assert ti.worst(rows + [dict(a=None, b=1.0)], lower=('a',), higher=('b',))['a'] is None


def test_stones_layout_respects_the_planner_reach():
    """TI08 theory: with every stone moved by its jitter the centre-to-centre step stays under L_FAR = 0.24 m (nominal pitch 0.20 m)."""
    sys.path.insert(0, str(STAGE))
    import task_TI08 as t8
    import numpy as np
    for seed in (0, 1, 1000, 1009):
        tops = t8.layout(seed)[1:-1]
        cx = np.array([(x0 + x1) / 2 for x0, x1, _, _ in tops]).reshape(-1, 2)         # one row per stone x, one column per side
        assert np.diff(cx, axis=0).max() <= 0.20 + 2 * t8.JITTER_X + 1e-9 < 0.24


def test_stone_margin_is_distance_to_nearest_edge():
    sys.path.insert(0, str(STAGE))
    import task_TI08 as t8
    top = (0.0, 0.14, -0.07, 0.07)
    assert t8.margin((0.07, 0.0), [top]) == pytest.approx(0.07)
    assert t8.margin((0.03, 0.0), [top]) == pytest.approx(0.03)
    assert t8.margin((0.2, 0.0), [top]) < 0

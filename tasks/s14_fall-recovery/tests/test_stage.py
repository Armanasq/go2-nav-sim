"""Fast checks of stage 14 (no simulation): every acceptance id has a task file with run(args) and a README section with the ten
headings; each check names a key the task declares in MEASURED; tuning and held-out seeds are disjoint; thresholds sit on the right
side of the sanity facts they were derived from; every results file re-judges to the status it records against the current
acceptance.json; a held-out result was produced under the frozen entry and task file (acceptance.lock.json); every re-freeze cites a
logged change."""
import importlib.util
import json
import pathlib
import re
import sys

import pytest

STAGE = pathlib.Path(__file__).resolve().parents[1]
ROOT = next(p for p in STAGE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path.insert(0, str(ROOT / 'skills'))
sys.path.insert(0, str(STAGE))
import motionlab as ml  # noqa: E402

ACC = json.loads((STAGE / 'acceptance.json').read_text())
IDS = [k for k in ACC if not k.startswith('_') and k != 'changes']
LOCK = json.loads((STAGE / 'acceptance.lock.json').read_text()) if (STAGE / 'acceptance.lock.json').exists() else {}
README = (STAGE / 'README.md').read_text()
HEADINGS = ['Objective', 'Prerequisites', 'Theory', 'Implementation', 'Execution', 'Demonstration', 'Measurement', 'Acceptance',
            'Failure analysis', 'Next task']


def load(tid):
    spec = importlib.util.spec_from_file_location(f'stage_task_{tid}', STAGE / f'task_{tid}.py')
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def test_all_seventeen_tasks_are_specified():
    assert IDS == [f'FR{i:02d}' for i in range(1, 18)]


@pytest.mark.parametrize('tid', IDS)
def test_task_file_seeds_and_checks(tid):
    mod = load(tid)
    assert callable(getattr(mod, 'run', None))
    ml.protocol._seeds(ACC[tid])                                   # raises if the seed sets overlap
    e = ACC[tid]
    assert e['heldout_seeds'] and e['tuning_seeds'] and e['checks'] and e['basis'] and e['conditions']
    unknown = [k for k in e['checks'] if k not in mod.MEASURED]
    assert not unknown, f'checks without a measured key in task_{tid}.MEASURED: {unknown}'
    for k, rule in e['checks'].items():
        assert len(rule) == 1 and next(iter(rule)) in ('max', 'min', 'equals'), (tid, k)


@pytest.mark.parametrize('tid', IDS)
def test_readme_section_has_ten_headings_and_a_status(tid):
    sec = re.search(rf'^## {tid} .*?(?=^## FR\d\d |\Z)', README, re.S | re.M)
    assert sec, f'no section {tid} in README.md'
    for h in HEADINGS:
        assert re.search(rf'^### {h}\s*$', sec.group(0), re.M), f'{tid}: heading {h} missing'
    assert re.search(r'^Status: \*\*(spec|tuning-pass|tuning-fail|verified|failed)', sec.group(0), re.M), f'{tid}: no status line'


def test_physics_anchors_of_thresholds():
    """Numbers the bases quote: free fall from the 0.288 m stand to the 0.077 m lie, the weight, the slope friction limit."""
    t_fall = (2 * (0.288 - 0.077) / 9.81) ** 0.5
    assert abs(t_fall - 0.207) < 0.001 and ACC['FR03']['checks']['alarm_latency_max_s']['max'] <= 0.20 + 1e-9
    assert abs(15.61 * 9.81 - 153.1) < 0.1
    import math
    assert math.degrees(math.atan(0.5)) > 26 and math.tan(math.radians(10)) < 0.5 / math.sqrt(2) / 1.9
    assert ACC['FR11']['heldout_seeds'].__len__() == 50 and ACC['FR11']['checks']['success_rate']['min'] == 0.90


RESULTS = sorted(p for p in (STAGE / 'results').glob('FR??*.json') if re.fullmatch(r'FR\d\d(-tuning)?\.json', p.name))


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
    """Every re-freeze in the lock cites an entry of acceptance.json "changes" (the task file and entry are in the hash)."""
    rec = LOCK[tid]
    while rec:
        if 'change' in rec:
            assert rec['change'] in ACC['changes'] and rec['change']['old_hash'] == rec['previous']['hash']
        rec = rec.get('previous')


def result_status(tid):
    """Status of a task: its held-out result if there is one, else its tuning result."""
    for name in (f'{tid}.json', f'{tid}-tuning.json'):
        p = STAGE / 'results' / name
        if p.exists():
            return json.loads(p.read_text())['status']
    return 'spec'


@pytest.mark.parametrize('tid', IDS)
def test_readme_table_and_section_status_agree_with_results(tid):
    """results/<id>.json, the status table of the README and the status line of the task section carry one value."""
    want = result_status(tid)
    row = re.search(rf'^\| {tid} \|.*\| (\S+) \|$', README, re.M)
    assert row and row.group(1) == want, (tid, row and row.group(1), want)
    sec = re.search(rf'^## {tid} .*?(?=^## FR\d\d |\Z)', README, re.S | re.M).group(0)
    assert re.search(rf'^Status: \*\*{want}\*\*', sec, re.M), f'{tid}: status line is not {want}'


@pytest.mark.parametrize('tid', IDS)
def test_every_task_has_a_result_and_run_py_dispatches_it(tid):
    """run.py hands every id to task_<id>.py through motionlab.stage_main: the file exists and the id is one stage_main accepts."""
    assert ml.protocol.task_file(STAGE, tid).exists()
    assert result_status(tid) != 'spec'
    assert 'stage_main(HERE)' in (STAGE / 'run.py').read_text()


def test_held_out_runs_exist_for_every_frozen_task_and_notes_are_merged():
    assert sorted(LOCK) == sorted(t for t in IDS if (STAGE / 'results' / f'{t}.json').exists())
    assert not (STAGE / 'notes').exists()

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


def test_fr04_empty_probe_log_is_scored_not_skipped():
    """FR04 on seeds 20000 to 20009 raised IndexError in truth_rest on an empty log (a skill refused before its first step, the base
    not standing at the end). The trial now has a true rest of 0.0 s and no detection: a miss, not an exception."""
    from types import SimpleNamespace
    t = load('FR04')
    assert t.truth_rest([]) == 0.0 and t.truth_rest(t.np.zeros((0, len(t.COLS)))) == 0.0
    probe = SimpleNamespace(rows=[], det=SimpleNamespace(fired=None, first=None, n_runs=0))
    r = t.finish(dict(seed=0, kind='crouch', probe=probe, posture='prone', tilt_end=11.0))
    assert r['fallen'] and r['t_rest'] == 0.0 and r['t_detect'] is None and r['latency'] is None
    s = t.summarise([r])
    assert s['detection_rate'] == 0.0 and s['n_false_alarms'] == 0


def _stand_feet(theta_deg, h=0.25):
    """Constructed standing rest: the body tilted by theta about y, four foot centres on the floor plane h below the body, in body axes."""
    np = load('FR05').np
    th = np.radians(theta_deg)
    u = np.array([-np.sin(th), 0.0, np.cos(th)])
    xy = np.array([[0.19, 0.13], [0.19, -0.13], [-0.19, 0.13], [-0.19, -0.13]])
    z = (-h - xy @ u[:2]) / u[2]
    return u, np.c_[xy, z]


def test_fr05_standing_cut_uses_the_foot_plane_not_the_biased_accelerometer():
    """Seeds 3012 to 3170 (standing starts at 4.9 to 5.1 deg): the accelerometer bias moves the tilt by up to 1.8 deg, the plane through the four
    foot centres has none. Standing at 4.6 deg read as 5.4 deg is standing; a fall at 5.1 deg read as 4.6 deg is not called standing;
    a floor that is not level for the body (feet plane 4 deg off the accelerometer) falls back to the accelerometer tilt."""
    t = load('FR05'); np = t.np
    r0 = np.zeros(3)
    u, F = _stand_feet(4.6)
    ub = np.array([-np.sin(np.radians(5.4)), 0.0, np.cos(np.radians(5.4))])
    assert t.classify(9.81 * ub, F, r0)[0] == 'standing'
    u, F = _stand_feet(5.1)
    ub = np.array([-np.sin(np.radians(4.6)), 0.0, np.cos(np.radians(4.6))])
    assert t.classify(9.81 * ub, F, r0)[0] == 'prone'
    u, F = _stand_feet(0.0)
    ua = np.array([np.sin(np.radians(4.0)), 0.0, np.cos(np.radians(4.0))])
    lab, info = t.classify(9.81 * ua, F, r0)
    assert lab == 'standing' and abs(info['stand_tilt_deg'] - info['tilt_deg']) < 1e-9

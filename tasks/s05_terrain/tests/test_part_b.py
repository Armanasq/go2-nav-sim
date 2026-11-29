"""Fast checks for stage 5 part B (no rendering, no walking): the step, bar, gap and stair scenes have the geometry they
claim, the foothold rule keeps feet EDGE from edges and out of the calf corridor, the search shortens or crosses as
documented in both walking directions, the edge clearance measure, the reachable-workspace rise, and every part B results
file agrees with acceptance.json.
run: python -m pytest -q tests"""
import json
import pathlib
import sys

import numpy as np
import pytest

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
import lib as G  # noqa: E402
import lib_step as S  # noqa: E402

PART_B = ('5.05', '5.06', '5.07', '5.08', '5.09', '5.10', '5.11', '5.14', '5.15')


def terrain(scene):
    return S.StepTerrain(G.model_for(scene))


def test_step_and_stairs_heights():
    tr = terrain(S.step_scene(0.07, 0.47, 0.70))
    assert tr.z(0.46, 0.1) == pytest.approx(0.0, abs=1e-9) and tr.z(0.48, 0.1) == pytest.approx(0.07, abs=1e-6)
    assert tr.z(1.18, 0.1) == pytest.approx(0.0, abs=1e-9)
    st = terrain(S.stairs_scene(3, 0.05, 0.30, x_e=0.45))
    for x, z in ((0.44, 0.0), (0.46, 0.05), (0.76, 0.10), (1.06, 0.15), (1.9, 0.15)):
        assert st.z(x, -0.2) == pytest.approx(z, abs=1e-6)
    assert np.allclose([e[0] for e in st.edges(0.3, 1.3)], [0.45, 0.75, 1.05], atol=0.0021)    # 2 mm scan


def test_foothold_keeps_edge_distance_and_avoids_gap():
    tr = terrain(S.gap_scene(0.10, 0.45))
    assert tr.z(0.50, 0.0) < S.Z_GAP
    assert tr.valid(0.45 - S.EDGE - 0.002, 0.0) and not tr.valid(0.45 - S.EDGE + 0.003, 0.0)
    assert tr.valid(0.55 + S.EDGE + 0.002, 0.0) and not tr.valid(0.50, 0.0)


def test_calf_corridor():
    bar = terrain(S.obstacle_scene(0.05, 0.45, 0.05))
    a = bar.calf
    need = (0.05 - bar.zc + S.CALF_R) / np.tan(a)                   # horizontal distance past the bar where the calf clears it
    assert not bar.valid(0.50 + need - 0.01, 0.0) and bar.valid(0.50 + need + 0.01, 0.0)
    up = terrain(S.step_scene(0.10, 0.47))
    assert up.valid(0.47 + S.EDGE + 0.002, 0.0)                       # on top of a step the calf is over the lower floor
    assert not up.valid(1.17 + S.EDGE + 0.01, 0.0)                    # just down a step walking forward it is not


def test_foothold_shortens_or_crosses():
    tr = terrain(S.step_scene(0.05, 0.47))
    x_e = 0.47
    assert S.foothold(tr, 0.14, x_e - 0.15, x_e - 0.01, x_e + 0.1) == pytest.approx(x_e - S.EDGE, abs=0.0051)   # shortened 30 mm
    assert S.foothold(tr, 0.14, x_e - 0.15, x_e + 0.01, x_e + 0.1) == pytest.approx(x_e + S.EDGE, abs=0.0051)   # crossed
    with pytest.raises(G.Rejected):
        S.foothold(tr, 0.14, x_e - S.EDGE + 0.004, x_e + 0.01, x_e + 0.02)
    back = S.foothold(tr, 0.14, x_e + 0.15, x_e + 0.01, x_e - 0.1, sgn=-1)                    # walking backward off the top
    assert back == pytest.approx(x_e + S.EDGE, abs=0.0051)


def test_swing_clearance_to_riser():
    tr = terrain(S.step_scene(0.10, 0.47))
    assert [r[0] for r in S.risers(tr, 0.1)] == pytest.approx([0.47, 1.17], abs=2e-6)   # located by bisection, not on the scan grid
    feet = np.array([[0.47 - 0.05, 0.1, 0.03], [0.47 + 0.03, 0.1, 0.10 + 0.04], [0.20, 0.1, 0.05]])
    c = S.swing_clearance(tr, feet, every=1)
    assert c[0] == pytest.approx(0.05 - G.R_FOOT, abs=1e-5)         # beside the riser: horizontal distance
    assert c[1] == pytest.approx(np.hypot(0.03, 0.04) - G.R_FOOT, abs=1e-5)     # above the platform, beyond the corner
    assert np.isinf(c[2])                                           # no edge within 0.1 m


def test_swing_rise_limit():
    xs, rise = S.swing_rise_limit(G.model_for(G.flat_scene()), xs=np.array([-0.04, 0.0, 0.04]))
    assert 0.15 < rise.min() < 0.18 and rise.argmin() == 1


def test_results_agree_with_acceptance():
    acc = json.loads((HERE / 'acceptance.json').read_text())
    for tid in PART_B:
        f = HERE / 'results' / f'{tid}.json'
        if not f.exists():
            continue
        r = json.loads(f.read_text())
        assert set(r['checks']) == set(acc[tid]['checks'])
        for k, c in r['checks'].items():
            (op, x), = acc[tid]['checks'][k].items()
            v = r['measured'].get(k)
            ok = v is not None and (v <= x if op == 'max' else v >= x if op == 'min' else v == x)
            assert c['passed'] == ok and c['rule'] == f'{op} {x}'
        assert r['status'] == ('verified' if all(c['passed'] for c in r['checks'].values()) else 'failed')


def test_step_records_when_the_run_stopped_before_the_load():
    """A run that fell during a load phase has a swing event and no load event; step_records must still return the swing
    (it raised StopIteration before, which a multiprocessing worker turned into a None result)."""
    tr = terrain(S.step_scene(0.05, 0.47))
    pose = type('P', (), dict(terrain=tr))()
    t = np.arange(0, 1.0, 0.002)
    N = len(t)
    feet = np.zeros((N, 4, 3)); feet[:, 0] = [0.30, 0.14, 0.01]
    log = dict(t=t, feet=feet, ref_P=feet.copy(), p=np.zeros((N, 3)), ref_p=np.zeros((N, 3)), cp=np.zeros((N, 4, 3)))
    recs = S.step_records(pose, log, [('FL', 'swing', 0.2, 0.8)])
    assert len(recs) == 1 and recs[0]['leg'] == 'FL' and recs[0]['placement_error_m'] == 0.0

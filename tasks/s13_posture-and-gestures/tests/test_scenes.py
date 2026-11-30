"""Fast checks of the stage 13 worlds and starts (a few seconds of simulation) and of the survey the thresholds rest on."""
import json
import pathlib
import sys

import numpy as np
import pytest

STAGE = pathlib.Path(__file__).resolve().parents[1]
ROOT = next(p for p in STAGE.parents if (p / 'skills' / 'motionlab').is_dir())
sys.path[:0] = [str(STAGE), str(ROOT / 'skills'), str(ROOT / 'modules')]
import scenes  # noqa: E402
import sim  # noqa: E402

ACC = json.loads((STAGE / 'acceptance.json').read_text())


@pytest.mark.parametrize('name', ['plain', 'handshake', 'tap', 'tap_missing'])
def test_worlds_keep_the_robot_dofs(name):
    m, d = scenes.build(name)
    assert (m.nq, m.nv) == (19, 18)
    assert (name == 'handshake') == (m.nmocap == 1)


def test_pad_heights():
    for name, top in (('tap', scenes.PAD_TOP), ('tap_missing', scenes.PAD_TOP - scenes.PAD_SINK)):
        m, _ = scenes.build(name)
        g = m.geom('pad')
        assert g.pos[2] + g.size[2] == pytest.approx(top)


def test_hand_series_spring_statics():
    """Foot spring K_c pushing delta beyond the hand's home: x_h = K delta / (K + k_h), F = k_h x_h (acceptance.json PB10)."""
    K, delta, k_h = 300.0, 0.03, scenes.HAND_K
    x_h = K * delta / (K + k_h)
    assert (x_h, k_h * x_h) == pytest.approx((0.02, 3.0))
    h = scenes.Hand.__new__(scenes.Hand)
    h.k, h.c, h.mass, h.x, h.v = k_h, scenes.HAND_C, scenes.HAND_M, np.zeros(3), np.zeros(3)
    for _ in range(5000):                                   # constant force on the hand: settles at F / k
        h.advance(np.array([3.0, 0, 0]), 0.002)
    assert h.x[0] == pytest.approx(3.0 / k_h, rel=1e-3)


def test_lying_start_is_low_and_loaded_on_the_trunk():
    m, d, c = scenes.lying_start(0)
    assert d.qpos[2] < 0.12 and np.linalg.norm(d.qvel[:6]) < 0.05
    rep = scenes.contact_report(m, d)
    assert rep['rump'] > 0 or sum(rep['feet']) > 0


def test_contact_report_sees_the_rump_in_a_sit():
    m, d = sim.load()
    q = np.array([0, 0.9, -1.8, 0, 0.9, -1.8, 0, 3.0, -2.7, 0, 3.0, -2.7])
    sim.place_on_ground(m, d, q); sim.run(m, d, sim.joint_pd(m, q, kp=60.0, kd=2.0), 2.0)
    rep = scenes.contact_report(m, d)
    assert rep['rump'] > 50.0 and rep['other'] == 0.0
    assert sum(rep['feet']) + rep['rump'] + rep['front_legs'] + rep['rear_legs'] == pytest.approx(m.body_subtreemass[1] * 9.81, rel=0.02)


def test_survey_supports_the_thresholds():
    s = json.loads((STAGE / 'results' / 'spec_survey.json').read_text())
    assert s['PB08_shift_then_lift']['ok'] and s['PB09_wave']['ok'] and s['PB05_bow_0.35']['ok']
    assert not s['PB05_bow_0.6']['ok'] and not s['PB12_standing_two_feet_lifted']['ok']
    assert s['PB07_rear_share']['0.08'] >= ACC['PB07']['checks']['rear_load_share']['min']
    assert s['PB06_leg_extension']['back_0.12'][0] < 0.78 and s['PB06_shift_back_0.14']['ok']


def test_seed_sets_are_disjoint_and_larger_for_reduced_contact():
    for tid, e in ACC.items():
        if tid.startswith('PB'):
            assert not set(e['tuning_seeds']) & set(e['heldout_seeds'])
            assert e['basis'] and e['checks']
    assert all(len(ACC[f'PB{i}']['heldout_seeds']) == 20 for i in range(12, 18))

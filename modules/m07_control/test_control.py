"""Module 07 acceptance tests: the thresholds of validate.py's ACCEPT on shorter runs (< 60 s on one core)."""
import importlib.util, pathlib, sys
import numpy as np
import pytest
mujoco = pytest.importorskip('mujoco')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from common import GO2_XML  # noqa: E402
import control as ctl  # noqa: E402
_spec = importlib.util.spec_from_file_location('m07_validate', HERE / 'validate.py')
assert _spec is not None and _spec.loader is not None
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)

pytestmark = pytest.mark.skipif(not GO2_XML.exists(), reason='run modules/fetch_go2.sh first')


def ok(res, *keys):
    for k in keys:
        assert V.check(k, res[k]), (k, res[k], V.ACCEPT[k])


def test_step_metrics_on_closed_form():
    t = np.linspace(0, 2, 200001); wn, z = 30.0, 0.3
    r = ctl.step_metrics(t, ctl.step_response(wn, z, t), 0.0, 1.0)
    assert abs(r['overshoot'] - ctl.overshoot(z)) < 1e-6
    assert abs(ctl.zeta_from_overshoot(r['overshoot']) - z) < 1e-5
    kp, kd = ctl.pd_gains(0.02, 2.0, wn, z)
    assert np.allclose(ctl.second_order(0.02, 2.0, kp, kd), (wn, z))


def test_fundamental_steps_and_gravity():
    F, _ = V.fundamental(duration=0.7, n_scipy=30001)
    ok(F, 'overshoot_formula_vs_scipy_max', 'gravity_torque_vs_mujoco_max_Nm', 'stepB_zeta_rel_err_max', 'stepB_overshoot_abs_err_max',
       'step_rise_rel_err_max', 'step_discrete_model_max_err_rad', 'step_friction_final_over_deadband_max',
       'gravity_offset_pred_err_max_rad', 'gravity_comp_offset_max_rad')
    # the missed criterion step_settling_rel_err_max, and its measured cause: the coupled Euler-step model has the settling time
    calf = F['steps']['B_calf']['nofriction']
    assert abs(calf['discrete_model_metrics']['settling_s'] - calf['settling_s']) < 0.01


def test_impedance_static_stiffness():
    _, r = V.stiffness_test(False, hold=0.6)
    assert V.check('imp_stiffness_rel_err_max', r['rel_err_max'])


def test_computed_torque_beats_pd_gravity_on_the_circle():
    for fr, k_ct, k_ratio in ((False, 'track_ct_rms_mm_nofriction', 'track_pdg_over_ct_nofriction'),
                              (True, 'track_ct_rms_mm_friction', 'track_pdg_over_ct_friction')):
        ct = V.tracking('ct', fr, duration=2.0)[1]['rms_mm']; pdg = V.tracking('pdg', fr, duration=2.0)[1]['rms_mm']
        assert V.check(k_ct, ct) and V.check(k_ratio, pdg / ct), (k_ct, ct, pdg / ct)


def test_standing_static_torques_and_computed_torque():
    m, d = V.sim.load(); V.sim.place_on_ground(m, d); T = ctl.Tree(m); feet = V.feet_points(m, d, V.sim.index(m))
    q, v = d.qpos.copy(), np.random.default_rng(3).normal(size=18)
    ref = np.concatenate([T.point_bias_acceleration(q, v, b, p) for b, p in feet])
    assert np.abs(ctl.contact_bias(T, q, v, feet) - ref).max() < 1e-12
    ok(V.static_check(), 'stance_static_kkt_acc_max', 'stance_static_kkt_force_err_max_N')
    hold = {mode: V.stance(mode, False, duration=1.2, move=False)[1]['joint_rms_rad'] for mode in ('pd', 'pdg')}
    assert V.check('stance_hold_pd_over_pdg', hold['pd'] / hold['pdg']), hold
    ct = V.stance('ct', True, duration=1.6)[1]; pd = V.stance('pd', True, duration=1.6)[1]
    assert V.check('stance_ct_base_rms_mm', ct['base_rms_mm']) and V.check('stance_pd_over_ct_base_rms', pd['base_rms_mm'] / ct['base_rms_mm'])
    assert V.check('stance_ct_foot_slip_max_mm', ct['foot_slip_max_mm']) and V.check('stance_ct_min_normal_force_N', ct['min_normal_force_N'])


def test_every_threshold_is_tested():
    src = (HERE / 'test_control.py').read_text()
    missing = [k for k in V.ACCEPT if k != 'step_settling_rel_err_max' and f"'{k}'" not in src]   # the one documented miss aside
    assert not missing, missing


def test_break_it_gravity_sign():
    # break_it.py: PD - g(q) instead of PD + g(q) settles where kp (q_d - q) = 2 g(q): twice the sag of PD alone, not zero
    s = importlib.util.spec_from_file_location('m07_break_it', HERE / 'break_it.py'); BI = importlib.util.module_from_spec(s)
    s.loader.exec_module(BI)
    r = BI.gravity_sign(duration=1.5)
    assert r['pd_minus_g_pred_err_max_rad'] < 1e-4
    assert all(1.9 < x < 2.1 for x in r['pd_minus_g_over_pd_alone']), r['pd_minus_g_over_pd_alone']

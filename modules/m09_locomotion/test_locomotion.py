"""Module 09 acceptance tests: the thresholds of validate.py's ACCEPT on shorter runs (no media)."""
import importlib.util, pathlib, sys
import numpy as np
import pytest
mujoco = pytest.importorskip('mujoco')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from common import GO2_XML  # noqa: E402
import locomotion as L  # noqa: E402
_spec = importlib.util.spec_from_file_location('m09_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)

pytestmark = pytest.mark.skipif(not GO2_XML.exists(), reason='run modules/fetch_go2.sh first')


def ok(key, val):
    assert V.check(key, val), (key, val, V.ACCEPT[key])


def test_scheduler():
    r = V.scheduler_checks()
    for k in ('gait_duty_err_max', 'trot_pair_violations', 'walk_min_feet_down'):
        ok(k, r[k])
    assert r['walk_liftoff_order'] == ['FL', 'RR', 'FR', 'RL']          # lateral sequence RL, FL, RR, FR, read from FL
    st, s_st, s_sw, T_st, T_sw = L.gaits()['trot'].state(0.05)
    assert list(st) == [True, False, False, True] and np.allclose(T_st, 0.2) and np.allclose(s_st[0], 0.25)


def test_bezier_and_swing():
    r = V.bezier_checks(np.random.default_rng(1), 200)
    for k in ('bezier_vs_scipy_max_m', 'bezier_deriv_vs_scipy_max', 'swing_xy_vs_minjerk_max_m', 'swing_end_speed_max_mps',
              'swing_apex_err_m'):
        ok(k, r[k])


def test_lip_step_map():
    r = V.lip_checks(0.267, 0.2)
    for k in ('lip_closed_vs_ivp_max_m', 'lip_neutral_speed_change_max', 'lip_deadbeat_residual_max'):
        ok(k, r[k])
    assert 0 < r['deadbeat_gain_s'] < r['raibert_gain_s'] < r['stable_gain_max_s']   # sqrt(h/g) overshoots but converges


def test_raibert_terms():
    hip = np.array([0.2, 0.1, 0.0])
    assert np.allclose(L.raibert_foothold(hip, [0, 0], [0, 0], 0.0, 0.2, 0.16, 0.27), hip[:2])
    p = L.raibert_foothold(hip, [0.5, 0], [0.5, 0], 0.0, 0.2, 0.16, 0.27)
    assert np.allclose(p - hip[:2], [0.05, 0])                         # half the stance stroke
    p = L.raibert_foothold(hip, [1.0, 0], [1.0, 0], 1.0, 0.2, 0.16, 0.27)
    assert p[1] < hip[1]                                               # left turn: foot outward (right), h/g v x w
    assert np.isclose(p[1] - hip[1], -0.27 / 9.81)


def test_lift_one_foot():
    r, _ = V.lift_trial()
    for k in ('lift_height_err_m', 'lift_tilt_max_deg', 'lift_margin_min_m', 'lift_swing_force_max_N'):
        ok(k, r[k])


def test_trot_in_place_and_forward():
    r, _ = V.trot_place_trial()
    for k in ('trot_place_drift_m', 'trot_place_height_std_m', 'trot_place_tilt_std_deg'):
        ok(k, r[k])
    rr = V.trot_trial(dur=4.0)
    m = V.metrics(rr, 2.0, 4.0)
    ok('trot_speed_err_mps', abs(m['vx'] - 0.5))
    f = V.force_errors(rr, 2.0, 4.0)
    for k, key in (('trot_force_all_rms_N', 'fz_rms_all'), ('trot_force_mid_rms_N', 'fz_rms_mid'), ('trot_contact_agreement', 'contact_agreement')):
        ok(k, f[key])


def test_stand():
    r = V.stand_trial()
    for k in ('stand_height_err_m', 'stand_tilt_max_deg'):
        ok(k, r[k])


def test_lateral():
    # 2.0 s per level, last 1.2 s measured (full sweep: 2.5 s, 1.5 s); same band. The 0.6 m/s reversal takes 0.6 s at
    # 1 m/s^2, so the window still starts 0.2 s after the command settles.
    rows, _ = V.sweep([(0, 0.3, 0), (0, -0.3, 0)], level=2.0, win=1.2)
    ok('sweep_vy_max_excess_mps', max(V.band_excess(r['cmd'][1], r['vy']) for r in rows))


def test_turn_and_arc():
    # full run: 8 s of arc; circle fitted over 2 s here. Do not shorten further: fitted over 1 s (arc=3.0) the radius
    # error was 0.130, a fail, because 0.5 rad of arc carrying the 5 Hz step oscillation does not fix the centre.
    r, _ = V.turn_trial(arc=4.0)
    for k in ('turn90_final_err_deg', 'arc_radius_err_rel'):
        ok(k, r[k])


def test_walk_speed():
    r, _ = V.walk_trial(dur=4.4)                                       # 2 walk cycles measured (full run: 5 s window)
    ok('walk_speed_err_rel', r['walk_speed_err_rel']); ok('walk_three_down_frac', r['walk_three_down_frac'])


def test_swing_end_speeds():
    """a_lo and a_td set the vertical speeds at lift-off and touchdown, and the apex stays where it was."""
    p0, pf, h, T = np.array([0, 0, 0.0]), np.array([0.1, 0, -0.01]), 0.07, 0.2
    for a_lo, a_td in ((0.0, 0.0), (0.02, 0.0), (0.0, 0.015), (0.02, 0.015)):
        (_, v0), (_, v1) = L.swing_ref(p0, pf, h, 0.0, T, a_lo, a_td), L.swing_ref(p0, pf, h, 1.0, T, a_lo, a_td)
        assert abs(v0[2] - 5 * a_lo / T) < 1e-12 and abs(v1[2] + 5 * a_td / T) < 1e-12
        assert abs(L.swing_ref(p0, pf, h, 0.5, T, a_lo, a_td)[0][2] - (0.5 * (p0[2] + pf[2]) + h)) < 1e-12


def test_cost_of_transport_net_of_damper():
    r = V.run(L.gaits()['trot'], V.staircase([0.6], level=4.5), 4.5)
    m = V.metrics(r, 2.5, 4.5)
    ok('cot_0.6', m['cot_net'])
    assert m['cot_net'] < m['cot_pos']                                  # the cancelled damper is real work in the actuator number
    assert abs(m['cot_pos'] - m['cot_net'] - m['damping_loss'] / (r['mass'] * V.G * m['dist'])) < 0.05

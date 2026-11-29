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
    ok('trot_force_all_rms_N', V.force_errors(rr, 2.0, 4.0)['fz_rms_all'])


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
    ok('walk_speed_err_rel', r['walk_speed_err_rel'])

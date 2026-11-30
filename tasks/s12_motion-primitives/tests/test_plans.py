"""Fast checks of the plan-level numbers of stage 12 on the nominal posture (no perturbed start, no execution)."""
import importlib.util
import pathlib
import sys

import numpy as np
import pytest

STAGE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(STAGE))
import mp_common as mc  # noqa: E402
ml, sim = mc.ml, mc.sim


def task(tid):
    spec = importlib.util.spec_from_file_location(f'plan_task_{tid}', STAGE / f'task_{tid}.py')
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def nominal():
    m, d = sim.load()
    return m, sim.Q_STAND.copy()


def test_quintic_peaks_are_the_closed_forms():
    tau = np.linspace(0, 1, 100001)
    _, s1, s2, _ = ml.scaling('quintic', tau)
    assert abs(s1.max() - 1.875) < 1e-9 and abs(np.abs(s2).max() - 10 / np.sqrt(3)) < 1e-6


def test_line_plan_is_exact(nominal):
    m, q = nominal
    t5 = task('MP05')
    tr, info = mc.gesture_plan(m, q, t5.LEG, t5.make, t5.T_CURVE)
    import mp_gesture as mg
    P, _ = mg.plan_trace(m, tr, info, t5.LEG)
    assert mg.plan_residual(m, tr, t5.LEG) < 1e-12
    assert mg.poly_dist(P, np.array([info['p0'], info['p1']])).max() < 1e-12
    assert mg.joint_jump_ratio(tr) < 1.5


def test_circle_closed_form_peak_acceleration(nominal):
    m, q = nominal
    t6 = task('MP06')
    tr, info = mc.gesture_plan(m, q, t6.LEG, t6.make, t6.T_CURVE)
    import mp_gesture as mg
    P, _ = mg.plan_trace(m, tr, info, t6.LEG)
    acc = np.linalg.norm(P[2:] - 2 * P[1:-1] + P[:-2], axis=1) / ml.DT ** 2
    assert abs(acc.max() / t6.closed_form_peak_accel() - 1) < 0.02


def test_mirror_plan_on_the_nominal_posture(nominal):
    m, _ = nominal
    r = task('MP08').plan_numbers(m)
    assert r['mirror_plan_error_rad'] < 1e-6 and r['mirror_feet_error_m'] < 1e-9 and r['mirror_stance_mismatch'] == 0


def test_figure_eight_passes_through_its_start_three_times(nominal):
    t7 = task('MP07')
    c = t7.make(np.array([0.2, 0.1, -0.2]))
    P = c(np.array([0.0, 0.5, 1.0]))
    assert np.abs(P - P[0]).max() < 1e-12


def test_pause_loses_exactly_the_pause_interval(nominal):
    m, q = nominal
    t11 = task('MP11')
    tr, _ = mc.gesture_plan(m, q, t11.LEG, t11.make, t11.T_CURVE)
    t, tau, qd, done = t11.player_run(tr, 0.25)
    assert abs(done - (tr.duration + t11.T_RESUME - t11.T_PAUSE)) < 0.01
    win = (t >= t11.T_PAUSE + t11.SETTLED) & (t <= t11.T_RESUME)
    assert np.ptp(tau[win]) < 1e-3


def test_convexity_bound_on_the_torque_ratio():
    """f(x) = max_n |g_n + x D_n| is convex with f(0) = max |g|, so (f(4) - f(0)) / (f(1) - f(0)) >= 4 (MP04)."""
    rng = np.random.default_rng(0)
    for _ in range(200):
        g, D = rng.normal(0, 1, 40), rng.normal(0, 1, 40)
        f = lambda x: np.abs(g + x * D).max()  # noqa: E731
        if f(1) - f(0) > 1e-6:
            assert (f(4) - f(0)) / (f(1) - f(0)) >= 4 - 1e-9


def test_cubic_steps_the_acceleration_and_the_quintic_does_not():
    """MP03: the cubic's acceleration jumps by 6 dq / T^2 at the start; the quintic starts and ends at rest in acceleration."""
    q0, q1, T = np.zeros(12), np.full(12, 0.31), 1.0
    cub, qui = ml.interpolate(q0, q1, T, 'cubic'), ml.interpolate(q0, q1, T, 'quintic')
    assert abs(np.abs(cub.qdd[1]).max() - 6 * 0.31 / T ** 2) < 0.02
    assert np.abs(qui.qdd[0]).max() < 1e-9 and np.abs(qui.qdd[-1]).max() < 1e-9


def test_time_scaling_divides_speed_by_k_and_acceleration_by_k_squared():
    """MP04."""
    base = ml.interpolate(np.zeros(12), np.full(12, 0.31), 1.2)
    for k in (0.5, 2.0):
        sc = base.scaled(k)
        assert abs(np.abs(sc.qd).max() * k / np.abs(base.qd).max() - 1) < 1e-3
        assert abs(np.abs(sc.qdd).max() * k ** 2 / np.abs(base.qdd).max() - 1) < 1e-3


def test_keyframes_round_trip_through_a_file(tmp_path):
    """MP01: save then load returns the same joint vectors, to float precision."""
    frames = {'a': np.linspace(0, 1, 12), 'b': np.linspace(-1, 0, 12)}
    ml.save_keyframes(tmp_path / 'k.json', frames)
    back = ml.load_keyframes(tmp_path / 'k.json')
    assert all(np.abs(np.asarray(back[k]) - frames[k]).max() < 1e-6 for k in frames)


def test_blend_is_c2_and_the_linear_weight_steps_the_velocity():
    """MP10: the quintic weight keeps the per-sample velocity step below 1.5 max|qdd| dt; the linear weight steps it by D / overlap."""
    a, b = ml.interpolate(np.zeros(12), np.full(12, 0.3), 1.2), ml.interpolate(np.full(12, 0.3), np.full(12, 0.5), 1.2)
    bound = np.abs(ml.blend(a, b, 0.5).qdd).max() * ml.DT
    jump = lambda t: np.abs(np.diff(t.qd, axis=0)).max()  # noqa: E731
    assert jump(ml.blend(a, b, 0.5)) < 1.5 * bound
    assert jump(ml.blend(a, b, 0.5, kind='linear')) > 10 * bound


def test_synchronised_feet_share_one_clock(nominal):
    """MP09: with one quintic clock the progress of every foot along its own line is s(t/T), whatever its length."""
    m, q = nominal
    t9 = task('MP09')
    tr = t9.plan(m, q)
    n = int(round(t9.T_MOVE / ml.DT)) + 1                          # the down move only
    P = np.array([[L.fk(tr.q[k, 3 * i:3 * i + 3]) for i, L in enumerate(ml.legs(m))] for k in range(n)])
    h = t9.half_times(P, np.arange(n) * ml.DT, P[-1] - P[0])
    assert max(h) - min(h) < 2e-3 and abs(h[0] - t9.T_MOVE / 2) < 2e-3


def test_every_infeasible_plan_is_rejected_by_the_plan_check():
    """MP12: each of the ten plans built to break a check is rejected at plan level, with no simulation step."""
    m, d = sim.load()
    q = d.qpos[7:19].copy()
    t12 = task('MP12')
    for name, tr in t12.infeasible_plans(m, q).items():
        rep = ml.check(m, d, tr)
        assert not rep['ok'], name

"""Module 08 acceptance tests: the thresholds of validate.py's ACCEPT on shorter runs (37 to 52 s in three runs, load average 21 to 33)."""
import importlib.util, json, pathlib, sys
import numpy as np
import pytest
mujoco = pytest.importorskip('mujoco')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from common import GO2_XML  # noqa: E402
import balance as B  # noqa: E402
_spec = importlib.util.spec_from_file_location('m08_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)
sim = V.sim

pytestmark = pytest.mark.skipif(not GO2_XML.exists(), reason='run modules/fetch_go2.sh first')


def ok(key, val):
    assert V.check(key, val), (key, val, V.ACCEPT[key])


def test_active_set_qp_on_a_small_problem():
    # min (x0 - 1)^2 + (x1 - 2)^2  s.t. x0 + x1 <= 1, x >= 0: solution (0, 1); -grad = (2, 2) = 2 (1, 1), so y = (2, 0, 0)
    H, g = 2 * np.eye(2), np.array([-2.0, -4.0])
    A, b = np.array([[1.0, 1.0], [-1, 0], [0, -1]]), np.array([1.0, 0, 0])
    x, y, _ = B.active_set_qp(H, g, A, b, np.zeros(2))
    assert np.allclose(x, [0, 1]) and np.allclose(y, [2, 0, 0])


def test_hull_and_margin():
    V_ = B.hull(np.array([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]]))
    assert len(V_) == 4 and B.margin([0.5, 0.2], V_) == pytest.approx(0.2) and B.margin([1.5, 0.5], V_) == pytest.approx(-0.5)
    e_area, e_marg = V.hull_margin_errors(np.random.default_rng(0), 40)
    ok('hull_area_vs_scipy_max_rel', e_area); ok('margin_vs_bruteforce_max_m', e_marg)


def test_fundamental_com_and_static_loads():
    pin = pytest.importorskip('pinocchio')
    m, d = sim.load(); T = B.Tree(m); rng = np.random.default_rng(0)
    pm = pin.buildModelFromMJCF(str(GO2_XML)); pdat = pm.createData()
    for _ in range(20):
        d.qpos[:] = V.random_state(m, rng)[0]; mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
        c = B.com(T, d.qpos)
        ok('com_vs_mujoco_max_m', np.abs(c - d.subtree_com[1]).max())
        ok('com_vs_pinocchio_max_m', np.abs(c - pin.centerOfMass(pm, pdat, V.to_pin_q(d.qpos))).max())
    sim.stand(m, d); mujoco.mj_forward(m, d)
    P = V.ground_feet(m, d); c = B.com(T, d.qpos)
    ok('static_forces_vs_mujoco_max_N', np.abs(B.static_forces(P, c, m.body_subtreemass[1]) - sim.foot_forces(m, d)[:, 2]).max())
    # the CoM is 2.0 cm behind the polygon centre: lifting a front foot leaves it inside the triangle, a rear foot does not
    assert B.margin(c, B.hull(P)) > 0.1 and B.margin(c, B.hull(np.delete(P, 1, 0))) > 0 > B.margin(c, B.hull(np.delete(P, 3, 0)))


def test_qp_against_slsqp_and_kkt():
    from scipy.optimize import minimize
    m, d = sim.load(); T = B.Tree(m); idx = sim.index(m); rng = np.random.default_rng(1)
    sim.stand(m, d); V.QSTAND0 = d.qpos.copy()
    for _ in range(30):
        Aw, w, A, b, S, alpha, *_ = V.qp_instance(m, d, T, rng, idx)
        H = 2 * (Aw.T @ S @ Aw + alpha * np.eye(12)); g = -2 * Aw.T @ S @ w
        f, y, *_ = B.solve_grf(Aw, w, A, b, S, alpha)
        r = minimize(lambda x: 0.5 * x @ H @ x + g @ x, np.zeros(12), jac=lambda x: H @ x + g, method='SLSQP',
                     options=dict(ftol=1e-14, maxiter=1000), constraints=[dict(type='ineq', fun=lambda x: b - A @ x, jac=lambda x: -A)])
        ok('qp_vs_slsqp_force_max_N', np.abs(f - r.x).max())
        cost = lambda x: 0.5 * x @ H @ x + g @ x  # noqa: E731
        ok('qp_vs_slsqp_cost_excess_max_rel', max((cost(f) - cost(r.x)) / abs(cost(r.x)), 0.0))
        try:                                                     # as in validate.py: only where module 04's solver converges
            ok('qp_vs_m04_force_max_N', np.abs(f - V.qp_active_set(H, g, A, b, np.zeros(12), max_iter=300)[0]).max())
        except (RuntimeError, np.linalg.LinAlgError):
            pass
        ok('qp_constraint_violation_max', max((A @ f - b).max(), 0))
        ok('qp_kkt_stationarity_max', np.abs(H @ f + g + A.T @ y).max())


def test_qp_torque_and_friction_limit_cases():
    m, d = sim.load(); T = B.Tree(m); idx = sim.index(m)
    sim.stand(m, d); V.QSTAND0 = d.qpos.copy()
    r = V.limit_cases(m, d, T, idx)
    ok('qp_torque_case_excess_max_Nm', r['qp_torque_case_excess_max_Nm'])
    ok('qp_friction_case_ratio_excess_max', r['qp_friction_case_ratio_excess_max'])
    assert r['torque_case_free_knee_max_Nm'] > 5.0 and r['torque_case']['torque_rows_active'] > 0   # the limit is binding


def test_centroidal_against_pinocchio_and_mujoco():
    pytest.importorskip('pinocchio')
    r = V.centroidal_checks(n=10)
    for k in ('ag_vs_pinocchio_max', 'hg_vs_mujoco_max', 'ic_vs_pinocchio_max_kgm2'):
        ok(k, r[k])


def test_balance_controller_holds_and_shifts():
    m, d = sim.load(); sim.stand(m, d, 0.5); ctl = V.controller(m, 'qp'); sim.run(m, d, ctl, 1.0)
    ok('stand_cmd_vs_measured_rms_N', np.sqrt(np.mean((ctl.f - sim.foot_forces(m, d).ravel()) ** 2)))
    ok('stand_internal_lateral_max_N', np.abs(sim.foot_forces(m, d)[:, 1]).max())
    ctl.c_d = ctl.c_d + [0, 0.02, 0]; sim.run(m, d, ctl, 1.5)
    ok('com_step_final_err_mm', np.linalg.norm(B.com(ctl.T, d.qpos) - ctl.c_d) * 1e3)
    c0 = ctl.c_d - [0, 0.02, 0]
    for dy in (0.06, 0.10, 0.12):                                # part of the validate.py sweep, every target inside
        ctl.c_d = c0 + [0, dy, 0]; sim.run(m, d, ctl, 1.0)
        P = V.ground_feet(m, d); Vh = B.hull(P); c = B.com(ctl.T, d.qpos)
        assert B.margin(c, Vh) > 0 and B.margin(ctl.c_d, Vh) > 0
        ok('com_shift_force_err_max_N', np.abs(sim.foot_forces(m, d)[:, 2] - B.static_forces(P, c, ctl.mass)).max())


def test_newton_euler_during_a_push():
    m, d = sim.load(); r, _ = V.newton_euler(m, d)
    ok('newton_euler_lin_rel_rms', r['newton_euler_lin_rel_rms']); ok('newton_euler_ang_rel_rms', r['newton_euler_ang_rel_rms'])


def test_push_recovery_and_fall():
    m, d = sim.load(); u = np.array([0.0, 1.0])
    assert V.trial(m, d, 'qp', 10.0, u)['recovered']
    r = V.trial(m, d, 'qp', 30.0, u, stop_on_fall=True)
    assert not r['recovered'] and r['fell']


def test_push_limits_against_joint_pd_and_lip():
    """The bisection limits are too slow for a test (about 100 s per direction). Instead, per direction: the balance QP
    recovers from the impulse at which validate.py's bisection saw joint PD fail, so J_max(QP) / J_max(PD) >= 1; and it fails
    at 1.1 times the LIP bound, so J_max(QP) / LIP < 1.1 (both assume that recovery is monotone in J)."""
    pd_fail = {k: v['J_fail'] for k, v in json.loads((HERE / 'results.json').read_text())['advanced']['push_max'].items()
               if k.startswith('pd_')}
    m, d = sim.load(); T = B.Tree(m); sim.stand(m, d); mujoco.mj_forward(m, d)
    c = B.com(T, d.qpos); Vh = B.hull(V.ground_feet(m, d)); mass = float(m.body_subtreemass[1])
    qp_over_pd, qp_over_lip = [], []
    for name, u in V.DIRS.items():
        u = np.array(u); J_pd, J_lip = pd_fail[f'pd_{name}'], B.capture_impulse(Vh, c, c[2], mass, u, V.PUSH['dt'])[0]
        assert not V.trial(m, d, 'pd', J_pd, u, stop_on_fall=True)['recovered'], name
        qp_over_pd.append(1.0 if V.trial(m, d, 'qp', J_pd, u, stop_on_fall=True)['recovered'] else 0.0)        # lower bound of the ratio
        qp_over_lip.append(1.1 if not V.trial(m, d, 'qp', 1.1 * J_lip, u, stop_on_fall=True)['recovered'] else np.inf)  # upper bound
    ok('push_qp_over_pd_min', min(qp_over_pd))
    ok('push_qp_over_lip_max', max(qp_over_lip))


def test_break_it_flipped_attitude_sign():
    # break_it.py: log(R R_d^T) in place of log(R_d R^T) turns the tilt loop unstable. Without joint damping and friction loss the
    # pitch error grows at the predicted pole w_r (sqrt(2) - 1); with the MJCF joint damping, which the controller does not
    # cancel, at less than half of it
    s = importlib.util.spec_from_file_location('m08_break_it', HERE / 'break_it.py'); BI = importlib.util.module_from_spec(s)
    s.loader.exec_module(BI)
    bare = BI.flipped_sign(duration=0.5, damping=False, frictionloss=False)
    assert abs(bare['measured_rate_per_s'] / bare['predicted_rate_per_s'] - 1) < 0.1, bare
    built = BI.flipped_sign(duration=0.7)
    assert built['measured_rate_per_s'] < 0.5 * built['predicted_rate_per_s'] and built['pitch_sign_at_first_10deg'] < 0, built


def test_attitude_step_hold_gains():
    """Friction loss leaves an attitude error that scales as 1/w_r^2; the hold gains must end the 5 deg pitch step inside 0.5 deg."""
    m, d = sim.load(); sim.stand(m, d, 0.5); ctl = V.controller(m, 'qp', hold=True); sim.run(m, d, ctl, 0.5)
    ctl.R_d = B.axis_angle_R([0, 1, 0], np.radians(5)) @ ctl.R_d; sim.run(m, d, ctl, 1.5)
    ok('attitude_step_final_err_deg', np.degrees(np.linalg.norm(B.rot_log(ctl.R_d @ B.quat_to_R(d.qpos[3:7]).T))))

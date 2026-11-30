"""Acceptance tests for module 15: the pieces of the loop on small cases, one short closed-loop mission with the InEKF in the
loop, and the recorded results.json against validate.ACCEPT.  Run: .venv-modules/bin/python -m pytest -q modules/m15_navigation"""
import importlib.util
import json
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import navigation as N  # noqa: E402  (imports sim first, which sets MUJOCO_GL)
import sim  # noqa: E402
import mujoco  # noqa: E402
from scipy.integrate import solve_ivp  # noqa: E402

_spec = importlib.util.spec_from_file_location('m15_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)

# Criteria missed in the recorded run, each explained in README "Failure analysis".
KNOWN_MISSES = set()


def test_results_json_meets_acceptance():
    r = json.loads((HERE / 'results.json').read_text())
    missing = [k for k in V.ACCEPT if k not in r['checks']]
    assert not missing, missing
    failed = {k for k, ok in r['checks'].items() if not ok}
    assert failed == KNOWN_MISSES, failed ^ KNOWN_MISSES


def test_fopdt_ramp_equals_ode():
    """The closed-form ramp of a first-order lag with dead time equals integrating r' = (u(t - td) - r) / tau, psi' = k r."""
    k, td, tau, u0 = 0.97, 0.03, 0.08, 0.8
    f = lambda t, y: [(u0 * (t >= td) - y[0]) / tau, k * y[0]]                # noqa: E731
    t = np.linspace(0, 2, 201)
    s = solve_ivp(f, (0, 2), [0, 0], t_eval=t, rtol=1e-10, atol=1e-12, max_step=1e-3)
    assert np.abs(s.y[1] - V.fopdt_ramp(t, k, td, tau, u0)).max() < 1e-6
    # the asymptote lags the ideal ramp by k u0 (td + tau)
    assert abs((k * u0 * 2 - V.fopdt_ramp(2.0, k, td, tau, u0)) - k * u0 * (td + tau)) < 1e-6


def test_imu_sample_is_mean_of_two_physics_steps():
    """With the noise, bias and quantisation off, read() returns the mean of the sensordata of the two steps since the last
    tick, and the encoder rate is the backward difference over one physics step."""
    m, d = N.build_model(N.World()); sim.place_on_ground(m, d)
    s = N.Proprioception(m, 0)
    s.gyro = N.S06.Inertial(N=0.0, K=0.0); s.acc = N.S06.Inertial(N=0.0, K=0.0)
    s.read()
    rows = []
    for _ in range(2):
        d.ctrl[:] = 0.3
        mujoco.mj_step(m, d); s.physics_step(m, d); rows.append(d.sensordata[s.sl_g].copy())
    q_now = d.qpos[sim.index(m).qpos].copy()
    gy, ac, q, dq, c = s.read()
    assert np.allclose(gy, np.mean(rows, 0), atol=1e-15)
    assert np.allclose(q, N.S06.quantise(q_now, N.ENC_RES)) and np.allclose(dq, (s.q - s.q_prev) / N.DT)


def test_height_from_feet_matches_truth_standing():
    """Standing on flat ground, FOOT_Z - mean (R fk_i)_z equals MuJoCo's base height to a few millimetres."""
    m, d = N.build_model(N.World()); sim.place_on_ground(m, d)
    sim.run(m, d, sim.joint_pd(m, sim.Q_STAND, N.KP_STAND, N.KD_STAND), 1.0, N.CTRL_DT)
    legs = N.E11.Legs(m)
    F, _, _ = legs(d.qpos[7:])
    R = N.quat_to_R(d.qpos[3:7])
    z = N.FOOT_Z - np.mean((F + legs.r_imu) @ R.T, 0)[2]
    assert abs(z - d.qpos[2]) < 0.004


def test_escape_moves_away_from_a_wall():
    """A robot inside the DWA margin of a wall finds no admissible command; escape() picks an arc whose clearance grows."""
    occ = np.zeros((80, 80), bool); occ[:, 50:] = True                    # wall at y >= 0.5 m (origin -2, -2; 5 cm cells)
    nav = N.Navigator(occ, 0.05, np.array([-2.0, -2.0]), (1.5, -1.0))
    pose = np.array([0.0, 0.09, np.pi / 2])                                # facing the wall, its nose about 4 cm from it
    v, w, info = N.P14.dwa(pose, (0.0, 0.0), np.array([1.5, -1.0]), nav.F, nav.origin, nav.res, nav.p, nav.fp)
    assert info['admissible'] == 0
    v, w = nav.escape(pose)
    end = N.P14.unicycle(pose, v, w, np.array([1.0]))
    c0 = N.P14.footprint_clearance(pose[None], nav.fp, nav.F, nav.origin, nav.res)[0]
    c1 = N.P14.footprint_clearance(end, nav.fp, nav.F, nav.origin, nav.res)[0]
    assert c1 > c0 + 0.02


def test_perception_costs_mark_a_step_lethal():
    """A 12 cm step in the elevation map is lethal for this controller; 1 cm noise on flat ground is not."""
    m, d = N.build_model(N.World(), N.P12.DepthCamera())
    pc = N.Perception(m, N.P12.DepthCamera(), (-1.0, 1.0), (-1.0, 1.0))
    X, Y = pc.map.centres()
    rng = np.random.default_rng(0)
    pc.map.h = np.where(X > 0.0, 0.12, 0.0) + 0.003 * rng.standard_normal(X.shape)
    occ, extra = pc.costs()
    inner = np.abs(Y) < 0.8                                                # the k = 7 window leaves a 3-cell unknown rim
    assert occ[(np.abs(X) < 0.03) & inner].all()
    assert not occ[np.abs(X) > 0.3][np.isfinite(pc.t[np.abs(X) > 0.3])].any()


def test_closed_loop_box_mission_with_inekf():
    """The Go2 walks 4 m around a box on its own estimate (no ground truth in the loop) and stops within the tolerance."""
    w = V.BOXW
    m, d = N.build_model(w)
    occ, org = N.occupancy(w, 0.05, (-1, 5), (-2, 2))
    nav = N.Navigator(occ, 0.05, org, V.BOX_GOAL)
    o = N.run_mission(m, d, N.Mission(V.BOX_START, V.BOX_GOAL, 20.0, 1), nav, estimator='inekf')
    assert o['reached'] and not o['fell'] and not o['collided']
    assert o['final_err_true'] < V.SUCCESS_TOL and o['est_err_end'] < 0.05 and o['min_clear'] > 0.05


def test_unicycle_lag_rollout_recovers_its_own_model():
    """A navlog made by a unicycle whose speed and yaw rate lag the commands with different (td, tau) is predicted by
    unicycle_errors with those two lags to integration precision, and worse with the yaw lag on both channels."""
    lag_v, lag_w, h = (0.034, 0.082), (0.024, 0.001), 0.002
    rng = np.random.default_rng(0); n_nav, sub = 60, round(N.NAV_DT / h)
    U = np.c_[rng.uniform(0.0, 0.5, n_nav), rng.uniform(-0.8, 0.8, n_nav)]
    u = np.repeat(U, sub, axis=0); nd = [round(lag_v[0] / h), round(lag_w[0] / h)]
    a = 1 - np.exp(-h / np.array([lag_v[1], lag_w[1]]))
    x = np.zeros(3); r = np.zeros(2); rows = []
    for j in range(len(u)):
        if j % sub == 0:
            rows.append((j * h, *x, *U[j // sub]))
        ud = np.array([u[j - nd[c], c] if j >= nd[c] else 0.0 for c in (0, 1)])
        r = r + (ud - r) * a
        x = x + h * np.array([r[0] * np.cos(x[2]), r[0] * np.sin(x[2]), r[1]])
    eu, el = V.unicycle_errors(rows, lag_v, lag_w)
    _, el_w = V.unicycle_errors(rows, lag_w, lag_w)
    assert np.max(el) < 1e-9 and np.median(eu) > 5e-3   # the same model and integrator: exact
    assert np.median(el_w) > 1e-3                      # the speed channel needs its own 117 ms lag


def test_partial_step_rule_threshold_on_ramps():
    """The 3 x 3 height-range rule spans two cell spacings (10 cm) along an axis and 14.1 cm on the diagonal, so a ramp along
    x reaches the 8 cm critical step at arctan(0.08 / 0.10) = 38.7 deg and a diagonal one at arctan(0.08 / 0.141) = 29.5 deg.
    The course's 12 deg slope (2.1 cm over the window) is far below both."""
    m, d = N.build_model(N.World(), N.P12.DepthCamera())
    pc = N.Perception(m, N.P12.DepthCamera(), (-1.0, 1.0), (-1.0, 1.0))
    X, Y = pc.map.centres(); inner = (np.abs(X) < 0.8) & (np.abs(Y) < 0.8)
    for deg, along, flagged in ((12, X, False), (37, X, False), (40, X, True),
                                (28, (X + Y) / np.sqrt(2), False), (31, (X + Y) / np.sqrt(2), True)):
        pc.map.h = along * np.tan(np.radians(deg))
        pc.costs()
        assert pc.edge[inner].all() == flagged and pc.edge[inner].any() == flagged, (deg, flagged)


def test_map_pose_takes_z_from_the_feet_not_the_filter():
    """Perception.pose returns the filter's attitude and x, y but the base height of the feet-based state the controller reads:
    a filter z that has drifted 12 cm upwards must not reach the elevation map."""
    from types import SimpleNamespace as NS
    flt = NS(R=np.eye(3), p=np.array([1.0, 2.0, 0.42]), P=np.eye(9) * 1e-4, blocks=lambda: dict(p=slice(0, 3), att=slice(3, 6)))
    br = NS(flt=flt, r_imu=np.zeros(3), height='feet', kind='inekf', s=NS(qpos=np.array([1.0, 2.0, 0.30])))
    R, p, S = N.Perception.pose(NS(cfg=N.PerceiveConfig()), br)
    assert np.allclose(p, [1.0, 2.0, 0.30]) and np.allclose(R, np.eye(3))
    br.height = 'filter'
    assert np.isclose(N.Perception.pose(NS(cfg=N.PerceiveConfig()), br)[1][2], 0.42)

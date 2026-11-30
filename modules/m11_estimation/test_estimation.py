"""Module 11 acceptance tests: validate.py's ACCEPT thresholds on short runs (no media, no Monte Carlo)."""
import json, pathlib, sys
import numpy as np
import pytest
mujoco = pytest.importorskip('mujoco')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from common import GO2_XML  # noqa: E402
import estimation as E  # noqa: E402
import importlib.util  # noqa: E402
_spec = importlib.util.spec_from_file_location('m11_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)      # other modules also have a validate.py

pytestmark = pytest.mark.skipif(not GO2_XML.exists(), reason='run modules/fetch_go2.sh first')


def ok(key, val):
    assert V.check(key, val), (key, val, V.ACCEPT[key])


@pytest.fixture(scope='module')
def legs():
    import sim
    return E.Legs(sim.load()[0])


@pytest.fixture(scope='module')
def short_log():
    log = V.record([(1.0, (0.4, 0.0, 0.0)), (4.0, (0.4, 0.0, 0.5)), (2.0, (0.2, 0.2, 0.0))]); log.pop('model')
    return log


def test_sensor_pairing_and_leg_velocity_identity(short_log, legs):
    r = V.pairing_checks(short_log)
    ok('pairing_gyro_max', r['pairing_gyro_max'])
    assert r['pairing_gyro_next_state_max'] > 1e-3                 # pairing with the state after the step is wrong
    ok('legvel_identity_max_mps', V.identity_check(short_log, legs, stride=3)['legvel_identity_max_mps'])


def test_umeyama_and_trajectory_metrics():
    r = V.umeyama_checks(np.random.default_rng(0))
    for k in ('umeyama_known_err', 'umeyama_vs_scipy_rot', 'umeyama_reflection_det'):
        ok(k, r[k])
    assert r['ate_of_rigid_copy_m'] < 1e-12
    R = np.repeat(np.eye(3)[None], 50, 0); p = np.c_[np.linspace(0, 1, 50), np.zeros((50, 2))]
    assert E.rpe(R, p, R, p, 10) == (0.0, 0.0)
    assert np.isclose(E.rpe(R, 1.1 * p, R, p, 10)[0], 0.1 * 10 / 49)   # a 10 % scale error over 10 of 49 steps


def test_rolling_velocity_sign():
    # calf pitching forward (+y) on flat ground: the sphere centre rolls forward by r Omega
    v = E.rolling_velocity(0.02, np.zeros(3), np.eye(3), np.array([0, 2.0, 0]), E.EZ)
    assert np.allclose(v, [0.04, 0, 0])


def test_leg_odometry_compliance_and_flight(legs):
    # a foot whose load rises by dF lowers its centre by kappa dF: the stationary-centre assumption would read that as the
    # body rising, so the compliant odometry must read less vertical velocity than the plain one, by kappa dF / dt
    q = np.array([0.0, 0.8, -1.5] * 4); R0 = np.eye(3); z3 = np.zeros(3); on = np.ones(4, bool)
    a, b = E.LegOdometry(legs, R0, z3), E.LegOdometry(legs, R0, z3, kappa=5e-5)
    for lo in (a, b):
        lo.step(z3, q, np.zeros(12), on, 0.004, np.full(4, 40.0))
        lo.step(z3, q, np.zeros(12), on, 0.004, np.full(4, 50.0))
    assert np.isclose(a.v_body[2] - b.v_body[2], 5e-5 * 10 / 0.004)
    # no foot in stance: the vertical velocity is dropped, the horizontal one held
    b.v_body = np.array([0.3, 0.1, 0.2]); b.step(z3, q, np.zeros(12), ~on, 0.004, np.full(4, 0.0))
    assert np.allclose(b.v_body, [0.3, 0.1, 0.0])


def test_slip_statistic_is_horizontal(legs):
    # a vertical foot velocity (the soft foot's rebound) must not trigger the slip test, a horizontal one of the same size must
    class F: pass
    f = F(); f.R = np.eye(3); f.r_roll = 0.0; f.v = np.zeros(3); f.velocity_cov = lambda: 1e-4 * np.eye(3)
    f.slip_sd_dq, f.slip_sd_w, f.slip_sd_v = E.QEKF.slip_sd_dq, E.QEKF.slip_sd_w, E.QEKF.slip_sd_v
    fk, J, Z = legs(np.array([0.0, 0.8, -1.5] * 4))
    z0, dq = np.zeros(3), np.zeros(3)
    f.v = np.array([0.0, 0.0, 0.2]); up = E.slip_test(f, 0, z0, fk[0], J[0], Z[0], dq)
    f.v = np.array([0.2, 0.0, 0.0]); side = E.slip_test(f, 0, z0, fk[0], J[0], Z[0], dq)
    assert up < 1e-9 < side and side > V.SLIP_CHI2


def test_filter_jacobians(legs):
    r = V.jacobian_checks(legs, np.random.default_rng(1))
    for k in ('qekf_F_fd_rel', 'qekf_H_fd_rel', 'inekf_F_fd_rel'):
        ok(k, r[k])
    ok('inekf_F_fd_order', r['inekf_F_fd_order'])                   # one-step error of a first-order scheme: second order in dt
    assert r['inekf_H_fd_rel'] < 1e-4


def test_invariant_error_is_log_linear(legs):
    r = V.loglinear_checks(legs, sizes=(1e-2, 0.3, 0.6), steps=100)
    assert max(r['loglinear_rel_dev']['inekf']) < V.ACCEPT['inekf_loglinear_dev_max'][1]
    assert r['loglinear_rel_dev']['qekf'][-1] > 1e-3                # the standard EKF error is only first-order linear


@pytest.fixture(scope='module')
def course_log():
    log = V.record(V.COURSE); log.pop('model')
    return log


@pytest.fixture(scope='module')
def r_roll(legs):
    # validate.py's rolling radius, refitted from the same calibration trot (10 s here) so nothing is rounded
    log = V.record(V.CALIB); log.pop('model')
    return V.rolling_fit(log, legs)['rolling_radius_m']


def test_filters_on_the_course(course_log, legs, r_roll):
    # the configuration of validate.py's course runs: full 20 s course (first turn at 3 s), seed 1, fitted r_roll, slip test
    # off, whole-run statistics, so the numbers equal results.json. With the slip test on, the course numbers move
    # (QEKF velocity RMSE 0.0294 -> 0.0278 m/s, README), which is why it is checked on its own trial below.
    s = V.sensors(course_log, V.SEED, settle=V.SETTLE_S)
    for cls, key in ((E.QEKF, 'qekf'), (E.InEKF, 'inekf')):
        o = V.run_filter(cls, legs, s, V.SEED, noise=E.Noise(**V.NOISE), r_roll=r_roll)
        mt = V.metrics(o, s)
        ok(f'{key}_vel_rmse_mps', mt['vel_rmse_mps'])
        ok(f'{key}_tilt_rms_deg', mt['tilt_rms_deg'])
        ok(f'{key}_ate_m', mt['ate_m'])
        assert np.all(np.isfinite(o['p'])) and np.all(np.linalg.eigvalsh(o['flt'].P) > 0)


def test_slip_test_quiet_on_normal_ground(legs, r_roll):
    # validate.py's slip trial and statistic: firing rate on settled feet outside the low-friction window
    ok('slip_fp_rate_normal', V.slip_trial(legs, r_roll)[0]['slip_fp_rate_normal'])


def test_unobservable_directions_standing(legs):
    log = V.record([(1.5, (0, 0, 0))], gait='stand'); log.pop('model')
    s = V.sensors(log, 0, settle=V.SETTLE_S, contact='truth')
    s['gyro'], s['acc'] = V.decimate(log['gyro'], 'mean'), V.decimate(log['acc'], 'mean')
    s['bg'][:] = 0; s['ba'][:] = 0; s['q'], s['dq'] = s['q_true'], s['dq_true']
    s = V.sub(s, len(s['t']) // 3)
    counts, weakest = {}, {}
    for cls, key in ((E.InEKF, 'inekf'), (E.QEKF, 'qekf')):
        P0 = E.make_P0(key, sd_att=np.full(3, 1.0), sd_v=1.0, sd_p=1.0, sd_bg=1.0, sd_ba=1.0)
        nz = E.Noise(gyro=1e-6, acc=1e-6, gyro_rw=1e-9, acc_rw=1e-9, contact=1e-4, fk=1e-3)
        o = V.run_filter(cls, legs, s, 0, noise=nz, init=(s['R'][0], s['v'][0], s['p'][0]), P0=P0)
        ix = np.r_[np.arange(0, 9), np.arange(21, 27)]
        ev = np.linalg.eigvalsh(o['flt'].P[np.ix_(ix, ix)]); counts[key] = int((ev > 0.1).sum())
        weakest[key] = np.sort(ev)[::-1][5]                         # variance left in the sixth direction (a unit prior is 1)
    ok('obs_stand_inekf', counts['inekf'])                          # position (3), yaw, two tilt / accelerometer-bias pairs
    # the standard EKF gains information it cannot have: with this standing pose it is not enough to cross the 0.1 count line
    # (6 and 6, README), but the sixth direction (yaw) keeps under half of the variance the InEKF keeps
    assert weakest['qekf'] < 0.5 * weakest['inekf']


def test_results_file_matches_thresholds():
    path = HERE / 'results.json'
    if not path.exists():
        pytest.skip('run validate.py first')
    R = json.loads(path.read_text())
    assert set(R['checks']) == set(V.ACCEPT)                        # no row dropped or added after the run
    for k, c in R['checks'].items():
        assert [c['op'], c['threshold']] == [V.ACCEPT[k][0], list(V.ACCEPT[k][1]) if isinstance(V.ACCEPT[k][1], tuple)
                                             else V.ACCEPT[k][1]], k
        assert c['passed'] == V.check(k, c['value']), k
    run = [c for c in R['checks'].values() if c['passed'] is not None]
    assert (R['passed'], R['total']) == (sum(c['passed'] for c in run), len(run))   # a 'not run' row is not a pass


def test_unmeasured_check_does_not_pass():
    assert V.check('media_under_6MB', None) is None                 # --no-media: nothing measured, no PASS
    assert V.check('media_under_6MB', 1.0) is True and V.check('media_under_6MB', 0.0) is False

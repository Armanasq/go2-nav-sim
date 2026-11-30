"""Module 10 acceptance tests: every threshold of validate.py's ACCEPT, on shorter runs (no media). Where a run is shortened
the test says how; the threshold is the same. Budget: under 60 s on one core."""
import importlib.util, json, os, pathlib, sys
os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np
import pytest
mujoco = pytest.importorskip('mujoco')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from common import GO2_XML  # noqa: E402
_spec = importlib.util.spec_from_file_location('m10_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)
M = V.M

pytestmark = pytest.mark.skipif(not GO2_XML.exists(), reason='run modules/fetch_go2.sh first')
V.GL['media'] = False
TROT = V.L9.gaits()['trot']
# Criteria missed in the recorded run, each explained in README "Failure analysis". A fix that makes one pass must remove it here.
KNOWN_MISSES = set()


def ok(key, val):
    if key in KNOWN_MISSES:
        assert not V.check(key, val), (key, val, 'now passes: remove it from KNOWN_MISSES and from the README misses')
    else:
        assert V.check(key, val), (key, val, V.ACCEPT[key])


def run(kind, segs, kw=None, push=None, hook=None):
    return V.trial(kind, TROT, V.V9.profile(segs), sum(s[0] for s in segs), kw=kw, push=push, hook=hook)


@pytest.fixture(scope='module')
def nom():
    V.NOM = n = V.nominal()
    return n


@pytest.fixture(scope='module')
def trot05():
    # 2.5 s, measured over 1.0 to 2.5 s (validate: 6 s, measured over 2 to 6 s)
    return {k: run(k, [(2.5, (0.5, 0, 0))]) for k in ('m09', 'mpc')}


@pytest.fixture(scope='module')
def plan_020(nom):
    return V.optimise_shift(nom, 0.20)


def test_discretisation(nom):
    r = V.discretisation_checks(nom, np.random.default_rng(0))
    ok('zoh_vs_expm_max', r['zoh_vs_expm_max']); ok('euler_vs_zoh_Bd_max_dt0.04', r['euler_vs_zoh_Bd_max_dt0.04'])
    assert r['M_cubed_max'] == 0.0                                    # the augmented matrix is nilpotent of index 3


def standing_trot_qp(nom):
    """The MPC problem at the standing state with the trot's first diagonal down and 0.5 m/s commanded."""
    c = nom['c']; c.cmd[:] = [0.5, 0, 0]
    c.p_d = nom['q0'][:3].copy(); c.yaw_d = 0.0
    P = np.array(nom['feet']); c.p_target = P.copy()                 # swing feet land where they stand
    mask, feet, Xref, psi, com = c.horizon(0.05, nom['q0'], P, np.array([1, 0, 0, 1], bool))
    x0 = np.r_[0, 0, 0, com, 0, 0, 0, 0, 0, 0, M.G]
    return c.mpc.build(x0, Xref, feet, mask, psi), x0


def test_condense_and_solver(nom):
    qp, x0 = standing_trot_qp(nom)
    ok('condense_vs_rollout_max', V.condense_check([qp]))
    H, g, A, b = qp['H'], qp['g'], qp['A'], qp['b']
    xa, _, info = M.qp_admm(H, g, A, b)
    xs = V.B8.active_set_qp(H, g, A, b, np.zeros(len(g)))[0]
    f = lambda x: 0.5 * x @ H @ x + g @ x
    ok('qp_admm_vs_aset_obj_rel_max', abs(f(xa) - f(xs)) / abs(f(xs)))
    ok('qp_admm_viol_max_N', max(0.0, (A @ xa - b).max()))
    assert info['polished']
    F = xa.reshape(-1, 3)
    assert np.all(np.abs(F[:, :2]) <= V.B8.MU * F[:, 2:3] + 1e-9) and F[:, 2].min() >= -1e-9   # inside the pyramid
    ok('qp_scipy_vs_aset_obj_rel_max', V.solver_checks([qp])['qp_scipy_vs_aset_obj_rel_max'])


def test_equivalent_gains(nom):
    g = V.equivalent_gains(nom, 'stand')
    ok('gain_fd_vs_closed_rel', g['gain_fd_vs_closed_rel'])
    assert g['y']['kp_N_per_m'] > g['m09_kp_xy_N_per_m']              # stiffer than module 09's 6 rad/s PD (README)
    t = V.equivalent_gains(nom, 'trot')                                # one diagonal: an inverted pendulum across its line
    neg, pos = t['K_rebuilt_xy_eig_N_per_m']
    assert -1.2 * t['mg_over_h_N_per_m'] < neg < -0.5 * t['mg_over_h_N_per_m'] and pos > 1500
    assert abs(abs(np.dot(t['K_rebuilt_xy_eigvec'][1], t['support_line_dir'])) - 1) < 1e-3


def test_trajectory_optimisation_bounds(nom, plan_020):
    b = V.shift_bounds(nom)
    m = V.to_metrics(nom, plan_020, 0.20)
    assert 0.20 < b['T_flat_s'] and m['dz_mm'][1] > 5.0
    ok('to_reached_below_flat_bound', int(m['err_mm'] < 1.0))
    ok('to_unconverged_feasible', int(m['steps_um'][-1] >= 1.0))      # 0.20 s >= T_impulse: SCP converged
    ok('to_friction_viol_max_N', m['friction_viol_N'])
    nl = V.nonlinear_defect(nom, plan_020)
    ok('to_nonlinear_defect_m', nl['to_nonlinear_defect_m']); ok('to_nonlinear_roll_defect_deg', nl['to_nonlinear_roll_defect_deg'])
    # below the impulse bound no iterate can reach the goal (the bound holds for any path), so 2 SCP iterations suffice
    x0 = nom['x0']; xg = x0.copy(); xg[4] += V.SHIFT_D; z0 = nom['com0'][2]
    slow = M.optimise_body_motion(nom['mass'], nom['I_b'], nom['feet'], x0, xg, 0.14, 0.2, alpha=1e-5,
                                  z_band=(z0 + V.Z_BAND[0], z0 + V.Z_BAND[1]), iters=2)
    assert 0.14 < b['T_impulse_s']
    ok('to_reached_below_impulse_bound', int(V.to_metrics(nom, slow, 0.14)['err_mm'] < 1.0))


def test_shift_execution(nom, plan_020):
    ex, _ = V.shift_execution(nom, plan_020, media=False, kinds=('mpc_minjerk', 'mpc_to'), dur=1.7)   # validate: 2 s
    ok('shift_settle_ratio_to_over_minjerk', ex['shift_settle_ratio_to_over_minjerk'])


def test_srb_momentum(nom):
    # 1 s trot instead of 2 s: 8 windows of 0.1 s instead of 28
    s2 = V.srb_model_check(nom, 'trot', dur=1.0)[0]; s1 = V.srb_model_check(nom, 'trot', ts=0.001, dur=1.0)[0]
    ok('srb_linear_dv_err_max_mps', s2['srb_linear_dv_err_max_mps'])
    ok('srb_linear_err_dt_ratio_dev', abs(s1['srb_linear_dv_err_max_mps'] / s2['srb_linear_dv_err_max_mps'] - 0.5))
    ok('centroidal_dk_err_rel', s2['centroidal_dk_err_rel']); ok('srb_dw_yaw_err_rel', s2['srb_dw_err_rel_axes'][2])


def test_trot_against_module09(trot05):
    r = trot05
    mt = {k: V.metrics(v, 1.0, 2.5) for k, v in r.items()}
    ok('trot_speed_err_mps', abs(mt['mpc']['vx'] - 0.5))
    ok('trot_roll_ptp_ratio_mpc_over_m09', mt['mpc']['roll_ptp'] / mt['m09']['roll_ptp'])
    st = V.solve_stats(r['mpc'])
    ok('solve_ms_median', st['solve_ms_median']); ok('solve_ms_p95', st['solve_ms_p95'])


def test_place_sweep_levels_and_horizon():
    # one MPC run: in place 1.5 s (drift and std over 0.5 to 1.5 s), 0.6 m/s for 3 s (last 1.5 s: the N = 10 row of the
    # horizon ablation and the 0.6 m/s roll ratio), then 2 s per sweep level, the last 1 s measured (validate: separate
    # runs and staircases, 1.5 to 2 s windows). N = 1 runs alone at 0.6 m/s for 2.5 s, the last 1.5 s measured; module 09
    # for 2.0 s, the last 1.0 s. With N = 1 cut to 2.0 s the ratio was 0.507, over the 0.5 threshold: its roll is still
    # growing at 2 s, so that run keeps its length.
    lv = [(0.8, 0, 0), (0, 0.3, 0), (0, 0, -0.5)]
    r = run('mpc', [(1.5, (0, 0, 0)), (3.0, (0.6, 0, 0))] + [(2.0, x) for x in lv])
    w = V.window(r, 0.5, 1.5); mt = V.metrics(r, 0.5, 1.5)
    ok('trot_place_drift_m', float(np.linalg.norm(r['qpos'][w][-1, :2] - r['qpos'][w][0, :2])))
    ok('trot_place_height_std_m', mt['z_std']); ok('trot_place_tilt_std_deg', max(mt['roll_std'], mt['pitch_std']))
    m = [V.metrics(r, 5.5 + 2 * k, 6.5 + 2 * k) for k in range(3)]
    ok('sweep_vx_max_excess_upto_0.8_mps', V.V9.band_excess(0.8, m[0]['vx']))
    ok('sweep_vy_max_excess_mps', V.V9.band_excess(0.3, m[1]['vy']))
    ok('sweep_wz_max_err_radps', abs(m[2]['wz'] + 0.5))
    roll = dict(N10=V.metrics(r, 3.0, 4.5)['roll_ptp'],
                N1=V.metrics(run('mpc', [(2.5, (0.6, 0, 0))], dict(N=1)), 1.0, 2.5)['roll_ptp'],
                m09=V.metrics(run('m09', [(2.0, (0.6, 0, 0))]), 1.0, 2.0)['roll_ptp'])
    ok('horizon_roll_ratio_N10_over_N1', roll['N10'] / roll['N1'])
    ok('sweep_roll_ptp_ratio_0.6', roll['N10'] / roll['m09'])


def test_pushes():
    # module 09 falls at 30 N s, the MPC survives 38 N s: the largest-survived ratio is at least 38 / 30 (the sweep: 42 / 26).
    # 37 N s is the level where the full Raibert gain fell (README, Failure analysis). 2.0 s runs, 2.2 s for the MPC at 38 N s
    # and 2.4 s at 37 N s, whose tilt peaks late (validate: 4 s). The 18 N s tilt peaks come at about 1.7 s and module 09 falls
    # at 1.81 s at 30 N s (measured on 2.2 s runs while setting these lengths).
    p = lambda J: (V.PUSH_T, V.PUSH_DUR, np.array([0, J / V.PUSH_DUR, 0]))
    r = {(k, J): run(k, [(2.2 if J == 38 else 2.4 if J == 37 else 2.0, (0.5, 0, 0))], push=p(J))
         for k, J in (('m09', 18), ('mpc', 18), ('m09', 30), ('mpc', 37), ('mpc', 38))}
    after = lambda x: x['tilt'][x['t'] >= V.PUSH_T].max()
    ok('push_tilt_ratio_18', after(r[('mpc', 18)]) / after(r[('m09', 18)]))
    assert r[('m09', 30)]['fell'] and not r[('mpc', 38)]['fell'] and not r[('mpc', 37)]['fell']
    ok('push_max_survived_ratio', 38 / 30)


def test_stand():
    # one run: standing 1 s (height and tilt over 0.25 to 1 s; validate 0.5 to 2 s), 8 N s sideways push at 1 s, return
    # error 2.4 s after the push ends
    r = V.trial('mpc', V.L9.gaits()['stand'], V.V9.profile([]), 3.5, push=(1.0, 0.1, np.array([0, 80.0, 0])))
    w = V.window(r, 0.25, 1.0)
    ok('stand_height_err_m', abs(r['qpos'][w, 2].mean() - r['height'])); ok('stand_tilt_max_deg', r['tilt'][w].max())
    ok('stand_push_return_err_m', abs(r['qpos'][-1, 1] - r['p_d'][0, 1]))


def test_wbc(trot05):
    # one run: 0.5 m/s for 2.5 s (1.0 to 2.5 s, the same window on the static run), 1.0 and 1.5 m/s for 2 s each (last 1 s);
    # validate: separate 4 s runs, last 2 s. With 1.5 s levels the 1.0 m/s level was still settling (error 0.023 m/s)
    states, log = [], []

    def hook(c, t, d):
        lst = c.mpc.last
        if lst is not None and (not log or log[-1][3] is not lst):
            log.append((c.t_plan - d.time + t, lst['Xpred'][0].copy(), lst['inputs'][0].copy(), lst))
        if c.wbc_last is not None and 1.0 < t < 2.5 and len(states) < 8 and int(round(t / V.CTRL_DT)) % 25 == 0:
            states.append(c.wbc_last)
    r = run('wbc', [(2.5, (0.5, 0, 0)), (2.0, (1.0, 0, 0)), (2.0, (1.5, 0, 0))], hook=hook)
    cl = V.wbc_closure(states, r['ctrl'].T)
    for k in ('wbc_closure_fd_max', 'wbc_vs_mj_inverse_max', 'wbc_task_acc_err_max'):
        ok(k, cl[k])
    s = trot05['mpc']
    ok('wbc_fz_rms_mid_ratio_0.5', V.V9.force_errors(r, 1.0, 2.5)['fz_rms_mid'] / V.V9.force_errors(s, 1.0, 2.5)['fz_rms_mid'])
    ok('wbc_speed_err_1.0_mps', abs(V.metrics(r, 3.5, 4.5)['vx'] - 1.0))
    ok('wbc_height_err_1.5_m', abs(V.metrics(r, 5.5, 6.5)['z_mean'] - r['height']))
    pe = V.prediction_errors(r, [x for x in log if x[0] < 2.5 - 0.04], 1.0)
    ok('wbc_pred_ratio_roll_0.5', pe['ratio'][0]); ok('wbc_pred_ratio_pitch_0.5', pe['ratio'][1])
    # the roll loop of the WBC (README, Failure analysis, "The WBC rolled")
    ok('wbc_roll_ptp_ratio_0.5', V.metrics(r, 1.0, 2.5)['roll_ptp'] / V.metrics(s, 1.0, 2.5)['roll_ptp'])


def test_every_threshold_is_tested_and_results_json_matches():
    src = (HERE / 'test_mpc.py').read_text()
    missing = [k for k in V.ACCEPT if f"'{k}'" not in src]
    assert not missing, missing
    r = json.loads((HERE / 'results.json').read_text())
    assert set(r['checks']) == set(V.ACCEPT), set(r['checks']) ^ set(V.ACCEPT)
    failed = {k for k, c in r['checks'].items() if not c['passed']}
    assert failed == KNOWN_MISSES, failed ^ KNOWN_MISSES

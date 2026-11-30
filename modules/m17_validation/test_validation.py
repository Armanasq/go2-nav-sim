"""Acceptance tests for module 17: the statistics against scipy and exact coverage, the randomisation plumbing on short
simulations, and the recorded results.json against validate.ACCEPT.  Run: .venv-modules/bin/python -m pytest -q modules/m17_validation"""
import importlib.util
import json
import math
import pathlib
import sys

import numpy as np
from scipy import stats

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import validation as V  # noqa: E402
import sim  # noqa: E402
import mujoco  # noqa: E402

_spec = importlib.util.spec_from_file_location('m17_validate', HERE / 'validate.py')
VAL = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(VAL)

# Criteria missed in the recorded run, each explained in README "Failure analysis". A fix that makes one pass must remove it here.
KNOWN_MISSES = set()


def test_results_json_meets_acceptance():
    r = json.loads((HERE / 'results.json').read_text())
    missing = [k for k in VAL.ACCEPT if k not in r['checks']]
    assert not missing, missing
    failed = {k for k, ok in r['checks'].items() if not ok}
    assert failed == KNOWN_MISSES, failed ^ KNOWN_MISSES


def test_post_hoc_rows_are_not_counted_as_pre_registered():
    r = json.loads((HERE / 'results.json').read_text())
    assert set(VAL.POST_HOC) <= set(VAL.ACCEPT) and r['post_hoc'] == list(VAL.POST_HOC)
    assert r['total_pre_registered'] == r['total'] - len(VAL.POST_HOC)
    assert r['passed_pre_registered'] == r['passed'] - sum(r['checks'][k] for k in VAL.POST_HOC)
    # the sensor-path row scores the pre-registered levels only, even with the later 4 ms level in the table
    t = {L: x for L, x in r['sensor_table'].items() if int(L) in VAL.SENSOR_MS}
    assert len(t) == len(VAL.SENSOR_MS) and set(r['sensor_table']) - set(t) == {str(L) for L in VAL.SENSOR_EXTRA_MS}


def test_intervals_equal_scipy():
    for n in (5, 20):
        for k in range(n + 1):
            lo, hi = V.clopper_pearson(k, n)
            assert abs(lo - (0 if k == 0 else stats.beta.ppf(0.025, k, n - k + 1))) < 1e-9
            assert abs(hi - (1 if k == n else stats.beta.ppf(0.975, k + 1, n - k))) < 1e-9
            w = stats.binomtest(k, n).proportion_ci(0.95, method='wilson')
            assert np.allclose(V.wilson(k, n), (w.low, w.high), atol=1e-12)


def test_exact_coverage_cp_never_below_nominal_wald_collapses():
    ps = np.linspace(0.01, 0.99, 99)
    assert VAL.exact_coverage(V.clopper_pearson, 20, ps).min() >= 0.95
    assert VAL.exact_coverage(V.wald, 20, [0.99])[0] < 0.2          # 20/20 happens 82 % of the time; Wald gives [1, 1]
    assert V.wald(20, 20) == (1.0, 1.0)


def test_rule_of_three_and_runs_needed():
    # zero failures in n runs: the one-sided 95 % upper bound on the failure rate is 1 - 0.05^(1/n), close to 3/n
    for n in (20, 59, 100):
        ub = 1 - 0.05 ** (1 / n)
        assert abs(ub - 1 + V.clopper_pearson(n, n, conf=0.90)[0]) < 1e-9
        assert abs(ub - 3 / n) < 0.25 * 3 / n
    assert V.runs_needed(0.05) == 59 and V.runs_needed(0.10) == 29


def test_mcnemar_and_logistic_equal_scipy():
    a = np.r_[np.ones(12, bool), np.zeros(8, bool)]; b = np.r_[np.ones(6, bool), np.zeros(6, bool), np.ones(2, bool), np.zeros(6, bool)]
    n01, n10, p = V.mcnemar(a, b)
    assert (n01, n10) == (2, 6) and abs(p - stats.binomtest(2, 8, 0.5).pvalue) < 1e-14
    x = np.r_[np.arange(0, 25, 4.0).repeat(6)]; y = (x + np.tile(np.linspace(-6, 6, 6), 7)) > 14
    beta, cov, _ = V.logistic_fit(x, y)
    from scipy.optimize import minimize
    X = np.c_[np.ones(len(x)), x]
    ref = minimize(lambda b: np.sum(np.logaddexp(0, X @ b) - y * (X @ b)), np.zeros(2), method='BFGS',
                   options=dict(gtol=1e-10)).x
    assert np.abs(beta - ref).max() < 1e-4
    assert 10 < V.x50(beta, cov)[0] < 18


def test_delay_margin_closed_form_and_discrete_onset():
    # critically damped PD: phase margin depends on zeta only (76.3 deg), delay margin scales as 1 / wn
    for wn in (6.0, 15.0):
        wc, pm, tau = V.delay_margin(wn ** 2, 2 * wn)
        assert abs(math.degrees(pm) - 76.345) < 1e-3 and abs(wc - wn * math.sqrt(2 + math.sqrt(5))) < 1e-9
        L = V.discrete_delay_limit(wn ** 2, 2 * wn)
        assert abs(1e3 * V.CTRL_DT * L - 1e3 * tau) <= 4.0


def test_latency_wrapper_is_an_exact_delay():
    class Count:
        k = 0

        def __call__(self, m, d):
            self.k += 1; return np.full(12, float(self.k))
    c = V.Delayed(Count(), 2)
    assert [c(None, None)[0] for _ in range(6)] == [1, 1, 1, 2, 3, 4]
    c.cmd = 5; assert c.c.cmd == 5


def test_perturb_mass_and_foot_friction_reach_the_contacts():
    m, _ = V.N.build_model(V.N.World()); M0 = V.perturb(m, V.Params(mass=1.1, mu=0.5))
    assert abs(m.body_subtreemass[1] - 1.1 * M0) < 1e-9
    d = mujoco.MjData(m); sim.stand(m, d, settle=0.2)
    assert d.ncon >= 4 and all(abs(d.contact[i].friction[0] - 0.5) < 1e-12 for i in range(d.ncon))
    # the pitfall: the floor alone does not set the contact friction (the feet have priority 1)
    m2, _ = V.N.build_model(V.N.World()); m2.geom_friction[0, 0] = 0.3
    d2 = mujoco.MjData(m2); sim.stand(m2, d2, settle=0.2)
    assert all(abs(d2.contact[i].friction[0] - 0.8) < 1e-12 for i in range(d2.ncon))


def test_paired_sampling():
    """Run i draws the same values in every condition; a condition only keeps its own factors."""
    for i in range(5):
        a, mo, la = V.sample('all', i), V.sample('mass', i), V.sample('latency', i)
        assert a.mass == mo.mass and a.latency_ms == la.latency_ms and a.seed == mo.seed == 1000 + i
        assert mo.mu == 0.8 and mo.latency_ms == 0.0 and la.mass == 1.0
        assert a.latency_ms in (0.0, 4.0, 8.0, 12.0) and 0.4 <= a.mu <= 1.2


def test_noisy_sensor_scales_white_noise():
    m, d = V.N.build_model(V.N.World()); sim.place_on_ground(m, d); mujoco.mj_forward(m, d)
    s1, s3 = V.NoisyProprioception(m, 3, 1.0), V.NoisyProprioception(m, 3, 3.0)
    assert np.allclose(s3.gyro.b0, 3 * s1.gyro.b0) and s3.gyro.N == 3 * s1.gyro.N
    assert np.allclose(s3.true_bias[1], 3 * s1.true_bias[1])


def test_separation_is_detected_and_bracketed():
    x = np.repeat([0.0, 8.0, 16.0, 24.0], 4); y = x >= 16
    assert V.separated(x, y)
    fr = V.fragility(x, y)
    assert fr['method'] == 'interp' and fr['lo'] == 8.0 and fr['hi'] == 16.0 and 8.0 < fr['x50'] <= 16.0
    y2 = y.copy(); y2[1] = True                                   # one early failure: overlap, the MLE exists
    assert not V.separated(x, y2) and V.fragility(x, y2)['method'] == 'logistic'


def test_split_delay_modes():
    """Leg 0 lifts off at tick 4, L = 2: 'swing' sends it the stance torques of ticks 2 and 3, then its own swing torques two
    ticks late; 'handover' only the first part, 'swing_loop' only the second; legs in stance stay fresh."""
    class Gait:
        k = 0; stance = np.ones(4, bool)

        def __call__(self, m, d):
            self.k += 1; self.stance = np.array([self.k < 4, True, True, True]); return np.full(12, float(self.k))
    want = {'swing': [1, 2, 3, 2, 3, 4, 5, 6], 'handover': [1, 2, 3, 2, 3, 6, 7, 8], 'swing_loop': [1, 2, 3, 4, 5, 4, 5, 6],
            'stance': [1, 1, 1, 4, 5, 6, 7, 8]}
    for mode, w in want.items():
        c = V.Delayed(Gait(), 2, mode); out = [c(None, None) for _ in range(8)]
        assert [o[0] for o in out] == w, mode
        assert all(o[3] == (j + 1 if mode != 'stance' else max(1, j - 1)) for j, o in enumerate(out)), mode


def test_leg_model_reduces_to_scalar_and_ranks_gains():
    for kp, kd, mm in ((1000.0, 20.0, 0.27), (250.0, 10.0, 0.9), (144.0, 24.0, 1.0)):
        assert V.leg_delay_limit(mm * np.eye(3), np.zeros((3, 3)), np.eye(3), kp, kd, 0.0) == V.discrete_delay_limit(kp, kd, mm)
    r = json.loads((HERE / 'results.json').read_text())['leg3_onset_ms']
    assert r['soft_b2'] > r['stock_b2']            # the linear leg model says the soft gains tolerate more delay (refuted)


def test_lost_counts_faults():
    assert V.down(dict(fell=False, cause='fault')) and V.down(dict(fell=True, cause='fall'))
    assert not V.down(dict(fell=False, cause='goal_miss'))


def test_sensor_delay_returns_the_reading_of_L_ticks_earlier():
    """Sensor-path latency: with the same seed, the delayed sensor returns what the fresh one returned L reads earlier (IMU,
    encoders and contact flags together); the first reading is held for the first L reads."""
    m, d = V.N.build_model(V.N.World()); sim.place_on_ground(m, d); mujoco.mj_forward(m, d)
    a, b = V.NoisyProprioception(m, 3), V.NoisyProprioception(m, 3, L=2)
    ra, rb = [], []
    for i in range(24):
        mujoco.mj_step(m, d); a.physics_step(m, d); b.physics_step(m, d)
        if i % 2:
            ra.append(a.read()); rb.append(b.read())
    for j in range(12):
        for x, y in zip(rb[j], ra[max(0, j - 2)]):
            assert np.array_equal(x, y), j


def test_oracle_feet_replace_only_the_contact_input():
    """With oracle_feet the filter's foot input is the true foot-centre velocity rotated into the filter's body frame."""
    m, d = V.N.build_model(V.N.World()); sim.place_on_ground(m, d); d.qvel[0] = 0.3; mujoco.mj_forward(m, d)
    br = V.TappedBridge(m, d, V.NoisyProprioception(m, 1), oracle_feet=True)
    br.start(np.eye(3), d.qpos[:3].copy()); br.tick(d)
    u = br.flt.contact_inputs(None, None, None)
    v = np.zeros(6)
    for i, g in enumerate(sim.index(m).feet):
        mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, int(g), v, 0)
        assert np.allclose(br.flt.R @ u[i], v[3:], atol=1e-12)
    assert abs(u[:, 0].mean() - 0.3) < 1e-9            # a rigid translation at 0.3 m/s moves every foot at 0.3 m/s


def test_touchdown_gate_reaches_the_contact_flags_and_leaves_other_draws_alone():
    a, b = V.sample('all', 3), V.sample('all', 3, settle_ms=V.GATED_MS)
    assert a.contact_settle_ms == V.N.SETTLE_S * 1e3 and b.contact_settle_ms == V.GATED_MS
    assert {k: v for k, v in V.asdict(a).items() if k != 'contact_settle_ms'} == \
           {k: v for k, v in V.asdict(b).items() if k != 'contact_settle_ms'}
    m, _ = V.N.build_model(V.N.World())
    with V.randomised(m, b):
        assert V.N.Proprioception(m, 0).n_settle == round(V.GATED_MS * 1e-3 / V.N.DT)
    with V.randomised(m, a):
        assert V.N.Proprioception(m, 0).n_settle == round(V.N.SETTLE_S / V.N.DT)


def test_tick_timing_counts_cpu_time_inside_a_run_only():
    import time
    pc = time.perf_counter
    m, _ = V.N.build_model(V.N.World())
    with V.randomised(m, V.Params()):
        assert time.perf_counter is time.thread_time
    assert time.perf_counter is pc


def test_swing_lead_moves_only_swing_feet_by_velocity_times_lead():
    m, d = V.N.build_model(V.N.World())
    c = V.N.make_controller(m); c.gait = V.N.L9.gaits()['trot']
    q, R, z = d.qpos.copy(), np.eye(3), np.zeros(3)
    c._dq = np.full(12, 0.3); c.t_last = 0.05                        # trot phase 0.125: legs 0 and 3 in stance, 1 and 2 in swing
    P, J, Vf = c.feet(q, z, z, R)
    V.lead_swing(c, 0.016)
    P2, J2, V2 = c.feet(q, z, z, R)
    sw = ~c.gait.state(0.05)[0]
    assert sw.any() and (~sw).any() and np.allclose(V2, Vf) and np.allclose(J2, J)
    assert np.allclose(P2[sw], P[sw] + 0.016 * Vf[sw]) and np.allclose(P2[~sw], P[~sw])


def test_lead_reference_reads_the_swing_further_along_and_is_restored():
    L9 = V.N.L9; orig = L9.swing_ref
    p0, pf = np.zeros(3), np.array([0.1, 0, 0])
    m, _ = V.N.build_model(V.N.World())
    with V.randomised(m, V.Params(lead_ref_ms=20.0)):
        a = L9.swing_ref(p0, pf, 0.07, 0.5, 0.2)[0]
        assert np.allclose(a, orig(p0, pf, 0.07, 0.6, 0.2)[0])
        assert np.allclose(L9.swing_ref(p0, pf, 0.07, 0.95, 0.2)[0], orig(p0, pf, 0.07, 1.0, 0.2)[0])
    assert L9.swing_ref is orig


def test_accept_changes_name_rows_that_exist_and_old_key_is_kept():
    r = json.loads((HERE / 'results.json').read_text())
    assert set(VAL.ACCEPT_CHANGES) <= set(r) and 'slip_ratio_onset_over_0' in VAL.ACCEPT and 'slip_ratio_12ms_over_0' not in VAL.ACCEPT
    for k, c in VAL.ACCEPT_CHANGES.items():
        assert c['old'][0] in ('<=', '>=') and c['why']
    assert VAL.ACCEPT['slip_ratio_onset_over_0'][1] == VAL.ACCEPT_CHANGES['slip_ratio_12ms_over_0']['old'][1]
    assert VAL.ACCEPT['handover_decisive'][1] == VAL.ACCEPT_CHANGES['handover_decisive']['old'][1]      # thresholds did not move


def test_slip_onset_is_the_lowest_level_that_loses_every_sweep_run():
    r = json.loads((HERE / 'results.json').read_text())
    lost_all = [float(L) for L, t in r['sweep_table'].items() if t['falls'] == t['n']]
    assert r['slip_onset_level_ms'] == min(lost_all)
    t = r['sweep_table']
    assert math.isclose(r['slip_ratio_onset_over_0'], t[f"{r['slip_onset_level_ms']:g}"]['slip_mean'] / t['0']['slip_mean'])
    assert math.isclose(r['slip_ratio_12ms_over_0'], t['12']['slip_mean'] / t['0']['slip_mean'])


def test_handover_experiment_decides_between_its_two_hypotheses():
    r = json.loads((HERE / 'results.json').read_text())
    h, w = r['split_table']['handover']['lost'], r['split_table']['swing_loop']['lost']
    assert r['handover_h_handover'] == int(h >= 6 and w <= 2) and r['handover_h_loop'] == int(w >= 6 and h <= 2)
    assert not (r['handover_h_handover'] and r['handover_h_loop'])          # one verdict at most: the arms are disjoint
    assert r['handover_decisive'] == (r['handover_h_handover'] or r['handover_h_loop'])
    assert r['handover_verdict'] in ('handover', 'swing_loop', 'undecided')


def test_compensated_swing_is_scored_and_the_plain_soft_swing_kept():
    r = json.loads((HERE / 'results.json').read_text())
    assert r['soft_swing_falls_at_16_20ms'] == r['comp_table']['16']['falls'] + r['comp_table']['20']['falls']
    assert r['soft_swing_plain_falls_at_16_20ms'] == r['soft_table']['16']['falls'] + r['soft_table']['20']['falls']

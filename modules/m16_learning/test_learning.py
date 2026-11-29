"""Module 16 acceptance tests. The from-scratch pieces are re-measured live; the learned policy that validate.py saved is
driven in closed loop for a short run; the expensive learning results are read from results.json and checked against the
same ACCEPT thresholds (the README marks any missed row)."""
import importlib.util, json, pathlib, sys
import numpy as np
import pytest
mujoco = pytest.importorskip('mujoco')
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from common import GO2_XML  # noqa: E402
import learning as Lr  # noqa: E402
_spec = importlib.util.spec_from_file_location('m16_validate', HERE / 'validate.py')   # other modules have a validate.py
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)

pytestmark = pytest.mark.skipif(not GO2_XML.exists(), reason='run modules/fetch_go2.sh first')
RES = HERE / 'results.json'


def ok(key, val):
    assert V.check(key, val), (key, val, V.ACCEPT[key])


def test_backprop_matches_finite_differences():
    rng = np.random.default_rng(3)
    net = Lr.MLP([4, 8, 5, 2], rng); X, Y = rng.normal(size=(10, 4)), rng.normal(size=(10, 2))
    _, g = net.mse(X, Y); th = net.theta.copy(); fd = np.zeros_like(th)
    for i in range(len(th)):
        net.theta[:] = th; net.theta[i] += 1e-6; fp = net.mse(X, Y)[0]
        net.theta[i] -= 2e-6; fd[i] = (fp - net.mse(X, Y)[0]) / 2e-6
    net.theta[:] = th
    ok('mlp_grad_vs_fd_rel', float(np.abs(fd - g).max() / np.abs(g).max()))


def test_adam_reaches_least_squares_and_first_step_is_lr():
    rng = np.random.default_rng(4)
    A = rng.normal(size=(100, 6)); b = rng.normal(size=100)
    x = np.zeros(6); opt = Lr.Adam(x, lr=0.05)
    for k in range(3000):
        opt.step(A.T @ (A @ x - b) / len(A))
        if k == 1500:
            opt.lr = 0.005
    ok('adam_vs_lstsq_max', float(np.abs(x - np.linalg.lstsq(A, b, rcond=None)[0]).max()))
    g1 = np.array([1e-6, 1.0, 1e3]); x1 = np.zeros(3); Lr.Adam(x1, lr=0.01).step(g1)
    assert np.allclose(x1, -0.01 * g1 / (np.abs(g1) + 1e-8), rtol=1e-12)   # first step: -lr g / (|g| + eps), any scale
    assert np.allclose(x1[1:], -0.01, rtol=1e-6)


def test_es_direction_and_snr_theory():
    rng = np.random.default_rng(5)
    ok('es_grad_cos_quadratic', V.es_cosine(rng, 20, 2000, 2))
    meas, theory = V.es_cosine(rng, 50, 8, 80), np.sqrt(8 / (8 + 49))
    assert abs(meas - theory) / theory < V.ACCEPT['es_cos_vs_theory_rel_max'][1]


def test_rank_shaping_and_cem():
    rng = np.random.default_rng(6)
    f = rng.normal(size=9)
    u = Lr.centered_ranks(f)
    assert np.isclose(u.min(), -0.5) and np.isclose(u.max(), 0.5) and np.isclose(u.sum(), 0)
    ok('rank_shaping_invariance_max', float(np.abs(u - Lr.centered_ranks(np.exp(2 * f))).max()))
    target = np.array([1.0, -0.5, 0.2])
    mu, _ = Lr.cem(lambda z: -np.sum((z - target) ** 2), np.zeros(3), np.ones(3), rng, 40, 30, 6)
    ok('cem_quadratic_err', float(np.abs(mu - target).max()))


def test_integrator_copy_equals_module09_and_reward_is_bounded():
    m, d = Lr.make_env()
    ex = Lr.Expert(m); h = Lr.reset(m, d); integ = Lr.CommandIntegrator(d, h); err = 0.0
    cmdf = Lr.rate_limited([(1.0, (0.4, 0.1, 0.5))])
    act = Lr.sim.index(m).act
    for _ in range(250):
        c = cmdf(d.time); o = Lr.observe(d, c, integ, d.time); tau = ex(m, d, c)
        err = max(err, float(np.abs(integ.p_d - ex.c.p_d).max()), abs(integ.yaw_d - ex.c.yaw_d))
        d.ctrl[act] = np.clip(tau, *m.actuator_ctrlrange.T); mujoco.mj_step(m, d); mujoco.mj_step(m, d)
        r, _ = Lr.reward(d, c, tau, tau)
        ok('reward_tick_max', r)
    assert o.shape == (Lr.N_OBS,)
    ok('integrator_vs_expert_max', err)


@pytest.mark.skipif(not (HERE / 'policy_dagger.npz').exists(), reason='run validate.py first')
def test_saved_student_walks():
    net = Lr.load_mlp(HERE / 'policy_dagger.npz')
    m, d = Lr.make_env()
    ep = Lr.rollout(m, d, net, Lr.rate_limited([(3.0, (0.5, 0, 0))]), 3.0)
    assert not ep['fallen']
    assert Lr.tracking_error(ep, 1.5)[0] < V.ACCEPT['dagger_exy_max_mps'][1]


@pytest.mark.skipif(not RES.exists(), reason='run validate.py first')
def test_results_json_consistent_with_thresholds():
    r = json.loads(RES.read_text())
    for k, (op, thr) in V.ACCEPT.items():
        c = r['checks'][k]
        assert c['op'] == op and c['threshold'] == thr, k                    # thresholds not moved after the run
        assert c['passed'] == V.check(k, r.get(k)), k
    for k in ('dagger_falls', 'dagger_profile_falls', 'dagger_exy_mean_mps', 'dagger_exy_max_mps', 'dagger_ewz_max_radps', 'bc_falls',
              'inference_speedup_over_m09', 'video_mb_max'):
        ok(k, r[k])


@pytest.mark.skipif(not (HERE / 'results_quick.json').exists(), reason='run validate.py --quick first')
def test_quick_mode_reproduces_run2():
    """validate.py --quick re-measures the table from the saved policies; apart from the timing ratio it must equal run 2."""
    q = json.loads((HERE / 'results_quick.json').read_text())['checks']
    for k, c in q.items():
        if c['source'] == 'measured now' and k != 'inference_speedup_over_m09':
            assert c['value'] == pytest.approx(c['run2'], rel=1e-9, abs=1e-12), k


def test_settled_start_does_not_depend_on_first_friction():
    """The settled stand is cached per model by the first reset; it must not inherit that moment's foot friction."""
    m1, _ = Lr.make_env(); m2, _ = Lr.make_env(); Lr.set_friction(m2, 0.3)
    q1, q2 = Lr.settled_state(m1)[0], Lr.settled_state(m2)[0]
    assert np.abs(q1 - q2).max() == 0.0
    assert np.all(m2.geom_friction[V.sim.index(m2).feet, 0] == 0.3)   # the caller's friction is restored

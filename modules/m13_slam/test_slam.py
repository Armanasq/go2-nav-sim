"""Acceptance tests for module 13, same thresholds as validate.py (ACCEPT), plus small checks of each piece on synthetic data.
Run: .venv-modules/bin/python -m pytest -q modules/m13_slam"""
import importlib.util
import json
import math
import pathlib
import sys

import numpy as np
from scipy.optimize import least_squares

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
_spec = importlib.util.spec_from_file_location('m13_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)      # imports sim first, which sets MUJOCO_GL
import slam as S  # noqa: E402
import world as Wd  # noqa: E402

# Criteria missed in the recorded run, each explained in README "Failure analysis". Empty: every row passes.
KNOWN_MISSES = set()


def test_results_json_meets_acceptance():
    r = json.loads((HERE / 'results.json').read_text())
    missing = [k for k in V.ACCEPT if k not in r['checks']]
    assert not missing, missing
    failed = {k for k, ok in r['checks'].items() if not ok}
    assert failed == KNOWN_MISSES, failed ^ KNOWN_MISSES


def test_edge_jacobians_against_finite_differences():
    rng = np.random.default_rng(5)
    for _ in range(20):
        a, b = rng.uniform(-3, 3, 3), rng.uniform(-3, 3, 3); z = S.between(a, b) + rng.normal(0, 0.1, 3)
        e, A, B = S.edge_error(a, b, z)
        ev, Av, Bv = S.PoseGraph._errors(np.array([a, b]), np.array([0]), np.array([1]), z[None])
        assert np.allclose(e, ev[0]) and np.allclose(A, Av[0]) and np.allclose(B, Bv[0])     # loop and vectorised forms agree
        for k in range(3):
            d = np.zeros(3); d[k] = 1e-6
            assert np.allclose((S.edge_error(a + d, b, z)[0] - S.edge_error(a - d, b, z)[0]) / 2e-6, A[:, k], atol=1e-6)
            assert np.allclose((S.edge_error(a, b + d, z)[0] - S.edge_error(a, b - d, z)[0]) / 2e-6, B[:, k], atol=1e-6)


def ring_graph(rng, n=40, outliers=0):
    """Robot on a 4 m circle, odometry with noise, closures between nodes a lap apart; full random SPD information."""
    th = np.linspace(0, 4 * math.pi, n, endpoint=False); P = np.c_[2 * np.cos(th), 2 * np.sin(th), S.wrap(th + math.pi / 2)]
    g = S.PoseGraph(); g.x = np.zeros((n, 3))
    for i in range(n - 1):
        M = rng.normal(size=(3, 3)); info = M @ M.T + np.diag([400, 400, 3000])
        g.add_edge(i, i + 1, S.between(P[i], P[i + 1]) + rng.normal(0, [0.02, 0.02, 0.01]), info, 'odom')
    for i in range(n // 2):
        g.add_edge(i, i + n // 2, S.between(P[i], P[i + n // 2]) + rng.normal(0, 0.005, 3), np.diag([1e4, 1e4, 1e5]), 'loop')
    for _ in range(outliers):
        i, j = rng.choice(n, 2, replace=False)
        g.add_edge(i, j, S.between(P[i], P[j]) + [1.0, -0.8, 0.3], np.diag([1e4, 1e4, 1e5]), 'loop')
    return g, P


def test_gauss_newton_equals_scipy_lm():
    g, P = ring_graph(np.random.default_rng(1)); x0 = V.chain(g, P[0]); g.x = x0.copy()
    hist, _ = g.optimize(iters=50, tol=1e-12)
    I, J, Z, Om, _ = g._arrays(); Lc = np.linalg.cholesky(Om)

    def resid(v):
        e, _, _ = S.PoseGraph._errors(np.vstack([P[0], v.reshape(-1, 3)]), I, J, Z)
        return np.einsum('mba,mb->ma', Lc, e).ravel()
    ls = least_squares(resid, x0[1:].ravel(), method='lm', xtol=1e-15, ftol=1e-15, gtol=1e-15)
    assert abs(ls.cost - hist[-1]) < 1e-8 * hist[-1]
    d = np.vstack([P[0], ls.x.reshape(-1, 3)]) - g.x; d[:, 2] = S.wrap(d[:, 2])
    assert np.abs(d).max() < 1e-6


def test_cauchy_rejects_injected_closures_least_squares_does_not():
    ate = {}
    for kern in ('l2', 'cauchy'):
        g, P = ring_graph(np.random.default_rng(2), outliers=4); g.x = V.chain(g, P[0])
        _, w = g.optimize(iters=40, kernel=kern, k=V.K_ROBUST); ate[kern] = S.ate(g.x, P)
        if kern == 'cauchy':
            assert np.all(w[-4:] < 0.1) and np.all(w[:-4] > 0.5)
    assert ate['cauchy'] < 0.05 and ate['l2'] > 5 * ate['cauchy']


def test_graduated_cauchy_reaches_the_same_optimum_as_plain_cauchy_when_that_works():
    """Graduation (the kernel starts 64 times wider and narrows over six iterations) changes the path, not the optimum: on a ring
    where the plain kernel already rejects the 4 false closures, both end at the same poses and the same weights. Where it
    matters (3 m lidar, a front end without the odometry prior) is validate.robust_natural."""
    out = {}
    for grad in (1.0, 64.0):
        g, P = ring_graph(np.random.default_rng(2), outliers=4); g.x = V.chain(g, P[0])
        _, w = g.optimize(iters=40, kernel='cauchy', k=V.K_ROBUST, graduate=grad); out[grad] = (g.x.copy(), w, S.ate(g.x, P))
    assert out[64.0][2] < 0.05 and np.all(out[64.0][1][-4:] < 0.1) and np.abs(out[64.0][0] - out[1.0][0]).max() < 1e-6


def test_info_scale_divides_the_information_of_every_edge():
    """Two sensors' worth of scans of a 6 x 4 m room: the same run with info_scale = 4 has exactly a quarter of the information."""
    rng = np.random.default_rng(6)

    def scan(p):
        a = np.linspace(-math.pi, math.pi, 600, endpoint=False) + p[2]; d = np.c_[np.cos(a), np.sin(a)]
        t = np.min(np.where(np.abs(d) > 1e-9, (np.sign(d) * np.array([3.0, 2.0]) - p[:2]) / np.where(np.abs(d) > 1e-9, d, 1), np.inf), 1)
        r = t + rng.normal(0, 0.01, len(t)); a0 = a - p[2]
        return np.c_[r * np.cos(a0), r * np.sin(a0)]
    poses = [np.array([0.1 * k, 0.0, 0.0]) for k in range(8)]; scans = [scan(p) for p in poses]; t = np.arange(8.0)
    Om = {c: S.run(scans, t, None, loops=False, kf_dist=0.25, info_scale=c).g.edges[0][3] for c in (1.0, 4.0)}
    assert np.allclose(Om[4.0], Om[1.0] / 4.0)


def test_hit_push_puts_wall_hits_in_the_wall_cell():
    """Wall surface on the cell boundary x = 1.0 m, 20 scans from different poses with 1 cm range noise. Without the push the
    cell in front of the wall is occupied too (the wall doubles); with a push of res/2 the hits stay in the wall's first cell;
    with a full cell they move one cell too deep. One scan alone does not show it: its own rays carve the cell in front."""
    rng = np.random.default_rng(3); scans, poses = [], []
    for _ in range(20):
        p = np.array([rng.uniform(-0.8, 0.2), rng.uniform(-0.3, 0.3), 0.0]); a = np.linspace(-0.6, 0.6, 150)
        r = (1.0 - p[0]) / np.cos(a) + rng.normal(0, 0.01, len(a)); scans.append(np.c_[r * np.cos(a), r * np.sin(a)]); poses.append(p)
    origin = (-1.5, -1.5); col_wall = int(round((1.0 - origin[0]) / 0.05))
    frac = {}
    for push in (0.0, 0.025, 0.05):
        cols = np.nonzero(S.classify(S.occupancy_grid(scans, poses, (60, 60), origin=origin, push=push)) == 1)[1]
        frac[push] = np.mean(cols == col_wall)
    assert frac[0.025] > 0.85 and frac[0.0] < 0.7 and frac[0.05] < 0.7, frac


def test_hessian_information_is_consistent_on_a_synthetic_room():
    """Scan of a 6 x 4 m room with 1 cm range noise, matched to a reference scan: mean NEES of 3-DOF errors near 3."""
    rng = np.random.default_rng(4)

    def scan(p):
        a = np.linspace(-math.pi, math.pi, 600, endpoint=False) + p[2]; d = np.c_[np.cos(a), np.sin(a)]
        t = np.min(np.where(np.abs(d) > 1e-9, (np.sign(d) * np.array([3.0, 2.0]) - p[:2]) / np.where(np.abs(d) > 1e-9, d, 1), np.inf), 1)
        r = t + rng.normal(0, 0.01, len(t)); a0 = a - p[2]
        return np.c_[r * np.cos(a0), r * np.sin(a0)]
    ref = S.voxel_downsample(scan(np.zeros(3)), 0.1); lm = S.LineMap(ref); nees = []
    for _ in range(40):
        p = np.array([rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(-0.1, 0.1)])
        src = S.voxel_downsample(scan(p), 0.1)
        x, _, _, ok, _ = S.register(src, lm, p + [0.05, -0.05, 0.02], 0.12, 0.0, fix_yaw=False)
        e = x - p; e[2] = S.wrap(e[2]); nees.append(e @ S.match_information(src, lm, x) @ e)
    assert 1.0 < np.mean(nees) < 8.0, np.mean(nees)


def test_mujoco_lidar_range_to_the_west_wall():
    """At A = (-4.5, -3.5) facing +x, the beam at -pi (pointing west) hits the inner face of the west wall at x = -5.9."""
    m, d = Wd.arena_model()
    r = Wd.lidar(m, d, np.array([*Wd.MA.A, 0.0]), 0.3)
    assert abs(r[0] - (Wd.MA.A[0] + Wd.MA.HALF_X - Wd.MA.WALL_T / 2)) < 1e-9


def test_hit_miss_grid_is_thinner_than_log_odds_under_pose_noise():
    """Same wall as the push test, but each pose is perturbed by 1 cm (a fifth of a cell). The hits then straddle the cell
    boundary; the hit/miss fraction marks only the wall column and the one behind it, never the cell in front, and fewer cells than the log-odds grid."""
    rng = np.random.default_rng(3); scans, poses, noisy = [], [], []
    for _ in range(40):
        p = np.array([rng.uniform(-0.8, 0.2), rng.uniform(-0.3, 0.3), 0.0]); a = np.linspace(-0.6, 0.6, 150)
        r = (1.0 - p[0]) / np.cos(a) + rng.normal(0, 0.01, len(a)); scans.append(np.c_[r * np.cos(a), r * np.sin(a)]); poses.append(p)
        noisy.append(p + [rng.normal(0, 0.01), rng.normal(0, 0.01), 0.0])
    origin = (-1.5, -1.5); col_wall = int(round((1.0 - origin[0]) / 0.05))
    Hc, Fc = S.hit_miss_grid(scans, noisy, (60, 60), origin=origin); c = S.classify_counts(Hc, Fc)
    cols = np.nonzero(c == 1)[1]; n_log = (S.classify(S.occupancy_grid(scans, noisy, (60, 60), origin=origin)) == 1).sum()
    assert len(cols) > 0 and set(cols) <= {col_wall, col_wall + 1} and (c == 1).sum() < n_log       # nothing in front; thinner than log-odds
    assert (c == -1).sum() > 0 and (c[Hc + Fc == 0] == -1).all()                  # cells no ray touched stay unknown


def test_degeneracy_ratio_and_gate_switch_off_a_wall_slide():
    """A closure whose information sees one wall (translation covariance ratio in the thousands) and that is 0.4 m off is given
    weight 0 when the gate is on; a closure that sees a corner (ratio 1) is kept at its own weight. Without the gate the same
    slide is only down-weighted by the kernel."""
    Om = np.array([np.diag([1e6, 1e6, 1e5]), np.diag([1e6, 1e2, 1e5])]); ratio = S.PoseGraph.degeneracy(Om)
    assert ratio[0] < 1.01 and ratio[1] > 1e3
    for gate, expect in ((400.0, 0.0), (None, 1.0)):
        g = S.PoseGraph()
        for k in range(4):
            g.add_node(np.array([float(k), 0.0, 0.0]))
        for k in range(3):
            g.add_edge(k, k + 1, np.array([1.0, 0.0, 0.0]), np.diag([1e4, 1e4, 1e4]), 'odom')
        g.add_edge(0, 3, np.array([3.0, 0.4, 0.0]), Om[1], 'loop')
        _, w = g.optimize(iters=20, kernel='cauchy', k=1.0, gate=gate, graduate=1.0)
        assert (w[0] == 0.0) if gate else (w[0] > 0.0)

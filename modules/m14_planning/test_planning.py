"""Acceptance tests for module 14 on small known grids, plus the recorded results.json against validate.ACCEPT.
Run: .venv-modules/bin/python -m pytest -q modules/m14_planning"""
import json
import math
import pathlib
import sys

import numpy as np
import pytest
from scipy import ndimage, sparse
from scipy.optimize import minimize
from scipy.sparse.csgraph import dijkstra

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import importlib.util  # noqa: E402
_spec = importlib.util.spec_from_file_location('m14_validate', HERE / 'validate.py')
V = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(V)      # imports sim first, which sets MUJOCO_GL
import planning as P  # noqa: E402

# Criteria missed in the recorded run, each explained in README "Failure analysis". A fix that makes one pass must remove it here.
KNOWN_MISSES = set()


def test_results_json_meets_acceptance():
    r = json.loads((HERE / 'results.json').read_text())
    missing = [k for k in V.ACCEPT if k not in r['checks']]
    assert not missing, missing
    failed = {k for k, ok in r['checks'].items() if not ok}
    assert failed == KNOWN_MISSES, failed ^ KNOWN_MISSES


# ---- maps -------------------------------------------------------------------------------------------------------------------

def test_read_map_orientation(tmp_path):
    """PGM row 0 is the top of the map (max y); cell (i, j) of the grid is x index i, y index j."""
    img = np.full((3, 4), 254, np.uint8); img[0, 0] = 0                       # black pixel top left: x min, y max
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# c\n4 3\n255\n' + img.tobytes())
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nmode: trinary\nresolution: 0.5\norigin: [-1.0, 2.0, 0.0]\nnegate: 0\n'
                                     'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    occ, res, org = P.read_map(tmp_path / 'm.yaml')
    assert occ.shape == (4, 3) and res == 0.5 and np.allclose(org, [-1, 2])
    assert occ[0, 2] and occ.sum() == 1
    assert np.allclose(P.centre_of((0, 2), res, org), [-0.75, 3.25]) and tuple(P.cell_of([-0.75, 3.25], res, org)) == (0, 2)


def test_edt_equals_scipy():
    rng = np.random.default_rng(0)
    for p in (0.02, 0.2, 0.6):
        m = rng.random((37, 23)) < p
        assert np.abs(P.edt(m, 0.05) - ndimage.distance_transform_edt(~m) * 0.05).max() < 1e-12


def test_costmap_inflation():
    occ = np.zeros((41, 41), bool); occ[20, 20] = True; res = 0.05
    c = P.costmap(P.clearance_field(occ, res), 0.2, 0.75, 4.0)
    d = P.clearance_field(occ, res)
    assert np.all(np.isinf(c[d <= 0.2])) and np.all(c[d >= 0.75] == 0)
    k = (d > 0.2) & (d < 0.75)
    assert np.allclose(c[k], np.exp(-4.0 * (d[k] - 0.2)))


# ---- grid search ------------------------------------------------------------------------------------------------------------

def test_astar_empty_grid_octile():
    cost = np.zeros((30, 20))
    for w in (0, 1):
        r = P.astar(cost, (2, 3), (25, 17), 0.1, 1.0, w)
        assert math.isclose(r['cost'], 0.1 * (14 * math.sqrt(2) + 9), rel_tol=1e-12)
    assert P.astar(cost, (2, 3), (25, 17), 0.1, 1.0, 1)['expanded'] < P.astar(cost, (2, 3), (25, 17), 0.1, 1.0, 0)['expanded']


def test_wall_gap_unreachable_and_corner_cutting():
    cost = np.zeros((20, 20)); cost[10, :] = np.inf; cost[10, 15] = 0.0     # wall at x = 10 with one gap at y = 15
    r = P.astar(cost, (2, 2), (18, 2))
    assert any((p == (10, 15)).all() for p in r['path'])
    cost[10, 15] = np.inf
    assert P.astar(cost, (2, 2), (18, 2))['path'] is None
    c2 = np.zeros((3, 3)); c2[0, 1] = c2[1, 0] = np.inf                   # diagonal squeeze between two blocked cells
    assert P.astar(c2, (0, 0), (1, 1))['path'] is None


def test_astar_and_dijkstra_equal_scipy_and_weighted_bound():
    rng = np.random.default_rng(1)
    for _ in range(5):
        cost = rng.random((25, 25)) * 2; cost[rng.random((25, 25)) < 0.2] = np.inf; cost[0, 0] = cost[-1, -1] = 0
        rows, cols, w = P.grid_edges(cost, 0.05, 1.0)
        D = dijkstra(sparse.csr_matrix((w, (rows, cols)), shape=(625, 625)), indices=0)[-1]
        for wt in (0, 1):
            r = P.astar(cost, (0, 0), (24, 24), 0.05, 1.0, wt)
            assert (r['path'] is None) == np.isinf(D)
            if np.isfinite(D):
                assert math.isclose(r['cost'], D, rel_tol=1e-9) and math.isclose(P.path_cost(r['path'], cost, 0.05), D, rel_tol=1e-9)
        if np.isfinite(D):
            assert P.astar(cost, (0, 0), (24, 24), 0.05, 1.0, 2.0)['cost'] <= 2.0 * D + 1e-9


# ---- local planner ----------------------------------------------------------------------------------------------------------

def test_unicycle_closed_form():
    pose = np.array([1.0, -2.0, 0.3])
    assert np.allclose(P.unicycle(pose, 0.5, 0.0, np.array([2.0]))[0], [1 + np.cos(0.3), -2 + np.sin(0.3), 0.3])
    q = P.unicycle(pose, 0.5, 1.0, np.array([2 * np.pi]))[0]                   # full circle returns to the start
    assert np.allclose(q[:2], pose[:2]) and math.isclose(q[2], pose[2] + 2 * np.pi)


def test_pure_pursuit_curvature():
    assert P.pure_pursuit(np.zeros(3), np.array([1.0, 0.0]), 0.5, 2.0)[1] == 0.0
    v, w = P.pure_pursuit(np.zeros(3), np.array([1.0, 1.0]), 0.5, 5.0)       # circle through (1, 1) tangent to x: radius 1
    assert math.isclose(w, 0.5, rel_tol=1e-12)


def test_dwa_avoids_and_stops():
    res = 0.05; org = np.array([-1.0, -1.0]); occ = np.zeros((80, 40), bool); occ[40:44, 10:30] = True   # wall at x 1.0..1.2
    F = P.clearance_field(occ, res); p = P.DWA(L=0.6, W=0.3)
    v, w, info = P.dwa(np.array([0.0, 0.0, 0.0]), (0.6, 0.0), np.array([2.5, 0.0]), F, org, res, p)
    assert info['admissible'] == 0                    # at 0.6 m/s, 1 m from the wall, no window velocity keeps 2 s clear (README)
    v, w, info = P.dwa(np.array([0.0, 0.0, 0.0]), (0.2, 0.0), np.array([2.5, 0.0]), F, org, res, p)
    assert info['admissible'] > 0 and P.footprint_clearance(info['traj'], p.footprint(), F, org, res).min() > p.margin
    v, w, info = P.dwa(np.array([0.95, 0.0, 0.0]), (0.0, 0.0), np.array([2.5, 0.0]), F, org, res, p)   # footprint in the wall
    assert (v, w) == (0.0, 0.0) and info['admissible'] == 0


# ---- footholds --------------------------------------------------------------------------------------------------------------

def test_project_polygon_equals_slsqp():
    rng = np.random.default_rng(2)
    for _ in range(20):
        V_ = P.ccw(rng.uniform(-0.3, 0.3, (3, 2))); p = rng.uniform(-0.5, 0.5, 2); mg = 0.01
        x = P.project_polygon(p, V_, mg)
        if x is None:
            continue
        E = np.roll(V_, -1, 0) - V_; A = np.c_[E[:, 1], -E[:, 0]]; A /= np.linalg.norm(A, axis=1, keepdims=True)
        b = (A * V_).sum(1) - mg
        ref = minimize(lambda z: np.sum((z - p) ** 2), V_.mean(0), constraints=[dict(type='ineq', fun=lambda z: b - A @ z)],
                       method='SLSQP', options=dict(ftol=1e-14)).x
        assert np.abs(x - ref).max() < 1e-6


def test_surface_fit_edge_distance_and_selection():
    res = 0.05; X, Y = np.meshgrid(np.arange(20) * res, np.arange(10) * res, indexing='ij')
    H = 0.2 * X + 0.1 * Y                                                       # plane: slope atan(sqrt(0.05)) = 12.6 deg
    a, b, r = P.surface_fit(H, res, 0.022)
    assert np.nanmax(np.abs(a[1:-1, 1:-1] - 0.2)) < 1e-12 and np.nanmax(np.abs(b[1:-1, 1:-1] - 0.1)) < 1e-12
    S = np.where(X >= 0.5 - 1e-9, 0.12, 0.0)                                    # 12 cm step at x = 0.5 (between cells 9 and 10)
    a, b, r = P.surface_fit(S, res, 0.022)
    assert np.nanmax(np.abs(a[1:-1, 1:-1])) < 1e-12                             # the other side of the step is not in the fit
    de = P.edge_distance(S, res, 0.022, 0.15)
    assert math.isclose(de[9, 5], 0.025) and math.isclose(de[7, 5], 0.125) and math.isclose(de[11, 5], 0.075)
    cost, info = P.foothold_cost(S, res)
    assert np.isfinite(cost[9, 5]) and cost[9, 5] > cost[7, 5]                  # 2.5 cm from the edge: valid, but worse
    xy, cell = P.select_foothold(cost, res, np.zeros(2), np.array([0.475, 0.25]), 0.08)
    assert cell[0] <= 8                                                         # moved away from the edge


def test_contact_lp():
    Pf = np.array([[0.19, 0.14, 0], [0.19, -0.14, 0], [-0.19, 0.14, 0], [-0.19, -0.14, 0.]]); N = np.tile([0, 0, 1.0], (4, 1))
    s, f, mu = P.contact_lp(Pf, N, np.array([0, 0, 0.27]), np.zeros(3), 15.2, 0.8)
    assert np.allclose(f[:, 2], 15.2 * 9.81 / 4, atol=1e-4) and mu < 1e-9     # min-norm: equal loads, no friction
    s, f, mu = P.contact_lp(Pf[:3], N[:3], np.array([-0.1, -0.1, 0.27]), np.zeros(3), 15.2, 0.8)
    assert s < 0                                                                # CoM outside the FL-FR-RL triangle
    s, f, mu = P.contact_lp(Pf[:3], N[:3], np.array([0.05, 0.03, 0.27]), np.zeros(3), 15.2, 0.8)
    assert s > 0 and np.abs(f.sum(0) - [0, 0, 15.2 * 9.81]).max() < 1e-3
    # README worked example: on three flat feet the normal loads are the CoM's barycentric weights times m g (the same in both
    # stages), s* is the smallest of them, and stage 1 puts a foot on a corner of the friction pyramid (ratio = mu)
    w = np.linalg.solve(np.r_[Pf[:3, :2].T, np.ones((1, 3))], [0.05, 0.03, 1.0])
    s1, f1, mu1 = P.contact_lp(Pf[:3], N[:3], np.array([0.05, 0.03, 0.27]), np.zeros(3), 15.2, 0.8, stage2=False)
    assert np.allclose(f1[:, 2], w * 15.2 * 9.81, atol=1e-6) and np.allclose(f[:, 2], w * 15.2 * 9.81, atol=1e-3)
    assert math.isclose(s1, min(w) * 15.2 * 9.81, rel_tol=1e-9) and math.isclose(mu1, 0.8, rel_tol=1e-6) and mu < 1e-3


def test_plan_until_feasible_raises_the_margin_until_the_check_passes():
    plans = []

    def plan_fn(margin, pitch_gain, search, clr):
        plans.append(margin); return P.Plan([], [])

    def check_fn(plan):
        return [], ('contact forces at t = 1.00 s' if plans[-1] < 0.01 else '')
    plan, out, log = P.plan_until_feasible(plan_fn, check_fn, dict(margin=-0.02, pitch_gain=0.5, search=True, clr=0.05))
    assert plans == [-0.02, -0.01, 0.0, 0.01] and log[-1]['failure'] == '' and len(log) == 4
    plan, out, log = P.plan_until_feasible(lambda **k: P.Plan([], [], 'no valid foothold for leg 0 near x = 1.00'),
                                           check_fn, dict(margin=0.0, pitch_gain=0.5, search=True, clr=0.05))
    assert len(log) == 1 and log[0]['failure'].startswith('no valid foothold')


def test_rect_clearance_exact():
    res = 0.05; org = np.array([-1.0, -1.0]); occ = np.zeros((40, 40), bool); occ[20, 20] = True   # square [0, 0.05]^2
    L, W = 0.742, 0.328
    d = V.rect_clearance(np.array([[0.55, 0.025, 0.0], [0.55, 0.025, np.pi / 2], [0.2, 0.025, 0.0]]), occ, res, org, L, W)
    assert math.isclose(d[0], 0.55 - L / 2 - 0.05, abs_tol=1e-12) and math.isclose(d[1], 0.55 - W / 2 - 0.05, abs_tol=1e-12)
    assert math.isclose(d[2], -0.05, abs_tol=1e-12)                       # the square lies inside the rectangle: overlap 5 cm
    # rectangle corner to square corner, diagonal: corner at (0.05 + 0.03, 0.05 + 0.04)
    d = V.rect_clearance(np.array([[0.08 + L / 2, 0.09 + W / 2, 0.0]]), occ, res, org, L, W)
    assert math.isclose(d[0], 0.05, abs_tol=1e-12)


@pytest.fixture(scope='module')
def robot():
    m, d = V.sim.load(); T = V.B.Tree(m); legs = [V.Leg(m, l) for l in V.LEGS]
    nominal = np.array([L.fk(V.sim.Q_STAND[:3]) for L in legs])
    return m, T, legs, nominal, V.B.com(T, np.r_[0, 0, 0, 1, 0, 0, 0, V.sim.Q_STAND])


def test_crawl_on_flat_ground_is_feasible_and_a_bad_margin_is_flagged(robot):
    m, T, legs, nominal, com_b = robot; res = 0.05; org = np.array([-0.5, -0.5]); H = np.zeros((40, 20))
    cost, info = P.foothold_cost(H, res); mass = float(m.body_mass.sum())
    for margin, feasible in ((0.03, True), (-0.03, False)):
        plan = P.crawl_plan(H, res, org, nominal, 0.0, 0.2, step=0.2, cost=cost, com_b=com_b, legs=legs, margin=margin)
        assert not plan.failed and len(plan.footholds) == 4
        out, first = P.check_plan(plan, legs, V.sim.Q_STAND, lambda q: V.B.com(T, q), lambda p: np.array([0, 0, 1.0]), mass,
                                  V.B.MU_FOOT, V.B.TAU_MAX[:3], H, res, org, V.FOOT_R, dt=0.1)
        assert (first == '') == feasible, first
        if feasible:
            assert min(o['margin'] for o in out) > 0.02


def test_recorded_referee_and_tie_break():
    r = json.loads((HERE / 'results.json').read_text())
    s = r['rect_vs_sampling']                       # sampling is a subset of the rectangle: never below the exact distance,
    assert s['poses'] == 40 and s['min_m'] >= -1e-9  # and above it by at most half a sampling cell's diagonal
    assert s['max_abs_m'] <= math.hypot(V.FP_L, V.FP_W) / (s['grid'] - 1) / 2
    t = r['tie_break']                              # one ulp in the lethal radius: equal cost, different cells
    assert t['cells_differ'] > 0 and t['cost_diff'] < 1e-12

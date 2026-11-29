"""Fast checks of terrain.py on synthetic points (no ROS, no simulator):  /usr/bin/python3 -m pytest -q tests"""
import math
import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
import terrain as T  # noqa: E402

Z0 = 0.015       # floor height in F, as measured in this stack


def scene(h, offset, yaw, z0=Z0, dx=0.01, depth=1.6, width=1.4, noise=0.0, seed=0):
    """Points of a floor and a box step in F: the near face is the line n . p = offset, n = (cos yaw, sin yaw); top at h,
    riser sampled every dx in height and along the edge. Floor in front of and beside the step."""
    rng = np.random.default_rng(seed)
    n = np.array([math.cos(yaw), math.sin(yaw)])
    t = np.array([-n[1], n[0]])
    g = np.mgrid[0.9:3.0:dx, -1.1:1.1:dx].reshape(2, -1).T
    u, v = g @ n, g @ t
    on = (u >= offset) & (u <= offset + depth) & (np.abs(v) <= width / 2)
    P = np.column_stack([g, np.where(on, h, 0.0)])
    vs = np.arange(-width / 2, width / 2, dx)
    zs = np.arange(dx / 2, h, dx)
    V, Z = np.meshgrid(vs, zs)
    face = np.column_stack([offset * n[0] + V.ravel() * t[0], offset * n[1] + V.ravel() * t[1], Z.ravel()])
    P = np.vstack([P, face])
    P[:, 2] += z0 + noise * rng.standard_normal(len(P))
    return P


@pytest.mark.parametrize('h,offset,yaw', [(0.03, 1.2, 0.2), (0.05, 1.0, -0.14), (0.12, 1.6, 0.0)])
def test_detect_step_recovers_height_edge_and_yaw(h, offset, yaw):
    r = T.detect_step(scene(h, offset, yaw), z_floor=Z0)
    assert r['detected'] and r['edge_src'] == 'riser'
    assert abs(r['height'] - h) < 1e-3
    assert abs(r['offset'] - offset) < 5e-3
    assert abs(T.wrap(r['yaw'] - yaw)) < math.radians(0.5)


def test_floor_window_matters():
    """With the floor height wrong by 15 mm (z_floor = 0 here, floor at 15 mm) the 8 mm window misses the floor."""
    r = T.detect_step(scene(0.05, 1.0, 0.0), z_floor=0.0)
    assert not r['detected']


def test_drop_is_negative_and_edge_is_support_boundary():
    """Robot on a top: the support plane ends at the edge, the lower floor is 4 cm below and beyond it."""
    n = np.array([1.0, 0.0])
    g = np.mgrid[0.9:3.0:0.01, -1.0:1.0:0.01].reshape(2, -1).T
    z = np.where(g[:, 0] < 1.15, 0.0, -0.04)
    keep = (g[:, 0] < 1.15) | (g[:, 0] > 1.15 + 0.04 * 0.26 / 0.22 * 3)     # an occlusion shadow behind the edge
    P = np.column_stack([g[keep], z[keep] + Z0])
    r = T.detect_step(P, z_floor=Z0, down=True)
    assert r['detected'] and r['edge_src'] == 'support'
    assert abs(r['height'] + 0.04) < 1e-3
    assert abs(r['offset'] - 1.15) < 0.015
    assert abs(r['yaw']) < math.radians(1.0) and r['normal'] @ n > 0.99


def test_classify():
    assert T.classify(0.03, 0.002, 0.04) == 'traversable'
    assert T.classify(0.038, 0.002, 0.04) == 'not traversable'     # 0.038 + 2 * 0.002 > 0.04
    assert T.classify(0.01, 0.002, None) == 'unknown'


def test_approach_pose_puts_feet_d_stop_before_the_edge():
    x, y, yaw = T.approach_pose(1.5, math.radians(20), 0.08)
    n = np.array([math.cos(yaw), math.sin(yaw)])
    assert abs((1.5 - np.array([x, y]) @ n) - (T.FOOT_X + 0.08)) < 1e-9


def test_height_grid_and_local_step():
    P = scene(0.05, 1.0, 0.0, z0=0.0)
    H = T.height_grid(P, 0.04, (0.9, 3.0), (-1.0, 1.0), stat='mean')
    s = T.local_step(H, r=2)
    assert np.nanmax(s) == pytest.approx(0.05, abs=2e-3)       # the whole riser is seen two cells apart
    assert np.nanmax(T.local_step(H, r=0)) == 0.0


def test_nav_cost_and_plan_go_around_a_high_block():
    res = 0.04
    xr, yr = (0.0, 4.0), (-1.5, 1.5)
    xy = np.mgrid[0:4:0.01, -1.5:1.5:0.01].reshape(2, -1).T
    boxes = [(2.0, 0.0, 0.6, 1.6, 0.10, 0.0)]
    H = T.height_grid(np.column_stack([xy, T.boxes_height(boxes, xy)]), res, xr, yr)
    cost, s, lethal = T.nav_cost(H, res, limit=0.04)
    path = T.plan(cost, res, np.array([xr[0], yr[0]]), (0.3, 0.0), (3.7, 0.0))
    assert path is not None
    assert not T.inside_box(boxes[0], path, margin=0.2).any()     # inflated by 0.25 m: never within 0.2 m of the block
    low = [(2.0, 0.0, 0.6, 1.6, 0.02, 0.0)]
    H2 = T.height_grid(np.column_stack([xy, T.boxes_height(low, xy)]), res, xr, yr)
    p2 = T.plan(T.nav_cost(H2, res, limit=0.04)[0], res, np.array([xr[0], yr[0]]), (0.3, 0.0), (3.7, 0.0))
    assert np.abs(p2[:, 1]).max() < 0.1                           # a 2 cm block is crossed straight


def test_boxes_height_and_trunk_points():
    b = (0.0, 0.0, 1.0, 0.5, 0.07, math.pi / 2)                   # rotated: 0.5 m along x, 1.0 m along y
    assert T.boxes_height([b], np.array([[0.2, 0.45]]))[0] == 0.07
    assert T.boxes_height([b], np.array([[0.3, 0.0]]))[0] == 0.0
    P = T.trunk_points(1.0, 2.0, 0.0)
    assert P[:, 0].min() == pytest.approx(0.65) and P[:, 1].max() == pytest.approx(2.155)


def test_calibrate_floor():
    P = scene(0.05, 2.6, 0.0)
    z, k = T.calibrate_floor(P)
    assert z == pytest.approx(Z0) and k > 1000


def test_fill_holes_fills_stripes_but_not_edges():
    H = np.zeros((10, 10))
    H[:, 5:] = 0.05                                  # an edge between columns 4 and 5
    H[2, 7] = np.nan                                 # a hole on the top
    H[6:8, :] = np.nan                               # a two-row stripe across everything
    F = T.fill_holes(H)
    assert F[2, 7] == pytest.approx(0.05)
    assert np.isfinite(F[6:8, 0:4]).all() and np.isfinite(F[6:8, 6:]).all()
    assert np.isnan(F[6:8, 4:6]).all()               # the stripe cells at the edge stay unknown


def test_side_face_does_not_turn_the_edge():
    """Robot 0.4 m to the side of a box step: the box's side face is in view as well; the edge must stay the near face."""
    P = scene(0.05, 1.0, 0.0)
    side = np.mgrid[1.0:2.6:0.01, 0.005:0.05:0.01].reshape(2, -1).T     # side face at y = -0.7, from the near face back
    P = np.vstack([P, np.column_stack([side[:, 0], np.full(len(side), -0.7), side[:, 1] + Z0])])
    r = T.detect_step(P, z_floor=Z0)
    assert abs(r['yaw']) < math.radians(0.5) and abs(r['offset'] - 1.0) < 5e-3


def test_fill_holes_keeps_the_shadow_behind_an_edge():
    H = np.full((10, 10), np.nan)
    H[:, :6] = 0.05                                  # the top, seen; columns 6.. are the shadow behind its far edge
    F = T.fill_holes(H)
    assert np.isnan(F[:, 6:]).all()


def test_level_removes_tilt():
    P = scene(0.05, 1.0, 0.0, z0=0.0)
    a = math.radians(0.5)                            # tilt F by 0.5 deg about y
    R = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    Q, tilt = T.level(P @ R.T, 0.0, tol=0.03)
    assert tilt == pytest.approx(0.5, abs=0.05)
    top = Q[:, 2] > 0.03
    assert np.median(Q[top, 2]) == pytest.approx(0.05, abs=1e-3)


def test_clopper_pearson_matches_the_binomial_tails():
    lo, hi = T.clopper_pearson(10, 10)
    assert hi == 1.0 and abs(lo - 0.025 ** 0.1) < 1e-9          # P(10 of 10) = p^10 = 0.025 at the lower bound
    lo, hi = T.clopper_pearson(0, 10)
    assert lo == 0.0 and abs((1 - hi) ** 10 - 0.025) < 1e-9
    lo, hi = T.clopper_pearson(2, 2)
    assert abs(lo - math.sqrt(0.025)) < 1e-9                     # 2 of 2 says little: p could be 0.16
    lo, hi = T.clopper_pearson(9, 10)
    assert 0.55 < lo < 0.56 and hi > 0.99


def test_rate_limit_needs_every_lower_height():
    assert T.rate_limit([(0.02, 10), (0.03, 9), (0.04, 7), (0.05, 10)]) == 0.03   # 5 cm 10/10 does not count after a 4 cm failure
    assert T.rate_limit([(0.02, 8), (0.03, 10)]) is None


def test_unseen_edge_of_a_high_block_is_lethal():
    """A slab whose far side is in its own shadow (unknown) must still have a lethal far edge; a low one must not."""
    res, lim = 0.04, 0.03
    for h, lethal_far in ((0.08, True), (0.02, False)):
        H = np.zeros((60, 40))
        H[20:45, 10:30] = h
        H[45:, :] = np.nan                                   # the shadow behind the slab
        cost, _, _ = T.nav_cost(H, res, lim)
        assert bool(np.isinf(cost[43, 20])) == lethal_far   # top cell next to the unknown far side, 0.4 m from the side edges


def test_drop_mixed_removes_the_in_between_pixel_but_keeps_a_floor():
    """A column crossing an occlusion edge as Gazebo renders it (near 3.30 m, one pixel at 5.08 m, far 6.87 m) loses the
    in-between pixel; a level floor seen by this camera (H = 0.245 m, f = 320 / tan 0.6 = 468 px: d = H f / v at v rows below
    the centre) loses nothing out to 2.5 m, and its rows only cross 5 % beyond 5.5 m (README 11.10, Failure analysis 5)."""
    D = np.array([[6.866], [6.866], [5.084], [3.301], [3.301]]) * np.ones((1, 4))
    out = T.drop_mixed(D)
    assert np.isnan(out[2]).all() and np.isfinite(out[0]).all() and np.isfinite(out[4]).all()
    v = np.arange(1, 181)
    d = 0.245 * 320 / np.tan(0.6) / v
    near = d[(d < 2.5)][:, None] * np.ones((1, 4))
    assert np.isfinite(T.drop_mixed(near)).all()
    far = d[(d > 6.0) & (d < 8.0)][:, None] * np.ones((1, 4))
    assert np.isnan(T.drop_mixed(far)).all()


def test_rough_patch_largest_difference_and_percentile():
    """11.08 Theory: for 16 x 8 blocks with heights uniform in [0, h], the largest neighbour difference is about
    (1 - sqrt(pi / n) / 2) h = 0.94 h (n = 232 pairs), and the 99.5th percentile of the local step on the 2 cm grid, with the
    floor border in view, is about 0.98 h."""
    rng = np.random.default_rng(0)
    big, pct = [], []
    for _ in range(300):
        U = rng.uniform(0.0, 1.0, (16, 8))
        big.append(max(np.abs(np.diff(U, axis=0)).max(), np.abs(np.diff(U, axis=1)).max()))
        H = np.zeros((16 * 5 + 10, 8 * 5 + 10))
        H[5:-5, 5:-5] = np.kron(U, np.ones((5, 5)))
        pct.append(np.percentile(T.local_step(H, 2)[3:-3, 3:-3], 99.5))
    assert 0.92 < np.mean(big) < 0.96 and abs(np.mean(big) - (1 - math.sqrt(math.pi / 232) / 2)) < 0.01
    assert 0.96 < np.mean(pct) <= 1.0

"""Stage 7 logic on synthetic data; no ROS, no simulator.   python3 -m pytest -q tasks/s07_state-estimation/tests"""
import json
import math
import pathlib
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'worlds'))
import estimation as es  # noqa: E402


def test_integrate_constant_rate():
    t = np.linspace(0, 2, 201)
    assert abs(es.integrate(t, np.full_like(t, 0.5))[-1] - 1.0) < 1e-12


def test_dead_reckon_quarter_circle_and_square_corner():
    # 0.5 rad/s with 0.25 m/s for pi s is a quarter circle of radius 0.5 m: ends at (0.5, 0.5), yaw pi/2
    p = es.dead_reckon([(0.0, 0.25, 0.5)], math.pi, dt=0.001)[-1]
    assert np.allclose(p[1:], [0.5, 0.5, math.pi / 2], atol=2e-3)
    # forward 1 m, turn left 90 deg, forward 1 m
    p = es.dead_reckon([(0, 0.25, 0), (4, 0, 0.5), (4 + math.pi, 0.25, 0), (8 + math.pi, 0, 0)], 9 + math.pi)[-1]
    assert np.allclose(p[1:], [1, 1, math.pi / 2], atol=0.01)


def test_relative_pose_and_anchoring():
    p1, p2 = np.array([1.0, 2.0, math.pi / 2]), np.array([1.0, 3.0, math.pi])
    assert np.allclose(es.relative(p1, p2), [1.0, 0.0, math.pi / 2])
    est = np.array([[0, 0, 0, 0], [1, 1.0, 1.0, 0.1]])                # same motion as gt, other origin and heading
    gt = np.array([[0, 1, 2, 0.3], [1, 1 + math.cos(0.3) - math.sin(0.3), 2 + math.sin(0.3) + math.cos(0.3), 0.4]])
    e, g = es.anchored(est, gt)
    assert np.allclose(e[:, 1:], g[:, 1:], atol=1e-9)


def test_crop_matches_lidar_odom_band():
    P = np.array([[1.0, 0, 0.2], [1.0, 0, 0.5], [0.3, 0, 0.5], [13.0, 0, 0.5], [2.0, 0, 1.1]])
    assert es.crop(P).shape == (1, 2)


def corridor_points(half_width=1.0, length=24.0, step=0.03):
    x = np.arange(-length / 2, length / 2, step)
    return np.vstack([np.column_stack([x, np.full_like(x, half_width)]), np.column_stack([x, np.full_like(x, -half_width)])])


def test_info_per_point_flags_corridor_not_room():
    walls = corridor_points()
    lmap = es.LineMap(es.voxel_downsample(walls, 0.15))
    src = es.voxel_downsample(walls[np.abs(walls[:, 0]) < 12], 0.15)
    ev, V = es.info_per_point(src, lmap, np.zeros(3))
    assert ev[0] < 0.02 < ev[1] and abs(V[0, 0]) > 0.99            # the weak direction is along x
    s = np.arange(-2, 2, 0.03)                                      # a 4 m square room: both directions informative
    room = np.vstack([np.column_stack([s, np.full_like(s, 2)]), np.column_stack([s, np.full_like(s, -2)]),
                      np.column_stack([np.full_like(s, 2), s]), np.column_stack([np.full_like(s, -2), s])])
    room = es.voxel_downsample(room, 0.15)
    ev, _ = es.info_per_point(room, es.LineMap(room), np.zeros(3))
    assert ev[0] > 0.02


def test_kf_learns_the_speed_and_beats_the_measurement():
    rng = np.random.default_rng(1)
    t = np.arange(0, 10, 0.1); p = 0.22 * t                          # true speed 0.22, commanded 0.25
    z = p + rng.normal(0, 0.02, len(t))
    S, D, nis, used = es.run_kf(t, z, v0=0.25, q=0.01, r=0.02 ** 2)
    assert abs(S[-50:, 1].mean() - 0.22) < 0.01
    assert np.sqrt(np.mean((S[:, 0] - p) ** 2)) < np.sqrt(np.mean((z - p) ** 2))
    assert 0.5 < nis[1:].mean() < 1.5 and used.all()                 # consistent: NIS averages about 1


def test_kf_gate_rejects_outliers():
    rng = np.random.default_rng(2)
    t = np.arange(0, 10, 0.1); p = 0.22 * t
    z = p + rng.normal(0, 0.01, len(t)); bad = np.arange(5, len(t), 7); z[bad] += 4.0   # range hits 4 m short
    S, _, _, used = es.run_kf(t, z, v0=0.25, q=0.1, r=0.01 ** 2, gate=9.0)
    assert not used[bad].any() and used.mean() > 0.8
    assert np.sqrt(np.mean((S[:, 0] - p) ** 2)) < 0.02


def test_leg_velocity_sign():
    # stance pair lf+rh sweeping backwards at 0.2 m/s under a still trunk: the base moves forward at 0.2 m/s
    t = np.linspace(0, 1, 101)
    P = np.zeros((101, 4, 3)); P[:, :, 2] = -0.3; P[:, [1, 2], 2] = -0.25          # rf, lh lifted
    P[:, [0, 3], 0] = (0.1 - 0.2 * t)[:, None]
    v, stance = es.leg_velocity(t, P, np.zeros((101, 3)))
    assert np.allclose(v[:, 0], 0.2) and stance[:, 0].all() and not stance[:, 1].any()


def test_leg_jacobian_matches_finite_differences():
    """The chapter 9 leg chain (hip about x, thigh and knee about y, Go2-like offsets): J dq = d p_f."""
    legs = es.legs()
    chain = ([(np.array([0.19, 0.05, 0]), np.array([1.0, 0, 0])), (np.array([0, 0.09, 0]), np.array([0, 1.0, 0])),
              (np.array([0, 0, -0.21]), np.array([0, 1.0, 0]))], np.array([0, 0, -0.21]))
    q = np.array([0.1, 0.8, -1.5]); p, J = legs.foot_and_jacobian(chain, q)
    for i in range(3):
        dq = np.zeros(3); dq[i] = 1e-6
        assert np.allclose((legs.foot_and_jacobian(chain, q + dq)[0] - p) / 1e-6, J[:, i], atol=1e-5)


def test_worlds_are_generated_consistently():
    import make_worlds as mw
    c = mw.corridor_world()
    assert c.count('<model name="corridor_') == 4 and "<model name='ground_plane'>" in c
    lo = mw.low_friction_world()
    assert '<mu>0.2</mu>' in lo and '<mu>100</mu>' not in lo
    # every robot position of the 7.15 walk is more than the 12 m range crop from the corridor ends
    for x in (mw.A[0], mw.A[0] + 4.0):
        assert min(x - mw.X0, mw.X1 - x) > es.MAX_R


def test_acceptance_has_every_task():
    acc = json.loads((HERE / 'acceptance.json').read_text())
    assert [k for k in acc if not k.startswith('_')] == [f'7.{i:02d}' for i in range(1, 16)]


def test_front_distance_ignores_the_floor_when_levelled():
    """A wall 10 m ahead and the floor 0.216 m below base_link, seen by a trunk pitched 2 deg nose down."""
    yy, zz = np.meshgrid(np.linspace(-0.3, 0.3, 7), np.linspace(-0.2, 0.8, 11))
    wall = np.column_stack([np.full(yy.size, 10.0), yy.ravel(), zz.ravel()])
    xx = np.linspace(1, 9, 40); floor = np.column_stack([xx, np.zeros_like(xx), np.full_like(xx, -0.216)])
    pitch = math.radians(2.0)
    body = es.level(np.vstack([wall, floor]), 0.0, -pitch)          # world-levelled points seen from the pitched trunk
    assert abs(es.front_distance(body, 0.0, pitch) - 10.0) < 1e-9
    assert np.allclose(es.level(es.level(wall, 0.1, 0.2), 0.0, 0.0), es.level(wall, 0.1, 0.2))


def test_zero_rate_update_zeros_stand_keeps_turn():            # 7.01
    import fix_7_01
    t = np.arange(0, 10, 0.01); w = np.full_like(t, -0.008); w[(t >= 2) & (t < 6)] = 0.5
    r = fix_7_01.zero_rate_update(t, w)
    assert np.all(r[t < 2] == 0) and np.all(r[(t >= 2) & (t < 6)] == 0.5) and np.all(r[t >= 6.6] == 0)


def test_wall_distance_is_independent_of_yaw():                # 7.10: D, not D / cos(yaw)
    import est_7_10
    y = np.linspace(-2, 2, 200); D, psi = 8.0, math.radians(5)
    P = np.stack([D / math.cos(psi) - math.tan(psi) * y, y, np.zeros_like(y) + 0.1], 1)   # wall line rotated by psi, normal distance D
    assert abs(est_7_10.wall_distance(P, 0.0, 0.0) - D) < 1e-6


def test_ins_kf_beats_noisy_scan_with_known_accel():           # 7.10: accelerometer-driven filter follows a ripple the scans alone cannot
    import est_7_10
    w = 2 * np.pi * 4; rng = np.random.default_rng(0); ta = np.arange(0, 10, 0.01); ts = np.arange(0, 10.001, 0.1)
    acc = 1.5 * np.sin(w * ta); p = lambda t: 0.25 * t + 1.5 / w * t - 1.5 / w ** 2 * np.sin(w * t)       # integral of acc, v(0) = 0.25
    z = p(ts) + rng.normal(0, 0.002, len(ts)); S = est_7_10.run_ins_kf(ts, z, ta, acc, 0.25, 1e-3, 1e-6, 0.002 ** 2)[0]
    assert np.sqrt(np.mean((S[:, 0] - p(ts)) ** 2)) < 0.9 * np.sqrt(np.mean((z - p(ts)) ** 2))

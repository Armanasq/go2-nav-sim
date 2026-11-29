"""Unit tests for mission_logic.py (no ROS):  /usr/bin/python3 -m pytest -q projects/p10_autonomous-patrol"""
import math

import numpy as np
import pytest

import mission_logic as ml

P07 = ml.MAP_POSES['arena_slam.yaml']


def test_marker_a_in_project7_map():
    # project 7 README: marker A is at (-0.002, 0.013) in the arena_slam map
    x, y, yaw = ml.to_map(P07, -4.5, -3.5, 0.0)
    assert (round(x, 3), round(y, 3)) == (-0.002, 0.013)
    assert yaw == pytest.approx(-math.radians(0.59))


def test_round_trip_and_far_corner_offset():
    for p in [(4.0, -3.8, 0.3), (0.0, -3.5, -2.0), (4.0, 1.5, 1.57)]:
        assert ml.to_world(P07, *ml.to_map(P07, *p)) == pytest.approx(p)
    # skipping only the rotation at waypoint 1, 9.9 m from A, costs about 0.59 deg x 9.9 m = 10 cm (README, Frames)
    x, y, _ = ml.to_map(P07, 4.0, 1.5)
    assert math.hypot(x - (4.0 + 4.498), y - (1.5 + 3.513)) == pytest.approx(math.radians(0.59) * math.hypot(8.498, 5.013), abs=1e-6)


def test_unknown_map_is_refused():
    assert ml.map_pose('/x/arena_fine.yaml') == (0.0, 0.0, 0.0)
    with pytest.raises(KeyError):
        ml.map_pose('/home/me/my_map.yaml')


def test_hold_age_and_value():
    t_in, v_in = [0.00, 0.05, 0.10], [0.1, 0.2, 0.3]
    t_out = [-0.01, 0.02, 0.05, 0.149, 0.30]
    age = ml.hold_age(t_in, t_out)
    assert np.isnan(age[0]) and age[1:] == pytest.approx([0.02, 0.0, 0.049, 0.20])
    assert ml.held_value(t_in, v_in, t_out)[1:] == pytest.approx([0.1, 0.2, 0.3, 0.3])


def test_ramp_stop_matches_project2():
    # project 2: v 0.3 m/s, timeout 0.6 s, a 0.5 m/s^2 -> zero output after 1.2 s and 0.27 m
    assert ml.ramp_stop(0.3, 0.6, 0.5) == pytest.approx((1.2, 0.27))


def test_age_pmf():
    # every gap equal to the 50 ms output period: uniform over the ten 5 ms grid values 0..45 ms, mean 22.5 ms = D/2 - h/2
    p = ml.age_pmf([0.05] * 100, k_max=12)
    assert p[:10] == pytest.approx([0.1] * 10) and p[10:] == pytest.approx([0, 0], abs=1e-12)
    # gaps of 35 ms (smoother on wall time, real-time factor 0.7): ages 0..30 ms only, mean 15 ms
    p = ml.age_pmf([0.035] * 100, k_max=12)
    assert p[:7] == pytest.approx([1 / 7] * 7) and (5 * np.arange(12) * p).sum() == pytest.approx(15.0)


def test_cross_track():
    path = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)]
    # left of the first segment, right of the second, beyond the start, beyond the end (right of the last segment)
    assert ml.cross_track([(0.5, 0.2), (1.3, 0.5), (-1.0, 0.0), (2.0, 2.0)], path) == pytest.approx([0.2, -0.3, 1.0, -math.sqrt(2)])


def test_pursuit_pole():
    a = 1 / 1.5                                     # v / L with Nav2's velocity-scaled lookahead, lookahead_time 1.5 s
    assert ml.pursuit_pole(0.0, a) == pytest.approx(complex(-a, a))
    # at the delay margin 0.520 L / v the pole reaches the imaginary axis at the crossover 2.197 a (README, delay margin)
    s = ml.pursuit_pole(0.7807, a)
    assert abs(s.real) < 2e-3 and s.imag == pytest.approx(2.197 * a, rel=1e-3)

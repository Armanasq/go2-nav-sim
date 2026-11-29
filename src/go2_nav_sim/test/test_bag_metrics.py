"""bag_metrics.track_split: AMCL error along and across the robot's heading."""
import math, pathlib, sys
import numpy as np
import pytest

pytest.importorskip('rosbag2_py')                       # bag_metrics reads bags; needs ROS sourced
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from bag_metrics import track_split  # noqa: E402


def test_an_estimate_behind_the_robot_is_negative_along_and_zero_across():
    heading = np.array([0.0, math.pi / 2, 0.7])         # facing +x, +y, and the A-to-B direction
    behind = -0.05 * np.stack([np.cos(heading), np.sin(heading)], 1)
    along, across = track_split(behind, heading)
    assert np.allclose(along, -0.05) and np.allclose(across, 0.0)


def test_left_of_the_robot_is_positive_across():         # REP-103: y is to the left
    along, across = track_split(np.array([[0.0, 0.03]]), np.array([0.0]))
    assert np.allclose(along, 0.0) and np.allclose(across, 0.03)

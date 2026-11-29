"""trunk_tf.py: height of base_link above the ground from foot positions and IMU roll/pitch."""
import math, pathlib, sys
import numpy as np
import pytest

pytest.importorskip('rclpy')                                    # trunk_tf.py is a ROS node; the maths below needs only numpy
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / 'scripts'))
from scipy.spatial.transform import Rotation  # noqa: E402
from trunk_tf import level, quat_rp, roll_pitch, trunk_height  # noqa: E402

HIPS = np.array([[0.19, 0.14], [0.19, -0.14], [-0.19, 0.14], [-0.19, -0.14]])   # lf rf lh rh, x y in base_link


def feet_for(height, roll, pitch, lift=(0.0, 0.05, 0.05, 0.0), r=0.02):
    """Foot centres in base_link for a trunk at `height` with that roll and pitch, over flat ground. lift: swing height per foot."""
    R = Rotation.from_euler('xyz', [roll, pitch, 0]).as_matrix()      # base_link -> level frame (extrinsic x then y = Ry Rx)
    level_pts = np.column_stack([HIPS @ R[:2, :2].T, np.array(lift) + r - height])   # feet under the hips, on or above ground
    return level_pts @ R                                                # back into base_link


@pytest.mark.parametrize('roll,pitch', [(0.0, 0.0), (math.radians(3.6), math.radians(-2.95))])
def test_height_from_the_two_stance_feet(roll, pitch):
    assert trunk_height(feet_for(0.217, roll, pitch), roll, pitch) == pytest.approx(0.217, abs=1e-9)


def test_swing_feet_are_left_out():
    """Two feet 5 cm up in swing: the mean of all four would put the trunk 2.5 cm too low."""
    feet = feet_for(0.217, 0.0, 0.0)
    assert trunk_height(feet, 0.0, 0.0, n_stance=4) == pytest.approx(0.217 - 0.025, abs=1e-9)
    assert trunk_height(feet, 0.0, 0.0) == pytest.approx(0.217, abs=1e-9)


def test_rotation_matches_scipy_and_round_trips():
    roll, pitch = 0.07, -0.05
    R = Rotation.from_euler('xyz', [roll, pitch, 0]).as_matrix()
    assert np.allclose(level(roll, pitch), R)
    q = quat_rp(roll, pitch)
    assert np.allclose(Rotation.from_quat(q).as_matrix(), R)
    assert roll_pitch(q) == pytest.approx((roll, pitch))

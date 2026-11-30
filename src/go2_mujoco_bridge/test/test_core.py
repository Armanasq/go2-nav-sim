"""Pure-Python tests of the bridge core (no ROS, no MuJoCo): command conditioning, pacing, stamps, conventions.
Run: python3 -m pytest -q src/go2_mujoco_bridge/test  (module 18 runs the full checks: modules/m18_ros2/test_integration.py)."""
import math
import pathlib
import sys

import numpy as np

sys.path.append(str(pathlib.Path(__file__).resolve().parents[1]))   # after an installed package: it has the generated interfaces
from go2_mujoco_bridge.core import CmdFilter, Pacer, odom_twist, quat_ros, rotation, stamp  # noqa: E402


def test_stamp_rounds_and_carries():
    assert stamp(1.5) == (1, 500_000_000)
    assert stamp(0.002 * 3) == (0, 6_000_000)            # 0.006000000000000001 in floating point
    assert stamp(2.9999999999) == (3, 0)


def test_quaternion_order():
    q = np.array([math.cos(0.3), 0, 0, math.sin(0.3)])   # w x y z, yaw 0.6 rad
    assert quat_ros(q) == (0.0, 0.0, math.sin(0.3), math.cos(0.3))
    assert abs(math.atan2(rotation(q)[1, 0], rotation(q)[0, 0]) - 0.6) < 1e-12


def test_odom_twist_in_child_frame():
    qpos = np.r_[0, 0, 0.3, math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4), np.zeros(12)]   # yawed 90 deg
    v_b, _ = odom_twist(qpos, np.r_[0.0, 1.0, 0.0, np.zeros(15)])                              # moving +y in the world
    assert np.allclose(v_b, [1, 0, 0])                                                         # = forward in the body


def test_cmd_filter_watchdog_and_reject():
    f = CmdFilter()
    assert not f.set((float('nan'), 0, 0), 0.0)
    f.set((0.2, 0, 0), 0.0)
    u = [f(t, 0.004)[0] for t in np.arange(0, 1.0, 0.004)]
    assert abs(max(u) - 0.2) < 1e-12 and u[-1] == 0.0


def test_pacer_absolute_schedule():
    clk = [0.0]
    pc = Pacer(0.004, 1.0, clock=lambda: clk[0], sleep=lambda s: clk.__setitem__(0, clk[0] + s))
    for _ in range(1000):
        pc.wait(); clk[0] += 0.0011                      # sleep error does not accumulate: wall = k * period
    assert abs(clk[0] - (999 * 0.004 + 0.0011)) < 1e-9 and pc.overruns == 0

"""estimation.launch.py with one change: lidar_odom.py solves yaw from the scans (fix_yaw false) instead of taking it from the
integrated gyro. Same arguments, nodes and EKF; the EKF still fuses /lidar_odom x, y, yaw and the IMU yaw rate.
    ros2 launch tasks/s08_feedback-movement/launch/estimation_scan_yaw.launch.py
Used by run.py for task 8.11 (README, "What changed and why")."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory as share

_spec = importlib.util.spec_from_file_location('estimation', os.path.join(share('go2_nav_sim'), 'launch/estimation.launch.py'))
E = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(E)
_overrides = E.overrides


def overrides(*args):
    odom, ekf = _overrides(*args)
    return {**odom, 'fix_yaw': False}, ekf


E.overrides = overrides            # nodes() looks overrides up in its module at launch time
generate_launch_description = E.generate_launch_description

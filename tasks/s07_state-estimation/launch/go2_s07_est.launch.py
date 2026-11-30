"""src/go2_nav_sim/launch/estimation.launch.py unchanged, with every node in it reading /imu/avg (the 10 ms means of the 1 kHz
IMU, go2_s07_sim.launch.py) where it read /imu/data: lidar_odom.py's yaw prediction and the EKF's yaw rate. Arguments pass through."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap


def generate_launch_description():
    est = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('go2_nav_sim'), 'launch/estimation.launch.py')))
    return LaunchDescription([GroupAction([SetRemap(src='/imu/data', dst='/imu/avg'), est])])

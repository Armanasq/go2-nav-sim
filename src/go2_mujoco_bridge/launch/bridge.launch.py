"""ros2 launch go2_mujoco_bridge bridge.launch.py [lifecycle:=true] [rtf:=1.0]
Starts the bridge with config/bridge.yaml. The bridge is the clock source and keeps use_sim_time false; every other node in
this graph should run with use_sim_time:=true. Needs PYTHONPATH with the module venv's site-packages (mujoco) and
GO2_MODULES_DIR=<repo>/modules (modules/m18_ros2/README.md, Experiment)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('go2_mujoco_bridge'), 'config', 'bridge.yaml')
    lc, rtf = LaunchConfiguration('lifecycle'), LaunchConfiguration('rtf')
    params = [cfg, {'rtf': rtf, 'use_sim_time': False}]
    return LaunchDescription([
        DeclareLaunchArgument('lifecycle', default_value='false'),
        DeclareLaunchArgument('rtf', default_value='1.0'),
        Node(package='go2_mujoco_bridge', executable='bridge', name='mujoco_bridge', output='screen', parameters=params,
             condition=UnlessCondition(lc)),
        LifecycleNode(package='go2_mujoco_bridge', executable='bridge_lifecycle', name='mujoco_bridge', namespace='',
                      output='screen', parameters=params, condition=IfCondition(lc)),
    ])

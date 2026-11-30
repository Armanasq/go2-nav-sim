"""The standard stack of sim.launch.py (CHAMP bring-up, Gazebo, trunk_tf, optional gt_odom) on a description given as a file.
    ros2 launch tasks/s01_import-and-inspect/launch/sim_effort.launch.py world:=$PWD/tasks/s01_import-and-inspect/worlds/empty.world
run.py 1.10 writes the default description, urdf/go2_nav_effort.urdf: go2_nav.xacro expanded with sim.launch.py's start
pose, plus one <state_interface name="effort"/> per joint, so /joint_states carries effort.
ponytail: the node list mirrors src/go2_nav_sim/launch/sim.launch.py, which hard-codes its xacro; if that file changes, copy
the change here (tests/test_stage_files.py checks the launch arguments still match)."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_spec = importlib.util.spec_from_file_location('sim', os.path.join(share('go2_nav_sim'), 'launch/sim.launch.py'))
S = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(S)                     # START_X, START_Y, BASE_TF, FOOT_RADIUS from the stack itself


def generate_launch_description():
    me, cfg = share('go2_nav_sim'), share('go2_config')
    desc = LaunchConfiguration('description')
    sim_time = {'use_sim_time': True}
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('champ_bringup'), 'launch/bringup.launch.py')),
        launch_arguments={
            'description_path': desc,
            'joints_map_path': os.path.join(cfg, 'config/joints/joints.yaml'),
            'links_map_path': os.path.join(cfg, 'config/links/links.yaml'),
            'gait_config_path': os.path.join(cfg, 'config/gait/gait.yaml'),
            'use_sim_time': 'true', 'robot_name': 'go2', 'gazebo': 'true', 'lite': 'false', 'rviz': 'false',
            'joint_controller_topic': 'joint_group_effort_controller/joint_trajectory',
            'hardware_connected': 'false', 'publish_foot_contacts': 'false', 'close_loop_odom': 'true',
            'gt_odom': 'true',
        }.items())
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('champ_gazebo'), 'launch/gazebo.launch.py')),
        launch_arguments={
            'use_sim_time': 'true', 'robot_name': 'go2', 'lite': 'false', 'description_path': desc,
            'world': LaunchConfiguration('world'), 'headless': LaunchConfiguration('headless'),
            'world_init_x': str(S.START_X), 'world_init_y': str(S.START_Y), 'world_init_z': '0.275', 'world_init_heading': '0.0',
        }.items())
    legs = IfCondition(PythonExpression(["'", LaunchConfiguration('base_tf'), "' == 'legs'"]))
    mute_champ = SetRemap(src='base_to_footprint_ekf:base_to_footprint_pose', dst='base_to_footprint_pose_unused', condition=legs)
    return LaunchDescription([
        DeclareLaunchArgument('description', default_value=os.path.join(HERE, 'urdf/go2_nav_effort.urdf'),
                              description='expanded URDF (run.py 1.10 writes the default)'),
        DeclareLaunchArgument('base_tf', default_value=S.BASE_TF),
        DeclareLaunchArgument('world', default_value=os.path.join(me, 'worlds/arena.world')),
        DeclareLaunchArgument('headless', default_value='True'),
        GroupAction([mute_champ, bringup]), gazebo,
        DeclareLaunchArgument('foot_radius', default_value=S.FOOT_RADIUS),
        Node(package='go2_nav_sim', executable='trunk_tf.py', output='screen', condition=legs,
             parameters=[sim_time, {'foot_radius': ParameterValue(LaunchConfiguration('foot_radius'), value_type=float)}]),
        DeclareLaunchArgument('odom', default_value='lidar'),
        Node(package='go2_nav_sim', executable='gt_odom.py', parameters=[sim_time], output='screen',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('odom'), "' == 'gt'"]))),
    ])

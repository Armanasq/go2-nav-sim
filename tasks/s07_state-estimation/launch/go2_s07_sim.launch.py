"""Stage 7 copy of src/go2_nav_sim/launch/sim.launch.py with two changes: the robot is urdf/go2_s07.xacro (the same Go2
plus a 1 kHz IMU on /imu_fast/data) and imu_avg.py publishes its 10 ms means on /imu/avg. Everything else is the
original, including /imu/data at 100 Hz.
Gazebo-classic arena + Go2 (CHAMP gait controller) + sensors + ground-truth odom. Start pose = marker A, heading +x.
base_tf selects the publisher of base_footprint -> base_link: 'legs' = trunk_tf.py (IMU roll/pitch, height from the feet),
'champ' = CHAMP's base_to_footprint_ekf, a constant (0, 0, 0.426) here because no foot contacts are published.
estimation.launch.py has the same argument for its height bands; give both the same value."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

STAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
START_X, START_Y = -4.5, -3.5          # == make_arena.A
BASE_TF = 'legs'                        # == estimation.launch.py BASE_TF; 'legs' chosen from 6+6 missions (research/stack-improvements.md)
FOOT_RADIUS = '0.02'                    # trunk_tf.py foot_radius [m]. 0.008 zeroes the 1.2 cm height error but was not better in 3+3 missions


def generate_launch_description():
    me, cfg = share('go2_nav_sim'), share('go2_config')
    xacro = f"{os.path.join(STAGE, 'urdf/go2_s07.xacro')} start_x:={START_X} start_y:={START_Y}"   # changed
    sim_time = {'use_sim_time': True}
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('champ_bringup'), 'launch/bringup.launch.py')),
        launch_arguments={
            'description_path': xacro,
            'joints_map_path': os.path.join(cfg, 'config/joints/joints.yaml'),
            'links_map_path': os.path.join(cfg, 'config/links/links.yaml'),
            'gait_config_path': os.path.join(cfg, 'config/gait/gait.yaml'),
            'use_sim_time': 'true', 'robot_name': 'go2', 'gazebo': 'true', 'lite': 'false', 'rviz': 'false',
            'joint_controller_topic': 'joint_group_effort_controller/joint_trajectory',
            'hardware_connected': 'false', 'publish_foot_contacts': 'false', 'close_loop_odom': 'true',
            'gt_odom': 'true',                       # patched arg: skip leg-odometry EKF, gt_odom node owns odom->base_footprint
        }.items())
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('champ_gazebo'), 'launch/gazebo.launch.py')),
        launch_arguments={
            'use_sim_time': 'true', 'robot_name': 'go2', 'lite': 'false', 'description_path': xacro,
            'world': LaunchConfiguration('world'), 'headless': LaunchConfiguration('headless'),
            'world_init_x': str(START_X), 'world_init_y': str(START_Y), 'world_init_z': '0.275', 'world_init_heading': '0.0',
        }.items())
    legs = IfCondition(PythonExpression(["'", LaunchConfiguration('base_tf'), "' == 'legs'"]))
    # node-targeted remap: only CHAMP's base_to_footprint_ekf loses its input, so it never initialises and never publishes TF
    mute_champ = SetRemap(src='base_to_footprint_ekf:base_to_footprint_pose', dst='base_to_footprint_pose_unused', condition=legs)
    return LaunchDescription([
        DeclareLaunchArgument('base_tf', default_value=BASE_TF, description="base_footprint->base_link: 'legs' (trunk_tf.py) or 'champ' (constant)"),
        DeclareLaunchArgument('world', default_value=os.path.join(me, 'worlds/arena.world'), description='Gazebo world file'),
        DeclareLaunchArgument('headless', default_value='True', description='True = no gzclient window'),
        GroupAction([mute_champ, bringup]), gazebo,
        # Gazebo's foot spheres (r = 0.02 m) sink 12 mm into the floor until the calf's collision box carries the trunk, so the
        # foot centre sits 0.8 cm above the floor, not 2.0 cm (research/stack-improvements.md, "Where the 1.2 cm comes from").
        DeclareLaunchArgument('foot_radius', default_value=FOOT_RADIUS, description='height of a foot centre above the floor, m (trunk_tf.py)'),
        Node(package='go2_nav_sim', executable='trunk_tf.py', output='screen', condition=legs,
             parameters=[sim_time, {'foot_radius': ParameterValue(LaunchConfiguration('foot_radius'), value_type=float)}]),
        DeclareLaunchArgument('odom', default_value='lidar', description="odom->base_footprint source: 'lidar' (estimation.launch.py) or 'gt' (simulator ground truth)"),
        Node(package='go2_nav_sim', executable='gt_odom.py', parameters=[sim_time], output='screen',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('odom'), "' == 'gt'"]))),
        ExecuteProcess(cmd=['/usr/bin/python3', os.path.join(STAGE, 'imu_avg.py'), '--ros-args', '-p', 'use_sim_time:=true'],
                       output='screen'),                                                             # added
    ])

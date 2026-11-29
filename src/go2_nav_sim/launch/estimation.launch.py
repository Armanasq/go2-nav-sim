"""Perception + state estimation: 3D cloud -> /scan, planar lidar(-inertial) odometry -> EKF -> odom TF. Robot/sim agnostic.
base_tf must match sim.launch.py: the height bands are in base_footprint, which is on the floor with 'legs' and 0.209 m under it
with 'champ'. gyro_bias / gyro_bias_inject go to lidar_odom.py; when either is set the EKF reads its /imu/corrected.
ekf_yaw:=lidar (default) has the EKF fuse the lidar odometry's yaw as well, so the heading of /odom is the one its x, y track
was built with; ekf_yaw:=imu restores the old setup (yaw from the IMU rate only)."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

BASE_TF = 'legs'                        # == sim.launch.py BASE_TF
EKF_YAW = 'lidar'                       # 'imu': EKF heading 4.4 deg RMSE, AMCL 11.0 cm; 'lidar': 0.82 deg, 6.9 cm (9 missions each, stack-improvements.md)
GYRO_BIAS = 'false'                     # off: no gain over 3+3 missions; Gazebo's gyro offset standing (1.6e-4 to 1.3e-3 rad/s) is not the one while walking (1.0-2.4e-4), so a bias learned standing over-corrects (stack-improvements.md)
# Same bands above the real floor in both modes: CHAMP's base_footprint is 0.426 - 0.217 = 0.209 m below the floor.
BANDS = {'legs': dict(scan=(0.09, 0.69), odom=(0.09, 0.79)), 'champ': dict(scan=(0.30, 0.90), odom=(0.30, 1.0))}


def overrides(ekf_yaw, gyro_bias, inject):
    """Parameters that the launch arguments change: (lidar_odom, EKF), on top of ekf.yaml and the node defaults."""
    odom = {'gyro_bias_estimation': gyro_bias, 'gyro_bias_inject': inject}
    ekf = {'imu0': 'imu/corrected'} if (gyro_bias or inject) else {}
    if ekf_yaw == 'imu':                                           # x, y from the lidar odometry, yaw only from the IMU rate
        odom['yaw_variance'] = 1e3                                 # published but too loose to matter
        ekf['odom0_config'] = [True, True] + [False] * 13
    return odom, ekf


def nodes(context):
    cfg = os.path.join(share('go2_nav_sim'), 'config')
    arg = lambda n: LaunchConfiguration(n).perform(context)
    sim = {'use_sim_time': arg('use_sim_time') == 'true'}           # listed after a YAML file, so it overrides the file's value
    band = BANDS[arg('base_tf')]
    odom, ekf = overrides(arg('ekf_yaw'), arg('gyro_bias') == 'true', float(arg('gyro_bias_inject')))
    odom.update(min_height=band['odom'][0], max_height=band['odom'][1])
    return [
        Node(package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node', name='pointcloud_to_laserscan',
             parameters=[os.path.join(cfg, 'scan.yaml'), sim, {'min_height': band['scan'][0], 'max_height': band['scan'][1]}],
             remappings=[('cloud_in', '/lidar/points'), ('scan', '/scan')]),
        Node(package='go2_nav_sim', executable='lidar_odom.py', name='lidar_odom', parameters=[sim, odom], output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='odom_ekf',
             parameters=[os.path.join(cfg, 'ekf.yaml'), sim, ekf], remappings=[('odometry/filtered', '/odom')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='take time from /clock (Gazebo or a bag)'),
        DeclareLaunchArgument('base_tf', default_value=BASE_TF, description="'legs' or 'champ', as in sim.launch.py"),
        DeclareLaunchArgument('ekf_yaw', default_value=EKF_YAW, description="'lidar': the EKF fuses the lidar odometry's yaw too; 'imu': yaw from the IMU rate only"),
        DeclareLaunchArgument('gyro_bias', default_value=GYRO_BIAS, description='estimate the z-gyro bias while still (lidar_odom.py)'),
        DeclareLaunchArgument('gyro_bias_inject', default_value='0.0', description='rad/s added to the measured z rate (experiments only)'),
        OpaqueFunction(function=nodes),
    ])

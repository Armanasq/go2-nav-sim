"""ros2 launch go2_mujoco_bridge ros2_control.launch.py
controller_manager (ros2_control_node) with the Go2BridgeSystem hardware interface (urdf/go2_ros2_control.urdf) and
leg_controller (joint_trajectory_controller, position commands on the 12 joints, config/controllers.yaml), loaded and
configured but left INACTIVE by the spawner. Start the bridge first; the hardware activates only when /joint_states arrives.
The bridge applies the commands only while an /execute_skill goal 'manual' owns the actuators, so: send the manual goal,
then activate leg_controller (controller_manager/switch_controller), so that it starts holding the posture the robot has
now, not the one it had at launch (modules/m18_ros2, Skills over ROS 2)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('go2_mujoco_bridge')
    with open(os.path.join(share, 'urdf', 'go2_ros2_control.urdf')) as f:
        urdf = f.read()
    ctl = os.path.join(share, 'config', 'controllers.yaml')
    return LaunchDescription([
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[{'robot_description': urdf}, ctl]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['leg_controller', '--controller-manager', '/controller_manager', '--inactive']),
    ])

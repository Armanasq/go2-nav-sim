"""Nav2 + AMCL on a chosen map, with every Nav2 velocity output sent through project 2's safety node before it reaches CHAMP.
Start the simulator and estimation with scripts/up.sh, stop its Nav2 with scripts/stop.sh nav, then
  ros2 launch projects/p10_autonomous-patrol/capstone.launch.py [map:=projects/p07_build-a-map/maps/arena_slam.yaml] [a_max:='[0.8, 0.5, 1.0]'] [delay:=0.4]
Chain:  controller_server -> cmd_vel_nav -> velocity_smoother --+
                                         behavior_server --------+--> nav/cmd_vel --> safety_node.py (p02) --> cmd_vel (CHAMP)
nav.launch.py is included unchanged. delay:=D > 0 (experiment only) puts delay_node.py between nav/cmd_vel and the safety node."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import SetRemap

HERE = os.path.dirname(os.path.abspath(__file__))
SAFETY = os.path.join(os.path.dirname(HERE), 'p02_teleop-and-safety/safety_node.py')
DELAY = os.path.join(HERE, 'delay_node.py')
ARENA = os.path.join(share('go2_nav_sim'), 'maps/arena_fine.yaml')


def generate_launch_description():
    delayed = PythonExpression([LaunchConfiguration('delay'), ' > 0'])
    safety_in = PythonExpression(["'nav/cmd_vel_delayed' if ", LaunchConfiguration('delay'), " > 0 else 'nav/cmd_vel'"])
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=ARENA, description='map for AMCL and Nav2'),
        DeclareLaunchArgument('a_max', default_value='[0.5, 0.5, 1.0]', description="safety node acceleration limits (p02's defaults)"),
        DeclareLaunchArgument('delay', default_value='0.0', description='experiment only: extra delay (s) before the safety node'),
        # A SetRemap comes before each node's own remaps and ROS uses the first rule that matches, so the smoother's output
        # (cmd_vel_smoothed, which nav2_bringup remaps to cmd_vel) and behavior_server's cmd_vel (spin, back up, wait) both land
        # on nav/cmd_vel. controller_server already publishes cmd_vel_nav, the smoother's input, and is left alone.
        GroupAction([
            SetRemap('cmd_vel_smoothed', 'nav/cmd_vel'),
            SetRemap('behavior_server:cmd_vel', 'nav/cmd_vel'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share('go2_nav_sim'), 'launch/nav.launch.py')),
                                     launch_arguments={'map': LaunchConfiguration('map')}.items()),
        ]),
        # project 2's node with its own defaults (v_max 0.3/0.25/0.5, dead-man 0.6 s, 20 Hz); only its input moves
        ExecuteProcess(cmd=['python3', SAFETY, '--ros-args', '-r', ['teleop/cmd_vel:=', safety_in], '-p', ['a_max:=', LaunchConfiguration('a_max')]],
                       output='screen'),
        ExecuteProcess(cmd=['python3', DELAY, '--ros-args', '-p', ['delay:=', LaunchConfiguration('delay')]], output='screen',
                       condition=IfCondition(delayed)),
    ])

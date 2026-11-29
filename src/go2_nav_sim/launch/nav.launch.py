"""Nav2 + AMCL on the arena map (the map is a launch argument), plus a passive slam_toolbox that builds its own map on /slam/map.
Needs sim.launch.py and estimation.launch.py (odom->base_footprint, /scan).
amcl_half_cell:=true gives AMCL its own copy of the map, moved by half a cell (half_cell_map.py says why), on /amcl_map; the
costmaps keep /map."""
import os, tempfile
import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

AMCL_HALF_CELL = 'false'                # research/stack-improvements.md, "AMCL on its own half-cell map"


def amcl_on_own_map(params):
    """The Nav2 parameter mapping with AMCL subscribed to /amcl_map instead of /map; nothing else changes."""
    p = yaml.safe_load(yaml.safe_dump(params))
    p['amcl']['ros__parameters']['map_topic'] = 'amcl_map'
    return p


def nav(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    params, extra = arg('params_file'), []
    if arg('amcl_half_cell') == 'true':
        f = tempfile.NamedTemporaryFile('w', prefix='nav2_params_amcl_map_', suffix='.yaml', delete=False)
        yaml.safe_dump(amcl_on_own_map(yaml.safe_load(open(params))), f); f.close(); params = f.name
        extra = [Node(package='go2_nav_sim', executable='half_cell_map.py', output='screen',
                      parameters=[{'use_sim_time': arg('use_sim_time') == 'true'}])]
    return extra + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('nav2_bringup'), 'launch/bringup_launch.py')),
        launch_arguments={'map': arg('map'), 'params_file': params, 'use_sim_time': arg('use_sim_time'),
                          'autostart': 'true', 'use_composition': 'False'}.items())]


def generate_launch_description():
    me = share('go2_nav_sim')
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(me, 'maps/arena_xfine.yaml'),    # 1.25 cm: make_arena.py says why
                              description='map for AMCL / Nav2'),
        DeclareLaunchArgument('mapper', default_value='true', description='run the passive mapper on /slam/map'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(me, 'config/nav2_params.yaml'),
                              description='Nav2 + AMCL parameter file'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='take time from /clock (Gazebo or a bag)'),
        DeclareLaunchArgument('amcl_half_cell', default_value=AMCL_HALF_CELL,
                              description='true: AMCL reads /amcl_map, /map moved by half a cell (half_cell_map.py)'),
        OpaqueFunction(function=nav),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
             parameters=[os.path.join(me, 'config/slam.yaml'), {'use_sim_time': use_sim_time}],
             remappings=[('/map', '/slam/map'), ('/map_metadata', '/slam/map_metadata')],
             condition=IfCondition(LaunchConfiguration('mapper'))),
    ])

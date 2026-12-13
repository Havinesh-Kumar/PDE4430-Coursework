"""Start Nav2 (map server, AMCL localisation, planner, controller) for the bay robot.

The static map comes from maps/assessment_bay_static.yaml. Settings are the
installed Nav2 defaults with config/nav2_overrides.yaml merged on top. Nav2
publishes plain Twist commands; cmd_vel_relay turns them into the
TwistStamped that diff_drive_controller expects.

Run (simulation must already be running):
    ros2 launch bay_bot_bringup nav.launch.py
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def merge(base, override):
    """Recursively merge override into base; '_replace: true' swaps a whole block."""
    for key, value in override.items():
        if isinstance(value, dict):
            if value.pop('_replace', False):
                base[key] = value
            else:
                merge(base.setdefault(key, {}), value)
        else:
            base[key] = value
    return base


def make_params_file(odom_topic):
    """Write the merged Nav2 parameter file and return its path."""
    nav2_share = get_package_share_directory('nav2_bringup')
    own_share = get_package_share_directory('bay_bot_bringup')
    with open(os.path.join(nav2_share, 'params', 'nav2_params.yaml')) as f:
        params = yaml.safe_load(f)
    with open(os.path.join(own_share, 'config', 'nav2_overrides.yaml')) as f:
        text = f.read().replace('ODOM_TOPIC', odom_topic)
    merge(params, yaml.safe_load(text))
    path = os.path.join(tempfile.gettempdir(), 'bay_bot_nav2_params.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(params, f)
    return path


def generate_launch_description():
    """Build the launch description."""
    own_share = get_package_share_directory('bay_bot_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')
    odom_topic = '/diff_drive_controller/odom'
    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=os.path.join(
                own_share, 'maps', 'assessment_bay_static.yaml'),
            description='map yaml file'),
        Node(package='bay_bot_control', executable='cmd_vel_relay',
             name='cmd_vel_relay', output='screen',
             parameters=[{'use_sim_time': True}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': make_params_file(odom_topic),
                'use_sim_time': 'true',
                'autostart': 'true',
                'use_composition': 'False',
            }.items()),
    ])

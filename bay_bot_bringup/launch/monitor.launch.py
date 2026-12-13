"""Open RViz with the saved monitor layout: robot model, lidar scan and camera image.

Run alongside the simulation (scripts/run_sim.sh). Uses simulation time.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('bay_bot_bringup'), 'rviz', 'monitor.rviz')
    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_monitor',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])

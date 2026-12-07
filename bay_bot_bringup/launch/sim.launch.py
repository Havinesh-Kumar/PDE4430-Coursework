"""Start the assessment_bay world and spawn bay_bot on the start pad.

Order of events:
  world starts -> robot_state_publisher + sensor bridge start
  -> (after spawn_delay) robot spawned on the pad
  -> joint_state_broadcaster loaded -> diff_drive_controller loaded
World arguments (render_engine, spawn_objects, layout, seed, headless)
are passed straight through to assessment_bay.launch.py.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory('bay_bot_description')
    bringup_pkg = get_package_share_directory('bay_bot_bringup')
    world_pkg = get_package_share_directory('assessment_bay')

    xacro_file = os.path.join(desc_pkg, 'urdf', 'robot.urdf.xacro')
    controllers_file = os.path.join(bringup_pkg, 'config', 'controllers.yaml')

    # --- Arguments forwarded to the world -------------------------------
    world_args = {'render_engine': 'ogre', 'spawn_objects': 'true',
                  'layout': 'fixed', 'seed': '-1', 'headless': 'false'}
    declared = [DeclareLaunchArgument(k, default_value=v)
                for k, v in world_args.items()]
    declared.append(DeclareLaunchArgument('spawn_delay', default_value='8.0'))

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(world_pkg, 'launch', 'assessment_bay.launch.py')),
        launch_arguments={k: LaunchConfiguration(k) for k in world_args}.items())

    # --- Robot description (controllers path is injected as a xacro arg) --
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' controllers_file:=', controllers_file]),
        value_type=str)

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description,
                            'use_sim_time': True}])

    # --- Spawn on the start pad, facing the bay (+y) --------------------
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'bay_bot',
                            '-x', '0.0', '-y', '-2.676', '-z', '0.02',
                            '-Y', '1.5708'])
    delayed_spawn = TimerAction(period=LaunchConfiguration('spawn_delay'),
                                actions=[spawn])

    # --- Gazebo <-> ROS bridge: clock and sensors -----------------------
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  output='screen',
                  parameters=[{'use_sim_time': True}],
                  arguments=[
                      '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                      '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                      '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                      '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                  ])

    # --- Controllers, started one after another -------------------------
    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    output='screen',
                    arguments=[name, '--controller-manager', '/controller_manager',
                               '--controller-manager-timeout', '60'])

    jsb = spawner('joint_state_broadcaster')
    ddc = spawner('diff_drive_controller')
    arm = spawner('arm_controller')

    after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn, on_exit=[jsb]))
    after_ddc = RegisterEventHandler(
        OnProcessExit(target_action=ddc, on_exit=[arm]))
    after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=jsb, on_exit=[ddc]))

    return LaunchDescription(declared + [world, rsp, bridge, delayed_spawn,
                                         after_spawn, after_jsb, after_ddc])

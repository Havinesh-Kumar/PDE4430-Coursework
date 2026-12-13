#!/usr/bin/env bash
# Start the bay simulation in a VM where the lidar needs software rendering.
#  - Gazebo server (physics + lidar + camera): software GL (LIBGL_ALWAYS_SOFTWARE=1),
#    because the VM's accelerated driver (SVGA3D) returns a blind lidar scan.
#  - Gazebo window: normal accelerated rendering.
#  - Any simulation left over from an earlier run is killed first: a stale Gazebo
#    server keeps a second /controller_manager alive and the controller spawners fail.
# Extra arguments are passed to sim.launch.py (e.g. layout:=random seed:=3).
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -f ros2_control_node 2>/dev/null
pkill -9 -f parameter_bridge 2>/dev/null
pkill -9 -f robot_state_publisher 2>/dev/null
pkill -9 -f spawner 2>/dev/null
sleep 2

(sleep 20; exec gz sim -g --render-engine ogre) &
GUI_PID=$!
trap 'kill $GUI_PID 2>/dev/null' EXIT

LIBGL_ALWAYS_SOFTWARE=1 ros2 launch bay_bot_bringup sim.launch.py headless:=true "$@"

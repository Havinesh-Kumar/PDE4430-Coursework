#!/usr/bin/env bash
# Start the bay simulation in a VM where the lidar needs software rendering.
#  - Gazebo server (physics + lidar + camera): software GL (LIBGL_ALWAYS_SOFTWARE=1),
#    because the VM's accelerated driver (SVGA3D) returns a blind lidar scan.
#  - Gazebo window: normal accelerated rendering.
# Extra arguments are passed to sim.launch.py (e.g. layout:=random seed:=3).
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

(sleep 20; exec gz sim -g --render-engine ogre) &
GUI_PID=$!
trap 'kill $GUI_PID 2>/dev/null' EXIT

LIBGL_ALWAYS_SOFTWARE=1 ros2 launch bay_bot_bringup sim.launch.py headless:=true "$@"

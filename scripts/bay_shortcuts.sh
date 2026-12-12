#!/usr/bin/env bash
# Operator shortcuts for manual testing of the bay robot.
# Usage: source scripts/bay_shortcuts.sh
# Arm presets (command = [left, right] rad; positive = arms swing outward).
# Never use negative values: they form a wedge that squirts objects out.
_arm() { ros2 topic pub --once /arm_controller/commands std_msgs/msg/Float64MultiArray "{data: [$1, $1]}" > /dev/null; }
alias arms_fold='_arm 0.0'      # narrow: free driving, no object contact
alias arms_small='_arm 0.20'    # small sphere and cylinder (tip gap 0.24 m)
alias arms_cradle='_arm 0.78'   # large sphere (V-shaped cradle)
alias arms_funnel='_arm 1.05'   # wide open: approach or release without squeezing
# Teleop modes (TwistStamped to the diff_drive_controller).
alias teleop_move='ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -p speed:=0.15 -p turn:=0.8 -r cmd_vel:=/diff_drive_controller/cmd_vel'
alias teleop_push='ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -p speed:=0.08 -p turn:=0.15 -r cmd_vel:=/diff_drive_controller/cmd_vel'

#!/usr/bin/env bash
# Put the robot back on the start pad and the three objects at their fixed starting
# places without restarting Gazebo, so that trial runs can follow each other quickly.
#
# TEST HARNESS ONLY: this is not part of the robot's control. It uses Gazebo's own
# services to move models, and the robot never receives ground truth from it.
#
# Use: stop the delivery node's work (this script sends "stop"), run this script in a
# free terminal, then restart the bay checker so that it starts from a clean state.
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

echo "1/4 stop any delivery in progress"
ros2 topic pub --once /delivery/command std_msgs/msg/String "{data: 'stop'}" > /dev/null

echo "2/4 robot back on the start pad"
gz service -s /world/assessment_bay/set_pose --reqtype gz.msgs.Pose \
  --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "bay_bot" position: {x: 0.0 y: -2.676 z: 0.03} orientation: {x: 0.0 y: 0.0 z: 0.7071068 w: 0.7071068}'

echo "3/4 objects back at their fixed places"
ros2 launch assessment_bay spawn_objects.launch.py 2>&1 | grep -iE "spawn|remov|error" | tail -5

echo "4/4 tell the localisation where the robot is"
sleep 2
ros2 topic pub -t 3 -r 2 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: -2.6, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.7071068, w: 0.7071068}}, covariance: [0.05, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.05]}}" > /dev/null
echo "done: check Gazebo, then restart the bay checker"

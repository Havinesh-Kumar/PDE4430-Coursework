# Trial log (manual teleoperation)

| Date | Object | Arm preset | Mode | Outcome | Notes |
|------|--------|-----------|------|---------|-------|
| 12 Dec | Large sphere | cradle 0.78 | teleop | Reached bay mouth in one diagonal push; then coasted away from the robot | Ball keeps rolling after the robot stops (no rolling friction) |
| 12 Dec | Large sphere | cradle 0.78 | teleop | Escaped the arms when turning in place at 0.8 rad/s | Fix: fold arms to reposition, straight pushes only, slow turn rate while touching |
| 13 Dec | Large sphere, cylinder, small sphere | cradle 0.78 / small 0.20 | teleop | bay_checker: 3/3 in bay | Evidence: images/teleop_3of3_gazebo.png and images/teleop_3of3_checker.png |

TODO: repeat as clean timed runs and record corrections or repositioning moves per object.

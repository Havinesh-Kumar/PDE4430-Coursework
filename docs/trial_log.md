# Trial log (manual teleoperation)

| Date | Object | Arm preset | Mode | Outcome | Notes |
|------|--------|-----------|------|---------|-------|
| 12 Dec | Large sphere | cradle 0.78 | teleop | Reached bay mouth in one diagonal push; then coasted away from the robot | Ball keeps rolling after the robot stops (no rolling friction) |
| 12 Dec | Large sphere | cradle 0.78 | teleop | Escaped the arms when turning in place at 0.8 rad/s | Fix: fold arms to reposition, straight pushes only, slow turn rate while touching |
| 13 Dec | Large sphere, cylinder, small sphere | cradle 0.78 / small 0.20 | teleop | bay_checker: 3/3 in bay | Evidence: images/teleop_3of3_gazebo.png and images/teleop_3of3_checker.png |

TODO: repeat as clean timed runs and record corrections or repositioning moves per object.

## 13 Dec (later) - teleop with bay_teleop node

- Result: 3/3 in bay (large_sphere, small_sphere, cylinder), checked with bay_checker.
- Large sphere was the hard object. It escapes the arms whenever the robot turns while
  touching it. Working method: line up robot, sphere and bay opening before contact,
  fold arms while repositioning, cradle just before contact, push in PUSH mode with
  forward only, stop at the opening and let the sphere roll in. The bay walls then
  bounce it deeper into the bay.
- The cylinder needs an L-shaped route (south of the bay opening first, then north),
  because it starts beside the bay's west wall.
- Problem found: a leftover Gazebo server from an earlier run registered a second
  /controller_manager, so the controller spawners died and the robot did not move.
  Fixed in scripts/run_sim.sh (kills stale processes first).
- TODO: timed runs with correction counts for each object.

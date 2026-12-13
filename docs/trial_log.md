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

## 13 Dec (afternoon) - perception validation

Detector (`object_detector`) checked live against known world geometry from the start pad:

- yellow_strip: bearing about 0.0 rad, range null (camera only, lidar cannot see the strip) - OK
- small_sphere: bearing +0.25 rad, range 2.44 m (expected about 2.5 m) - OK
- cylinder: bearing -0.43 rad (matches geometry), range 4.04 m (expected about 5.7 m) - lidar ray hit a nearer pillar
- large_sphere: not detected from the start pad because a grey pillar sits on the line of sight - camera occlusion

Limitations to document: bearing comes from the camera and is reliable; range comes from the lidar ray at that bearing
and can be too short when another obstacle is in the line of sight. Autonomy must re-detect while approaching and
reposition when an object is occluded.

## 13 Dec (afternoon) - semi-autonomous search and approach (bay_autonomy)

Command: `ros2 topic pub --once /autonomy/command std_msgs/msg/String "{data: 'approach <name>'}"`

| Target | Search time | Approach time | Result |
|---|---|---|---|
| small_sphere | 0.4 s (already visible) | 18.5 s | ARRIVED at hand-over distance, sphere undisturbed |
| large_sphere | 11.7 s (turned to find it) | 31.3 s | ARRIVED at hand-over distance, sphere undisturbed |

Unit-tested only (not yet run live): give-up after 40 s when the target is hidden, abort with BLOCKED when
something is within 0.35 m in front, stop on stale lidar data, re-search when the target is lost.

Known limitation: the approach steers straight at the target and does not plan around pillars; a pillar in the way
triggers the BLOCKED stop instead of a detour.

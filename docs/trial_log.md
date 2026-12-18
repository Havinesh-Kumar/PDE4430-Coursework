# Trial log

| Date | Object | Arm preset | Mode | Outcome | Notes |
|------|--------|-----------|------|---------|-------|
| 12 Dec | Large sphere | cradle 0.78 | teleop | Reached bay mouth in one diagonal push; then coasted away from the robot | Ball keeps rolling after the robot stops (no rolling friction) |
| 12 Dec | Large sphere | cradle 0.78 | teleop | Escaped the arms when turning in place at 0.8 rad/s | Fix: fold arms to reposition, straight pushes only, slow turn rate while touching |
| 13 Dec | Large sphere, cylinder, small sphere | cradle 0.78 / small 0.20 | teleop | bay_checker: 3/3 in bay | Evidence: images/teleop_3of3_gazebo.png and images/teleop_3of3_checker.png |

Follow-up: repeated as full autonomous runs with the corrections counted, see "Autonomous delivery trials" below.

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
- Follow-up: autonomous runs with correction counts are logged below.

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

## 14-15 Dec - delivery node development (bay_deliver)

Results from the delivery node's own log files.

| Date | Test | Result |
|---|---|---|
| 14 Dec 12:26 | small_sphere alone | FAILED: could not reach the staging pose |
| 14 Dec 12:33 | small_sphere alone | FAILED: no push line, no room to stage behind the object |
| 14 Dec 14:29 | small_sphere alone | FAILED: no push line, line passes 0.00 m from an obstacle |
| 14 Dec 17:22-17:40 | large_sphere, small_sphere, cylinder one at a time | Each pushed, with re-pushes after CHECK |
| 15 Dec 13:28 | first `deliver all` | All three FAILED: large_sphere not found, cylinder and small_sphere could not reach the staging pose |
| 15 Dec 13:45 | cylinder + small_sphere | Both DONE, one re-push each |

## 15-17 Dec - autonomous delivery trials (`deliver all`)

Fixed layout, robot on the start pad, one `deliver all` command, no help from the operator.
Checked with bay_checker (ground truth, testing only). A re-push is counted every time the robot's
own CHECK found the object short of the bay and went back to push it again (`CHECK -> STAGE` in the log).

| Run | Date | large_sphere | cylinder | small_sphere | Re-pushes | Notes |
|---|---|---|---|---|---|---|
| 1 | 15 Dec | DONE | DONE | DONE | 3 (one each) | Large sphere held against the back wall. Evidence: images/run1_three_in_bay_gazebo.png |
| 2 | 15 Dec | DONE | DONE | DONE | 2 (large, cylinder) | Large sphere held against the back wall |
| 3 | 16-17 Dec | - | - | - | - | No log kept |
| 4 | 17 Dec | FAILED | stopped | stopped | 1 (large) | Large sphere entered the bay, was held against the back wall and rolled out beside the opening to (0.65, 2.62). CHECK saw it and stopped: "no push line, object is beside or behind the bay opening". Run stopped by the operator |
| 5 | 17 Dec | DONE | DONE | DONE | 2 (large, cylinder) | Large sphere held against the back wall. Evidence: images/run5_*.png |
| 6 | 17 Dec | DONE | DONE | DONE | 1 (cylinder) | Holding turned off (secure_rolling false). Recorded for the demo video. Cylinder first stopped at (-0.40, 1.18); re-planned and pushed in. Evidence: images/run6_*.png |

Conclusions:
- 3/3 with one command in runs 1, 2, 5 and 6.
- Corrections went down as the code improved: 3, 2, 2, 1 re-pushes.
- The only logged failure after 15 Dec came from holding a ball against the back wall (run 4), so holding is off by
  default since 17 Dec. With it off, run 6 needed only one correction.
- Run 6 took about 14 minutes of wall-clock time with Gazebo at about 45-50 % real-time in the VM.


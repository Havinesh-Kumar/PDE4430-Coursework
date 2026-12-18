# PDE4430 Mobile Robotics Coursework: Autonomous Bay Delivery Robot

A small differential-drive robot (`bay_bot`) with two hinged front arms that delivers objects into the loading
bay of the `assessment_bay` world. It moves each object by pushing it, never by attaching or teleporting it.
The three objects are:

1. **Large sphere**: blue ball, radius 0.30 m
2. **Small sphere**: red ball, radius 0.10 m
3. **Cylinder**: green upright cylinder, radius 0.10 m

One command, `deliver all`, makes the robot find, push and check all three objects on its own. It only uses its
own sensors (lidar, camera and wheel odometry) and never reads the object positions from Gazebo.

Built with ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04 (virtual machine), with all nodes in Python.

## Demo video

[![Demo video](https://img.youtube.com/vi/_yO7rA0LBYk/hqdefault.jpg)](https://youtu.be/_yO7rA0LBYk)

**Watch on YouTube: https://youtu.be/_yO7rA0LBYk**

The same video is in this repository: [video/PDE4430_demo_video.mp4](video/PDE4430_demo_video.mp4) (4:46).
It covers the robot model, then one complete `deliver all` run (run 6 in the [results](#results)) with all three
objects delivered from a single command.

## GitHub repository link

https://github.com/Havinesh-Kumar/PDE4430-Coursework.git

---

## Contents

- [Screenshots](#screenshots)
- [Robot design](#robot-design)
- [Repository structure](#repository-structure)
- [Installation](#installation)
- [How to run](#how-to-run)
- [Teleoperation controls](#teleoperation-controls)
- [How I approached it](#how-i-approached-it)
- [How the system works](#how-the-system-works)
- [Techniques used and why](#techniques-used-and-why)
- [Safety checks](#safety-checks)
- [Development history](#development-history)
- [Results](#results)
- [Limitations and future work](#limitations-and-future-work)
- [External packages used and why](#external-packages-used-and-why)

---

## Screenshots

**All three objects in the bay** at the end of run 6 (large sphere, small sphere and cylinder behind the yellow strip):

![All three objects in the bay](docs/images/run6_three_in_bay_gazebo.png)

Frames from the same run. Each one shows the delivery node's log (top), Gazebo (left) and RViz with the map,
the costmaps, the lidar scan and the planned path (right).

**Driving to the staging pose with Nav2.** The robot has located the large sphere, and Nav2 takes it to the
point behind the sphere where the push will start:

![Nav2 to the staging pose](docs/images/run6_nav2_to_staging_pose.png)

**Large sphere: pushing in the cradle.** The arms at 0.78 rad form a V that holds the ball. The log shows the
distance left to the aim point and how far the robot is off the push line:

![Large sphere push](docs/images/run6_large_sphere_push.png)

**Cylinder: lining up on the push line** before driving into it:

![Cylinder align](docs/images/run6_cylinder_align.png)

**Cylinder: carried into the bay** with the arms almost closed (0.26 m left to the aim point inside the bay):

![Cylinder push](docs/images/run6_cylinder_push.png)

**Small sphere: located and staged.** After 8 sightings the robot plans the push line and Nav2 drives it to the
staging pose behind the ball:

![Small sphere staging](docs/images/run6_small_sphere_staging.png)

**Small sphere: narrow arms, pushing towards the opening:**

![Small sphere push](docs/images/run6_small_sphere_push.png)

**Result**: the robot's own summary (left) and the world's bay checker, which uses ground truth and is only used
to verify (right):

| Delivery node: `sequence finished`, all three DONE | Bay checker: all three objects ENTERED the bay |
|---|---|
| ![sequence finished](docs/images/run6_sequence_finished_terminal.png) | ![bay checker](docs/images/run6_checker_terminal.png) |

---

## Robot design

| Top | Side | Front |
|---|---|---|
| ![Robot from the top](docs/images/robot_model_top.png) | ![Robot from the side](docs/images/robot_model_side.png) | ![Robot from the front](docs/images/robot_model_front.png) |

| Part | Details | Why |
|---|---|---|
| Chassis | Box 0.26 x 0.24 x 0.08 m, 3.0 kg, purple | Low and heavy enough not to be pushed back by the large sphere. Purple so the camera never mistakes it for the yellow strip |
| Drive | Two wheels (radius 0.05 m, track 0.28 m) and a rear ball caster | A differential drive turns on the spot, which is needed to line up behind an object |
| Arms | Two plates 0.20 x 0.02 x 0.12 m on revolute joints at the front corners, range -0.45 to +1.2 rad, magenta | The opening angle is changed for each object (see [below](#one-robot-three-objects)). Magenta so the camera never mistakes them for the blue sphere |
| Front bar | Fixed bar 0.16 m wide between the arms, 0.03-0.10 m above the floor | Takes the pushing load. Low enough to push the cylinder below its centre of mass (0.20 m), so it slides instead of tipping |
| Lidar | 360 degrees, 720 samples, 0.12-10 m, 10 Hz, scan plane 0.17 m above the floor | Above the arms (top at 0.15 m), so they never block the scan. Used for localisation, object range and obstacle stops |
| Camera | 640 x 480, 1.2 rad field of view, 15 Hz, on top of the lidar, tilted 25 degrees down | Tilted down to see the floor strip and objects close in front of the arms |
| Footprint at spawn | 0.47 m long x 0.31 m wide (arms folded) | Inside the 0.5 m x 0.5 m limit in the brief |

The model is written in Xacro and split into files, with macros for the parts that repeat:

| File | Contents |
|---|---|
| `robot.urdf.xacro` | Top level: every dimension and colour as a property; includes the other files |
| `inertial_macros.xacro` | `box_inertial`, `cylinder_inertial` and `sphere_inertial` macros, so every link has correct inertia |
| `wheel.xacro` | `wheel` macro, used for the left and right wheel |
| `arm.xacro` | `arm` macro, used for both arms. The right arm's axis is flipped, so a positive angle opens both arms outwards |
| `base.xacro`, `bumper.xacro`, `sensors.xacro` | Chassis, caster and `base_footprint`; front bar; lidar, camera and camera optical frame |
| `gazebo.xacro` | Friction, `gpu_lidar` and camera sensor definitions |
| `ros2_control.xacro` | Wheel velocity and arm position interfaces, `gz_ros2_control` plugin |

Every link has visual, collision and inertial elements. `ros2 launch bay_bot_description display.launch.py`
shows the model in RViz with sliders for the joints, to check the model and the TF tree.

## Repository structure

| Folder / file | Purpose |
|---|---|
| `bay_bot_description/` | Robot model (URDF/Xacro) and the RViz display launch |
| `bay_bot_bringup/launch/sim.launch.py` | Starts the world, spawns the robot on the start pad, starts the sensor bridge and the controllers |
| `bay_bot_bringup/launch/nav.launch.py` | Starts Nav2 with the static map and AMCL, plus `cmd_vel_relay` |
| `bay_bot_bringup/launch/monitor.launch.py` | RViz with the robot model, lidar scan and camera image |
| `bay_bot_bringup/config/` | `controllers.yaml` (ros2_control), `nav2_overrides.yaml`, `slam_toolbox.yaml` |
| `bay_bot_bringup/maps/` | Static map of the arena, built from the world file |
| `bay_bot_control/bay_bot_control/bay_deliver.py` | **Main node**: autonomous delivery (ROS side) |
| `bay_bot_control/bay_bot_control/deliver_behaviour.py` | Delivery state machine (plain Python, no ROS) |
| `bay_bot_control/bay_bot_control/delivery_geometry.py` | Push-route planner and bay geometry (plain Python) |
| `bay_bot_control/bay_bot_control/delivery_queue.py` | Command parsing and the queue behind `deliver all` |
| `bay_bot_control/bay_bot_control/bay_teleop.py` | Keyboard teleoperation with safety checks and arm presets |
| `bay_bot_control/bay_bot_control/bay_autonomy.py`, `behaviour.py` | Earlier search-and-approach node, replaced by `bay_deliver` |
| `bay_bot_control/bay_bot_control/cmd_vel_relay.py` | Converts Nav2's `Twist` into the `TwistStamped` the drive controller expects |
| `bay_bot_perception/` | `object_detector` node, `vision.py` (colour detection), `fusion.py` (bearing and lidar range) |
| `bay_bot_control/test/`, `bay_bot_perception/test/` | Unit tests for the behaviour, planner, queue and vision |
| `scripts/run_sim.sh` | Starts the simulation in the VM (see [How to run](#how-to-run)) |
| `scripts/reset_world.sh` | Puts the robot and objects back between trials (testing only) |
| `scripts/make_static_map.py` | Builds the static map from the world SDF |
| `scripts/bay_shortcuts.sh` | Arm preset aliases for manual testing |
| `docs/trial_log.md` | All trial notes and results |
| `docs/images/` | Screenshots and diagrams used in this README |

## Installation

1. Ubuntu 24.04 with **ROS 2 Jazzy** and **Gazebo Harmonic**.
2. Install the ROS packages this project uses:
   ```
   sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
     ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
     ros-jazzy-cv-bridge python3-opencv ros-jazzy-teleop-twist-keyboard \
     ros-jazzy-joint-state-publisher-gui ros-jazzy-xacro
   ```
3. Put the provided `assessment_bay` world package (`ros2_assessment_world`) and this repository in the same
   workspace, then build:
   ```
   mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
   git clone https://github.com/Havinesh-Kumar/PDE4430-Coursework.git pde4430_robot
   cd ~/ros2_ws
   colcon build --symlink-install
   source install/setup.bash
   ```
4. Optional: run the unit tests (no simulation needed):
   ```
   colcon test --packages-select bay_bot_control bay_bot_perception
   colcon test-result --verbose
   ```

## How to run

### Autonomous delivery (`deliver all`)

Open five terminals and run `source ~/ros2_ws/install/setup.bash` in each one first.

| Terminal | Command | What it starts |
|---|---|---|
| 1 | `~/ros2_ws/src/pde4430_robot/scripts/run_sim.sh` | Gazebo, the robot on the start pad, the sensor bridge and the controllers |
| 2 | `ros2 launch bay_bot_bringup nav.launch.py` | Nav2 (map, AMCL, planner, controller) and `cmd_vel_relay` |
| 3 | `ros2 run bay_bot_perception object_detector` | Camera and lidar object detection |
| 4 | `ros2 run bay_bot_control bay_deliver` | The delivery node, waiting for a command |
| 5 | `ros2 topic pub --once /delivery/command std_msgs/msg/String "{data: 'deliver all'}"` | Starts the task |

Start Nav2 (terminal 2) while the robot is still on the start pad, because AMCL is given the start pad as the
robot's initial pose.

`run_sim.sh` is used instead of launching `sim.launch.py` directly because of the VM. The Gazebo server runs with
software rendering, because the VM's graphics driver returns an empty lidar scan, while the Gazebo window runs
normally. The script also kills any Gazebo server left over from an earlier run first: a stale server keeps a
second `/controller_manager` alive, and the controllers then fail to load.

### Other commands

| Command (on `/delivery/command`) | What it does |
|---|---|
| `deliver all` | Large sphere, then cylinder, then small sphere (order set by the `sequence` parameter) |
| `deliver large_sphere` | One object only (also `small_sphere` or `cylinder`) |
| `deliver cylinder small_sphere` | Several objects in the order given |
| `stop` | Cancels the Nav2 goal and stops the robot |

### Monitoring tools

| Command | What it shows |
|---|---|
| `ros2 launch nav2_bringup rviz_launch.py` | Map, costmaps, lidar scan, planned path, robot pose |
| `ros2 launch bay_bot_bringup monitor.launch.py` | Robot model, lidar scan and camera image |
| `ros2 run rqt_image_view rqt_image_view /perception/debug_image` | Camera image with the detected objects boxed and labelled |
| `ros2 topic echo /delivery/status` | Current state, target object and Nav2 status, once a second |
| `ros2 launch assessment_bay bay_checker.launch.py` | Ground-truth check of which objects are in the bay (testing only) |

To run another trial without restarting Gazebo, run `scripts/reset_world.sh`. It puts the robot and the objects
back at their starting places and resets AMCL. This is a test tool only: it moves the models with Gazebo's
services, and the robot never receives that information.

## Teleoperation controls

```
ros2 run bay_bot_control bay_teleop
```

| Key | Action |
|---|---|
| `w` / `s` | Drive forward / backward (keeps going until `space`) |
| `a` / `d` | Turn left / right |
| `e` | Stop turning |
| `space` or `x` | Stop now |
| `m` | Switch between MOVE mode (faster, lidar stop on) and PUSH mode (slow, gentle turns, front stop off so the robot can touch an object) |
| `1` | Arms folded (0.0 rad): free driving |
| `2` | Arms small (0.20 rad): small sphere and cylinder |
| `3` | Arms cradle (0.78 rad): large sphere |
| `4` | Arms funnel (1.05 rad): wide open, to approach or release |
| `h` / `q` | Help / quit |

The drive keys are latched (the robot keeps moving after the key is released). With hold-to-drive teleop the
key-repeat delay made the robot stutter, and a stutter makes a pushed ball roll away. Every command goes through
an acceleration ramp, and latched driving stops by itself after 20 s without a key press.

---

## How I approached it

1. **Follow the worksheet order.** I built the project in stages: robot model, Gazebo and ros2_control,
   teleoperation, perception, SLAM and Nav2, then autonomy. Each stage was done on its own git branch and merged
   into `master` when it worked.
2. **Design for pushing, not grasping.** The objects may only be moved by contact, and two of them roll. A gripper
   would need a precise grasp on a ball. A caging pusher (two arms forming a V, plus a front bar) holds an object in
   front of the robot while it drives, and handles all three objects by changing only the arm angle.
3. **Prove it by hand first.** Before writing any autonomy, I delivered all three objects with teleoperation. This
   showed that the design worked and taught me how each object behaves (see
   [development history](#teleoperation-first)).
4. **Test the logic without the simulator.** The state machine, push planner and colour detection are in separate
   Python files from the ROS nodes, so I could check them with unit tests in seconds instead of starting Gazebo
   every time.
5. **Use standard tools where they fit.** Nav2 drives the robot to the start of each push, because it handles the
   pillars and costmaps well. My own code drives the short, precise moves (line up, push, back off), where Nav2's
   goal tolerances are too loose.
6. **Test with the real task.** I ran full `deliver all` trials, counted the corrections, and changed the code after
   each failure (see [results](#results)).

## How the system works

![System architecture](docs/images/architecture.png)

1. **Sensors**: Gazebo simulates the lidar and camera, and `ros_gz_bridge` brings `/scan`, `/camera/image_raw`,
   `/camera/camera_info` and `/clock` into ROS.
2. **Perception**: `object_detector` finds each object in the camera image and gets its distance from the lidar. It
   publishes the result on `/perception/detections`.
3. **Localisation**: Nav2's AMCL matches the lidar scan to the static map and publishes where the robot is (the
   `map -> odom` transform).
4. **Decision**: `bay_deliver` turns each detection into a position on the map, plans a push line into the bay, and
   runs the delivery state machine.
5. **Driving**: for the drive to the start of a push, `bay_deliver` sends a goal to Nav2's `navigate_to_pose`
   action, and Nav2's velocity commands go through `cmd_vel_relay` to the drive controller. For the push itself,
   `bay_deliver` publishes velocity commands directly, and only while Nav2 is idle, so the two never fight over the
   wheels.
6. **Arms**: `bay_deliver` sets the arm angle for each phase on `/arm_controller/commands`.
7. **Feedback**: `/delivery/status` reports the state, target object and Nav2 status once a second.

**rqt_graph** of `bay_deliver` while it runs, showing its inputs (detections, lidar scan, Nav2 action) and outputs
(arm and wheel commands). rqt hides topics with only one connection, such as `/delivery/command` and
`/delivery/status`:

![rqt graph](docs/images/rqt_graph.png)

### Nodes I wrote

The first three run during `deliver all` and are the orange boxes in the architecture diagram above.


| Node | Subscribes | Publishes | Other |
|---|---|---|---|
| `bay_deliver` | `/perception/detections` (String), `/scan` (LaserScan), `/delivery/command` (String), tf `map -> base_footprint` | `/diff_drive_controller/cmd_vel` (TwistStamped), `/arm_controller/commands` (Float64MultiArray), `/delivery/status` (String) | Action client `navigate_to_pose` (NavigateToPose) |
| `object_detector` | `/camera/image_raw` (Image), `/camera/camera_info` (CameraInfo), `/scan` (LaserScan) | `/perception/detections` (String, JSON), `/perception/debug_image` (Image) | |
| `cmd_vel_relay` | `/cmd_vel` (Twist) | `/diff_drive_controller/cmd_vel` (TwistStamped) | |
| `bay_teleop` | `/scan` (LaserScan) | `/diff_drive_controller/cmd_vel`, `/arm_controller/commands`, `/bay_teleop/status` (String) | Keyboard input. Used on its own for manual driving, not during `deliver all` |
| `bay_autonomy` | `/perception/detections`, `/scan`, `/autonomy/command` (String) | `/diff_drive_controller/cmd_vel`, `/arm_controller/commands`, `/autonomy/status` (String) | Earlier search-and-approach node |

### Message formats

- **`/delivery/command`** (`std_msgs/String`): `deliver all`, `deliver <name> [<name> ...]` or `stop`.
- **`/perception/detections`** (`std_msgs/String`, JSON), one message per camera frame:
  ```
  {"stamp": 812.3, "image": [640, 480],
   "objects": [{"name": "large_sphere", "bearing_rad": 0.12, "range_m": 1.8,
                "cx": 410.2, "cy": 233.0, "area": 5120, "bbox": [x, y, w, h]}]}
  ```
  `bearing_rad` is 0 straight ahead and positive to the left. `range_m` is `null` for the yellow strip, because the
  strip is flat on the floor and the lidar cannot see it.
- **`/arm_controller/commands`** (`std_msgs/Float64MultiArray`): `[left, right]` in rad. Positive opens the arms.

## Techniques used and why

### One robot, three objects

| Object | Arm angle while pushing | How it is delivered | Why |
|---|---|---|---|
| Large sphere | 0.78 rad (wide V cradle) | Pushed along a straight line; the robot stops 0.8 m before the opening and the ball rolls on into the bay | A ball keeps rolling after the robot stops, so the robot does not need to enter the bay |
| Small sphere | 0.30 rad (narrow) | Same as the large sphere | Narrow arms stop the small ball slipping out sideways |
| Cylinder | 0.20 rad (almost closed) | **Carried past the yellow strip** into the bay, then the robot backs out | The cylinder slides but does not roll, so it stops as soon as the robot stops |

Arm angles are never negative: closed arms form a wedge that squeezes an object out.

### Perception: colour detection with lidar range (`object_detector`)

1. **HSV colour threshold** (`vision.py`) for blue (large sphere), red (small sphere; two hue ranges, because red
   wraps around 0), green (cylinder) and yellow (strip). HSV is used instead of RGB because the hue stays the same
   when the lighting makes an object brighter or darker.
2. **Closing** (3x3) fills the small holes left by the shiny highlights on the spheres. There is no opening step:
   from far away the strip is only a few pixels tall, and opening would erase it.
3. **Largest connected region** of each colour gives the object's centre and size in pixels.
4. **Bearing** (`fusion.py`): the pixel column is turned into an angle using the focal length from
   `/camera/camera_info`.
5. **Range**: the nearest lidar return within the object's angular width at that bearing.
6. **Map position** (in `bay_deliver`): bearing, range and the robot's pose from AMCL, plus the object's radius
   (the lidar measures to the surface, not the centre). The **median of 8 sightings** is used, which ignores single
   bad readings.

**Why:** the objects are single, strong colours on a white floor with grey walls and pillars, so colour is a fast
and reliable cue. The camera gives an accurate direction but no distance; the lidar gives an accurate distance but
cannot tell the objects apart. Using both gives the full position.

| Camera detection on `/perception/debug_image` (yellow strip and cylinder found) | RViz monitor: robot model, lidar scan and camera image |
|---|---|
| ![Perception debug image](docs/images/perception_debug.png) | ![RViz monitor](docs/images/rviz_monitor.png) |

### Localisation and navigation

- **SLAM first**: I mapped the arena with `slam_toolbox` while driving with teleop (see
  [development history](#slam-and-the-static-map)).
- **Static map** built from the world file by `scripts/make_static_map.py`. It holds only the fixed walls, bay walls
  and pillars; the movable objects are not in it and still have to be sensed live.
- **AMCL** localises the robot on that map with the lidar.
- **Nav2** plans a path around the walls and pillars and drives the robot along it. Nav2's default path-following
  controller was too slow on the VM, so I switched to a lighter one that simply steers towards a point a little
  ahead on the path.
- **`NavigateToPose` action client** inside `bay_deliver`. The node has to cancel a goal part-way (for example when
  the robot is already close enough to the staging point to line up by itself) while its own 20 Hz control loop
  keeps running.

### Push planning (`delivery_geometry.py`)

1. From the object's estimated position, draw a **straight line from the object through the bay opening**. The
   staging pose is on this line, behind the object (gaps of 0.9, 0.7, 0.55 and 0.45 m are tried, largest first).
2. Check the line against the static map, so that it stays clear of the pillars and the bay wall ends, with the
   robot's width and a margin taken into account. The line must also enter the opening at a shallow enough angle.
3. If no straight line is clear, try a **two-leg route**: first push the object to a point in front of the opening,
   then push it in. Under teleoperation the cylinder needed this, because it starts next to the bay's west wall.
4. The object estimate is only good to about 0.15 m, so if the estimate gives no line, positions 0.07 m and 0.14 m
   away are tried before giving up.

### Delivery state machine (`deliver_behaviour.py`)

![Delivery state machine](docs/images/state_machine.png)

| State | What happens |
|---|---|
| SEARCH | Turn on the spot until the camera sees the object. If it is not found, drive with Nav2 to look-out points and look again |
| LOCATE | Take 8 sightings and use the median as the object position. If it is further than 2.6 m, APPROACH with Nav2 and measure again, because the range is less reliable far away |
| STAGE | Plan the push line and drive to the staging pose with Nav2 |
| ALIGN | Turn to face along the push line |
| REFINE | Look at the object again from close range. If it is not where the plan assumed, re-plan |
| PUSH | Close the arms to the object's angle and drive along the line with gentle steering. If there was no contact by the end of the line, go back to LOCATE |
| SETTLE | Wait for the object to stop moving |
| RETREAT | Open the arms and back off |
| CHECK | Measure the object again. In the bay: DONE. Short of the bay: push again (a re-push). Out of view: VERIFY with one full spin |

`deliver all` uses a queue (`delivery_queue.py`) that starts the next object as soon as one is finished, and
prints a summary line (`sequence finished: ...`) at the end.

## Safety checks

- **Stale data**: the robot stops if the lidar scan is older than 0.5 s, and ignores detections older than 0.5 s.
- **Obstacle stop**: a push stops if anything is closer than 0.18 m straight ahead. In teleop MOVE mode the lidar
  stops the robot before it hits something in front or behind.
- **Push limits**: a push is aborted if the robot drifts more than 0.40 m off the line, or after 70 s.
- **No contact, no success**: PUSH never finishes without having touched the object, and CHECK measures the object
  again after every push before reporting DONE.
- **Bad ranges rejected**: a sighting whose lidar range lands on a known wall or pillar is ignored, because the lidar
  ray hit something in front of the object.
- **Arm limits**: arm angles are clamped to 0 to 1.2 rad.
- **Teleop timeout**: latched driving stops by itself after 20 s without a key press.
- **Clean shutdown**: on Ctrl+C, `bay_deliver` cancels the Nav2 goal and sends zero velocity.
- **Clean restart**: `run_sim.sh` kills a leftover Gazebo server before starting a new one.

---

## Development history

| Date | Git branch | What was added |
|---|---|---|
| 7 Dec | `feat/description` | Robot model: inertia macros, wheels, chassis and caster, arms, front bar, lidar, tilted camera; RViz display |
| 7 Dec | `feat/control` | Gazebo sensors, ros2_control wheel interfaces, controller configuration, simulation launch |
| 7-10 Dec | `feat/arms` | Position-controlled arms (`arm_controller`) |
| 13 Dec | `feat/tuning` | Arm presets; first delivery of all three objects by teleoperation |
| 13 Dec | `feat/teleop` | `bay_teleop` node with latched keys, arm presets, lidar stop and timeout |
| 13 Dec | `feat/sim-launcher`, `fix/sim-cleanup` | VM launcher with a software-rendered Gazebo server; kills stale servers |
| 13 Dec | `feat/rviz` | RViz monitor layout |
| 13 Dec | `feat/perception` | Colour detection with lidar range; robot recoloured so it never matches an object colour |
| 13 Dec | `feat/autonomy` | Search-and-approach node (`bay_autonomy`) |
| 13 Dec | `feat/slam` | slam_toolbox settings, static map from the world, Nav2 with AMCL, `cmd_vel_relay` |
| 14 Dec | `feat/delivery` | Push-route planner and the delivery state machine (`bay_deliver`) |
| 15 Dec | `feat/hold-in-bay` | `deliver all` queue and `reset_world.sh` |
| 17 Dec | `master` | Holding a delivered ball against the back wall turned off by default after trial run 4 |

### Teleoperation first

| Teleoperation: all three objects in the bay | Bay checker: 3/3 in bay |
|---|---|
| ![Teleop result in Gazebo](docs/images/teleop_3of3_gazebo.png) | ![Teleop bay checker](docs/images/teleop_3of3_checker.png) |

What I learned, and then built into the autonomy:
- The large sphere escapes the arms if the robot **turns while touching it**. So the robot lines up first and only
  drives straight, with gentle steering, during a push.
- A ball keeps rolling after the robot stops, so it is **released before the opening** and rolls in. The bay walls
  then bounce it deeper into the bay.
- The cylinder starts next to the bay's west wall, so it needed an **L-shaped route**. That is why the planner
  supports routes with more than one leg.

### Perception testing

The detector was checked from the start pad against the known world layout (13 Dec):

| Object | Result |
|---|---|
| Yellow strip | Found straight ahead, with no range as expected (the lidar passes over it) |
| Small sphere | Bearing +0.25 rad, range 2.44 m (expected about 2.5 m) |
| Cylinder | Bearing correct, but range 4.04 m instead of about 5.7 m: the lidar ray hit a nearer pillar |
| Large sphere | Not seen: a pillar blocks the line of sight from the start pad |

This is why the delivery node rejects ranges that land on a known obstacle, measures again from close range, and
visits look-out points when an object is hidden.

### SLAM and the static map

I mapped the arena with `slam_toolbox` in online async mode, driving the robot with teleop. The mapping worked,
but the map came out rotated against the world frame:

![SLAM mapping in RViz](docs/images/slam_mapping_rviz.png)

The walls, bay and pillars are fixed and known from the world file, so instead of fixing the rotation I wrote `scripts/make_static_map.py`. It
reads the world SDF and draws only the fixed geometry into an occupancy grid, in world coordinates. This gave an
exact map, and the push planner uses the same map to keep push lines clear.

To map the arena yourself:
```
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$HOME/ros2_ws/src/pde4430_robot/bay_bot_bringup/config/slam_toolbox.yaml use_sim_time:=true
```

### Nav2

Goals sent from RViz were reached reliably on the static map:

| Goal in the centre | Path to the left corner | Path along the right side |
|---|---|---|
| ![Nav2 goal in the centre](docs/images/nav2_goal_centre.png) | ![Nav2 path to the left corner](docs/images/nav2_path_left_corner.png) | ![Nav2 path along the right side](docs/images/nav2_path_right_side.png) |

### From approach to delivery

`bay_autonomy` (13 Dec) could find an object and drive up to it (small sphere: found in 0.4 s, reached in 18.5 s;
large sphere: found in 11.7 s after turning, reached in 31.3 s). The full delivery node added planning, Nav2,
pushing and checking. Its logs show how it got to a working `deliver all`:

| Date | Test | Result from the log |
|---|---|---|
| 14 Dec 12:26 | Small sphere on its own | Failed: could not reach the staging pose |
| 14 Dec 12:33 | Small sphere on its own | Failed: no push line, no room to stage behind the object |
| 14 Dec 14:29 | Small sphere on its own | Failed: no push line, the line passed a pillar |
| 14 Dec 17:22-17:40 | Large sphere, small sphere, cylinder, one at a time | Each pushed, with re-pushes after CHECK |
| 15 Dec 13:28 | First `deliver all` | All three failed: large sphere not found, the others could not reach the staging pose |
| 15 Dec 13:45 | Cylinder and small sphere | Both delivered, one re-push each |
| 15 Dec 14:30 | Run 1, `deliver all` | All three delivered |

After the 14 Dec failures I changed the planner: push lines are kept clear of the bay wall ends, sliding objects
are aimed at the centre of the opening, and sightings whose lidar range lands on a known obstacle are ignored.

| Large sphere delivered | Small sphere delivered |
|---|---|
| ![Large sphere delivered](docs/images/deliver_large_sphere.png) | ![Small sphere delivered](docs/images/deliver_small_sphere.png) |

---

## Results

Six full trials of `deliver all` with the fixed layout, starting from the start pad, with no help during the run.
Each run was checked with the world's bay checker (ground truth, for testing only). A **re-push** is counted each
time the robot's own CHECK found an object short of the bay and went back to push it again (`CHECK -> STAGE` in
the log). This is the measure of corrections and repositioning moves.

| Run | Date | Large sphere | Cylinder | Small sphere | Re-pushes | Notes |
|---|---|---|---|---|---|---|
| 1 | 15 Dec | Delivered | Delivered | Delivered | 3 (one each) | First full 3/3. Large sphere held against the back wall |
| 2 | 15 Dec | Delivered | Delivered | Delivered | 2 (large sphere, cylinder) | Large sphere held against the back wall |
| 3 | 16-17 Dec | - | - | - | - | No log kept for this run |
| 4 | 17 Dec | Failed | Stopped | Stopped | 1 (large sphere) | The large sphere entered the bay, was held against the back wall, then rolled out beside the opening to (0.65, 2.62). CHECK saw this and stopped ("no push line": a ball beside the bay cannot be pushed straight in). I stopped the run |
| 5 | 17 Dec | Delivered | Delivered | Delivered | 2 (large sphere, cylinder) | Large sphere held against the back wall |
| 6 | 17 Dec | Delivered | Delivered | Delivered | 1 (cylinder) | Holding turned off after run 4. Recorded for the video. The cylinder first stopped at (-0.40, 1.18), short of the bay; the robot saw it, re-planned and pushed it in |

- **All three objects were delivered with one command in runs 1, 2, 5 and 6.**
- **Corrections went down as the code improved**: 3, 2, 2 and then 1 re-push.
- The only logged failure after 15 Dec was caused by holding a ball against the back wall (run 4), so that step is
  now off by default (`secure_rolling:=false`). With it off, run 6 needed the fewest corrections.
- In run 6 the large and small spheres each went in with one push and no repositioning.
- Run 6 took about 14 minutes of wall-clock time; Gazebo ran at about 45-50% of real time in the VM.

| Run 1 | Run 5 |
|---|---|
| ![Run 1 in Gazebo](docs/images/run1_three_in_bay_gazebo.png) | ![Run 5 in Gazebo](docs/images/run5_three_in_bay_gazebo.png) |

The full notes for every trial, including the teleoperation and perception tests, are in
**[docs/trial_log.md](docs/trial_log.md)**.

## Limitations and future work

- **Range can be too short when something is in front of the object.** The range is the nearest lidar return at the
  camera bearing, so a pillar on that line gives the pillar's range. Sightings that land on a known obstacle are
  already rejected and the object is measured again from close range; a depth camera, or fitting circles of the
  known radius to the lidar points, would fix it properly.
- **Hidden objects.** A single camera cannot see past a pillar, so an object hidden from the start pad is only found
  after driving to a look-out point. Shape detection on the lidar would see objects the camera cannot.
- **Colour-dependent detection.** The HSV ranges are tuned to this world's colours. A small learned detector, or
  lidar shape fitting, would work with other objects.
- **The small sphere is not always centred.** In run 6 it started the push 0.22 m off the line and rode on the inside
  of the left arm instead of against the front bar. A final close-range alignment step before contact would seat it
  in the middle.
- **The cylinder can stop short.** It turns slightly on the arm, so the push can end early. CHECK already catches
  this and pushes again (run 6); a wider front bar would hold it straighter.
- **A delivered ball can roll out.** Holding it against the back wall was tried, but it pushed the ball out in run 4,
  so it is off by default. A gentler final push, or delivering the balls after the cylinder, would make this more
  robust.
- **Speed.** Gazebo runs at about half real time in the VM because the lidar needs software rendering. On a machine
  with a GPU, Nav2 and the push speeds could be raised.
- **Mostly tested on the fixed layout.** The next step is to run the same trials with `layout:=random` and several
  seeds, to measure how well it generalises.

## External packages used and why

| Package | What it gives me | Why it is a good fit |
|---|---|---|
| `ros_gz_sim`, `ros_gz_bridge` | Spawning the robot; lidar, camera and clock topics in ROS | The standard link between Gazebo Harmonic and ROS 2 Jazzy |
| `gz_ros2_control`, `diff_drive_controller`, `position_controllers`, `joint_state_broadcaster` | Wheel and arm control, odometry, joint states | The same controllers would run on a real robot, so no custom motor code is needed |
| `robot_state_publisher` | The TF tree from the URDF | The standard way to publish the robot's frames |
| Nav2 (`nav2_bringup`: map server, AMCL, path planner and controller) | Localisation and obstacle-aware driving to the staging pose | Mature, and handles the pillars and costmaps; I only drive the robot myself for the short, precise push |
| `slam_toolbox` | Online mapping | Used to explore and map the arena |
| OpenCV, `cv_bridge` | Colour detection on the camera image | Simple and fast enough for single-colour objects on the CPU |
| `teleop_twist_keyboard` | Basic keyboard driving | Used before `bay_teleop` was written; still available through `bay_shortcuts.sh` |
| `bay_checker` (from the world package) | Ground-truth check of which objects are in the bay | **Testing only**: the robot never subscribes to it |

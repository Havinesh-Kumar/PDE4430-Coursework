#!/usr/bin/env python3
"""Autonomous delivery node: finds an object and pushes it into the bay.

All decisions are made in deliver_behaviour.py (pure Python, unit-tested);
this file connects them to ROS and uses Nav2 to drive to the staging pose.

Subscribes:
    /perception/detections   std_msgs/String   JSON from object_detector
    /scan                    sensor_msgs/LaserScan
    /delivery/command        std_msgs/String   "deliver <name>", "deliver <name> <name> ...",
                                               "deliver all" or "stop"
    tf                       map -> base_footprint (from Nav2 / AMCL)
Publishes:
    /diff_drive_controller/cmd_vel  geometry_msgs/TwistStamped  (only when Nav2 is idle)
    /arm_controller/commands        std_msgs/Float64MultiArray   [left, right]
    /delivery/status                std_msgs/String
Action client:
    navigate_to_pose                nav2_msgs/NavigateToPose

Needs the simulation, the Nav2 launch (nav.launch.py) and the object detector
to be running, with the robot standing on the start pad when Nav2 starts.
"""
import dataclasses
import json
import math
import os

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener

from bay_bot_control.behaviour import front_min_from_scan
from bay_bot_control.deliver_behaviour import (
    DeliverBehaviour, Detection, OBJECTS, Observation, Params)
from bay_bot_control.delivery_geometry import (
    Bay, ClearanceMap, yaw_from_quaternion)
from bay_bot_control.delivery_queue import DeliverQueue, parse_command

SCALAR_PARAMS = [f for f in dataclasses.fields(Params) if f.name != 'tour']


class BayDeliver(Node):
    """ROS wrapper around DeliverBehaviour."""

    def __init__(self):
        super().__init__('bay_deliver')
        default_map = os.path.join(
            get_package_share_directory('bay_bot_bringup'),
            'maps', 'assessment_bay_static.yaml')
        self.declare_parameter('map_yaml', default_map)
        # Holding a delivered ball against the back wall is off by default: the
        # extra push can squeeze or roll balls out. Enable with -p secure_rolling:=true
        defaults = Params(secure_rolling=False)
        for f in SCALAR_PARAMS:
            self.declare_parameter(f.name, getattr(defaults, f.name))
        self.declare_parameter('front_deg', 15.0)
        self.declare_parameter('ignore_below', 0.14)
        self.declare_parameter('det_timeout', 0.5)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('sequence', 'large_sphere,cylinder,small_sphere')
        self.declare_parameter('hold_every_ball', False)

        self.cmap = ClearanceMap.from_yaml(self.get_parameter('map_yaml').value)
        self.beh = DeliverBehaviour(self.cmap, Bay(), self.read_params())
        self.last_state = self.beh.state
        self.last_text = ''
        self.queue = DeliverQueue()       # objects waiting behind the current one

        self.dets = []            # latest detections: (time, Detection)
        self.front_min = math.inf
        self.scan_time = -1e9
        self.arms_value = 0.0
        self.nav = 'idle'
        self.goal_id = 0
        self.goal_handle = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.create_subscription(
            String, '/perception/detections', self.on_detections, 10)
        self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            String, '/delivery/command', self.on_command, 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.arm_pub = self.create_publisher(
            Float64MultiArray, '/arm_controller/commands', 10)
        self.status_pub = self.create_publisher(String, '/delivery/status', 10)

        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.tick)
        self.create_timer(1.0, self.slow_tick)
        self.get_logger().info(
            'ready. Command with: ros2 topic pub --once /delivery/command '
            "std_msgs/msg/String \"{data: 'deliver large_sphere'}\"")

    # ------------------------------------------------------------ helpers
    def now(self):
        """Return the current (simulation) time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def read_params(self):
        """Build a Params object from the current ROS parameters."""
        values = {f.name: self.get_parameter(f.name).value for f in SCALAR_PARAMS}
        return Params(**values)

    def robot_pose(self):
        """(x, y, yaw) of base_footprint in the map frame, or None."""
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return (t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def send_velocity(self, lin, ang):
        """Publish a body velocity request to the diff-drive controller."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.cmd_pub.publish(msg)

    def send_arms(self, value=None):
        """Command both arms (rad) and remember the value."""
        if value is not None:
            self.arms_value = float(value)
        msg = Float64MultiArray()
        msg.data = [self.arms_value, self.arms_value]
        self.arm_pub.publish(msg)

    # --------------------------------------------------------------- Nav2
    def send_goal(self, goal):
        """Ask Nav2 to drive to (x, y, yaw) in the map frame."""
        if not self.nav_client.wait_for_server(timeout_sec=0.5):
            self.get_logger().error('navigate_to_pose is not available: is nav.launch.py running?')
            self.nav = 'failed'
            return
        x, y, yaw = goal
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = 'map'
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.goal_id += 1
        gid = self.goal_id
        self.nav = 'active'
        future = self.nav_client.send_goal_async(msg)
        future.add_done_callback(lambda f, gid=gid: self.on_goal_response(f, gid))

    def on_goal_response(self, future, gid):
        """Nav2 accepted or rejected the goal."""
        if gid != self.goal_id:
            return
        handle = future.result()
        if not handle.accepted:
            self.nav = 'failed'
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, gid=gid: self.on_goal_result(f, gid))

    def on_goal_result(self, future, gid):
        """Nav2 finished (or was cancelled)."""
        if gid != self.goal_id:
            return
        status = future.result().status
        self.nav = 'succeeded' if status == 4 else 'failed'     # 4 = SUCCEEDED

    def cancel_goal(self):
        """Cancel the running Nav2 goal, if any."""
        self.goal_id += 1               # ignore results of the old goal
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.nav = 'idle'

    # ---------------------------------------------------------- callbacks
    def on_detections(self, msg):
        """Keep the latest detections that have a range."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        now = self.now()
        self.dets = [
            (now, Detection(o['name'], o['bearing_rad'], o['range_m']))
            for o in data.get('objects', [])
            if o.get('range_m') is not None and 'name' in o]

    def on_scan(self, msg):
        """Summarise the lidar as the nearest return straight ahead."""
        self.front_min = front_min_from_scan(
            msg.ranges, msg.angle_min, msg.angle_increment,
            math.radians(self.get_parameter('front_deg').value),
            msg.range_min, msg.range_max,
            self.get_parameter('ignore_below').value)
        self.scan_time = self.now()

    def on_command(self, msg):
        """Handle "stop", "deliver <name> [<name> ...]" and "deliver all"."""
        sequence = self.get_parameter('sequence').value.split(',')
        cmd = parse_command(msg.data, OBJECTS, sequence)
        if cmd is None:
            self.get_logger().warn(
                "bad command '%s' (use: deliver %s | deliver <name> <name> ... | "
                'deliver all | stop)' % (msg.data, ' | '.join(OBJECTS)))
        elif cmd[0] == 'stop':
            self.queue.clear()
            self.cancel_goal()
            self.beh.stop()
            self.send_velocity(0.0, 0.0)
            self.get_logger().info('stop requested')
        else:
            self.cancel_goal()
            self.queue.start(cmd[1])
            self.start_next()

    def start_next(self):
        """Start the next queued object. Return False when there is none."""
        name = self.queue.next_name()
        if name is None:
            return False
        params = self.read_params()
        if params.secure_rolling and not self.get_parameter('hold_every_ball').value \
                and not self.queue.hold_allowed(OBJECTS):
            params = dataclasses.replace(params, secure_rolling=False)
            self.get_logger().info('a ball is already in the bay: this one is not held')
        self.beh.p = params
        self.beh.start(name)
        self.send_arms(0.0)
        self.get_logger().info('deliver %s: searching' % name)
        return True

    # --------------------------------------------------------------- loop
    def tick(self):
        """Control loop: run the behaviour and carry out its action."""
        was_active = self.beh.active
        if not was_active:
            return
        pose = self.robot_pose()
        now = self.now()
        scan_ok = now - self.scan_time < self.get_parameter('scan_timeout').value
        if pose is None:
            self.get_logger().warn('no map->base_footprint transform yet',
                                   throttle_duration_sec=2.0)
            return
        limit = self.get_parameter('det_timeout').value
        fresh = [d for (t, d) in self.dets if now - t < limit]
        obs = Observation(now, pose, fresh, self.front_min, scan_ok, self.nav)
        act = self.beh.step(obs)

        if act.cancel_nav:
            self.cancel_goal()
        if act.arms is not None:
            self.send_arms(act.arms)
        if act.goal is not None:
            self.send_goal(act.goal)
        # Nav2 owns the wheels while it is driving.
        if act.cmd is not None and self.nav != 'active':
            self.send_velocity(*act.cmd)
        if act.text and act.text != self.last_text:
            self.last_text = act.text
            self.get_logger().info('[%s] %s' % (self.beh.state, act.text))
        if self.beh.state != self.last_state:
            self.get_logger().info('%s -> %s %s' % (
                self.last_state, self.beh.state, self.beh.reason))
            self.last_state = self.beh.state
        if not self.beh.active:          # this object is finished: go on to the next one
            self.queue.record(self.beh.target, self.beh.state, self.beh.reason)
            if not self.start_next() and len(self.queue.results) > 1:
                self.get_logger().info('sequence finished: ' + self.queue.summary())

    def slow_tick(self):
        """1 Hz: publish status and keep the arms where they were put."""
        text = '%s target=%s nav=%s front=%.2f' % (
            self.beh.state, self.beh.target, self.nav, self.front_min)
        if self.beh.reason:
            text += ' (%s)' % self.beh.reason
        if self.queue.waiting:
            text += ' next=%s' % ','.join(self.queue.waiting)
        self.status_pub.publish(String(data=text))
        if self.beh.active:
            self.send_arms()


def main():
    """Entry point."""
    rclpy.init()
    node = BayDeliver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():                  # on Ctrl+C the context may already be gone
            node.cancel_goal()          # do not leave Nav2 driving on its own
            node.send_velocity(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

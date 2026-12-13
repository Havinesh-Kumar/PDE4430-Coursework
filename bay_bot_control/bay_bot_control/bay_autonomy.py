#!/usr/bin/env python3
"""Semi-autonomous "search and approach" node for the bay robot.

The operator names a target; the robot turns until the perception node sees
it, then drives up to it and stops at the hand-over distance. All decisions
are made in behaviour.py - this file only connects them to ROS topics.

Subscribes:
    /perception/detections   std_msgs/String   JSON from object_detector
    /scan                    sensor_msgs/LaserScan
    /autonomy/command        std_msgs/String   "approach <name>" or "stop"
Publishes:
    /diff_drive_controller/cmd_vel  geometry_msgs/TwistStamped
    /arm_controller/commands        std_msgs/Float64MultiArray  [left, right]
    /autonomy/status                std_msgs/String

Only publishes velocity while a command is active, so bay_teleop can be used
again afterwards. Run only one of teleop / autonomy at a time.
"""
import dataclasses
import json
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, String

from bay_bot_control.behaviour import (
    ApproachBehaviour, Detection, Params, front_min_from_scan)

TARGETS = ('large_sphere', 'small_sphere', 'cylinder')


class BayAutonomy(Node):
    """ROS wrapper around ApproachBehaviour."""

    def __init__(self):
        super().__init__('bay_autonomy')

        # Every behaviour tunable is exposed as a ROS parameter.
        defaults = Params()
        for field in dataclasses.fields(Params):
            self.declare_parameter(field.name, getattr(defaults, field.name))
        self.declare_parameter('front_deg', 20.0)       # sector half-angle
        self.declare_parameter('ignore_below', 0.14)    # robot's own body
        self.declare_parameter('det_timeout', 0.4)      # s, detection age limit
        self.declare_parameter('scan_timeout', 0.5)     # s, lidar age limit
        self.declare_parameter('rate_hz', 20.0)
        # Arm angle (rad) used while approaching each object.
        self.declare_parameter('arms_large_sphere', 1.05)   # funnel
        self.declare_parameter('arms_small_sphere', 0.78)   # cradle
        self.declare_parameter('arms_cylinder', 0.20)       # small

        params = Params(**{f.name: self.get_parameter(f.name).value
                           for f in dataclasses.fields(Params)})
        self.beh = ApproachBehaviour(params)
        self.target = None
        self.last_state = self.beh.state

        self.det = None            # latest Detection of the target
        self.det_time = -1e9
        self.front_min = math.inf
        self.scan_time = -1e9

        self.create_subscription(
            String, '/perception/detections', self.on_detections, 10)
        self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(
            String, '/autonomy/command', self.on_command, 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        self.arm_pub = self.create_publisher(
            Float64MultiArray, '/arm_controller/commands', 10)
        self.status_pub = self.create_publisher(String, '/autonomy/status', 10)

        period = 1.0 / self.get_parameter('rate_hz').value
        self.create_timer(period, self.tick)
        self.create_timer(1.0, self.slow_tick)
        self.get_logger().info(
            "ready. Command with: ros2 topic pub --once /autonomy/command "
            "std_msgs/msg/String \"{data: 'approach small_sphere'}\"")

    # ------------------------------------------------------------ helpers
    def now(self):
        """Current (simulation) time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def send_velocity(self, lin, ang):
        """Publish a body velocity request to the diff-drive controller."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.cmd_pub.publish(msg)

    def send_arms(self):
        """Hold both arms at the preset for the current target."""
        angle = self.get_parameter('arms_' + self.target).value
        msg = Float64MultiArray()
        msg.data = [float(angle), float(angle)]
        self.arm_pub.publish(msg)

    # ---------------------------------------------------------- callbacks
    def on_detections(self, msg):
        """Keep the latest detection of the chosen target."""
        if self.target is None:
            return
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.det = None
        for obj in data.get('objects', []):
            if obj.get('name') == self.target:
                self.det = Detection(obj['bearing_rad'], obj.get('range_m'))
                self.det_time = self.now()
                break

    def on_scan(self, msg):
        """Summarise the lidar as the nearest return straight ahead."""
        self.front_min = front_min_from_scan(
            msg.ranges, msg.angle_min, msg.angle_increment,
            math.radians(self.get_parameter('front_deg').value),
            msg.range_min, msg.range_max,
            self.get_parameter('ignore_below').value)
        self.scan_time = self.now()

    def on_command(self, msg):
        """Handle "approach <name>" and "stop" from the operator."""
        words = msg.data.split()
        if words and words[0] == 'stop':
            self.beh.stop()
            self.send_velocity(0.0, 0.0)
            self.get_logger().info('stop requested')
        elif len(words) == 2 and words[0] == 'approach' \
                and words[1] in TARGETS:
            self.target = words[1]
            self.det = None
            self.det_time = -1e9
            self.beh.start(self.now())
            self.send_arms()
            self.get_logger().info('approach %s: searching' % self.target)
        else:
            self.get_logger().warn(
                "bad command '%s' (use: approach %s | stop)"
                % (msg.data, ' | '.join(TARGETS)))

    # --------------------------------------------------------------- loop
    def tick(self):
        """Control loop: run the behaviour and publish its command."""
        was_active = self.beh.active
        now = self.now()
        fresh = (self.det is not None
                 and now - self.det_time < self.get_parameter('det_timeout').value)
        scan_ok = now - self.scan_time < self.get_parameter('scan_timeout').value
        cmd = self.beh.step(now, self.det if fresh else None,
                            self.front_min, scan_ok)
        if was_active or self.beh.active:    # include the final zero command
            self.send_velocity(cmd.lin, cmd.ang)
        if self.beh.state != self.last_state:
            self.get_logger().info('%s -> %s %s' % (
                self.last_state, self.beh.state, self.beh.reason))
            self.last_state = self.beh.state

    def slow_tick(self):
        """1 Hz: publish status and keep the arms at their preset."""
        det = self.det
        text = '%s target=%s front=%.2f' % (
            self.beh.state, self.target, self.front_min)
        if det is not None:
            text += ' bearing=%.2f range=%s' % (
                det.bearing, det.range_m if det.range_m is None
                else '%.2f' % det.range_m)
        if self.beh.reason:
            text += ' (%s)' % self.beh.reason
        self.status_pub.publish(String(data=text))
        if self.beh.active:
            self.send_arms()


def main():
    """Entry point."""
    rclpy.init()
    node = BayAutonomy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_velocity(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

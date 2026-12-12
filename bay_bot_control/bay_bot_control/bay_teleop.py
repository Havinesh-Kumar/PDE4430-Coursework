#!/usr/bin/env python3
"""
bay_teleop.py - keyboard teleoperation and safety layer for the bay robot.

Subscribes : /scan                           sensor_msgs/LaserScan        lidar, used for stop checks
Publishes  : /diff_drive_controller/cmd_vel  geometry_msgs/TwistStamped   drive command (20 Hz)
             /arm_controller/commands        std_msgs/Float64MultiArray   [left, right] arm angle, rad
             /bay_teleop/status              std_msgs/String              human-readable status line

Design notes
  * Drive keys are latched: the robot keeps its last command until SPACE is
    pressed. This avoids the key-repeat delay of hold-to-drive teleop, which
    matters when pushing a ball (a stutter makes it roll away).
  * Every command passes through an acceleration ramp, so starts and stops
    are gentle.
  * MOVE mode: faster, and the lidar stops the robot before it hits something
    ahead or behind (fails safe if the scan is missing).
  * PUSH mode: slow with gentle turning. The front stop is disabled because
    touching the object is intended.
  * Latched driving also stops after `drive_timeout` seconds without any key
    press (press w/s again to continue), so the robot cannot drive on forever
    into a wall in PUSH mode.
  * Lidar ranges at or below `ignore_below` are treated as the robot's own
    body, not as obstacles.
  * Arm commands are clamped to [ARM_MIN, ARM_MAX]. Negative angles are never
    sent: they form a wedge that squirts objects out of the arms.
"""

import math
import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, String

# Arm presets: key -> (name, angle in rad applied to both arms).
ARM_PRESETS = {
    '1': ('fold', 0.0),      # narrow: free driving, no object contact
    '2': ('small', 0.20),    # small sphere and cylinder
    '3': ('cradle', 0.78),   # large sphere
    '4': ('funnel', 1.05),   # wide open: approach or release without squeezing
}
ARM_MIN = 0.0   # never negative (wedge)
ARM_MAX = 1.2   # joint limit in the URDF

SCAN_TIMEOUT_S = 1.0  # MOVE mode refuses to drive forward if the scan is older

HELP = """
bay_teleop - keyboard control for the bay robot
  w / s   forward / reverse (latched)      a / d   turn left / right (latched)
  e       stop turning                     SPACE   stop immediately
  1 fold  2 small  3 cradle  4 funnel      (arm presets)
  m       toggle MOVE (fast, lidar stop) / PUSH (slow, gentle)
  h       show this help                   q       quit
"""


def clamp(value, low, high):
    """Limit value to the range [low, high]."""
    return max(low, min(high, value))


def ramp(current, target, max_step):
    """Move current towards target by at most max_step (acceleration limit)."""
    delta = target - current
    if abs(delta) <= max_step:
        return target
    return current + math.copysign(max_step, delta)


class BayTeleop(Node):
    """Latched keyboard teleop with acceleration ramps and lidar stop checks."""

    def __init__(self):
        super().__init__('bay_teleop')

        # Parameters (all tunable from the command line with --ros-args -p).
        self.declare_parameter('move_speed', 0.15)   # m/s
        self.declare_parameter('move_turn', 0.8)     # rad/s
        self.declare_parameter('push_speed', 0.08)   # m/s
        self.declare_parameter('push_turn', 0.15)    # rad/s
        self.declare_parameter('lin_accel', 0.3)     # m/s^2
        self.declare_parameter('ang_accel', 1.5)     # rad/s^2
        self.declare_parameter('front_stop', 0.35)   # m, lidar range that blocks forward
        self.declare_parameter('rear_stop', 0.30)    # m, lidar range that blocks reverse
        self.declare_parameter('sector_deg', 30.0)   # half-angle of the checked cone
        self.declare_parameter('ignore_below', 0.14)  # m, ranges at or below this are self-hits
        self.declare_parameter('drive_timeout', 20.0)  # s, latched drive stops if no key pressed
        self.declare_parameter('cmd_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('arm_topic', '/arm_controller/commands')
        self.declare_parameter('scan_topic', '/scan')

        get = self.get_parameter
        self.caps = {
            'MOVE': (get('move_speed').value, get('move_turn').value),
            'PUSH': (get('push_speed').value, get('push_turn').value),
        }
        self.lin_accel = get('lin_accel').value
        self.ang_accel = get('ang_accel').value
        self.front_stop = get('front_stop').value
        self.rear_stop = get('rear_stop').value
        self.sector = math.radians(get('sector_deg').value)
        self.ignore_below = get('ignore_below').value
        self.drive_timeout = get('drive_timeout').value

        # State.
        self.mode = 'MOVE'
        self.target_lin = 0.0   # latched operator request
        self.target_ang = 0.0
        self.cmd_lin = 0.0      # what is actually sent (after ramp and safety)
        self.cmd_ang = 0.0
        self.front_min = math.inf
        self.rear_min = math.inf
        self.last_scan_time = None
        self.arm_name = '-'
        self.blocked = ''
        self.quit_requested = False
        self.dt = 0.05          # control period, s (20 Hz)
        self.last_key_time = self.get_clock().now()

        # Interfaces.
        self.pub_cmd = self.create_publisher(TwistStamped, get('cmd_topic').value, 10)
        self.pub_arm = self.create_publisher(Float64MultiArray, get('arm_topic').value, 10)
        self.pub_status = self.create_publisher(String, 'bay_teleop/status', 10)
        self.create_subscription(LaserScan, get('scan_topic').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.create_timer(self.dt, self.on_tick)
        self.create_timer(0.25, self.on_status)

        # Terminal: read single key presses without waiting for Enter.
        if not sys.stdin.isatty():
            raise RuntimeError('bay_teleop needs an interactive terminal')
        self.fd = sys.stdin.fileno()
        self.old_attr = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        print(HELP)

    # ---------------------------------------------------------------- sensing
    def on_scan(self, msg):
        """Store the closest valid lidar range in the front and rear cones."""
        front = math.inf
        rear = math.inf
        for i, r in enumerate(msg.ranges):
            if (not math.isfinite(r) or r <= self.ignore_below
                    or r < msg.range_min or r > msg.range_max):
                continue
            a = msg.angle_min + i * msg.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))   # wrap to [-pi, pi]
            if abs(a) <= self.sector:
                front = min(front, r)
            elif abs(a) >= math.pi - self.sector:
                rear = min(rear, r)
        self.front_min = front
        self.rear_min = rear
        self.last_scan_time = self.get_clock().now()

    def scan_is_fresh(self):
        """True if a lidar scan arrived within SCAN_TIMEOUT_S."""
        if self.last_scan_time is None:
            return False
        age = (self.get_clock().now() - self.last_scan_time).nanoseconds * 1e-9
        return age < SCAN_TIMEOUT_S

    # ------------------------------------------------------------------ input
    def read_keys(self):
        """Handle every key press waiting in the terminal (non-blocking)."""
        while select.select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 1)
            if not data:
                break
            self.handle_key(data.decode(errors='ignore'))

    def handle_key(self, key):
        """Apply one key press: drive request, arm preset or mode change."""
        self.last_key_time = self.get_clock().now()
        cap_lin, cap_ang = self.caps[self.mode]
        if key == 'w':
            self.blocked = ''
            self.target_lin = cap_lin
        elif key == 's':
            self.blocked = ''
            self.target_lin = -cap_lin
        elif key == 'a':
            self.target_ang = cap_ang
        elif key == 'd':
            self.target_ang = -cap_ang
        elif key == 'e':
            self.target_ang = 0.0
        elif key in (' ', 'x'):
            self.blocked = ''
            self.target_lin = self.target_ang = 0.0
            self.cmd_lin = self.cmd_ang = 0.0      # hard stop, no ramp
        elif key in ARM_PRESETS:
            name, angle = ARM_PRESETS[key]
            self.set_arm(name, angle)
        elif key == 'm':
            self.mode = 'PUSH' if self.mode == 'MOVE' else 'MOVE'
            self.target_lin = self.target_ang = 0.0  # stop when changing mode
        elif key == 'h':
            print(HELP)
        elif key == 'q':
            self.quit_requested = True

    def set_arm(self, name, angle):
        """Send the same angle to both arms, clamped to the safe range."""
        angle = clamp(angle, ARM_MIN, ARM_MAX)
        self.pub_arm.publish(Float64MultiArray(data=[angle, angle]))
        self.arm_name = name

    # ---------------------------------------------------------------- control
    def on_tick(self):
        """20 Hz loop: read keys, apply safety checks, ramp, publish."""
        self.read_keys()
        if self.quit_requested:
            raise KeyboardInterrupt

        # Dead-man timeout: latched driving stops if no key was pressed recently.
        idle = (self.get_clock().now() - self.last_key_time).nanoseconds * 1e-9
        if idle > self.drive_timeout and (self.target_lin or self.target_ang):
            self.target_lin = self.target_ang = 0.0
            self.blocked = 'TIMEOUT'

        lin_t, ang_t = self.target_lin, self.target_ang

        # Safety checks apply in MOVE mode only (PUSH mode touches objects).
        if self.mode == 'MOVE':
            if lin_t > 0.0 and not self.scan_is_fresh():
                self.blocked = 'NO SCAN'
            elif lin_t > 0.0 and self.front_min < self.front_stop:
                self.blocked = 'FRONT'
            elif lin_t < 0.0 and self.rear_min < self.rear_stop:
                self.blocked = 'REAR'
            if self.blocked:
                self.target_lin = lin_t = 0.0

        self.cmd_lin = ramp(self.cmd_lin, lin_t, self.lin_accel * self.dt)
        self.cmd_ang = ramp(self.cmd_ang, ang_t, self.ang_accel * self.dt)
        self.publish_cmd(self.cmd_lin, self.cmd_ang)

    def publish_cmd(self, lin, ang):
        """Publish a stamped velocity command to the diff-drive controller."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(lin)
        msg.twist.angular.z = float(ang)
        self.pub_cmd.publish(msg)

    # ------------------------------------------------------------- monitoring
    def on_status(self):
        """Show and publish a one-line status summary."""
        def dist(d):
            return '--' if math.isinf(d) else f'{d:.2f}'
        text = (f'[{self.mode}] lin {self.cmd_lin:+.2f} ang {self.cmd_ang:+.2f} | '
                f'arms {self.arm_name} | front {dist(self.front_min)} '
                f'rear {dist(self.rear_min)}')
        if self.blocked:
            text += f' | BLOCKED: {self.blocked}'
        self.pub_status.publish(String(data=text))
        sys.stdout.write('\r\033[K' + text)
        sys.stdout.flush()

    def shutdown(self):
        """Stop the robot and restore the terminal."""
        try:
            self.publish_cmd(0.0, 0.0)
        except Exception:   # context may already be shut down
            pass
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_attr)
        print('\nbay_teleop stopped.')


def main(args=None):
    """Entry point: run the node until q or Ctrl+C."""
    rclpy.init(args=args)
    node = BayTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""object_detector: finds the yellow strip and the three objects in the camera image.

Subscribes : /camera/image_raw   (sensor_msgs/Image)
             /camera/camera_info (sensor_msgs/CameraInfo)  focal length for bearings
             /scan               (sensor_msgs/LaserScan)   range to each object
Publishes  : /perception/detections   (std_msgs/String)   JSON, see below
             /perception/debug_image  (sensor_msgs/Image) camera image with boxes drawn

Detection JSON (one message per camera frame):
  {"stamp": <s>, "image": [width, height],
   "objects": [{"name": "large_sphere", "bearing_rad": 0.12, "range_m": 1.8,
                "cx": 410.2, "cy": 233.0, "area": 5120.0, "bbox": [x, y, w, h]}, ...]}
bearing_rad is 0 straight ahead and positive to the left. range_m comes from the lidar
ray(s) nearest that bearing and is null when the lidar does not see the object (the
yellow strip is flat on the floor, so it has no range; use cy for how close it is).
"""
import json
import math

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String

from bay_bot_perception.fusion import focal_from_hfov, pixel_bearing, range_at_bearing
from bay_bot_perception.vision import detect_blobs, draw_blobs

NO_RANGE = ('yellow_strip',)  # flat on the floor: the lidar plane passes over it


class ObjectDetector(Node):
    """Colour detection on the camera image, fused with the lidar for range."""

    def __init__(self):
        super().__init__('object_detector')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('info_topic', '/camera/camera_info')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('min_area', 60.0)           # px, smaller blobs are noise
        self.declare_parameter('hfov', 1.2)                # rad, used only without camera_info
        self.declare_parameter('range_window_deg', 1.0)    # min lidar window; widened to blob
        self.declare_parameter('ignore_below', 0.14)       # m, ignore the robot's own body
        self.declare_parameter('publish_debug', True)

        self.bridge = CvBridge()
        self.fx = None
        self.cx0 = None
        self.scan = None

        qos = qos_profile_sensor_data
        self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image, qos)
        self.create_subscription(
            CameraInfo, self.get_parameter('info_topic').value, self.on_info, qos)
        self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value, self.on_scan, qos)
        self.det_pub = self.create_publisher(String, '/perception/detections', 10)
        self.dbg_pub = self.create_publisher(Image, '/perception/debug_image', 1)
        self.get_logger().info('object_detector ready')

    def on_info(self, msg: CameraInfo):
        """Remember the camera intrinsics (focal length and principal point)."""
        if msg.k[0] > 0.0:
            self.fx, self.cx0 = msg.k[0], msg.k[2]

    def on_scan(self, msg: LaserScan):
        """Keep the latest lidar scan for range look-ups."""
        self.scan = msg

    def lidar_range(self, bearing: float, half_width: float):
        """Range (m) at `bearing`, searching +/- `half_width` rad (the blob's width), or None."""
        if self.scan is None:
            return None
        s = self.scan
        return range_at_bearing(
            s.ranges, s.angle_min, s.angle_increment, bearing,
            max(math.radians(self.get_parameter('range_window_deg').value), half_width),
            s.range_min, s.range_max, self.get_parameter('ignore_below').value)

    def on_image(self, msg: Image):
        """Detect blobs in one frame and publish the detections (and debug image)."""
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        height, width = bgr.shape[:2]
        fx = self.fx or focal_from_hfov(width, self.get_parameter('hfov').value)
        cx0 = self.cx0 if self.cx0 is not None else width / 2.0

        blobs = detect_blobs(bgr, self.get_parameter('min_area').value)
        objects = []
        for name, blob in blobs.items():
            bearing = pixel_bearing(blob.cx, cx0, fx)
            half_width = math.atan2(blob.w / 2.0, fx)   # angular half-width of the blob
            rng = None if name in NO_RANGE else self.lidar_range(bearing, half_width)
            objects.append({
                'name': name,
                'bearing_rad': round(bearing, 4),
                'range_m': None if rng is None else round(rng, 3),
                'cx': round(blob.cx, 1), 'cy': round(blob.cy, 1),
                'area': blob.area, 'bbox': [blob.x, blob.y, blob.w, blob.h],
            })

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        out = String()
        out.data = json.dumps({'stamp': stamp, 'image': [width, height], 'objects': objects})
        self.det_pub.publish(out)

        if self.get_parameter('publish_debug').value and self.dbg_pub.get_subscription_count() > 0:
            dbg = self.bridge.cv2_to_imgmsg(draw_blobs(bgr, blobs), 'bgr8')
            dbg.header = msg.header
            self.dbg_pub.publish(dbg)

        names = ', '.join(o['name'] for o in objects) or 'nothing'
        self.get_logger().info('sees: ' + names, throttle_duration_sec=2.0)


def main(args=None):
    """Run the object_detector node."""
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()

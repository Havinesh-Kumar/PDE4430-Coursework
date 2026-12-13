"""Unit tests for the camera colour detection and the pixel/lidar maths (no ROS needed)."""
import math

import cv2
import numpy as np

from bay_bot_perception.fusion import focal_from_hfov, pixel_bearing, range_at_bearing
from bay_bot_perception.vision import detect_blobs


def _bgr(r, g, b):
    return (int(b * 255), int(g * 255), int(r * 255))


def _scene():
    img = np.full((480, 640, 3), 255, np.uint8)                         # white floor
    img[:120] = (150, 150, 150)                                         # grey wall
    cv2.circle(img, (200, 250), 40, _bgr(0.1, 0.2, 0.9), -1)            # blue large sphere
    cv2.circle(img, (200, 250), 12, (255, 255, 255), -1)                # highlight
    cv2.circle(img, (420, 300), 14, _bgr(0.9, 0.1, 0.1), -1)            # red small sphere
    cv2.rectangle(img, (500, 200), (520, 260), _bgr(0.1, 0.7, 0.2), -1)  # green cylinder
    cv2.rectangle(img, (150, 400), (500, 430), _bgr(1.0, 0.82, 0.15), -1)  # yellow strip
    cv2.rectangle(img, (0, 330), (110, 480), _bgr(0.8, 0.1, 0.7), -1)   # magenta robot arm
    cv2.rectangle(img, (250, 340), (300, 380), (90, 90, 90), -1)        # grey pillar
    return img


def test_all_objects_found_and_distractors_ignored():
    found = detect_blobs(_scene())
    assert set(found) == {'yellow_strip', 'large_sphere', 'small_sphere', 'cylinder'}
    assert abs(found['large_sphere'].cx - 200) < 3
    assert abs(found['small_sphere'].cx - 420) < 3
    assert abs(found['cylinder'].cx - 510) < 3
    assert abs(found['yellow_strip'].cy - 415) < 3


def test_empty_scene_finds_nothing():
    assert detect_blobs(np.full((480, 640, 3), 255, np.uint8)) == {}


def test_bearing_sign_and_centre():
    assert pixel_bearing(320, 320, 500) == 0.0
    assert pixel_bearing(420, 320, 500) < 0          # right of centre is negative
    assert pixel_bearing(220, 320, 500) > 0          # left of centre is positive
    f = focal_from_hfov(640, math.radians(90))
    assert abs(pixel_bearing(640, 320, f) + math.radians(45)) < 1e-6


def test_range_at_bearing_skips_invalid_and_body_hits():
    inc = math.radians(1.0)
    ranges = [5.0] * 360
    ranges[180] = 0.12                       # own body, below ignore threshold
    ranges[181] = float('inf')
    ranges[179] = 1.5                        # the real object, 1 degree to one side
    r = range_at_bearing(ranges, -math.pi, inc, 0.0, math.radians(3), 0.12, 10.0, 0.14)
    assert r == 1.5
    assert range_at_bearing([], 0.0, inc, 0.0, 0.1, 0.1, 10.0) is None


def test_thin_distant_strip_is_still_detected():
    img = np.full((480, 640, 3), 255, np.uint8)
    cv2.rectangle(img, (265, 330), (375, 332), _bgr(1.0, 0.82, 0.15), -1)   # 111 x 3 px
    found = detect_blobs(img)
    assert 'yellow_strip' in found
    assert abs(found['yellow_strip'].cx - 320) < 3


def test_measured_two_row_strip_is_detected():
    """The strip seen from the start pad: 2 rows tall, 119 px wide, S 64 then S 121."""
    img = np.full((480, 640, 3), 255, np.uint8)
    for row, sat in ((45, 64), (46, 121)):
        hsv = np.full((1, 119, 3), (24, sat, 240), np.uint8)
        img[row:row + 1, 260:379] = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    found = detect_blobs(img)
    assert 'yellow_strip' in found
    assert abs(found['yellow_strip'].cx - 319.5) < 2
    assert found['yellow_strip'].area >= 100

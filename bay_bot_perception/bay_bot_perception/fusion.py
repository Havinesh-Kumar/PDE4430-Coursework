"""Helpers that turn camera pixels into robot-frame bearings and lidar ranges.

Pure numpy/math, no ROS imports, so the maths can be tested on its own.
Bearing convention follows ROS: 0 = straight ahead, positive = to the left.
"""
import math
from typing import Optional, Sequence


def pixel_bearing(cx: float, cx0: float, fx: float) -> float:
    """Bearing (rad) of image column `cx`, given principal point `cx0` and focal length `fx` (px).

    Image x grows to the right but ROS bearing grows to the left, hence the minus sign.
    """
    return -math.atan2(cx - cx0, fx)


def focal_from_hfov(width: int, hfov: float) -> float:
    """Focal length (px) of an image `width` px wide with horizontal field of view `hfov` (rad)."""
    return (width / 2.0) / math.tan(hfov / 2.0)


def range_at_bearing(ranges: Sequence[float], angle_min: float, angle_increment: float,
                     bearing: float, window: float, range_min: float, range_max: float,
                     ignore_below: float = 0.0) -> Optional[float]:
    """Smallest valid lidar range within +/- `window` rad of `bearing`, or None.

    Rays that are not finite, are outside [range_min, range_max] or are at or below
    `ignore_below` (the robot's own body) are skipped.
    """
    if angle_increment <= 0.0 or not ranges:
        return None
    first = int(math.floor((bearing - window - angle_min) / angle_increment))
    last = int(math.ceil((bearing + window - angle_min) / angle_increment))
    best = None
    for i in range(max(first, 0), min(last, len(ranges) - 1) + 1):
        r = ranges[i]
        if not math.isfinite(r) or r < range_min or r > range_max or r <= ignore_below:
            continue
        if best is None or r < best:
            best = r
    return best

"""Colour-blob detection for the bay robot camera.

Pure OpenCV/numpy, no ROS imports, so it can be unit-tested on plain images.

The world objects are saturated, single-colour shapes on a white floor with grey
walls, so a hue/saturation threshold is enough to find them:
    yellow_strip : the strip across the bay entrance (lidar cannot see it)
    large_sphere : blue sphere
    small_sphere : red sphere
    cylinder     : green cylinder
The robot's own arms are magenta, so they never match any of these ranges.
"""
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

# OpenCV HSV: H 0-179, S 0-255, V 0-255.  A list of (low, high) pairs per object,
# because red wraps around hue 0.
COLOUR_RANGES: Dict[str, List[Tuple[Tuple[int, int, int], Tuple[int, int, int]]]] = {
    'yellow_strip': [((18, 50, 110), (38, 255, 255))],   # measured strip: S 64..121, V 225+
    'large_sphere': [((98, 110, 40), (130, 255, 255))],
    'small_sphere': [((0, 120, 60), (8, 255, 255)), ((172, 120, 60), (179, 255, 255))],
    'cylinder': [((42, 100, 40), (85, 255, 255))],
}

# BGR colours used only to draw the debug image.
DRAW_COLOURS: Dict[str, Tuple[int, int, int]] = {
    'yellow_strip': (0, 255, 255),
    'large_sphere': (255, 120, 0),
    'small_sphere': (0, 0, 255),
    'cylinder': (0, 200, 0),
}

MIN_AREA_PX = 60  # blobs smaller than this are treated as noise


@dataclass
class Blob:
    """One detected colour blob, in image pixel coordinates."""
    name: str
    cx: float      # centroid column
    cy: float      # centroid row
    area: float    # blob area in pixels
    x: int         # bounding box left
    y: int         # bounding box top
    w: int         # bounding box width
    h: int         # bounding box height


def colour_mask(hsv: np.ndarray, name: str) -> np.ndarray:
    """Binary mask of the pixels inside the HSV range(s) of object `name`."""
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for low, high in COLOUR_RANGES[name]:
        mask |= cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))
    # Close small holes (specular highlights on the spheres). No opening step: it would
    # erase the strip, which is only a few pixels tall when seen from far away.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    return mask


def largest_blob(mask: np.ndarray, name: str, min_area: float = MIN_AREA_PX) -> Optional[Blob]:
    """Largest 8-connected region of `mask` with at least `min_area` pixels, or None.

    Area is the pixel count. (contourArea would give 0 for a one-pixel-tall line, which
    is exactly what the distant strip looks like.)
    """
    count, _, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if count <= 1:                       # label 0 is the background
        return None
    best = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = float(stats[best, cv2.CC_STAT_AREA])
    if area < min_area:
        return None
    x = int(stats[best, cv2.CC_STAT_LEFT])
    y = int(stats[best, cv2.CC_STAT_TOP])
    w = int(stats[best, cv2.CC_STAT_WIDTH])
    h = int(stats[best, cv2.CC_STAT_HEIGHT])
    return Blob(name, float(centroids[best][0]), float(centroids[best][1]), area, x, y, w, h)


def detect_blobs(bgr: np.ndarray, min_area: float = MIN_AREA_PX) -> Dict[str, Blob]:
    """Find the largest blob of every known colour in a BGR image."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    found: Dict[str, Blob] = {}
    for name in COLOUR_RANGES:
        blob = largest_blob(colour_mask(hsv, name), name, min_area)
        if blob is not None:
            found[name] = blob
    return found


def draw_blobs(bgr: np.ndarray, blobs: Dict[str, Blob]) -> np.ndarray:
    """Return a copy of `bgr` with a box and label drawn around each blob."""
    out = bgr.copy()
    for name, blob in blobs.items():
        colour = DRAW_COLOURS[name]
        cv2.rectangle(out, (blob.x, blob.y), (blob.x + blob.w, blob.y + blob.h), colour, 2)
        cv2.putText(out, name, (blob.x, max(12, blob.y - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 1, cv2.LINE_AA)
    return out

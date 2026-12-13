#!/usr/bin/env python3
"""Build a static occupancy-grid map (PGM + YAML) from the assessment_bay world.

The map holds only the fixed geometry of the world file: the arena walls, the
three bay walls and the pillars. The movable objects (two spheres and the
cylinder) are not in the world file, so they are not in the map; Nav2 sees
them live through the lidar instead. Map coordinates are world coordinates.

Usage:
    make_static_map.py WORLD.sdf OUTPUT_PREFIX [resolution_m]
Writes OUTPUT_PREFIX.pgm and OUTPUT_PREFIX.yaml (readable by nav2_map_server).
"""
import collections
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np

MIN_HEIGHT = 0.05      # m: ignore flat markings such as the strip and the pad
MARGIN = 0.25          # m of border around the arena


def parse_pose(text):
    """Return (x, y, yaw) from an SDF '<pose>' string (x y z r p y)."""
    if not text:
        return 0.0, 0.0, 0.0
    v = [float(n) for n in text.split()]
    return v[0], v[1], v[5]


def read_shapes(sdf_path):
    """List the static collision shapes as ('box'|'cyl', x, y, yaw, a, b)."""
    world = ET.parse(sdf_path).getroot().find('world')
    shapes = []
    for model in world.findall('model'):
        static = model.findtext('static', 'false').strip().lower()
        if static != 'true':
            continue
        x, y, yaw = parse_pose(model.findtext('pose'))
        for col in model.iter('collision'):
            geom = col.find('geometry')
            box = geom.find('box')
            cyl = geom.find('cylinder')
            if box is not None:
                sx, sy, sz = [float(n) for n in box.findtext('size').split()]
                if sz > MIN_HEIGHT:
                    shapes.append(('box', x, y, yaw, sx, sy))
            elif cyl is not None:
                length = float(cyl.findtext('length'))
                if length > MIN_HEIGHT:
                    shapes.append(('cyl', x, y, yaw, float(cyl.findtext('radius')), 0.0))
    return shapes


def extent(shape):
    """Axis-aligned half-size of a shape (conservative for rotated boxes)."""
    kind, _, _, yaw, a, b = shape
    if kind == 'cyl':
        return a, a
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    return (a * c + b * s) / 2.0, (a * s + b * c) / 2.0


def rasterise(shapes, resolution):
    """Return (grid, origin_x, origin_y); grid is True where occupied."""
    xmin = min(s[1] - extent(s)[0] for s in shapes) - MARGIN
    xmax = max(s[1] + extent(s)[0] for s in shapes) + MARGIN
    ymin = min(s[2] - extent(s)[1] for s in shapes) - MARGIN
    ymax = max(s[2] + extent(s)[1] for s in shapes) + MARGIN
    w = int(math.ceil((xmax - xmin) / resolution))
    h = int(math.ceil((ymax - ymin) / resolution))
    xs = xmin + (np.arange(w) + 0.5) * resolution
    ys = ymin + (np.arange(h) + 0.5) * resolution
    gx, gy = np.meshgrid(xs, ys)            # gy[row][col], row 0 = ymin
    occ = np.zeros((h, w), dtype=bool)
    for kind, x, y, yaw, a, b in shapes:
        dx, dy = gx - x, gy - y
        if kind == 'cyl':
            occ |= dx * dx + dy * dy <= a * a
        else:
            c, s = math.cos(yaw), math.sin(yaw)
            lx, ly = c * dx + s * dy, -s * dx + c * dy
            occ |= (np.abs(lx) <= a / 2) & (np.abs(ly) <= b / 2)
    # Everything outside the walls is also occupied so no path leaves the arena.
    arena = [s for s in shapes if s[0] == 'box' and max(s[4], s[5]) >= 6.0]
    if arena:
        ax0 = min(s[1] - extent(s)[0] for s in arena)
        ax1 = max(s[1] + extent(s)[0] for s in arena)
        ay0 = min(s[2] - extent(s)[1] for s in arena)
        ay1 = max(s[2] + extent(s)[1] for s in arena)
        occ |= (gx < ax0) | (gx > ax1) | (gy < ay0) | (gy > ay1)
    return seal_unreachable(occ, gx, gy), xmin, ymin


def seal_unreachable(occ, gx, gy):
    """Mark free cells that cannot be reached from the arena centre as occupied.

    This closes tiny gaps such as the corner where two wall boxes only touch.
    """
    free = np.argwhere(~occ)
    dist = (gx[tuple(free.T)] ** 2 + gy[tuple(free.T)] ** 2)
    seed = tuple(free[int(np.argmin(dist))])          # free cell nearest (0, 0)
    reach = np.zeros_like(occ)
    reach[seed] = True
    queue = collections.deque([seed])
    h, w = occ.shape
    while queue:
        r, c = queue.popleft()
        for nr, nc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= nr < h and 0 <= nc < w and not occ[nr, nc] \
                    and not reach[nr, nc]:
                reach[nr, nc] = True
                queue.append((nr, nc))
    return ~reach


def write_map(occ, ox, oy, resolution, prefix):
    """Write prefix.pgm (binary PGM) and prefix.yaml."""
    img = np.where(occ, 0, 254).astype(np.uint8)[::-1]   # PGM row 0 = top = ymax
    with open(prefix + '.pgm', 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (img.shape[1], img.shape[0]))
        f.write(img.tobytes())
    with open(prefix + '.yaml', 'w') as f:
        f.write('image: %s\n' % os.path.basename(prefix + '.pgm'))
        f.write('mode: trinary\nresolution: %g\n' % resolution)
        f.write('origin: [%.3f, %.3f, 0.0]\n' % (ox, oy))
        f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


def main():
    """Command-line entry point."""
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    resolution = float(sys.argv[3]) if len(sys.argv) > 3 else 0.05
    shapes = read_shapes(sys.argv[1])
    occ, ox, oy = rasterise(shapes, resolution)
    write_map(occ, ox, oy, resolution, sys.argv[2])
    print('%d shapes, map %dx%d cells, origin (%.2f, %.2f), %d occupied cells'
          % (len(shapes), occ.shape[1], occ.shape[0], ox, oy, int(occ.sum())))


if __name__ == '__main__':
    main()

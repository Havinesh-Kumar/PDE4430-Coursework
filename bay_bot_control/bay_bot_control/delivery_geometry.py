"""Geometry and push-route planning for the delivery behaviour (no ROS imports).

Everything is in the map frame, which equals the world frame (x east, y north).
The planner works on the static map only: walls, bay and pillars. Movable
objects are not in that map.
"""
from dataclasses import dataclass, replace
import math
import os
from typing import Optional

import numpy as np
import yaml


def wrap(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(x, y, z, w):
    """Yaw of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def object_position(pose, bearing, range_m, radius):
    """Map position of an object centre seen at (bearing, range) from pose.

    range_m is the lidar distance to the object's surface, so the radius is
    added to reach its centre. bearing is positive to the left.
    """
    x, y, yaw = pose
    dist = range_m + radius
    angle = yaw + bearing
    return (x + dist * math.cos(angle), y + dist * math.sin(angle))


def staging_pose(obj, aim, standoff):
    """Pose `standoff` metres behind obj on the line from aim through obj.

    A robot standing there and facing along its heading has the object dead
    ahead and the aim point beyond it. Returns (x, y, yaw).
    """
    ux, uy = aim[0] - obj[0], aim[1] - obj[1]
    norm = math.hypot(ux, uy)
    if norm < 1e-6:
        raise ValueError('object is at the aim point')
    ux, uy = ux / norm, uy / norm
    return (obj[0] - ux * standoff, obj[1] - uy * standoff, math.atan2(uy, ux))


@dataclass
class Bay:
    """Loading-bay geometry (matches the world package's bay_layout.py)."""

    cx: float = 0.0           # x of the bay centre line
    open_y: float = 1.6       # y of the opening
    inner_w: float = 1.0      # clear width
    inner_d: float = 1.2      # clear depth
    strip_inner_y: float = 1.65

    def in_bay(self, x, y, r):
        """Return True if a round object of radius r at (x, y) is wholly inside."""
        return (abs(x - self.cx) <= self.inner_w / 2 - r + 1e-3
                and y - r >= self.strip_inner_y - 1e-3
                and y + r <= self.open_y + self.inner_d + 1e-3)

    def probably_in_bay(self, x, y, r, margin=0.25, margin_x=0.05):
        """Return True if an estimated position is close enough to the bay to accept.

        Estimates of an object behind the low bay walls are poor in depth (the
        lidar range can land on a wall), so y gets a generous `margin`. Sideways
        the bearing is good, and an object on the foot of a side wall is NOT in
        the bay, so x only gets the small `margin_x`.
        """
        return (abs(x - self.cx) <= self.inner_w / 2 - r + margin_x
                and y - r >= self.open_y - margin
                and y + r <= self.open_y + self.inner_d + margin)

    def clamp_inside(self, x, y, r):
        """Return the nearest point where a round object of radius r lies wholly in the bay.

        Used when the object is known to be in the bay but a measurement of it
        puts it inside a wall.
        """
        lx = max(0.0, self.inner_w / 2 - r)
        y_lo = self.strip_inner_y + r
        y_hi = max(y_lo, self.open_y + self.inner_d - r)
        return (self.cx + max(-lx, min(lx, x - self.cx)), max(y_lo, min(y_hi, y)))

    def through_opening(self, pose, est, r, short=0.45):
        """Return where a ball is taken to be when its range fell short at the mouth.

        The lidar range to a ball behind the low walls can land on a wall end,
        which puts the ball at the opening. The bearing is still good: if the
        line of sight runs through the opening between the wall ends, the ball
        is behind it, so the first point on that line where it would lie wholly
        inside the bay is returned. Seen from an angle that line can leave the
        bay again; the estimate itself is then clamped to the bay's width. In
        both cases the point is only a starting guess (the ball is pushed to the
        back wall next). Return None when the estimate is not at the mouth.
        """
        if est[1] - r < self.open_y - short or abs(est[0] - self.cx) > self.inner_w / 2 - r + 0.25:
            return None
        half = self.inner_w / 2 - r + 0.05
        dy = est[1] - pose[1]
        back = self.open_y + self.inner_d
        if dy > 0.1:
            def x_at(y):
                return pose[0] + (est[0] - pose[0]) * (y - pose[1]) / dy

            if abs(x_at(self.open_y) - self.cx) <= self.inner_w / 2 - 0.05:
                y = self.strip_inner_y + r + 0.05
                while y + r <= back + 1e-6:
                    if abs(x_at(y) - self.cx) <= half:
                        return (x_at(y), y)
                    y += 0.1
        limit = max(0.0, self.inner_w / 2 - r)
        return (self.cx + max(-limit, min(limit, est[0] - self.cx)),
                max(est[1], self.strip_inner_y + r + 0.05))

    def near_mouth(self, x, y):
        """Return True in the box in front of the opening where bay walls are expected."""
        return (abs(x - self.cx) <= self.inner_w / 2 + 0.5
                and y >= self.open_y - 0.8)


class ClearanceMap:
    """Distance (m) from every map cell to the nearest occupied cell."""

    def __init__(self, occupied, resolution, origin_x, origin_y):
        self.res = resolution
        self.ox = origin_x
        self.oy = origin_y
        self.occ = occupied                      # row 0 = lowest y
        self.dist = self._distance(occupied, resolution)

    @classmethod
    def from_yaml(cls, path):
        """Load a nav2_map_server style map (.yaml + binary .pgm)."""
        with open(path) as f:
            meta = yaml.safe_load(f)
        pgm = os.path.join(os.path.dirname(path), meta['image'])
        with open(pgm, 'rb') as f:
            assert f.readline().strip() == b'P5'
            w, h = [int(v) for v in f.readline().split()]
            f.readline()
            img = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)[::-1]
        occupied = img < 128                     # 0 = occupied, 254 = free
        origin = meta['origin']
        return cls(occupied, float(meta['resolution']), origin[0], origin[1])

    @staticmethod
    def _distance(occupied, res):
        """Exact distance transform (small maps only)."""
        h, w = occupied.shape
        dist = np.zeros((h, w))
        rows, cols = np.nonzero(occupied)
        if len(rows) == 0:
            return dist + 1e3
        occ_xy = np.stack([cols, rows], axis=1).astype(float)
        free_rows, free_cols = np.nonzero(~occupied)
        free_xy = np.stack([free_cols, free_rows], axis=1).astype(float)
        for start in range(0, len(free_xy), 2000):
            chunk = free_xy[start:start + 2000]
            d2 = ((chunk[:, None, :] - occ_xy[None, :, :]) ** 2).sum(axis=2)
            dist[free_rows[start:start + 2000],
                 free_cols[start:start + 2000]] = np.sqrt(d2.min(axis=1)) * res
        return dist

    def clearance(self, x, y):
        """Distance to the nearest obstacle at (x, y); 0 outside the map."""
        col = int((x - self.ox) / self.res)
        row = int((y - self.oy) / self.res)
        if 0 <= row < self.dist.shape[0] and 0 <= col < self.dist.shape[1]:
            return float(self.dist[row, col])
        return 0.0

    def segment_clearance(self, p0, p1, ignore=None, step=0.05):
        """Smallest clearance along the segment p0-p1 (skipping ignored points)."""
        length = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        n = max(2, int(length / step) + 1)
        best = 1e3
        for i in range(n):
            t = i / (n - 1)
            x = p0[0] + (p1[0] - p0[0]) * t
            y = p0[1] + (p1[1] - p0[1]) * t
            if ignore is not None and ignore(x, y):
                continue
            best = min(best, self.clearance(x, y))
        return best


def corner_gap(obj, aim, bay):
    """Return the smallest distance from the push path obj -> aim to a bay wall end.

    An object whose centre passes closer than its radius to a wall end hits it
    and is thrown sideways. A rolling object is never seen again after that.
    """
    ax, ay = aim[0] - obj[0], aim[1] - obj[1]
    length2 = ax * ax + ay * ay
    best = 1e3
    for sign in (-1.0, 1.0):
        cx, cy = bay.cx + sign * bay.inner_w / 2, bay.open_y
        t = 0.0 if length2 < 1e-9 else ((cx - obj[0]) * ax + (cy - obj[1]) * ay) / length2
        t = max(0.0, min(1.0, t))
        best = min(best, math.hypot(obj[0] + ax * t - cx, obj[1] + ay * t - cy))
    return best


@dataclass
class PlanParams:
    """Tunable numbers of the push planner."""

    robot_half: float = 0.25        # half the robot width
    margin: float = 0.05            # extra clearance wanted on each side
    stage_gaps: tuple = (0.9, 0.7, 0.55, 0.45)  # gaps tried, preferred first
    stage_clear: float = 0.40       # free space round the staging pose (turning circle 0.35)
    # (stage_clear, margin) pairs tried in turn if the defaults above give no valid line
    relax: tuple = ((0.35, 0.05), (0.30, 0.05), (0.30, 0.02))
    max_entry_angle: float = 1.1    # rad: steepest approach to the bay opening
    corner_margin: float = 0.04     # object edge to the end of a bay wall, beyond its radius
    aim_offsets: tuple = (0.0, -0.12, 0.12, -0.25, 0.25, -0.32, 0.32)
    via_depths: tuple = (1.4, 1.1, 0.8)   # via points this far south of the opening


@dataclass
class Leg:
    """One straight push."""

    stage: tuple            # (x, y, yaw) staging pose
    aim: tuple              # (x, y) point the object is pushed towards
    final: bool             # True if this leg ends at the bay opening
    clearance: float        # smallest side clearance along the push line


@dataclass
class Plan:
    """Result of planning: a first leg, or why there is none."""

    leg: Optional[Leg]
    note: str = ''


def _stage_ok(cmap, stage, p):
    return cmap.clearance(stage[0], stage[1]) >= p.stage_clear


def plan_leg(obj, radius, rolls, bay, cmap, p=None):
    """Plan the next straight push, preferring roomy staging poses and lines.

    The planner first insists on the full stage_clear and margin. Only if that
    gives no valid line does it relax them step by step (p.relax), so a tight
    spot beside a pillar is used only when nothing roomier works.
    """
    p = p or PlanParams()
    plan = None
    for clear, margin in [(p.stage_clear, p.margin)] + list(p.relax):
        plan = _plan_leg(obj, radius, rolls, bay, cmap,
                         replace(p, stage_clear=clear, margin=margin))
        if plan.leg is not None:
            break
    return plan


def _plan_leg(obj, radius, rolls, bay, cmap, p):
    """Plan the next straight push for an object centred at obj.

    Direct to the bay opening if the line is clear. Objects that stop when the
    robot stops (rolls=False) may use one via point on the bay axis; rolling
    objects need a single direct line because they cannot be re-captured.
    """
    need = p.robot_half + p.margin
    best = None
    best_key = None
    note = []

    def line_clear(a, b):
        return cmap.segment_clearance(a, b, ignore=bay.near_mouth)

    if bay.in_bay(obj[0], obj[1], radius):
        return Plan(None, 'already in the bay')

    # --- direct line to the opening -------------------------------------
    if obj[1] < bay.open_y - 0.25:
        for gap in p.stage_gaps:
            standoff = radius + gap
            for dx in p.aim_offsets:
                if abs(dx) > bay.inner_w / 2 - radius - 0.05:
                    continue                       # object would clip a bay wall
                aim = (bay.cx + dx, bay.open_y)
                ux, uy = aim[0] - obj[0], aim[1] - obj[1]
                if abs(math.atan2(ux, uy)) > p.max_entry_angle:
                    note.append('entry angle too steep')
                    continue
                stage = staging_pose(obj, aim, standoff)
                if not _stage_ok(cmap, stage, p):
                    note.append('no room to stage behind the object')
                    continue
                theta = abs(math.atan2(ux, uy))
                if corner_gap(obj, aim, bay) < radius + p.corner_margin:
                    note.append('would clip the end of a bay wall')
                    continue
                clear = line_clear((stage[0], stage[1]), aim)
                if clear < need:
                    note.append('line passes %.2f m from an obstacle' % clear)
                    continue
                slack = min(corner_gap(obj, aim, bay) - radius, 0.12)
                if rolls:
                    # most room at the wall ends first, then the squarest entry
                    key = (-round(slack, 2), round(theta, 2), -clear)
                else:
                    # an object that stops where it is pushed is aimed at the middle of
                    # the opening: localisation error then cannot put it on a bay wall
                    key = (round(abs(dx), 2), round(theta, 2), -clear)
                if best is None or key < best_key:
                    best, best_key = Leg(stage, aim, True, clear), key
            if best:
                break                              # prefer the larger gap
    else:
        note.append('object is beside or behind the bay opening')
    if best:
        return Plan(best)

    # --- one via point on the bay axis (objects that do not roll) -------
    if not rolls:
        top = None
        for depth in p.via_depths:
            via = (bay.cx, bay.open_y - depth)
            if math.hypot(via[0] - obj[0], via[1] - obj[1]) < 0.4:
                continue
            stage = staging_pose(obj, via, radius + p.stage_gaps[0])
            if not _stage_ok(cmap, stage, p):
                continue
            c1 = line_clear((stage[0], stage[1]), via)
            c2 = line_clear(via, (bay.cx, bay.open_y))
            if min(c1, c2) < need:
                continue
            total = (math.hypot(via[0] - obj[0], via[1] - obj[1])
                     + depth)
            if top is None or total < top[0]:
                top = (total, Leg(stage, via, False, min(c1, c2)))
        if top:
            return Plan(top[1])
        note.append('no clear via point')
    else:
        note.append('rolling object needs one straight line')
    return Plan(None, '; '.join(sorted(set(note))))


def plan_secure(obj, radius, bay, cmap, p=None):
    """Plan the push that holds a delivered rolling object against the back wall.

    Nothing on the floor slows a rolling object down, so one that was released
    while moving keeps wandering inside the bay and rolls out again after a few
    minutes. Pushed straight into the back wall it is held there, and let go
    of at rest. The push line runs from outside the opening, through the
    object, to the back wall.
    """
    p = p or PlanParams()
    back_y = bay.open_y + bay.inner_d
    limit = max(0.0, bay.inner_w / 2 - radius - 0.05)
    aim = (bay.cx + max(-limit, min(limit, obj[0] - bay.cx)), back_y)
    for gap in p.stage_gaps + (1.2, 1.5):           # further back if the ball is at the wall
        stage = staging_pose(obj, aim, radius + gap)
        if stage[1] > bay.open_y - 0.3 + 1e-6:
            continue                                # the robot must start outside the bay
        if not _stage_ok(cmap, stage, p):
            continue
        clear = cmap.segment_clearance((stage[0], stage[1]), (stage[0], bay.open_y - 0.1),
                                       ignore=bay.near_mouth)
        if clear >= p.robot_half + p.margin:
            return Plan(Leg(stage, aim, True, clear))
    return Plan(None, 'no room to stage in front of the bay')

"""Decision logic for the semi-autonomous "search and approach" behaviour.

This module has no ROS imports, so it can be unit-tested on its own. The ROS
node (bay_autonomy.py) feeds it the latest detection and lidar summary and
publishes the velocity command it returns.

States:
    IDLE      nothing requested
    SEARCH    turn on the spot until the target is seen
    APPROACH  steer towards the target and stop in front of it
    ARRIVED   stopped at the hand-over distance (ready for line-up / push)
    FAILED    gave up (see ``reason``); robot is stopped
"""
import math
from dataclasses import dataclass
from typing import Optional

IDLE, SEARCH, APPROACH, ARRIVED, FAILED = (
    "IDLE", "SEARCH", "APPROACH", "ARRIVED", "FAILED")


@dataclass
class Params:
    """Tunable numbers (all become ROS parameters of the node)."""
    search_turn: float = 0.30      # rad/s while searching
    search_timeout: float = 40.0   # s of searching before giving up (~2 turns)
    total_timeout: float = 120.0   # s for the whole command
    max_lin: float = 0.15          # m/s, same as teleop MOVE mode
    min_lin: float = 0.05          # m/s creep speed near the target
    max_ang: float = 0.50          # rad/s
    k_ang: float = 1.2             # steering gain (rad/s per rad of bearing)
    k_lin: float = 0.25            # speed gain (m/s per m of remaining range)
    turn_only: float = 0.35        # rad: turn on the spot if bearing is larger
    stop_range: float = 0.65       # m: lidar range at which we hand over
    safety_stop: float = 0.35      # m: anything closer in front -> abort
    lost_grace: float = 1.0        # s without detection before reacting
    blind_range: float = 1.0       # m: target lost closer than this = arrived
    max_retries: int = 2           # how many times to re-search after a loss


@dataclass
class Detection:
    """Target as reported by the perception node."""
    bearing: float                  # rad, +ve = left
    range_m: Optional[float] = None  # m, None if lidar had no valid ray


@dataclass
class Command:
    """Body velocity request."""
    lin: float = 0.0
    ang: float = 0.0


def clip(value, limit):
    """Limit ``value`` to the range [-limit, +limit]."""
    return max(-limit, min(limit, value))


class ApproachBehaviour:
    """Search for a target, then drive up to it and stop."""

    def __init__(self, params=None):
        self.p = params or Params()
        self.state = IDLE
        self.reason = ""
        self._t_start = 0.0
        self._t_state = 0.0
        self._last_seen = 0.0
        self._last_range = None
        self._retries = 0

    @property
    def active(self):
        """True while the behaviour wants to drive the robot."""
        return self.state in (SEARCH, APPROACH)

    def start(self, now):
        """Begin a new search-and-approach run."""
        self.reason = ""
        self._t_start = now
        self._last_seen = now
        self._last_range = None
        self._retries = 0
        self._set(SEARCH, now)

    def stop(self, reason="stopped by operator"):
        """Abort immediately (operator request)."""
        self.state = IDLE
        self.reason = reason

    def _set(self, state, now, reason=""):
        self.state = state
        self.reason = reason
        self._t_state = now

    def step(self, now, det, front_min, scan_ok):
        """One control tick.

        now        time in seconds
        det        Detection of the target, or None if not currently visible
        front_min  nearest lidar return straight ahead (m), inf if none
        scan_ok    False if the lidar data is stale (safety stop)
        Returns the Command to publish.
        """
        p = self.p
        if not self.active:
            return Command()
        if not scan_ok:
            return self._finish(FAILED, now, "no recent lidar data")
        if now - self._t_start > p.total_timeout:
            return self._finish(FAILED, now, "timed out")

        if det is not None:
            self._last_seen = now
            self._last_range = det.range_m

        if self.state == SEARCH:
            if det is None:
                if now - self._t_state > p.search_timeout:
                    return self._finish(
                        FAILED, now, "target not found (hidden or out of view)")
                return Command(0.0, p.search_turn)
            self._set(APPROACH, now)

        # ---- APPROACH ----
        if det is None:
            return self._target_lost(now)

        if det.range_m is not None and det.range_m <= p.stop_range:
            return self._finish(ARRIVED, now, "at hand-over distance")
        if front_min < p.safety_stop:
            return self._finish(FAILED, now, "BLOCKED: obstacle in front")

        ang = clip(p.k_ang * det.bearing, p.max_ang)
        if abs(det.bearing) > p.turn_only:
            return Command(0.0, ang)       # point at it before driving
        if det.range_m is None:
            lin = p.min_lin                # no range: creep forward
        else:
            lin = clip(p.k_lin * (det.range_m - p.stop_range),
                       p.max_lin)
            lin = max(lin, p.min_lin)
        lin *= 1.0 - abs(det.bearing) / p.turn_only   # slow down while turning
        return Command(max(lin, 0.0), ang)

    def _target_lost(self, now):
        """Target disappeared during approach: wait, then arrive or re-search."""
        p = self.p
        if now - self._last_seen < p.lost_grace:
            return Command()               # stand still, it may reappear
        if self._last_range is not None and self._last_range < p.blind_range:
            return self._finish(
                ARRIVED, now, "target lost at close range (below camera view)")
        self._retries += 1
        if self._retries > p.max_retries:
            return self._finish(FAILED, now, "target lost")
        self._last_seen = now
        self._set(SEARCH, now)
        return Command()

    def _finish(self, state, now, reason):
        self._set(state, now, reason)
        return Command()


def front_min_from_scan(ranges, angle_min, angle_increment, half_width,
                        range_min, range_max, ignore_below):
    """Nearest valid lidar return within +/-half_width rad of straight ahead."""
    best = math.inf
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < max(range_min, ignore_below) \
                or r > range_max:
            continue
        if abs(angle_min + i * angle_increment) <= half_width and r < best:
            best = r
    return best

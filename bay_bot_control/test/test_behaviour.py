"""Unit tests for bay_bot_control.behaviour (no ROS needed).

A tiny kinematic simulation drives a unicycle robot with the behaviour's
commands and a pretend camera (field of view +/-0.6 rad) and lidar.
"""
import math

from bay_bot_control.behaviour import (
    APPROACH, ARRIVED, FAILED, IDLE, SEARCH, ApproachBehaviour, Detection,
    Params, front_min_from_scan)

DT = 0.05
HALF_FOV = 0.6


def simulate(target, pose=(0.0, 0.0, 0.0), occluded=False, blocker=None,
             seconds=150.0, scan_ok=True, params=None):
    """Run the behaviour against a point target; return (beh, pose, time)."""
    beh = ApproachBehaviour(params)
    x, y, th = pose
    beh.start(0.0)
    t = 0.0
    while t < seconds and beh.active:
        dx, dy = target[0] - x, target[1] - y
        rng = math.hypot(dx, dy) - 0.3          # to the sphere's surface
        bearing = math.atan2(dy, dx) - th
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        visible = (not occluded) and abs(bearing) < HALF_FOV and rng < 6.0
        det = Detection(bearing, rng) if visible else None
        front = rng if abs(bearing) < 0.35 else math.inf
        if blocker is not None:
            bx, by = blocker
            bb = math.atan2(by - y, bx - x) - th
            if abs(bb) < 0.35:
                front = min(front, math.hypot(bx - x, by - y))
        cmd = beh.step(t, det, front, scan_ok)
        x += cmd.lin * math.cos(th) * DT
        y += cmd.lin * math.sin(th) * DT
        th += cmd.ang * DT
        t += DT
    return beh, (x, y, th), t


def test_idle_does_nothing():
    beh = ApproachBehaviour()
    cmd = beh.step(0.0, Detection(0.0, 1.0), 1.0, True)
    assert beh.state == IDLE and cmd.lin == 0.0 and cmd.ang == 0.0


def test_target_ahead_arrives_and_stops_in_front():
    beh, (x, y, _), _ = simulate((3.0, 0.0))
    assert beh.state == ARRIVED
    assert 0.55 < 3.0 - 0.3 - x < 0.75     # stopped about stop_range away


def test_target_behind_is_found_by_searching():
    beh, (x, y, _), _ = simulate((-3.0, 0.5))
    assert beh.state == ARRIVED
    assert math.hypot(-3.0 - x, 0.5 - y) < 1.2


def test_target_far_left_and_right():
    for target in [(1.0, 2.5), (1.0, -2.5), (-2.0, -2.0)]:
        beh, pos, _ = simulate(target)
        assert beh.state == ARRIVED, target
        assert math.hypot(target[0] - pos[0], target[1] - pos[1]) < 1.2


def test_hidden_target_gives_up_with_reason():
    beh, _, t = simulate((3.0, 0.0), occluded=True)
    assert beh.state == FAILED
    assert "not found" in beh.reason
    assert 39.0 < t < 41.5


def test_blocker_in_front_aborts():
    beh, (x, _, _), _ = simulate((4.0, 0.0), blocker=(1.2, 0.0))
    assert beh.state == FAILED and "BLOCKED" in beh.reason
    assert x < 1.0                           # never reached the blocker


def test_stale_lidar_stops_immediately():
    beh, _, t = simulate((3.0, 0.0), scan_ok=False)
    assert beh.state == FAILED and "lidar" in beh.reason and t < 0.2


def test_lost_at_close_range_counts_as_arrived():
    beh = ApproachBehaviour()
    beh.start(0.0)
    beh.step(0.1, Detection(0.0, 0.8), 0.8, True)
    assert beh.state == APPROACH
    for k in range(1, 60):                   # target vanishes
        beh.step(0.1 + k * 0.05, None, 0.8, True)
    assert beh.state == ARRIVED


def test_lost_at_long_range_researches_then_fails():
    beh = ApproachBehaviour(Params(lost_grace=0.5, search_timeout=3.0))
    beh.start(0.0)
    beh.step(0.1, Detection(0.0, 3.0), 3.0, True)
    t = 0.1
    while beh.active and t < 60.0:
        t += 0.05
        beh.step(t, None, 3.0, True)
    assert beh.state == FAILED


def test_operator_stop():
    beh = ApproachBehaviour()
    beh.start(0.0)
    beh.stop()
    assert beh.state == IDLE and not beh.active


def test_front_min_from_scan():
    ranges = [0.12, 5.0, 2.0, 1.5, 3.0, math.inf, 0.9]
    # angles: -0.3, -0.2, -0.1, 0, 0.1, 0.2, 0.3 ; ignore the 0.12 body hit
    got = front_min_from_scan(ranges, -0.3, 0.1, 0.15, 0.1, 10.0, 0.14)
    assert abs(got - 1.5) < 1e-9
    assert front_min_from_scan([math.inf] * 5, -0.2, 0.1, 0.5, 0.1, 10, 0.14) \
        == math.inf

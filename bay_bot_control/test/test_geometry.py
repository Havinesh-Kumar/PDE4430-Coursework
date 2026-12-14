"""Tests for delivery_geometry (no ROS needed)."""
import math
import os

import pytest

from bay_bot_control.delivery_geometry import (
    Bay, ClearanceMap, object_position, plan_leg, staging_pose, wrap)

HERE = os.path.dirname(__file__)
MAP = os.path.join(HERE, '..', '..', 'bay_bot_bringup', 'maps',
                   'assessment_bay_static.yaml')
HAVE_MAP = os.path.exists(MAP)


def test_object_position_adds_radius_and_uses_bearing():
    x, y = object_position((1.0, 2.0, math.pi / 2), 0.0, 1.0, 0.3)
    assert abs(x - 1.0) < 1e-9 and abs(y - 3.3) < 1e-9
    x, y = object_position((0.0, 0.0, 0.0), math.pi / 2, 1.0, 0.0)  # left
    assert abs(x) < 1e-9 and abs(y - 1.0) < 1e-9


def test_staging_pose_is_behind_object_facing_aim():
    sx, sy, yaw = staging_pose((2.0, 0.0), (0.0, 0.0), 1.2)
    assert abs(sx - 3.2) < 1e-9 and abs(sy) < 1e-9
    assert abs(abs(yaw) - math.pi) < 1e-9


def test_wrap():
    assert abs(wrap(3 * math.pi) - math.pi) < 1e-9 or \
        abs(wrap(3 * math.pi) + math.pi) < 1e-9


def test_bay_in_bay_rules():
    bay = Bay()
    assert bay.in_bay(0.0, 2.2, 0.3)
    assert not bay.in_bay(0.0, 1.7, 0.3)        # not fully past the strip
    assert not bay.in_bay(0.4, 2.2, 0.3)        # touches the side wall


@pytest.mark.skipif(not HAVE_MAP, reason='static map not found')
class TestPlanner:
    cmap = None

    @classmethod
    def setup_class(cls):
        cls.cmap = ClearanceMap.from_yaml(MAP)

    def test_clearance_values(self):
        assert self.cmap.clearance(0.0, 0.0) > 1.0          # open floor
        assert self.cmap.clearance(1.0, -1.5) < 0.05        # inside a pillar
        assert self.cmap.clearance(-3.98, 0.0) < 0.05       # wall

    def test_large_sphere_direct_line(self):
        plan = plan_leg((2.2, 0.0), 0.30, True, Bay(), self.cmap)
        assert plan.leg is not None and plan.leg.final
        assert plan.leg.clearance >= 0.30

    def test_cylinder_needs_via_point(self):
        plan = plan_leg((-2.5, 2.5), 0.10, False, Bay(), self.cmap)
        assert plan.leg is not None and not plan.leg.final
        assert abs(plan.leg.aim[0]) < 1e-9                  # via on the bay axis

    def test_rolling_object_beside_bay_is_refused(self):
        plan = plan_leg((-2.5, 2.5), 0.10, True, Bay(), self.cmap)
        assert plan.leg is None and 'beside' in plan.note

    def test_already_in_bay(self):
        plan = plan_leg((0.0, 2.2), 0.10, True, Bay(), self.cmap)
        assert plan.leg is None and 'already' in plan.note

    def test_small_sphere_reports_a_decision(self):
        plan = plan_leg((-2.2, -1.5), 0.10, True, Bay(), self.cmap)
        print('small sphere:', plan)
        assert plan.leg is not None and plan.leg.final

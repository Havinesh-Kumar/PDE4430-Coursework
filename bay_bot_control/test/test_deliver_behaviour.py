"""Whole-delivery tests of DeliverBehaviour against a small fake world."""
import math
import os

import pytest

from bay_bot_control.deliver_behaviour import (
    Action, DeliverBehaviour, Detection, OBJECTS, Observation, Params)
from bay_bot_control.delivery_geometry import (
    Bay, ClearanceMap, corner_gap, plan_leg, wrap)

HERE = os.path.dirname(__file__)
MAP = os.path.join(HERE, '..', '..', 'bay_bot_bringup', 'maps',
                   'assessment_bay_static.yaml')
PILLARS = [(-1.5, 1.2, .15), (1, -1.5, .25), (1.8, 1, .1), (-1.2, -.8, .175),
           (-2.6, .6, .2), (-2.8, -2.5, .125), (2.5, -2, .225), (-.5, -3.2, .15),
           (3, 1.5, .175)]
START = {'large_sphere': (2.2, 0.0), 'small_sphere': (-2.2, -1.5),
         'cylinder': (-2.5, 2.5)}
REACH = 0.50      # robot centre to the front of the arms when closed on an object


def ray_hit(x, y, ang, circles, limit=10.0):
    """Distance along a ray to the nearest circle, or limit."""
    best = limit
    dx, dy = math.cos(ang), math.sin(ang)
    for cx, cy, r in circles:
        fx, fy = cx - x, cy - y
        t = fx * dx + fy * dy
        if t <= 0:
            continue
        d2 = fx * fx + fy * fy - t * t
        if d2 <= r * r:
            best = min(best, t - math.sqrt(r * r - d2))
    return best


class FakeWorld:
    """Kinematic robot, one movable object, static pillars, instant nav."""

    def __init__(self, name, bias=0.0, hide_in_bay=False, nav_never_succeeds=False,
                 slip=False):
        self.name = name
        self.slip = slip                  # wheels spin on against a pinned object
        self.nav_never_succeeds = nav_never_succeeds   # Nav2 arrives but keeps 'active'
        self.bias = bias                  # bearing error when the object is far (rad)
        self.hide_in_bay = hide_in_bay    # the camera cannot see over the bay walls
        self.spec = OBJECTS[name]
        self.pose = [0.0, -2.6, math.pi / 2]
        self.obj = list(START[name])
        self.vel = [0.0, 0.0]
        self.t = 0.0
        self.nav = 'idle'
        self.nav_goal = None
        self.nav_done = 0.0
        self.arms = 0.0
        self.cmd = (0.0, 0.0)

    def observe(self):
        r = self.spec['radius']
        dx, dy = self.obj[0] - self.pose[0], self.obj[1] - self.pose[1]
        dist = math.hypot(dx, dy)
        bearing = wrap(math.atan2(dy, dx) - self.pose[2])
        dets = []
        blocked = ray_hit(self.pose[0], self.pose[1], math.atan2(dy, dx), PILLARS) < dist - r
        if dist > 2.5:
            bearing += self.bias
        hidden = self.hide_in_bay and self.obj[1] > 1.65 and abs(self.obj[0]) < 0.6
        if abs(bearing) < 0.55 and not blocked and dist < 7 and not hidden:
            dets.append(Detection(self.name, bearing, dist - r))
        front = ray_hit(self.pose[0], self.pose[1], self.pose[2],
                        PILLARS + [(self.obj[0], self.obj[1], r)]) - 0.25
        return Observation(self.t, tuple(self.pose), dets, max(front, 0.0), True, self.nav)

    def apply(self, act: Action):
        if act.arms is not None:
            self.arms = act.arms
        if act.cancel_nav:
            self.nav = 'idle'
        if act.goal is not None:
            self.nav = 'active'
            self.nav_goal = act.goal
            d = math.hypot(act.goal[0] - self.pose[0], act.goal[1] - self.pose[1])
            self.nav_done = self.t + d / 0.2 + 1.0
        if act.cmd is not None and self.nav != 'active':
            self.cmd = act.cmd
        elif self.nav == 'active':
            self.cmd = (0.0, 0.0)

    def tick(self, dt=0.1):
        self.t += dt
        if self.nav == 'active' and self.t >= self.nav_done:
            g = self.nav_goal
            self.pose = [g[0] + 0.08, g[1] - 0.06, g[2] + 0.1]    # imperfect arrival
            if not self.nav_never_succeeds:
                self.nav = 'succeeded'
        lin, ang = self.cmd
        r = self.spec['radius']
        dx0, dy0 = self.obj[0] - self.pose[0], self.obj[1] - self.pose[1]
        along0 = dx0 * math.cos(self.pose[2]) + dy0 * math.sin(self.pose[2])
        lat0 = -dx0 * math.sin(self.pose[2]) + dy0 * math.cos(self.pose[2])
        touching = 0 < along0 <= REACH + r + 0.02 and abs(lat0) < 0.35
        if (self.spec['rolls'] and not self.slip and abs(self.obj[0]) < 0.6 and touching
                and self.obj[1] + r >= 2.8 - 1e-6 and lin > 0 and self.pose[1] < self.obj[1]):
            lin = 0.0                             # object against the back wall: robot stalls
        ang += 0.004 if lin > 0 else 0.0           # wheel asymmetry: drifts left
        self.pose[2] = wrap(self.pose[2] + ang * dt)
        self.pose[0] += lin * math.cos(self.pose[2]) * dt
        self.pose[1] += lin * math.sin(self.pose[2]) * dt
        # contact: a flat pusher of half-width 0.35 sitting REACH in front of the robot
        r = self.spec['radius']
        hx, hy = math.cos(self.pose[2]), math.sin(self.pose[2])
        dx, dy = self.obj[0] - self.pose[0], self.obj[1] - self.pose[1]
        along = dx * hx + dy * hy
        lat = -dx * hy + dy * hx
        if 0 < along < REACH + r and abs(lat) < 0.35 and lin > 0:
            along = REACH + r
            self.obj[0] = self.pose[0] + hx * along - hy * lat
            self.obj[1] = self.pose[1] + hy * along + hx * lat
            self.vel = [lin * hx, lin * hy]
            if self.spec['rolls'] and abs(self.obj[0]) < 0.6 and self.obj[1] + r > 2.8:
                self.obj[1] = 2.8 - r             # pinned against the back wall
                self.vel = [0.0, 0.0]
        elif self.spec['rolls']:
            self.obj[0] += self.vel[0] * dt
            self.obj[1] += self.vel[1] * dt
            if self.obj[1] - r > 1.6 and abs(self.obj[0]) < 0.6:   # in the bay
                lim = 0.5 - r
                if abs(self.obj[0]) > lim:
                    self.obj[0] = math.copysign(lim, self.obj[0])
                    self.vel[0] *= -0.05          # almost no bounce, but not zero
                if self.obj[1] + r > 2.8:
                    self.obj[1] = 2.8 - r
                    self.vel[1] *= -0.05          # almost no bounce, but not zero
        else:
            self.vel = [0.0, 0.0]


def run(name, limit=900.0, params=None, world=None, hook=None):
    """Run one delivery. hook(beh, world) is called every tick to stage mishaps."""
    cmap = ClearanceMap.from_yaml(MAP)
    beh = DeliverBehaviour(cmap, Bay(), params or Params())
    world = world or FakeWorld(name)
    beh.start(name)
    log = []
    while beh.active and world.t < limit:
        if hook:
            hook(beh, world)
        act = beh.step(world.observe())
        world.apply(act)
        world.tick()
        if act.text and (not log or log[-1] != act.text):
            log.append(act.text)
    return beh, world, log


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('name', ['large_sphere', 'small_sphere', 'cylinder'])
def test_full_delivery(name):
    beh, world, log = run(name)
    print(name, beh.state, beh.reason, 't=%.0f' % world.t, world.obj)
    assert beh.state == 'DONE', (beh.reason, log[-5:])
    assert Bay().in_bay(world.obj[0], world.obj[1], OBJECTS[name]['radius'])


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_missing_object_fails_cleanly():
    cmap = ClearanceMap.from_yaml(MAP)
    beh = DeliverBehaviour(cmap, Bay(), Params(search_timeout=3.0))
    world = FakeWorld('large_sphere')
    world.obj = [-30.0, -30.0]                # never visible
    beh.start('large_sphere')
    while beh.active and world.t < 300:
        world.apply(beh.step(world.observe()))
        world.tick()
    assert beh.state == 'FAILED' and 'not found' in beh.reason


def test_unknown_object_name():
    beh = DeliverBehaviour(None)
    beh.start('banana')
    assert beh.state == 'FAILED'


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('name', ['large_sphere', 'small_sphere', 'cylinder'])
def test_far_estimate_error_is_corrected_by_refine(name):
    beh, world, log = run(name, world=FakeWorld(name, bias=0.07))
    print(name, beh.state, beh.reason, [t for t in log if 'refined' in t])
    assert beh.state == 'DONE', (beh.reason, log[-5:])
    assert Bay().in_bay(world.obj[0], world.obj[1], OBJECTS[name]['radius'])


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_object_moved_while_navigating_is_found_again():
    name = 'large_sphere'
    state = {'moved': False}

    def hook(beh, world):
        if beh.state == 'STAGE' and not state['moved']:
            state['moved'] = True
            world.obj = [2.4, -0.3]            # something nudged it

    beh, world, log = run(name, hook=hook)
    print(beh.state, beh.reason, log[-6:])
    assert beh.state == 'DONE', (beh.reason, log[-5:])


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_push_without_contact_goes_back_to_looking():
    name = 'small_sphere'
    state = {'moved': False}

    def hook(beh, world):
        # the ball vanishes sideways just as the push starts
        if beh.state == 'PUSH' and not state['moved']:
            state['moved'] = True
            yaw = world.pose[2]               # 0.7 m to the left of the line
            world.obj = [world.obj[0] - 0.7 * math.sin(yaw), world.obj[1] + 0.7 * math.cos(yaw)]

    beh, world, log = run(name, hook=hook)
    print(beh.state, beh.reason, log[-6:])
    assert any('looking for it again' in t for t in log), log
    assert beh.state == 'DONE', (beh.reason, log[-5:])


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_object_far_from_the_bay_is_not_reported_delivered():
    name = 'large_sphere'
    state = {'moved': False}

    def hook(beh, world):
        if beh.state == 'CHECK' and not state['moved']:
            state['moved'] = True
            world.obj = [-3.6, 3.6]           # it rolled into the corner
            world.vel = [0.0, 0.0]

    beh, world, log = run(name, hook=hook)
    print(beh.state, beh.reason)
    assert beh.state == 'FAILED', (beh.state, beh.reason)


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_object_hidden_in_bay_needs_a_full_look_round():
    name = 'small_sphere'
    beh, world, log = run(name, world=FakeWorld(name, hide_in_bay=True))
    print(beh.state, beh.reason)
    assert beh.state == 'DONE' and 'unverified' in beh.reason
    assert any('all round' in t for t in log)


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('name', ['large_sphere', 'small_sphere', 'cylinder'])
def test_arriving_without_nav2_success_is_enough(name):
    beh, world, log = run(name, world=FakeWorld(name, nav_never_succeeds=True))
    print(name, beh.state, beh.reason)
    assert beh.state == 'DONE', (beh.reason, log[-5:])
    assert any('at staging pose' in t for t in log)


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_estimate_error_does_not_decide_whether_a_line_exists():
    beh = DeliverBehaviour(ClearanceMap.from_yaml(MAP), Bay(), Params())
    beh.start('small_sphere')
    beh._obj = (-2.17, -1.63)                 # the estimate seen in a real run
    plan = beh._plan()
    assert plan.leg is not None and 'shifted' in plan.note


def test_object_on_the_foot_of_a_bay_wall_is_not_accepted_as_delivered():
    # real run: a cylinder left on the west wall's foot was estimated at (-0.46, 1.92)
    assert not Bay().probably_in_bay(-0.46, 1.92, 0.10)
    assert Bay().probably_in_bay(-0.38, 1.92, 0.10)


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_object_that_stops_when_pushed_is_aimed_at_the_middle_of_the_opening():
    beh = DeliverBehaviour(ClearanceMap.from_yaml(MAP), Bay(), Params())
    beh.start('cylinder')
    beh._obj = (-0.44, 1.10)                  # where a real run left it after the first push
    plan = beh._plan()
    assert plan.leg is not None and abs(plan.leg.aim[0]) < 1e-6, plan.note


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('name', ['large_sphere', 'small_sphere'])
def test_push_line_of_a_rolling_object_clears_the_ends_of_the_bay_walls(name):
    """A large sphere aimed at the middle from the east clips the wall end and is thrown off."""
    cmap = ClearanceMap.from_yaml(MAP)
    radius = OBJECTS[name]['radius']
    plan = plan_leg(START[name], radius, True, Bay(), cmap)
    assert plan.leg is not None, plan.note
    assert corner_gap(START[name], plan.leg.aim, Bay()) >= radius + 0.04


def _sighting(name, pose, target, radius):
    """Detection of an object whose centre is at `target`, seen from `pose`."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    return Detection(name, wrap(math.atan2(dy, dx) - pose[2]), math.hypot(dx, dy) - radius)


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_sighting_whose_range_lands_inside_a_pillar_is_ignored():
    """Real runs: a cylinder and a small sphere were placed on the pillar at (-1.2, -0.8)."""
    beh = DeliverBehaviour(ClearanceMap.from_yaml(MAP), Bay(), Params())
    beh.start('small_sphere')
    pose = (0.0, -2.4, math.pi / 2)
    on_pillar = _sighting('small_sphere', pose, (-1.09, -0.93), 0.10)
    free = _sighting('small_sphere', pose, (-2.2, -1.5), 0.10)
    assert beh._seen(Observation(0.0, pose, [on_pillar], 3.0), vetted=True) is None
    assert beh._seen(Observation(0.0, pose, [free], 3.0), vetted=True) is free
    assert beh._seen(Observation(0.0, pose, [on_pillar], 3.0)) is on_pillar   # CHECK etc.


class GhostWorld(FakeWorld):
    """For the first `until` seconds every range lands on the pillar at (-1.2, -0.8)."""

    def __init__(self, name, until=40.0):
        super().__init__(name)
        self.until = until

    def observe(self):
        obs = super().observe()
        if self.t < self.until:
            ghost = _sighting(self.name, self.pose, (-1.09, -0.93), self.spec['radius'])
            obs.detections[:] = [ghost]
        return obs


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('name', ['small_sphere', 'cylinder'])
def test_bad_ranges_are_waited_out_not_acted_on(name):
    beh, world, log = run(name, world=GhostWorld(name))
    print(name, beh.state, beh.reason, 't=%.0f' % world.t)
    assert beh.state == 'DONE', (beh.reason, log[-5:])
    assert any('ignored' in t for t in log)


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('slip', [False, True])
@pytest.mark.parametrize('name', ['large_sphere', 'small_sphere'])
def test_rolling_object_is_still_in_the_bay_ten_minutes_later(name, slip):
    """Nothing slows a rolling object down, so it has to be held and let go of at rest."""
    beh, world, log = run(name, world=FakeWorld(name, slip=slip))
    assert beh.state == 'DONE', (beh.reason, log[-5:])
    assert 'held against the back wall' in beh.reason, beh.reason
    world.cmd = (0.0, 0.0)
    for _ in range(6000):
        world.tick()
    print(name, 'slip' if slip else 'stall', world.obj, world.vel)
    assert Bay().in_bay(world.obj[0], world.obj[1], OBJECTS[name]['radius'])
    assert math.hypot(*world.vel) < 1e-6


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
def test_without_securing_the_ball_drifts_out_again():
    """The behaviour this feature exists for, shown on the fake world."""
    beh, world, log = run('small_sphere', params=Params(secure_rolling=False),
                          world=FakeWorld('small_sphere'))
    assert beh.state == 'DONE'
    world.cmd = (0.0, 0.0)
    for _ in range(60000):
        world.tick()
    assert not Bay().in_bay(world.obj[0], world.obj[1], 0.10)


def test_sighting_through_the_opening_is_taken_into_the_bay():
    """A range that fell short on a wall end still has a good bearing through the opening."""
    bay = Bay()
    pose = (-0.2, 0.2, math.pi / 2)
    pt = bay.through_opening(pose, (-0.17, 1.64), 0.30)
    assert pt is not None and pt[1] > 1.9 and abs(pt[0]) < 0.25
    # seen from the east, at an angle: the line of sight leaves the bay, the estimate is clamped
    pt = bay.through_opening((1.03, 0.80, 2.5), (0.12, 1.63), 0.30)
    assert pt is not None and abs(pt[0]) <= 0.25 and bay.in_bay(pt[0], pt[1], 0.30)
    assert bay.through_opening(pose, (-0.17, 1.20), 0.30) is None      # clearly outside
    assert bay.through_opening(pose, (1.0, 1.64), 0.30) is None        # beside the bay


class WallEndWorld(FakeWorld):
    """The lidar range to a ball in the bay lands on the opening line, as with a wall end."""

    def observe(self):
        obs = super().observe()
        r = self.spec['radius']
        if self.obj[1] - r > 1.65 and abs(self.obj[0]) < 0.6 and self.pose[1] < 1.4:
            for i, d in enumerate(obs.detections):
                dy = self.obj[1] - self.pose[1]
                dist = math.hypot(self.obj[0] - self.pose[0], dy)
                short = dist * (1.6 - self.pose[1]) / dy      # where the ray crosses y=1.6
                obs.detections[i] = Detection(d.name, d.bearing, short - r)
        return obs


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('name', ['large_sphere', 'small_sphere'])
def test_short_range_in_the_check_does_not_fail_the_delivery(name):
    beh, world, log = run(name, world=WallEndWorld(name))
    print(name, beh.state, beh.reason, 't=%.0f' % world.t, world.obj)
    assert beh.state == 'DONE', (beh.reason, log[-5:])
    assert Bay().in_bay(world.obj[0], world.obj[1], OBJECTS[name]['radius'])


def test_clamp_inside_puts_an_impossible_estimate_back_in_the_bay():
    bay = Bay()
    x, y = bay.clamp_inside(-0.40, 2.35, 0.30)
    assert bay.in_bay(x, y, 0.30)
    assert bay.clamp_inside(0.0, 2.0, 0.30) == (0.0, 2.0)


class SidewaysWorld(FakeWorld):
    """Close to the bay the ball is seen too far to one side, as if it were inside the wall."""

    def __init__(self, name, shift):
        super().__init__(name)
        self.shift = shift

    def observe(self):
        keep = self.obj[0]
        if self.obj[1] > 1.65 and abs(keep) < 0.6:
            self.obj[0] += self.shift
        obs = super().observe()
        self.obj[0] = keep
        return obs


@pytest.mark.skipif(not os.path.exists(MAP), reason='static map not found')
@pytest.mark.parametrize('name,shift', [('large_sphere', -0.2), ('large_sphere', 0.2),
                                        ('small_sphere', -0.2), ('small_sphere', 0.1)])
def test_ball_seen_inside_a_wall_is_still_held(name, shift):
    beh, world, log = run(name, world=SidewaysWorld(name, shift))
    print(name, shift, beh.state, beh.reason, world.obj)
    assert beh.state == 'DONE', (beh.reason, log[-5:])
    assert 'held against the back wall' in beh.reason, beh.reason
    world.cmd = (0.0, 0.0)
    for _ in range(6000):
        world.tick()
    assert Bay().in_bay(world.obj[0], world.obj[1], OBJECTS[name]['radius'])

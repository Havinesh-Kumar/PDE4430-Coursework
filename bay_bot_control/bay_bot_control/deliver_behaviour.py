"""Delivery state machine (pure logic, no ROS imports).

Each tick the ROS node hands the behaviour an Observation and gets back an
Action. Keeping the logic free of ROS lets the whole delivery run against a
fake world in the unit tests.

Sequence per object:
  SEARCH -> (APPROACH) -> LOCATE -> STAGE -> ALIGN -> REFINE -> PUSH -> SETTLE
         -> RETREAT -> CHECK -> DONE   (or FAILED with a reason)

REFINE looks at the object again from the staging pose (close range, so a much
better estimate than the first sighting) and re-plans if it is not where the
plan assumed. PUSH never finishes without having touched the object: if the
robot reaches the end of the line without contact it goes back to LOCATE.
CHECK only reports success for an object it has seen in the bay; an object that
is out of sight is looked for with a full VERIFY spin first.
"""
from dataclasses import dataclass
import math
import statistics
from typing import List, Optional, Tuple

from bay_bot_control.delivery_geometry import (
    Bay, ClearanceMap, object_position, Plan, plan_leg, plan_secure, PlanParams, wrap)

# Per-object facts: radius (m), rolls when pushed, arm angles (rad) used while
# driving up and while pushing. Radii match the world package.
OBJECTS = {
    'large_sphere': {'radius': 0.30, 'rolls': True,
                     'arms_approach': 1.05, 'arms_push': 0.78},
    'small_sphere': {'radius': 0.10, 'rolls': True,
                     'arms_approach': 0.78, 'arms_push': 0.30},
    'cylinder': {'radius': 0.10, 'rolls': False,
                 'arms_approach': 0.78, 'arms_push': 0.20},
}
# How far the robot centre stops short of the bay opening at the end of a push.
# A rolling object is released at the opening and coasts in; one that stops
# when pushed has to be carried past the entrance strip, so the robot goes in.
for _name, _spec in OBJECTS.items():
    _spec['end_dist'] = 0.80 if _spec['rolls'] else -0.20
ARMS_FOLDED = 0.0


@dataclass
class Params:
    """Tunable numbers (m, s, rad)."""

    search_turn: float = 0.30          # rad/s while spinning to search
    search_timeout: float = 30.0       # one full spin plus margin
    far_range: float = 2.6             # beyond this the range is not trusted
    approach_standoff: float = 1.8     # coarse approach stops this far short
    max_approaches: int = 3
    locate_samples: int = 8
    locate_timeout: float = 6.0
    nav_timeout: float = 90.0
    plan_shifts: Tuple[float, ...] = (0.07, 0.14)   # estimate error tried when no line
    sighting_margin: float = 0.15      # a sighting this close to a solid obstacle: bad range
    secure_rolling: bool = True        # hold a delivered rolling object against the back wall
    pin_reach: float = 0.25            # smallest robot-centre to object-edge gap when pinned
    stall_time: float = 2.0            # not advancing for this long while pressing: pinned
    stage_tol: float = 0.15            # close enough to the staging point: stop Nav2 and
    stage_accept: float = 0.40         # align ourselves (after a timeout, accept this close)
    max_stage_tries: int = 2
    align_tol: float = 0.04            # rad
    align_gain: float = 1.2
    align_max: float = 0.35
    drive_speed: float = 0.10          # m/s while closing on the object
    contact_gap: float = 0.45          # lidar front range at which arms close
    push_speed: float = 0.08
    push_end_dist: float = 0.80        # same, for the intermediate legs of a route
    max_lateral: float = 0.40          # abort push if off the line by this
    steer_gain_yaw: float = 0.8        # push steering: heading error (rad/s per rad)
    steer_gain_lat: float = 0.6        # push steering: line offset (rad/s per m)
    steer_max: float = 0.08            # push steering limit (rad/s), kept gentle
    min_front: float = 0.18            # abort push if something is this close
    push_timeout: float = 70.0
    settle_time: float = 4.0
    retreat_dist: float = 0.60
    retreat_speed: float = 0.10
    max_legs: int = 4
    refine_shift: float = 0.10         # re-stage if the close-range estimate moves the
    refine_yaw: float = 0.06           # staging pose by more than this (m, rad)
    max_refines: int = 2
    max_relocs: int = 2                # times to look for a lost object during a push
    travel_margin: float = 0.20        # no contact this far beyond the object = lost
    verify_time: float = 26.0          # one full spin at search_turn, plus margin
    tour: Tuple[Tuple[float, float, float], ...] = (
        (0.0, -1.0, 0.0), (1.8, 2.2, 3.14), (-1.8, 0.0, 0.0))
    stop_after: str = ''               # '', 'locate', 'stage' or 'push' (testing)


@dataclass
class Detection:
    """One camera/lidar detection: bearing (rad, left positive) and range (m)."""

    name: str
    bearing: float
    range_m: float


@dataclass
class Observation:
    """Everything the behaviour is told on each tick."""

    now: float
    pose: Tuple[float, float, float]      # x, y, yaw in the map frame
    detections: List[Detection]
    front_min: float                      # lidar range straight ahead
    scan_ok: bool = True
    nav: str = 'idle'                     # idle | active | succeeded | failed


@dataclass
class Action:
    """What the behaviour wants done this tick."""

    cmd: Optional[Tuple[float, float]] = None   # (linear, angular); None = no command
    goal: Optional[Tuple[float, float, float]] = None
    cancel_nav: bool = False
    arms: Optional[float] = None
    text: str = ''


class DeliverBehaviour:
    """Delivers one named object into the bay."""

    def __init__(self, cmap: ClearanceMap, bay: Bay = None, params: Params = None,
                 plan_params: PlanParams = None):
        self.cmap = cmap
        self.bay = bay or Bay()
        self.p = params or Params()
        self.pp = plan_params or PlanParams()
        self.state = 'IDLE'
        self.reason = ''
        self.target = ''
        self._reset()

    # -- public ---------------------------------------------------------
    def start(self, name):
        """Begin delivering the named object."""
        if name not in OBJECTS:
            self.state, self.reason = 'FAILED', 'unknown object %s' % name
            return
        self.target = name
        self.spec = OBJECTS[name]
        self._reset()
        self.state = 'SEARCH'
        self.reason = ''

    def stop(self):
        """Abandon the delivery."""
        self.state, self.reason = 'IDLE', 'stopped'

    @property
    def active(self):
        """True while a delivery is running."""
        return self.state not in ('IDLE', 'DONE', 'FAILED')

    def step(self, obs: Observation) -> Action:
        """One control tick."""
        if not self.active:
            return Action()
        if not obs.scan_ok:
            return Action(cmd=(0.0, 0.0), text='waiting for lidar')
        if self._t0 is None:
            self._t0 = obs.now
        handler = getattr(self, '_do_' + self.state.lower())
        act = handler(obs)
        return act or Action(cmd=(0.0, 0.0))

    # -- helpers --------------------------------------------------------
    def _reset(self):
        self._t0 = None
        self._st = None              # time the current state began
        self._enter_time = None
        self._samples = []
        self._obj = None
        self._leg = None
        self._approaches = 0
        self._stage_tries = 0
        self._legs = 0
        self._tour_i = 0
        self._tours = 0
        self._start_pose = None
        self._push_origin = None
        self._nav_sent = False
        self._arms_sent = None
        self._refines = 0
        self._relocs = 0
        self._verifies = 0
        self._travel_limit = 0.0
        self._contact = False
        self._rejected = 0               # sightings ignored because the range was bad
        self._securing = False           # pushing a delivered ball against the back wall
        self._secured = False
        self._delivered_text = ''
        self._stall = None               # (position, time) when the robot last moved

    def _go(self, state, obs, text=''):
        self.state = state
        self._enter_time = obs.now
        self._nav_sent = False
        self._samples = []
        return Action(cmd=(0.0, 0.0), text=text or state)

    def _fail(self, obs, reason):
        if self._securing:
            # the object is already in the bay: not holding it is a shortfall, not a failure
            return self._done(obs, '%s; could not hold it against the back wall (%s)'
                              % (self._delivered_text, reason))
        if self.state == 'CHECK':
            reason += ' [seen from (%.2f, %.2f, yaw %.2f) at (%.2f, %.2f)]' % (
                tuple(obs.pose) + tuple(self._obj))
        self.state, self.reason = 'FAILED', reason
        return Action(cmd=(0.0, 0.0), cancel_nav=True, arms=ARMS_FOLDED,
                      text='FAILED: ' + reason)

    def _elapsed(self, obs):
        if self._enter_time is None:
            self._enter_time = obs.now
        return obs.now - self._enter_time

    def _seen(self, obs, vetted=False):
        """Return the detection of the target, or None.

        With vetted=True a sighting is ignored when the position it implies is
        inside, or hard against, something the static map says is solid. The
        bearing of a sighting is good but its range can be the lidar return of
        a pillar standing in front of the object, which puts the object inside
        the pillar. Such a sighting is skipped, so the robot keeps searching
        and gets a clean view from somewhere else.
        """
        for d in obs.detections:
            if d.name != self.target:
                continue
            if vetted and self.cmap is not None:
                x, y = object_position(obs.pose, d.bearing, d.range_m, self.spec['radius'])
                if self.cmap.clearance(x, y) < self.spec['radius'] + self.p.sighting_margin:
                    self._rejected += 1
                    continue
            return d
        return None

    def _arms(self, value):
        """Return the arm value only when it changes."""
        if self._arms_sent != value:
            self._arms_sent = value
            return value
        return None

    # -- states ---------------------------------------------------------
    def _do_search(self, obs):
        t = self._elapsed(obs)
        det = self._seen(obs, vetted=True)
        if det is not None:
            self._samples = []
            self._enter_time = obs.now
            self.state = 'LOCATE'
            return Action(cmd=(0.0, 0.0), arms=self._arms(ARMS_FOLDED),
                          text='%s seen at bearing %.2f' % (self.target, det.bearing))
        if self._tour_i >= 0 and self._nav_sent:
            # touring between waypoints
            if obs.nav == 'active':
                return Action(text='touring to waypoint %d' % self._tour_i)
            self._nav_sent = False
            self._enter_time = obs.now
            return Action(cmd=(0.0, 0.0), text='tour waypoint done')
        if t < self.p.search_timeout:
            return Action(cmd=(0.0, self.p.search_turn), arms=self._arms(ARMS_FOLDED),
                          text='searching' + (' (a sighting was ignored: its range lands on an '
                                              'obstacle)' if self._rejected else ''))
        if self._tour_i >= len(self.p.tour):
            return self._fail(obs, '%s not found' % self.target)
        goal = self.p.tour[self._tour_i]
        self._tour_i += 1
        self._nav_sent = True
        return Action(cmd=(0.0, 0.0), goal=goal, text='no sighting, touring')

    def _do_locate(self, obs):
        det = self._seen(obs, vetted=True)
        t = self._elapsed(obs)
        if det is not None:
            self._samples.append(object_position(
                obs.pose, det.bearing, det.range_m, self.spec['radius']))
            self._last_range = det.range_m
        if len(self._samples) >= self.p.locate_samples:
            xs = [s[0] for s in self._samples]
            ys = [s[1] for s in self._samples]
            self._obj = (statistics.median(xs), statistics.median(ys))
            dist = math.hypot(self._obj[0] - obs.pose[0], self._obj[1] - obs.pose[1])
            if dist > self.p.far_range and self._approaches < self.p.max_approaches:
                return self._to_approach(obs, dist)
            if self.p.stop_after == 'locate':
                return self._done(obs, 'located at (%.2f, %.2f)' % self._obj)
            return self._to_stage(obs)
        if t > self.p.locate_timeout:
            self.state = 'SEARCH'
            self._enter_time = obs.now
            return Action(cmd=(0.0, self.p.search_turn), text='lost it, searching again')
        return Action(cmd=(0.0, 0.0), text='locating %d/%d' % (
            len(self._samples), self.p.locate_samples))

    def _to_approach(self, obs, dist):
        self._approaches += 1
        ux = (self._obj[0] - obs.pose[0]) / dist
        uy = (self._obj[1] - obs.pose[1]) / dist
        gx = self._obj[0] - ux * self.p.approach_standoff
        gy = self._obj[1] - uy * self.p.approach_standoff
        self.state = 'APPROACH'
        self._enter_time = obs.now
        self._nav_sent = True
        return Action(cmd=(0.0, 0.0), goal=(gx, gy, math.atan2(uy, ux)),
                      text='far (%.1f m): approaching to (%.2f, %.2f)' % (dist, gx, gy))

    def _do_approach(self, obs):
        t = self._elapsed(obs)
        if obs.nav == 'active' and t < self.p.nav_timeout:
            return Action(text='approaching')
        # arrived, failed or timed out: look again
        self.state = 'LOCATE'
        self._samples = []
        self._enter_time = obs.now
        return Action(cmd=(0.0, 0.0), cancel_nav=(t >= self.p.nav_timeout),
                      text='approach finished, locating again')

    def _plan(self):
        """Plan from the object estimate, which is only good to about 0.15 m.

        If the estimate itself gives no line (a pillar is nearly in the way, so
        a few centimetres decide it), nearby positions are tried before giving
        up. REFINE measures again from close range and fails properly if the
        object really is somewhere that has no line.
        """
        if self._securing:
            return plan_secure(self._obj, self.spec['radius'], self.bay, self.cmap, self.pp)

        def plan_at(x, y):
            return plan_leg((x, y), self.spec['radius'], self.spec['rolls'],
                            self.bay, self.cmap, self.pp)
        plan = plan_at(*self._obj)
        if plan.leg is not None or plan.note == 'already in the bay':
            return plan
        for shift in self.p.plan_shifts:
            for k in range(8):
                ang = k * math.pi / 4
                alt = plan_at(self._obj[0] + shift * math.cos(ang),
                              self._obj[1] + shift * math.sin(ang))
                if alt.leg is not None:
                    alt.note = 'object position shifted %.2f m to find a line' % shift
                    return alt
        return plan

    def _to_stage(self, obs, count_leg=True, plan=None):
        plan = plan or self._plan()
        if plan.leg is None:
            if plan.note == 'already in the bay':
                return self._done(obs, 'already in the bay')
            return self._fail(obs, 'no push line for the object at (%.2f, %.2f): %s'
                              % (self._obj + (plan.note,)))
        self._leg = plan.leg
        if count_leg:
            self._legs += 1
        self._stage_tries = 0
        self.state = 'STAGE'
        self._enter_time = obs.now
        self._nav_sent = True
        return Action(cmd=(0.0, 0.0), goal=self._leg.stage, arms=self._arms(ARMS_FOLDED),
                      text='object at (%.2f, %.2f); staging at (%.2f, %.2f), '
                           'push line clearance %.2f m%s' % (
                               self._obj + self._leg.stage[:2] + (self._leg.clearance,
                                                                  '; ' + plan.note
                                                                  if plan.note else '')))

    def _relocate(self, obs, why):
        """Look for the object again because it is not where the plan said."""
        self._relocs += 1
        if self._relocs > self.p.max_relocs or self._legs >= self.p.max_legs:
            return self._fail(obs, 'lost the object (%s)' % why)
        self.state = 'LOCATE'
        self._enter_time = obs.now
        self._samples = []
        return Action(cmd=(0.0, 0.0), arms=self._arms(ARMS_FOLDED),
                      text='%s: looking for it again' % why)

    def _do_stage(self, obs):
        t = self._elapsed(obs)
        dist = math.hypot(obs.pose[0] - self._leg.stage[0], obs.pose[1] - self._leg.stage[1])
        # Nav2 can keep fussing over the final heading in a tight spot and never report
        # success; being at the right place is enough, ALIGN does the turning.
        arrived = obs.nav == 'succeeded' or (t > 2.0 and dist < self.p.stage_tol) or (
            t >= self.p.nav_timeout and dist < self.p.stage_accept)
        if not arrived and obs.nav == 'active' and t < self.p.nav_timeout:
            return Action(text='navigating to staging pose')
        if arrived:
            if self.p.stop_after == 'stage':
                return self._done(obs, 'at the staging pose')
            self.state = 'ALIGN'
            self._enter_time = obs.now
            return Action(cmd=(0.0, 0.0), cancel_nav=(obs.nav == 'active'),
                          text='at staging pose (%.2f m off), aligning' % dist)
        self._stage_tries += 1
        if self._stage_tries > self.p.max_stage_tries:
            return self._fail(obs, 'could not reach the staging pose')
        self._nav_sent = True
        self._enter_time = obs.now
        return Action(cmd=(0.0, 0.0), goal=self._leg.stage, cancel_nav=(obs.nav == 'active'),
                      text='staging retry %d' % self._stage_tries)

    def _do_align(self, obs):
        """Turn on the spot to the push heading."""
        err = wrap(self._leg.stage[2] - obs.pose[2])
        if abs(err) < self.p.align_tol:
            self.state = 'REFINE'
            self._enter_time = obs.now
            self._samples = []
            return Action(cmd=(0.0, 0.0), text='aligned, looking at the object again')
        if self._elapsed(obs) > 20.0:
            return self._fail(obs, 'could not align')
        w = max(-self.p.align_max, min(self.p.align_max, self.p.align_gain * err))
        if abs(w) < 0.08:
            w = math.copysign(0.08, err)
        return Action(cmd=(0.0, w), text='aligning, error %.2f rad' % err)

    def _do_refine(self, obs):
        """Re-measure the object from close range and re-plan if it moved."""
        det = self._seen(obs)
        if det is not None:
            self._samples.append(object_position(
                obs.pose, det.bearing, det.range_m, self.spec['radius']))
        if len(self._samples) < self.p.locate_samples:
            if self._elapsed(obs) > self.p.locate_timeout:
                return self._relocate(obs, 'object not in view at the staging pose')
            return Action(cmd=(0.0, 0.0), text='refining %d/%d' % (
                len(self._samples), self.p.locate_samples))
        xs = [q[0] for q in self._samples]
        ys = [q[1] for q in self._samples]
        old = self._obj
        self._obj = (statistics.median(xs), statistics.median(ys))
        if self._securing:
            # it is in the bay (CHECK said so): a measurement inside a wall is just noise
            self._obj = self.bay.clamp_inside(self._obj[0], self._obj[1], self.spec['radius'])
        plan = self._plan()
        if plan.leg is None and self._securing:
            plan = Plan(self._leg)          # keep the line already staged on
        if plan.leg is None:
            if plan.note == 'already in the bay':
                return self._done(obs, 'already in the bay')
            return self._fail(obs, 'no push line after refining: ' + plan.note)
        shift = math.hypot(plan.leg.stage[0] - self._leg.stage[0],
                           plan.leg.stage[1] - self._leg.stage[1])
        turn = abs(wrap(plan.leg.stage[2] - self._leg.stage[2]))
        if (shift > self.p.refine_shift or turn > self.p.refine_yaw) \
                and self._refines < self.p.max_refines:
            self._refines += 1
            act = self._to_stage(obs, count_leg=False, plan=plan)
            act.text = ('refined object (%.2f, %.2f) -> (%.2f, %.2f), re-staging at '
                        '(%.2f, %.2f)' % (old + self._obj + self._leg.stage[:2]))
            return act
        self._leg = plan.leg            # small correction: just use the better line
        return self._start_push(obs)

    def _start_push(self, obs):
        yaw = self._leg.stage[2]
        self._push_origin = (obs.pose[0], obs.pose[1])
        self._push_dir = (math.cos(yaw), math.sin(yaw))
        gap = ((self._obj[0] - obs.pose[0]) * self._push_dir[0]
               + (self._obj[1] - obs.pose[1]) * self._push_dir[1])
        self._travel_limit = max(gap, 0.5) + self.p.travel_margin
        self._contact = False
        self._stall = None
        self.state = 'PUSH'
        self._enter_time = obs.now
        return Action(cmd=(0.0, 0.0), arms=self._arms(self.spec['arms_approach']),
                      text='object at (%.2f, %.2f), %.2f m ahead; opening arms'
                           % (self._obj + (gap,)))

    def _do_push(self, obs):
        if self.p.stop_after == 'push':
            return self._done(obs, 'ready to push')
        t = self._elapsed(obs)
        # Offset (m, left positive) and heading error of the robot from the push line.
        yaw_line = self._leg.stage[2]
        dx = obs.pose[0] - self._leg.stage[0]
        dy = obs.pose[1] - self._leg.stage[1]
        lateral = -dx * math.sin(yaw_line) + dy * math.cos(yaw_line)
        steer = (self.p.steer_gain_yaw * wrap(yaw_line - obs.pose[2])
                 - self.p.steer_gain_lat * lateral)
        steer = max(-self.p.steer_max, min(self.p.steer_max, steer))
        aim = self._leg.aim
        # signed distance still to go to the aim point, measured along the push
        to_aim = ((aim[0] - obs.pose[0]) * self._push_dir[0]
                  + (aim[1] - obs.pose[1]) * self._push_dir[1])
        end_dist = self.spec['end_dist'] if self._leg.final else self.p.push_end_dist
        if self._securing:
            # robot centre this far from the back wall: ball held against it. The real
            # reach is not known exactly, so go on until it has been reached for certain
            end_dist = 2 * self.spec['radius'] + self.p.pin_reach
        if abs(lateral) > self.p.max_lateral:
            return self._fail(obs, 'pushed off the line (%.2f m)' % lateral)
        if t > self.p.push_timeout:
            return self._fail(obs, 'push timed out')
        if not self._contact and obs.front_min < self.p.min_front:
            return self._fail(obs, 'obstacle %.2f m ahead' % obs.front_min)
        travelled = ((obs.pose[0] - self._push_origin[0]) * self._push_dir[0]
                     + (obs.pose[1] - self._push_origin[1]) * self._push_dir[1])
        if not self._contact and (to_aim <= end_dist or travelled > self._travel_limit):
            return self._relocate(obs, 'reached the end of the line without touching it')
        if to_aim <= end_dist or self._pinned(obs):
            self.state = 'SETTLE'
            self._enter_time = obs.now
            self._securing = False
            return Action(cmd=(0.0, 0.0), text='push finished, waiting for the object to settle')
        arms = None
        if not self._contact and obs.front_min <= self.p.contact_gap:
            self._contact = True
            arms = self._arms(self.spec['arms_push'])
        if not self._contact:
            speed = self.p.drive_speed
            return Action(cmd=(speed, steer),
                          text='closing on the object, front %.2f m' % obs.front_min)
        return Action(cmd=(self.p.push_speed, steer), arms=arms,
                      text='pushing, %.2f m to aim, lateral %.2f' % (to_aim, lateral))

    def _pinned(self, obs):
        """True when the robot is pressing a ball against the back wall and not advancing."""
        if not (self._securing and self._contact):
            return False
        here = (obs.pose[0], obs.pose[1])
        if self._stall is None or math.hypot(here[0] - self._stall[0][0],
                                             here[1] - self._stall[0][1]) > 0.03:
            self._stall = (here, obs.now)
            return False
        return obs.now - self._stall[1] >= self.p.stall_time

    def _delivered(self, obs, text):
        """Report a delivery; a rolling object is first held against the back wall."""
        if self.spec['rolls'] and self.p.secure_rolling and not self._secured:
            self._obj = self.bay.clamp_inside(self._obj[0], self._obj[1], self.spec['radius'])
            plan = plan_secure(self._obj, self.spec['radius'], self.bay, self.cmap, self.pp)
            if plan.leg is None:
                return self._done(obs, '%s; not held against the back wall (%s)'
                                  % (text, plan.note))
            self._secured = True
            self._securing = True
            self._delivered_text = text
            self._refines = 0
            self._relocs = 0
            self._stall = None
            act = self._to_stage(obs, count_leg=False, plan=plan)
            act.text = '%s; holding it against the back wall, staging at (%.2f, %.2f)' % (
                text, self._leg.stage[0], self._leg.stage[1])
            return act
        if self._secured:
            text += ', held against the back wall'
        return self._done(obs, text)

    def _do_settle(self, obs):
        if self._elapsed(obs) >= self.p.settle_time:
            self.state = 'RETREAT'
            self._enter_time = obs.now
            self._retreat_origin = (obs.pose[0], obs.pose[1])
            return Action(cmd=(0.0, 0.0), arms=self._arms(ARMS_FOLDED),
                          text='releasing the object')
        return Action(cmd=(0.0, 0.0), text='settling')

    def _do_retreat(self, obs):
        if self._elapsed(obs) < 1.0:
            return Action(cmd=(0.0, 0.0), text='arms opening')
        moved = math.hypot(obs.pose[0] - self._retreat_origin[0],
                           obs.pose[1] - self._retreat_origin[1])
        if moved >= self.p.retreat_dist or self._elapsed(obs) > 12.0:
            self.state = 'CHECK'
            self._enter_time = obs.now
            self._samples = []
            return Action(cmd=(0.0, 0.0), text='backed off, checking')
        return Action(cmd=(-self.p.retreat_speed, 0.0), text='backing off')

    def _do_check(self, obs):
        det = self._seen(obs)
        t = self._elapsed(obs)
        if det is not None:
            self._samples.append(object_position(
                obs.pose, det.bearing, det.range_m, self.spec['radius']))
        if len(self._samples) >= self.p.locate_samples:
            xs = [s[0] for s in self._samples]
            ys = [s[1] for s in self._samples]
            self._obj = (statistics.median(xs), statistics.median(ys))
            r = self.spec['radius']
            if self.bay.in_bay(self._obj[0], self._obj[1], r):
                return self._delivered(obs, 'delivered: in the bay at (%.2f, %.2f)' % self._obj)
            deeper = None
            if self.spec['rolls'] and self.p.secure_rolling and self._leg is not None \
                    and self._leg.final:
                deeper = self.bay.through_opening(obs.pose, self._obj, r)
            if deeper is not None:
                # the range landed on a wall end, the bearing runs through the opening
                self._obj = deeper
                return self._delivered(
                    obs, 'delivered: seen through the opening (range fell short), '
                    'taken as (%.2f, %.2f)' % self._obj)
            margin_x = 0.2 if self.spec['rolls'] and self.p.secure_rolling else 0.05
            if self._leg is not None and self._leg.final and self.bay.probably_in_bay(
                    self._obj[0], self._obj[1], r, margin_x=margin_x):
                return self._delivered(
                    obs, 'delivered: estimated at (%.2f, %.2f), within the check tolerance'
                    % self._obj)
            if self._legs >= self.p.max_legs:
                return self._fail(obs, 'not in the bay after %d pushes, last seen at '
                                  '(%.2f, %.2f)' % ((self._legs,) + self._obj))
            dist = math.hypot(self._obj[0] - obs.pose[0], self._obj[1] - obs.pose[1])
            if dist > self.p.far_range and self._approaches < self.p.max_approaches:
                return self._to_approach(obs, dist)
            return self._to_stage(obs)
        if t > 4.0:
            if self._leg is not None and not self._leg.final:
                # intermediate leg and the object is out of sight: search again
                self.state = 'SEARCH'
                self._enter_time = obs.now
                return Action(cmd=(0.0, self.p.search_turn),
                              text='intermediate leg done, looking for it')
            if self._verifies >= 2:
                return self._fail(obs, 'lost sight of the object while checking')
            self._verifies += 1
            self.state = 'VERIFY'
            self._enter_time = obs.now
            return Action(cmd=(0.0, self.p.search_turn),
                          text='object not in view: looking all round to confirm')
        return Action(cmd=(0.0, 0.0), text='checking')

    def _do_verify(self, obs):
        """Spin once. Only an object that is nowhere in view counts as inside the bay."""
        if self._seen(obs) is not None:
            self.state = 'CHECK'
            self._enter_time = obs.now
            self._samples = []
            return Action(cmd=(0.0, 0.0), text='%s seen again, checking where it is'
                          % self.target)
        if self._elapsed(obs) > self.p.verify_time:
            return self._done(obs, 'not visible anywhere after a full look round, so '
                              'assumed inside the bay (unverified)')
        return Action(cmd=(0.0, self.p.search_turn), text='looking all round')

    def _done(self, obs, text):
        self.state, self.reason = 'DONE', text
        return Action(cmd=(0.0, 0.0), cancel_nav=True, text=text)

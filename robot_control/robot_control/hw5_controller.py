"""Subsumption layers around the HW2 controller. The sweep drives, and higher layers take over when they must."""
import math
from collections import Counter

from hw5_coverage.layers import arbitrate

LOOKAHEAD = 0.4  # m, aim this far ahead along the lane, so a lane started off the line is back on it within about a metre
MAX_APPROACH = math.radians(10)  # steepest angle to rejoin the lane at, kept under the controller's 12 degree re-aim limit


class CoverageController:
    def __init__(self, sweep, make_controller, tags, bounds, feed=None):
        self.sweep, self.make_controller, self.tags, self.bounds = sweep, make_controller, tags, bounds
        self.targets = list(sweep.waypoints)  # the real waypoints, the sweep's own list gets a moving aim point while driving
        self.feed = feed  # returns (sigma, seconds since a tag), so the node can keep calling step(pose, t)
        self.layer = 'sweep'
        self.counts = Counter()
        self.stop_reason = ''
        self.override = None
        self.override_kind = ''
        self.attempt = 0
        self.override_start = 0.0
        self.hold_start = None
        self.lost = 0.0  # total time the sweep spent suppressed, so its clocks and timeouts ignore it

    @property
    def done(self):
        return self.sweep.done or bool(self.stop_reason)

    @property
    def phase(self):
        return self.sweep.phase if self.layer == 'sweep' else self.layer

    i = property(lambda self: self.sweep.i)
    done_wp = property(lambda self: self.sweep.done_wp)
    timeouts = property(lambda self: self.sweep.timeouts)
    reaims = property(lambda self: self.sweep.reaims)

    def step(self, pose, t, sigma=None, since_tag=None):
        if sigma is None:
            sigma, since_tag = self.feed()
        waypoint = self.sweep.waypoints[min(self.sweep.i, len(self.sweep.waypoints) - 1)][:2]
        if self.override is not None and self.override.done and self.override_kind == 'relocalize':
            self.attempt += 1  # it turned to face the tag and still saw nothing
        action = arbitrate(pose, sigma, since_tag, waypoint, self.tags, self.bounds, self.attempt)
        self.counts[action.kind] += 1
        self.layer = action.kind
        if action.kind == 'stop':
            self.stop_reason = f'filter lost (sigma {sigma:.2f} m, {since_tag:.0f} s since a tag)'
            return (0.0, 0.0)
        if action.kind == 'sweep':
            self.aim(pose)
            if self.hold_start is not None:
                self.lost += t - self.hold_start
                self.hold_start = self.override = None
                self.attempt = 0
            return self.sweep.step(pose, t - self.lost)
        if self.hold_start is None:
            self.hold_start = t
        if self.override is None or self.override.done:
            target = action.target or pose[:2]  # relocalize turns in place
            heading = action.heading
            if heading is None:
                heading = math.atan2(waypoint[1] - target[1], waypoint[0] - target[0])
            self.override, self.override_kind = self.make_controller([(*target, heading)]), action.kind
            self.override_start = t
        return self.override.step(pose, t - self.override_start)

    def aim(self, pose):
        i = self.sweep.i
        if i >= len(self.targets):
            return
        gx, gy, theta = self.targets[i]
        if self.sweep.phase in ('face', 'drive') and i > 0:
            sx, sy, _ = self.targets[i - 1]
            length = math.hypot(gx - sx, gy - sy)
            ux, uy = (gx - sx) / length, (gy - sy) / length
            along = max((pose[0] - sx) * ux + (pose[1] - sy) * uy, 0.0)
            off = abs((pose[0] - sx) * uy - (pose[1] - sy) * ux)
            ahead = min(along + max(LOOKAHEAD, off / math.tan(MAX_APPROACH)), length)
            gx, gy = sx + ahead * ux, sy + ahead * uy
        self.sweep.waypoints[i] = (gx, gy, theta)

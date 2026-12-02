"""Behavior layers in priority order (Lecture 16, subsumption): stop, return_inside, relocalize, sweep."""
import math
from dataclasses import dataclass

SIGMA_RELOC = 0.07
GAP_RELOC = 20.0
SIGMA_STOP = 0.20
BOUND_TOL = 0.05
TAG_RANGE = (1.0, 3.6)  # m, closer tags are too close to see and farther ones are lost in the poor light
TAG_MAX_ANGLE = math.radians(50)


@dataclass(frozen=True)
class Action:
    kind: str
    target: tuple = None
    heading: float = None


def viewing_angle(x, y, tag):
    tx, ty, yaw = tag
    return abs(math.remainder(math.atan2(y - ty, x - tx) - yaw, 2 * math.pi))


def arbitrate(pose, sigma, since_tag, waypoint, tags, bounds, attempt=0, relocalize=True):
    x, y, _ = pose
    if sigma > SIGMA_STOP:
        return Action('stop')
    x0, y0, x1, y1 = bounds
    if not (x0 - BOUND_TOL <= x <= x1 + BOUND_TOL and y0 - BOUND_TOL <= y <= y1 + BOUND_TOL):
        return Action('return_inside', target=(min(max(x, x0), x1), min(max(y, y0), y1)))
    if relocalize and (sigma > SIGMA_RELOC or since_tag > GAP_RELOC):
        in_view = [t for t in tags if TAG_RANGE[0] <= math.dist((x, y), t[:2]) <= TAG_RANGE[1]
                   and viewing_angle(x, y, t) <= TAG_MAX_ANGLE]
        if in_view:
            order = sorted(in_view, key=lambda t: math.dist((x, y), t[:2]))
        else:
            order = sorted(tags, key=lambda t: viewing_angle(x, y, t))
        tag = order[attempt % len(order)]
        return Action('relocalize', heading=math.atan2(tag[1] - y, tag[0] - x))
    return Action('sweep', target=waypoint)

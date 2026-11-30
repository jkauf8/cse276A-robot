"""Behavior layers in priority order (Lecture 16, subsumption). Highest first they are stop, boundary, relocalize and sweep."""
import math
from dataclasses import dataclass

SIGMA_RELOC = 0.10
GAP_RELOC = 6.0
SIGMA_STOP = 0.20
GAP_STOP = 20.0
BOUND_TOL = 0.05
TAG_MIN_RANGE = 0.6  # m, closer tags are too close or too far off axis to see


@dataclass(frozen=True)
class Action:
    kind: str
    target: tuple = None
    heading: float = None


def arbitrate(pose, sigma, since_tag, waypoint, tags, bounds, attempt=0):
    x, y, _ = pose
    if sigma > SIGMA_STOP or since_tag > GAP_STOP:
        return Action('stop')
    x0, y0, x1, y1 = bounds
    if not (x0 - BOUND_TOL <= x <= x1 + BOUND_TOL and y0 - BOUND_TOL <= y <= y1 + BOUND_TOL):
        return Action('return_inside', target=(min(max(x, x0), x1), min(max(y, y0), y1)))
    if sigma > SIGMA_RELOC or since_tag > GAP_RELOC:
        far = sorted((t for t in tags if math.dist((x, y), t) >= TAG_MIN_RANGE), key=lambda t: math.dist((x, y), t))
        tag = far[attempt % len(far)]
        return Action('relocalize', heading=math.atan2(tag[1] - y, tag[0] - x))
    return Action('sweep', target=waypoint)

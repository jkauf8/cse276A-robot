"""Run a sweep through the coverage grid with a bounded sideways error on each lane."""
import math
import random

from hw2_localization.ekf import wrap
from hw4_planning.export import CRUISE_SPEED, PAUSE, TURN_RATE
from hw5_coverage.coverage import CoverageGrid


def simulate(points, width, eps=0.0, seed=0, arena=3.048):
    rng = random.Random(seed)
    path = []
    for i in range(0, len(points), 2):
        offset = rng.uniform(-eps, eps)
        path += [(x + offset, y) for x, y in points[i:i + 2]]
    grid = CoverageGrid(arena)
    grid.mark(path, width)
    return grid


def duration(points, heading=math.pi / 2):
    t = 0.0
    for (ax, ay), (bx, by) in zip(points, points[1:]):
        length = math.hypot(bx - ax, by - ay)
        if length == 0:
            continue
        target = math.atan2(by - ay, bx - ax)
        turn = abs(wrap(target - heading))
        if turn > 0.02:
            t += turn / TURN_RATE + PAUSE
        heading = target
        t += length / CRUISE_SPEED + PAUSE
    return t


def coverage_curve(points, width, arena=3.048, heading=math.pi / 2):
    grid = CoverageGrid(arena)
    curve = []
    for k in range(1, len(points)):
        grid.mark(points[k - 1:k + 1], width)
        curve.append((duration(points[:k + 1], heading), grid.fraction()))
    return curve

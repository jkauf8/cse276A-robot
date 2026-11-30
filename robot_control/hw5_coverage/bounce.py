"""Random-bounce baseline. The robot wanders straight and, at the virtual wall, turns to a random heading that points back in."""
import math
import random

MIN_LEG = 0.1


def exit_point(x, y, heading, low, high):
    dx, dy = math.cos(heading), math.sin(heading)
    ts = []
    if dx > 1e-9:
        ts.append((high - x) / dx)
    elif dx < -1e-9:
        ts.append((low - x) / dx)
    if dy > 1e-9:
        ts.append((high - y) / dy)
    elif dy < -1e-9:
        ts.append((low - y) / dy)
    t = min(ts)
    return min(max(x + t * dx, low), high), min(max(y + t * dy, low), high), t


def bounce(arena, inset, legs, seed=0):
    rng = random.Random(seed)
    low, high = inset, arena - inset
    x, y = low, low
    points = [(x, y)]
    for _ in range(legs):
        while True:
            nx, ny, t = exit_point(x, y, rng.uniform(0.0, 2 * math.pi), low, high)
            if t >= MIN_LEG:
                break
        x, y = nx, ny
        points.append((x, y))
    return points

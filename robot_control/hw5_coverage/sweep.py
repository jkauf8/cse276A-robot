"""Lawnmower sweep of an empty square, the one-cell case of cell decomposition (Lecture 12)."""
import math

import numpy as np


def lanes(arena, inset, spacing):
    low, high = inset, arena - inset
    xs = np.linspace(low, high, math.ceil((high - low) / spacing) + 1)  # a little under spacing apart, so the last lane lands on the wall
    points = []
    for i, x in enumerate(xs):
        ends = (low, high) if i % 2 == 0 else (high, low)
        points += [(x, ends[0]), (x, ends[1])]
    return points

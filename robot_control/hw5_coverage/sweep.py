import math

import numpy as np


def lanes(arena, inset, spacing, end_inset=None):
    low, high = inset, arena - inset
    end = inset if end_inset is None else end_inset
    xs = np.linspace(low, high, math.ceil((high - low) / spacing) + 1)
    points = []
    for i, x in enumerate(xs):
        ends = (end, arena - end) if i % 2 == 0 else (arena - end, end)
        points += [(x, ends[0]), (x, ends[1])]
    return points

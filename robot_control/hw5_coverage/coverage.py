"""Grid of floor cells the robot body has passed over (the approximate cell decomposition of Lecture 12)."""
import numpy as np


class CoverageGrid:
    def __init__(self, arena, cell=0.01):
        self.arena = arena
        self.cell = cell
        self.n = round(arena / cell)
        self.covered = np.zeros((self.n, self.n), dtype=bool)
        self.centers = (np.arange(self.n) + 0.5) * cell

    def mark(self, path, width):
        radius = width / 2
        xs, ys = np.meshgrid(self.centers, self.centers, indexing='ij')
        for (ax, ay), (bx, by) in zip(path, path[1:]):
            dx, dy = bx - ax, by - ay
            length2 = dx * dx + dy * dy
            t = np.clip(((xs - ax) * dx + (ys - ay) * dy) / length2, 0.0, 1.0) if length2 else 0.0
            self.covered |= np.hypot(xs - (ax + t * dx), ys - (ay + t * dy)) <= radius

    def fraction(self, rect=None):
        if rect is None:
            return float(self.covered.mean())
        x0, y0, x1, y1 = rect
        inside = np.outer((self.centers >= x0) & (self.centers <= x1), (self.centers >= y0) & (self.centers <= y1))
        return float(self.covered[inside].mean())

"""Laptop plots of one real run from its log: estimated trajectory, covered floor, coverage over time (numpy, matplotlib)."""
import argparse
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.colors import ListedColormap  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from hw4_planning.export import CONFIG, from_start_frame  # noqa: E402
from hw5_coverage.coverage import CoverageGrid  # noqa: E402
from hw5_coverage.sim import coverage_curve  # noqa: E402
from hw5_coverage.sweep import lanes  # noqa: E402
from hw5_coverage.world import load_world  # noqa: E402

GREEN, ORANGE = '#3aa17e', '#d9782d'
MAX_LEG = 0.25  # m, the robot moves at most 0.11 m between samples, so a longer leg is a tag fix moving the estimate
MAX_TICK = 0.1  # m, the robot moves at most 0.03 m per tick


def load_path(csv_path, world):
    with open(csv_path) as f:
        rows = list(csv.DictReader(f))
    return [float(r['t']) for r in rows], [from_start_frame(world, (float(r['x']), float(r['y']))) for r in rows]


def coverage_over_time(t, points, width, arena, step=4):
    grid = CoverageGrid(arena)
    curve = []
    for k in range(step, len(points), step):
        if np.hypot(points[k][0] - points[k - step][0], points[k][1] - points[k - step][1]) <= MAX_LEG:
            grid.mark(points[k - step:k + 1], width)
        curve.append((t[k], grid.fraction()))
    return grid, curve


def draw_floor(ax, world):
    a = world.arena
    ax.plot([0, a, a, 0, 0], [0, 0, a, a, 0], 'k-', lw=2)
    ax.plot([world.inset, a - world.inset, a - world.inset, world.inset, world.inset],
            [world.end_inset, world.end_inset, a - world.end_inset, a - world.end_inset, world.end_inset],
            '--', color='grey', lw=1, label='virtual wall')
    for i, (x, y) in world.landmarks.items():
        ax.plot(x, y, 's', color='black', ms=6)
        ax.annotate(str(i), (x, y), textcoords='offset points', xytext=(7 if x < a / 2 else -12, 5 if y < a / 2 else -12), fontsize=8)
    ax.plot(*world.start, 'o', color='tab:blue', ms=9, label='start')
    ax.set_xlim(-0.15, a + 0.15)
    ax.set_ylim(-0.15, a + 0.15)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')


def plot_trajectory(world, t, points, out):
    fig, ax = plt.subplots(figsize=(7, 7))
    draw_floor(ax, world)
    segments = np.stack([points[:-1], points[1:]], axis=1)
    driven = np.hypot(*(segments[:, 1] - segments[:, 0]).T) <= MAX_TICK  # leave out the tag-fix jumps
    lines = LineCollection(segments[driven], array=np.array(t[:-1])[driven], cmap='viridis', lw=1.2)
    ax.add_collection(lines)
    ax.plot(*points[-1], '*', color='tab:red', ms=14, label='end')
    fig.colorbar(lines, ax=ax, fraction=0.046, pad=0.04, label='time (s)')
    ax.set_title('Trajectory (filter pose)')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=3, fontsize=8)
    fig.savefig(out, dpi=150, bbox_inches='tight')
    plt.close(fig)


def plot_covered(world, grid, ideal, out):
    fig, ax = plt.subplots(figsize=(7, 7))
    a = world.arena
    ax.imshow(grid.covered.T, origin='lower', extent=(0, a, 0, a), cmap=ListedColormap(['#e6e6e6', GREEN]), zorder=0)
    draw_floor(ax, world)
    ax.set_title(f'Floor covered by the robot body: {100 * grid.fraction():.0f}% '
                 f'(the planned sweep reaches {100 * ideal.fraction():.0f}%)')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=2, fontsize=8)
    fig.savefig(out, dpi=150, bbox_inches='tight')
    plt.close(fig)


def plot_over_time(curve, ideal_curve, out):
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(*zip(*ideal_curve), '--', color=ORANGE, lw=2, label='planned sweep (speed model)')
    ax.plot(*zip(*curve), color=GREEN, lw=2, label='this run')
    ax.set_xlabel('time (s)')
    ax.set_ylabel('fraction of the floor covered')
    ax.set_ylim(0, 1)
    ax.grid(alpha=0.3)
    ax.legend(loc='lower right')
    fig.savefig(out, dpi=150, bbox_inches='tight')
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('log')
    ap.add_argument('--world', default=os.path.join(CONFIG, 'hw5_world.yaml'), help='the world the run used, if it differs from the current one')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', '..', 'logs', 'hw5'))
    args = ap.parse_args()
    world = load_world(args.world)
    t, points = load_path(args.log, world)
    grid, curve = coverage_over_time(t, points, world.body, world.arena)
    sweep = lanes(world.arena, world.inset, world.spacing, world.end_inset)
    ideal = CoverageGrid(world.arena)
    ideal.mark(sweep, world.body)
    os.makedirs(args.out, exist_ok=True)
    plot_trajectory(world, t, points, os.path.join(args.out, 'run_trajectory.png'))
    plot_covered(world, grid, ideal, os.path.join(args.out, 'run_covered.png'))
    plot_over_time(curve, coverage_curve(sweep, world.body), os.path.join(args.out, 'run_coverage_time.png'))
    print(f'run: {t[-1]:.0f} s, {100 * grid.fraction():.1f}% of the floor covered, planned sweep {100 * ideal.fraction():.1f}%')


if __name__ == '__main__':
    main()

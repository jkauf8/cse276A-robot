"""Laptop plot of coverage over time for the sweep and the random bounce (numpy, matplotlib)."""
import argparse
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from hw5_coverage.bounce import bounce  # noqa: E402
from hw5_coverage.sim import coverage_curve  # noqa: E402
from hw5_coverage.sweep import lanes  # noqa: E402

ARENA, INSET, BODY, SPACING = 3.048, 0.15, 0.165, 0.12
LEGS, SEEDS = 150, 20
SWEEP_COLOR, BOUNCE_COLOR = '#3aa17e', '#d9782d'


def resample(curve, times):
    ts, fs = zip(*curve)
    return np.interp(times, (0.0,) + ts, (0.0,) + fs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', '..', 'logs', 'hw5'))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    sweep = coverage_curve(lanes(ARENA, INSET, SPACING), BODY)
    sweep_time = sweep[-1][0]
    times = np.linspace(0, 2 * sweep_time, 400)
    runs = np.array([resample(coverage_curve(bounce(ARENA, INSET, LEGS, seed), BODY), times) for seed in range(SEEDS)])
    mean = runs.mean(axis=0)

    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(times, resample(sweep, times), color=SWEEP_COLOR, lw=2, label='sweep')
    ax.plot(times, mean, color=BOUNCE_COLOR, lw=2, label=f'random bounce (mean of {SEEDS})')
    ax.fill_between(times, runs.min(axis=0), runs.max(axis=0), color=BOUNCE_COLOR, alpha=0.2)
    ax.set_xlabel('time (s, from the HW4 speed, turn rate and pause)')
    ax.set_ylabel('fraction of the floor covered')
    ax.set_ylim(0, 1)
    ax.grid(alpha=0.3)
    ax.legend(loc='lower right')
    fig.savefig(os.path.join(args.out, 'sim_coverage.png'), dpi=140, bbox_inches='tight')

    print(f'sweep: {sweep_time:.0f} s, final {sweep[-1][1]:.3f}')
    print(f'bounce at the same time: mean {np.interp(sweep_time, times, mean):.3f}, '
          f'range {np.interp(sweep_time, times, runs.min(axis=0)):.3f} to {np.interp(sweep_time, times, runs.max(axis=0)):.3f}')
    print(f'bounce at twice that time: mean {mean[-1]:.3f}')
    for target in (0.5, 0.8, 0.9):
        hit = times[np.argmax(mean >= target)] if (mean >= target).any() else None
        print(f'bounce reaches {target:.0%} at', f'{hit:.0f} s' if hit is not None else 'not within 2x the sweep time')


if __name__ == '__main__':
    main()

import os

import pytest

from hw5_coverage.plot_run import coverage_over_time, load_path
from hw5_coverage.world import load_world

WORLD_FILE = os.path.join(os.path.dirname(__file__), '..', 'config', 'hw5_world.yaml')


@pytest.fixture(scope='module')
def world():
    return load_world(WORLD_FILE)


def write_log(path, rows):
    path.write_text('t,x,y\n' + ''.join(f'{t},{x},{y}\n' for t, x, y in rows))


def test_the_log_poses_come_back_in_the_floor_frame(world, tmp_path):
    log = tmp_path / 'run.csv'
    write_log(log, [(0.05, 0.0, 0.0), (0.10, 1.0, 0.0), (0.15, 0.0, -1.0)])
    t, points = load_path(log, world)
    assert t == [0.05, 0.10, 0.15]
    assert points[0] == pytest.approx((0.0825, 0.075))  # the corner start
    assert points[1] == pytest.approx((0.0825, 1.075))  # one metre ahead of the start is one metre up the floor
    assert points[2] == pytest.approx((1.0825, 0.075))  # one metre to its right is one metre along the floor


def test_coverage_grows_over_time_and_ends_at_the_area_the_path_swept(world, tmp_path):
    log = tmp_path / 'run.csv'
    write_log(log, [(0.05 * k, 2.748 * k / 100, 0.0) for k in range(101)])  # one straight pass, the length of a lane
    t, points = load_path(log, world)
    grid, curve = coverage_over_time(t, points, world.body, world.arena)
    fractions = [f for _, f in curve]
    assert all(b >= a for a, b in zip(fractions, fractions[1:]))
    assert curve[-1][0] == pytest.approx(5.0)
    assert fractions[-1] == pytest.approx(0.0511, rel=0.05)  # (0.165 * 2.748 + pi * 0.0825**2) / 3.048**2
    assert grid.fraction() == fractions[-1]


def test_a_jump_of_the_estimate_is_not_counted_as_the_robot_driving_across_the_floor(world, tmp_path):
    log = tmp_path / 'run.csv'
    write_log(log, [(0.0, 0.0, 0.0), (0.05, 0.05, 0.0), (0.10, 2.0, 0.0)])  # 5 cm of driving, then a tag fix moves it 1.95 m
    t, points = load_path(log, world)
    grid, _ = coverage_over_time(t, points, world.body, world.arena, step=1)
    # only the 5 cm leg is swept: (0.165 * 0.05 + pi * 0.0825**2) / 3.048**2
    assert grid.fraction() == pytest.approx(0.0032, rel=0.2)

import math
import os

import pytest
import yaml

from hw5_coverage.export import sweep, to_start_frame, waypoints, write_localization_yaml
from hw5_coverage.world import load_world

WORLD_FILE = os.path.join(os.path.dirname(__file__), '..', 'config', 'hw5_world.yaml')


@pytest.fixture(scope='module')
def world():
    return load_world(WORLD_FILE)


def test_the_start_frame_has_the_start_at_the_origin_forward_up_the_floor_and_right_along_the_floor_x(world):
    assert to_start_frame(world, world.start) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert to_start_frame(world, (0.15, 1.15)) == pytest.approx((1.0, 0.0), abs=1e-9)
    assert to_start_frame(world, (1.15, 0.15)) == pytest.approx((0.0, -1.0), abs=1e-9)


def test_sweep_waypoints_start_with_a_full_lane_then_a_right_turn_for_the_shift(world):
    wps = waypoints(world, sweep(world))
    assert len(wps) == 48  # 24 lanes, 2 ends each
    (x0, y0, t0), (x1, y1, t1) = wps[0], wps[1]
    assert (x0, y0, t0) == pytest.approx((0.07, 0.0, 0.0), abs=1e-9)  # the lane starts 0.22 - 0.15 ahead of the start mark
    assert (x1, y1) == pytest.approx((2.678, 0.0), abs=1e-9)  # up to 3.048 - 0.22 on the floor, 2.678 ahead of the start
    assert t1 == pytest.approx(-math.pi / 2)


def test_tag_map_has_every_tag_in_the_start_frame_facing_inward(world, tmp_path):
    out = tmp_path / 'loc.yaml'
    write_localization_yaml(out, world)
    params = yaml.safe_load(out.read_text())['/**']['ros__parameters']
    tags = params['tags']
    assert tags['ids'] == list(range(12))
    by_id = {i: (x, y, yaw) for i, x, y, yaw in zip(tags['ids'], tags['x'], tags['y'], tags['yaw'])}
    # bottom wall tag 0 at floor (0.762, 0): start frame (-0.15, -0.612), faces floor +y, which is the robot's forward
    assert by_id[0] == pytest.approx((-0.15, -0.612, 0.0), abs=1e-3)
    # right wall tag 4 at floor (3.048, 1.524): start frame (1.374, -2.898), faces floor -x, the robot's left
    assert by_id[4] == pytest.approx((1.374, -2.898, math.pi / 2), abs=1e-3)
    # top wall tag 7 at floor (1.524, 3.048): start frame (2.898, -1.374), faces back at the robot
    assert by_id[7][:2] == pytest.approx((2.898, -1.374), abs=1e-3)
    assert abs(by_id[7][2]) == pytest.approx(math.pi, abs=1e-3)
    # left wall tag 10 at floor (0, 1.524): start frame (1.374, 0.15), faces floor +x, the robot's right
    assert by_id[10] == pytest.approx((1.374, 0.15, -math.pi / 2), abs=1e-3)
    assert params['ekf']['gate'] == 1000.0
    assert params['log_dir'] == '/home/ubuntu/hw5_logs'


def test_the_virtual_wall_is_the_inset_rectangle_in_the_start_frame_and_contains_the_start_mark(world, tmp_path):
    out = tmp_path / 'loc.yaml'
    write_localization_yaml(out, world)
    params = yaml.safe_load(out.read_text())['/**']['ros__parameters']
    # floor x in [0.15, 2.898], y in [0.22, 2.828] but reaching down to the start mark at y = 0.15:
    # forward = floor y - 0.15 in [0, 2.678], left = 0.15 - floor x in [-2.748, 0]
    assert params['virtual_wall'] == pytest.approx([0.0, -2.748, 2.678, 0.0], abs=1e-3)

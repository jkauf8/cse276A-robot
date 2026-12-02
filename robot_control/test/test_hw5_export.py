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
    assert to_start_frame(world, (0.0825, 1.075)) == pytest.approx((1.0, 0.0), abs=1e-9)
    assert to_start_frame(world, (1.0825, 0.075)) == pytest.approx((0.0, -1.0), abs=1e-9)


def test_sweep_waypoints_start_with_a_full_lane_then_a_right_turn_for_the_shift(world):
    wps = waypoints(world, sweep(world))
    assert len(wps) == 50
    (x0, y0, t0), (x1, y1, t1) = wps[0], wps[1]
    assert (x0, y0, t0) == pytest.approx((0.095, -0.0375, 0.0), abs=1e-9)  # lane at floor x = 0.12, from y = 0.17: 0.095 ahead and 0.0375 right of the start
    assert (x1, y1) == pytest.approx((2.803, -0.0375), abs=1e-9)  # up to floor y = 3.048 - 0.17
    assert t1 == pytest.approx(-math.pi / 2)


def test_tag_map_has_every_tag_in_the_start_frame_facing_inward(world, tmp_path):
    out = tmp_path / 'loc.yaml'
    write_localization_yaml(out, world)
    params = yaml.safe_load(out.read_text())['/**']['ros__parameters']
    tags = params['tags']
    assert tags['ids'] == list(range(12))
    by_id = {i: (x, y, yaw) for i, x, y, yaw in zip(tags['ids'], tags['x'], tags['y'], tags['yaw'])}
    assert by_id[0] == pytest.approx((-0.1004, -0.6795, 0.0), abs=1e-3)  # on the floor at (0.762, -0.0254), set back an inch from the tape
    assert by_id[4] == pytest.approx((1.449, -2.9655, math.pi / 2), abs=1e-3)
    assert by_id[7][:2] == pytest.approx((2.973, -1.4415), abs=1e-3)
    assert abs(by_id[7][2]) == pytest.approx(math.pi, abs=1e-3)
    assert by_id[10] == pytest.approx((1.449, 0.0825, -math.pi / 2), abs=1e-3)
    assert params['ekf']['gate'] == 1000.0
    assert params['log_dir'] == '/home/ubuntu/hw5_logs'


def test_the_virtual_wall_is_the_inset_rectangle_in_the_start_frame_and_contains_the_start_mark(world, tmp_path):
    out = tmp_path / 'loc.yaml'
    write_localization_yaml(out, world)
    params = yaml.safe_load(out.read_text())['/**']['ros__parameters']
    assert params['virtual_wall'] == pytest.approx([0.0, -2.8455, 2.803, 0.0], abs=1e-3)

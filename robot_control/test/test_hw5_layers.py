import math
import os

import yaml

from hw5_coverage.layers import arbitrate

BOUNDS = (0.15, 0.30, 2.898, 2.50)  # x0, y0, x1, y1, not a square so the axes cannot be mixed up
TAGS = [(1.0, 1.3, -math.pi / 2), (1.0, 3.0, -math.pi / 2)]  # x, y, yaw (the way the tag faces)
WAYPOINT = (1.5, 2.0)


def decide(pose=(1.0, 1.0, 0.0), sigma=0.03, since_tag=1.0, tags=TAGS, attempt=0):
    return arbitrate(pose, sigma, since_tag, WAYPOINT, tags, BOUNDS, attempt)


def test_with_a_healthy_estimate_inside_the_walls_the_robot_sweeps():
    action = decide()
    assert action.kind == 'sweep'
    assert action.target == WAYPOINT


def test_a_stretch_without_a_tag_that_still_has_a_confident_estimate_does_not_interrupt_the_sweep():
    assert decide(since_tag=15.0, sigma=0.04).kind == 'sweep'  # healthy lane ends go 13 s blind with sigma under 0.05


def test_a_long_gap_or_a_growing_uncertainty_sends_the_robot_to_face_a_tag_it_can_see_head_on():
    # the tag at (1.0, 1.3) is 0.3 m away, too close, so the one at (1.0, 3.0), 2 m straight up and facing down, is picked
    for action in (decide(since_tag=21.0), decide(sigma=0.08)):
        assert action.kind == 'relocalize'
        assert abs(action.heading - math.pi / 2) < 1e-9


def test_at_the_top_end_of_lane_16_it_picks_a_tag_it_can_see_and_not_the_one_beside_it_seen_edge_on():
    with open(os.path.join(os.path.dirname(__file__), '..', 'config', 'hw5_localization.yaml')) as f:
        params = yaml.safe_load(f)['/**']['ros__parameters']
    tags = params['tags']
    tag_map = list(zip(tags['x'], tags['y'], tags['yaw']))
    # at the top end of the lane, tag 7 is 0.68 m away along the wall, seen edge-on. Tag 9 on the left wall is 2.24 m away and
    # 14 degrees off head-on: atan2(0.15 - -2.02, 2.136 - 2.678) = atan2(2.17, -0.542) = 1.8135
    action = arbitrate((2.678, -2.02, 3.06), 0.03, 21.0, WAYPOINT, tag_map, params['virtual_wall'])
    assert action.kind == 'relocalize'
    assert abs(action.heading - 1.8135) < 0.01


def test_past_the_virtual_wall_the_robot_goes_back_inside_even_if_it_also_needs_a_tag():
    action = decide(pose=(0.05, 1.5, 0.0), since_tag=21.0)
    assert action.kind == 'return_inside'
    assert action.target == (0.15, 1.5)
    assert decide(pose=(1.0, 0.10, 0.0)).target == (1.0, 0.30)


def test_a_few_centimetres_past_the_wall_is_tolerated_so_a_lane_on_the_inset_does_not_chatter():
    assert decide(pose=(0.12, 1.5, 0.0)).kind == 'sweep'
    assert decide(pose=(1.0, 0.27, 0.0)).kind == 'sweep'


def test_a_lost_filter_stops_the_robot_whatever_else_is_true():
    assert decide(pose=(0.05, 1.5, 0.0), sigma=0.25).kind == 'stop'
    assert decide(since_tag=50.0).kind == 'stop'


def test_each_failed_attempt_to_find_a_tag_moves_on_to_the_next_most_head_on_tag():
    # from (1, 1): both 1.5 to 2 m away, the east one faces west straight at the robot, the north one faces it 30 degrees off
    tags = [(2.5, 1.0, math.pi), (1.0, 3.0, -math.pi / 2 + math.radians(30))]

    def heading(attempt):
        return decide(since_tag=21.0, tags=tags, attempt=attempt).heading

    assert abs(heading(0) - 0.0) < 1e-9
    assert abs(heading(1) - math.pi / 2) < 1e-9
    assert abs(heading(2) - 0.0) < 1e-9


def test_a_tag_that_would_be_seen_edge_on_is_never_chosen_while_a_visible_one_exists():
    tags = [(2.5, 1.0, math.pi / 2), (1.0, 3.0, -math.pi / 2)]  # the east tag faces north, so the robot sees it edge-on
    assert abs(decide(since_tag=21.0, tags=tags).heading - math.pi / 2) < 1e-9

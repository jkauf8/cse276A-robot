import math

from hw5_coverage.layers import arbitrate

BOUNDS = (0.15, 0.30, 2.898, 2.50)  # x0, y0, x1, y1, not a square so the axes cannot be mixed up
TAGS = [(1.0, 1.3), (1.0, 3.0)]
WAYPOINT = (1.5, 2.0)


def decide(pose=(1.0, 1.0, 0.0), sigma=0.03, since_tag=1.0):
    return arbitrate(pose, sigma, since_tag, WAYPOINT, TAGS, BOUNDS)


def test_with_a_healthy_estimate_inside_the_walls_the_robot_sweeps():
    action = decide()
    assert action.kind == 'sweep'
    assert action.target == WAYPOINT


def test_after_a_long_gap_without_a_tag_the_robot_turns_to_face_a_tag_at_least_half_a_metre_away():
    action = decide(since_tag=7.0)
    assert action.kind == 'relocalize'
    # the tag at (1.0, 1.3) is only 0.3 m away, so the one at (1.0, 3.0), straight up, is picked: pi / 2
    assert abs(action.heading - math.pi / 2) < 1e-9


def test_past_the_virtual_wall_the_robot_goes_back_inside_even_if_it_also_needs_a_tag():
    action = decide(pose=(0.05, 1.5, 0.0), since_tag=7.0)
    assert action.kind == 'return_inside'
    assert action.target == (0.15, 1.5)
    assert decide(pose=(1.0, 0.10, 0.0)).target == (1.0, 0.30)


def test_a_few_centimetres_past_the_wall_is_tolerated_so_a_lane_on_the_inset_does_not_chatter():
    assert decide(pose=(0.12, 1.5, 0.0)).kind == 'sweep'
    assert decide(pose=(1.0, 0.27, 0.0)).kind == 'sweep'


def test_a_lost_filter_stops_the_robot_whatever_else_is_true():
    assert decide(pose=(0.05, 1.5, 0.0), sigma=0.25).kind == 'stop'
    assert decide(since_tag=25.0).kind == 'stop'


def test_each_failed_attempt_to_find_a_tag_moves_on_to_the_next_nearest_far_tag():
    tags = [(1.0, 1.3), (2.5, 1.0), (1.0, 3.0)]  # from (1, 1): too close, 1.5 m east, 2.0 m north

    def heading(attempt):
        return arbitrate((1.0, 1.0, 0.0), 0.03, 7.0, WAYPOINT, tags, BOUNDS, attempt=attempt).heading

    assert abs(heading(0) - 0.0) < 1e-9
    assert abs(heading(1) - math.pi / 2) < 1e-9
    assert abs(heading(2) - 0.0) < 1e-9

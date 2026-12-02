import math

from hw5_coverage.layers import arbitrate

BOUNDS = (0.15, 0.30, 2.898, 2.50)  # x0, y0, x1, y1, not a square so the axes cannot be mixed up
TAGS = [(1.0, 1.3, -math.pi / 2), (1.0, 3.0, -math.pi / 2)]
WAYPOINT = (1.5, 2.0)


def decide(pose=(1.0, 1.0, 0.0), sigma=0.03, since_tag=1.0, tags=TAGS, attempt=0, relocalize=True):
    return arbitrate(pose, sigma, since_tag, WAYPOINT, tags, BOUNDS, attempt, relocalize)


def test_with_a_healthy_estimate_inside_the_walls_the_robot_sweeps():
    action = decide()
    assert action.kind == 'sweep'
    assert action.target == WAYPOINT


def test_a_stretch_without_a_tag_that_still_has_a_confident_estimate_does_not_interrupt_the_sweep():
    assert decide(since_tag=15.0, sigma=0.04).kind == 'sweep'


def test_a_long_gap_or_a_growing_uncertainty_sends_the_robot_to_face_a_tag_it_can_see_head_on():
    for action in (decide(since_tag=21.0), decide(sigma=0.08)):
        assert action.kind == 'relocalize'
        assert abs(action.heading - math.pi / 2) < 1e-9


def test_at_the_top_end_of_lane_16_it_turns_to_the_nearest_tag_it_can_see_and_not_the_one_beside_it_seen_edge_on():
    tags = [(2.136, -2.898, math.pi / 2), (2.898, -1.374, -math.pi), (2.136, 0.15, -math.pi / 2), (1.374, 0.15, -math.pi / 2)]  # tags 5, 7, 9, 10
    action = arbitrate((2.678, -2.02, 3.06), 0.03, 21.0, WAYPOINT, tags, (0.0, -2.748, 2.678, 0.0))
    assert action.kind == 'relocalize'
    assert abs(action.heading - math.atan2(-2.898 + 2.02, 2.136 - 2.678)) < 1e-9  # tag 5, where the robot did see tags 4 and 5


def test_from_the_start_corner_it_turns_to_the_top_wall_tags_it_saw_from_3_to_3_6_m_at_the_start():
    tags = [(2.898, -2.136, -math.pi), (2.898, -1.374, -math.pi), (2.898, -0.612, -math.pi),
            (1.374, 0.15, -math.pi / 2), (-0.15, -1.374, 0.0), (3.9, -0.03, -math.pi)]  # tags 6, 7, 8, 10, 1, one 3.8 m off
    action = arbitrate((0.08, -0.03, 2.3), 0.03, 21.0, WAYPOINT, tags, (0.0, -2.748, 2.678, 0.0))
    assert action.kind == 'relocalize'
    assert abs(action.heading - math.atan2(-0.612 + 0.03, 2.898 - 0.08)) < 1e-9  # tag 8, 2.88 m away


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


def test_a_long_gap_alone_does_not_stop_the_robot_while_the_estimate_is_still_good():
    assert decide(since_tag=200.0).kind == 'relocalize'


def test_while_looking_for_tags_is_on_hold_the_robot_keeps_sweeping():
    assert decide(since_tag=30.0, sigma=0.08, relocalize=False).kind == 'sweep'


def test_each_failed_attempt_to_find_a_tag_moves_on_to_the_next_most_head_on_tag():
    tags = [(2.5, 1.0, math.pi), (1.0, 3.0, -math.pi / 2 + math.radians(30))]

    def heading(attempt):
        return decide(since_tag=21.0, tags=tags, attempt=attempt).heading

    assert abs(heading(0) - 0.0) < 1e-9
    assert abs(heading(1) - math.pi / 2) < 1e-9
    assert abs(heading(2) - 0.0) < 1e-9


def test_a_tag_that_would_be_seen_edge_on_is_never_chosen_while_a_visible_one_exists():
    tags = [(2.5, 1.0, math.pi / 2), (1.0, 3.0, -math.pi / 2)]
    assert abs(decide(since_tag=21.0, tags=tags).heading - math.pi / 2) < 1e-9

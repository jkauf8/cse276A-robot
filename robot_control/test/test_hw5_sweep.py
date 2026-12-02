from hw5_coverage.sweep import lanes

ARENA = 3.048
INSET = 0.15
SPACING = 0.12


def lane_xs(points):
    return sorted({round(x, 6) for x, _ in points})


def test_lanes_span_the_allowed_rectangle_with_no_gap_over_the_spacing():
    xs = lane_xs(lanes(ARENA, INSET, SPACING))
    # (3.048 - 2 * 0.15) / 0.12 = 22.9, so 23 gaps and 24 lanes
    assert len(xs) == 24
    assert xs[0] == INSET
    assert abs(xs[-1] - (ARENA - INSET)) < 1e-9
    assert all(b - a <= SPACING + 1e-9 for a, b in zip(xs, xs[1:]))


def test_lanes_can_stop_farther_from_the_end_walls_than_from_the_side_walls():
    points = lanes(ARENA, INSET, SPACING, end_inset=0.22)
    ys = {round(y, 6) for _, y in points}
    assert ys == {0.22, round(ARENA - 0.22, 6)}  # the ends, 2.828 at the top
    assert len({round(x, 6) for x, _ in points}) == 24  # the lanes across are unchanged
    assert points[0] == (INSET, 0.22)

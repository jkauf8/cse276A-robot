from hw5_coverage.coverage import CoverageGrid

ARENA = 3.048
BODY = 0.165


def test_nothing_is_covered_before_the_robot_moves():
    assert CoverageGrid(ARENA).fraction() == 0.0


def test_one_straight_pass_covers_a_body_wide_strip():
    grid = CoverageGrid(ARENA)
    grid.mark([(0.15, 0.15), (0.15, 2.898)], BODY)
    # (0.165 * 2.748 + pi * 0.0825**2) / 3.048**2
    # a 1 cm grid can only resolve the strip width to about one cell in 16, so allow 5%
    assert abs(grid.fraction() - 0.0511) < 0.05 * 0.0511

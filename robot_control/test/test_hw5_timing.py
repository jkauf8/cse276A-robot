from hw5_coverage.sim import duration


def test_duration_of_a_straight_leg_and_a_right_angle_turn():
    # 2 legs of (1 / 0.55 + 1 s pause), plus one 90 degree turn of (pi / 2 / 3.49 + 1 s pause)
    assert abs(duration([(0.0, 0.0), (0.0, 1.0), (1.0, 1.0)]) - 7.086) < 0.001

from hw5_coverage.sim import coverage_curve  # noqa: E402
from hw5_coverage.sweep import lanes  # noqa: E402


def test_coverage_curve_of_a_sweep_starts_after_one_lane_and_ends_at_the_reachable_floor():
    curve = coverage_curve(lanes(3.048, 0.15, 0.12), 0.165)
    # first lane: 2.748 m / 0.55 m/s + 1 s pause
    assert abs(curve[0][0] - 5.996) < 0.001
    assert all(b[1] >= a[1] for a, b in zip(curve, curve[1:]))
    assert abs(curve[-1][1] - 0.9128) < 0.03 * 0.9128

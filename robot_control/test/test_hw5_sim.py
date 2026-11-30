from hw5_coverage.sim import simulate
from hw5_coverage.sweep import lanes

ARENA = 3.048
INSET = 0.15
BODY = 0.165


def test_a_perfect_sweep_covers_everything_the_body_can_reach():
    grid = simulate(lanes(ARENA, INSET, 0.12), BODY, eps=0.0)
    # reachable region is the allowed square grown by half the body, with round corners:
    # (2.748**2 + 4 * 2.748 * 0.0825 + pi * 0.0825**2) / 3.048**2
    assert abs(grid.fraction() - 0.9128) < 0.03 * 0.9128

ALLOWED = (INSET, INSET, ARENA - INSET, ARENA - INSET)


def allowed_fraction(spacing, eps, seed):
    return simulate(lanes(ARENA, INSET, spacing), BODY, eps=eps, seed=seed).fraction(ALLOWED)


def test_b_spacing_within_body_minus_twice_the_error_leaves_no_gap():
    # 0.1195 + 2 * 0.02 = 0.1595 m between neighbouring lane lines in the worst case, under the 0.165 m body
    assert all(allowed_fraction(0.12, 0.02, seed) == 1.0 for seed in range(20))


def test_c_breaking_the_bound_leaves_gaps():
    assert allowed_fraction(0.20, 0.0, 0) < 1.0
    assert any(allowed_fraction(0.12, 0.06, seed) < 1.0 for seed in range(20))

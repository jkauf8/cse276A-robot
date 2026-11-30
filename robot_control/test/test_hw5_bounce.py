from hw5_coverage.bounce import bounce

ARENA = 3.048
INSET = 0.15
LOW, HIGH = INSET, ARENA - INSET


def test_every_leg_ends_on_the_virtual_wall_and_never_leaves_the_allowed_square():
    points = bounce(ARENA, INSET, 40, seed=1)
    assert points[0] == (LOW, LOW)
    assert len(points) == 41
    for x, y in points:
        assert LOW - 1e-9 <= x <= HIGH + 1e-9 and LOW - 1e-9 <= y <= HIGH + 1e-9
    for x, y in points[1:]:
        assert min(abs(x - LOW), abs(x - HIGH), abs(y - LOW), abs(y - HIGH)) < 1e-9


def test_same_seed_gives_the_same_path_and_another_seed_a_different_one():
    assert bounce(ARENA, INSET, 10, seed=3) == bounce(ARENA, INSET, 10, seed=3)
    assert bounce(ARENA, INSET, 10, seed=3) != bounce(ARENA, INSET, 10, seed=4)

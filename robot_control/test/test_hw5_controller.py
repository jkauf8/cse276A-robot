import math

from hw2_localization.controller import Controller
from robot_control.hw5_controller import CoverageController

DT = 0.05
HALF_TRACK = 0.3 / 2
BOUNDS = (0.2, 0.2, 0.8, 0.8)
TAGS = [(0.5, 1.7, -math.pi / 2), (0.5, -1.6, math.pi / 2)]  # x, y, yaw. From (0.2, 0.2), the one behind is 9.6 degrees off head-on, the one ahead 11.3
LANES = [(0.2, 0.2), (0.2, 0.8), (0.5, 0.8), (0.5, 0.2), (0.8, 0.2), (0.8, 0.8)]


def wheel_cmds(v, w):
    return (v - w * HALF_TRACK, v + w * HALF_TRACK)


def make_controller(waypoints):  # the tolerances and floors from config/hw5_localization.yaml
    return Controller(waypoints, wheel_cmds, 0.55, 3.49, 1.0, min_cmd=0.30, deadband=0.10, turn_tol=math.radians(5),
                      reaim_tol=math.radians(12), pos_tol=0.03, final_checks=2, min_turn_cmd=0.38)


def sweep_waypoints():
    thetas = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(LANES, LANES[1:])]
    return [(x, y, th) for (x, y), th in zip(LANES, thetas + [thetas[-1]])]


def run(sigma=lambda t: 0.03, since_tag=lambda t: 1.0, pose_jump=None, limit=4000):
    """Drive a unicycle through the coverage controller. pose_jump(t) may return (dx, dy) to move the estimate."""
    ctrl = CoverageController(make_controller(sweep_waypoints()), make_controller, TAGS, BOUNDS)
    pose = [0.2, 0.2, math.pi / 2]
    t, trace = 0.0, []
    for _ in range(limit):
        if ctrl.done:
            break
        t += DT
        jump = pose_jump(t) if pose_jump else None
        if jump:
            pose[0] += jump[0]
            pose[1] += jump[1]
        left, right = ctrl.step(tuple(pose), t, sigma(t), since_tag(t))
        v, w = (left + right) / 2, (right - left) / 0.3
        pose[0] += v * math.cos(pose[2]) * DT
        pose[1] += v * math.sin(pose[2]) * DT
        pose[2] += w * DT
        trace.append((t, *pose))
    return ctrl, pose, trace


def test_a_healthy_robot_inside_the_walls_just_sweeps_to_the_last_waypoint():
    ctrl, pose, _ = run()
    assert ctrl.done
    assert math.dist(pose[:2], LANES[-1]) < 0.05
    assert set(ctrl.counts) == {'sweep'}


def test_when_the_estimate_jumps_past_the_wall_the_robot_comes_back_inside_and_still_finishes():
    jumped = []

    def jump(t):
        if t > 2.0 and not jumped:
            jumped.append(t)
            return (-0.2, 0.0)

    ctrl, pose, trace = run(pose_jump=jump)
    assert ctrl.done
    assert ctrl.counts['return_inside'] > 0
    assert math.dist(pose[:2], LANES[-1]) < 0.05
    assert min(x for _, x, _, _ in trace) > -0.05  # the jump left it at x = 0.0, and recovery does not push it further out


def test_with_no_tag_in_view_the_robot_turns_to_face_one_and_then_resumes_the_sweep():
    ctrl, pose, trace = run(since_tag=lambda t: 21.0 if t < 10.0 else 1.0)
    assert ctrl.done
    assert ctrl.counts['relocalize'] > 0
    assert math.dist(pose[:2], LANES[-1]) < 0.05
    assert ctrl.sweep.timeouts == 0
    # the most head-on tag in range from (0.2, 0.2) is the one at (0.5, -1.6), behind the robot
    _, x, y, theta = min(trace, key=lambda r: abs(r[0] - 9.5))
    want = math.atan2(-1.6 - y, 0.5 - x)
    assert abs(math.remainder(theta - want, 2 * math.pi)) < 0.15


def test_a_lost_filter_stops_the_robot_for_good_and_says_why():
    ctrl, pose, trace = run(sigma=lambda t: 0.25 if t > 3.0 else 0.03)
    assert ctrl.done
    assert 'sigma' in ctrl.stop_reason
    assert ctrl.counts['stop'] > 0
    assert trace[-1][0] < 3.2
    assert ctrl.step(tuple(pose), 99.0, 0.25, 1.0) == (0.0, 0.0)


def test_if_the_first_tag_never_shows_up_the_robot_tries_the_next_one():
    ctrl, pose, trace = run(since_tag=lambda t: 21.0 if t < 17.0 else 1.0)

    def faced(tag):  # dwelling on it for a second, not just spinning past it
        ticks = sum(1 for t, x, y, th in trace
                    if t < 17.0 and abs(math.remainder(th - math.atan2(tag[1] - y, tag[0] - x), 2 * math.pi)) < 0.15)
        return ticks >= 20

    assert faced((0.5, -1.6)) and faced((0.5, 1.7))
    assert ctrl.done


def test_the_node_can_drive_it_like_the_plain_controller_and_log_which_layer_is_active():
    state = {'sigma': 0.03, 'since_tag': 1.0}
    ctrl = CoverageController(make_controller(sweep_waypoints()), make_controller, TAGS, BOUNDS,
                              feed=lambda: (state['sigma'], state['since_tag']))
    pose = (0.2, 0.2, math.pi / 2)
    ctrl.step(pose, 0.1)
    assert ctrl.phase == ctrl.sweep.phase and ctrl.i == 0 and ctrl.done_wp == -1
    assert (ctrl.timeouts, ctrl.reaims) == (0, 0)
    state['since_tag'] = 21.0
    ctrl.step(pose, 0.2)
    assert ctrl.phase == 'relocalize'
    state['sigma'] = 0.25
    assert ctrl.step(pose, 0.3) == (0.0, 0.0)
    assert ctrl.done and ctrl.phase == 'stop'


def test_a_lane_started_off_the_line_is_back_on_it_within_two_centimetres_by_one_and_a_half_metres():
    ctrl = CoverageController(make_controller([(0.0, 0.0, 0.0), (2.5, 0.0, 0.0)]), make_controller, TAGS, (-1, -1, 3, 1))
    pose = [0.0, 0.0, 0.0]
    t, kicked, y_at = 0.0, False, None
    for _ in range(4000):
        if ctrl.done:
            break
        t += DT
        if not kicked and ctrl.phase == 'drive':
            pose[1] -= 0.07  # 7 cm inside the lane and 5 degrees off, like the start of lane 0 in the first runs
            pose[2] -= math.radians(5)
            kicked = True
        left, right = ctrl.step(tuple(pose), t, 0.03, 1.0)
        v, w = (left + right) / 2, (right - left) / 0.3
        pose[0] += v * math.cos(pose[2]) * DT
        pose[1] += v * math.sin(pose[2]) * DT
        pose[2] += w * DT
        if kicked and y_at is None and pose[0] >= 1.5:
            y_at = pose[1]
    assert ctrl.done
    assert abs(y_at) < 0.02


def test_a_lane_started_far_off_the_line_converges_without_stalling_in_re_aims():
    ctrl = CoverageController(make_controller([(0.0, 0.0, 0.0), (2.5, 0.0, 0.0)]), make_controller, TAGS, (-1, -1, 3, 1))
    pose = [0.0, 0.0, 0.0]
    t, kicked, y_at, t_kick = 0.0, False, None, None
    for _ in range(4000):
        if ctrl.done:
            break
        t += DT
        if not kicked and ctrl.phase == 'drive':
            pose[1] -= 0.25  # a tag fix moved the estimate 25 cm sideways, as in lanes 14 and 16 of the full run
            kicked, t_kick = True, t
        left, right = ctrl.step(tuple(pose), t, 0.03, 1.0)
        v, w = (left + right) / 2, (right - left) / 0.3
        pose[0] += v * math.cos(pose[2]) * DT
        pose[1] += v * math.sin(pose[2]) * DT
        pose[2] += w * DT
        if kicked and y_at is None and pose[0] >= 2.0:
            y_at = pose[1]
    assert ctrl.done and ctrl.timeouts == 0
    assert t - t_kick < 30.0  # the full run lost 60 s per lane to the timeout
    assert abs(y_at) < 0.03

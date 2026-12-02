"""Write the HW5 sweep waypoints and tag map in the start frame, which is what the HW2 filter and controller use."""
import math
import os

import yaml

from hw2_localization.ekf import wrap
from hw3_slam.paths import write as write_waypoints
from hw4_planning.export import CONFIG, to_start_frame
from hw5_coverage.sim import duration
from hw5_coverage.sweep import lanes
from hw5_coverage.world import load_world


def sweep(world):
    return lanes(world.arena, world.inset, world.spacing, world.end_inset)


def waypoints(world, points):
    pts = [to_start_frame(world, p) for p in points]
    thetas = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(pts, pts[1:])]
    thetas.append(thetas[-1])
    return [(x, y, th) for (x, y), th in zip(pts, thetas)]


def _inward_normal(world, p):
    walls = [(p[0], 0.0), (p[1], math.pi / 2), (world.arena - p[0], math.pi), (world.arena - p[1], -math.pi / 2)]
    return min(walls)[1]


def write_localization_yaml(path, world):
    ids = sorted(world.landmarks)
    pos = [to_start_frame(world, world.landmarks[i]) for i in ids]
    yaw = [wrap(_inward_normal(world, world.landmarks[i]) - world.start_heading) for i in ids]
    corners = [to_start_frame(world, (world.inset, world.end_inset)),
               to_start_frame(world, (world.arena - world.inset, world.arena - world.end_inset)),
               to_start_frame(world, world.start)]  # the start mark is inside the wall too
    wall = [min(c[0] for c in corners), min(c[1] for c in corners), max(c[0] for c in corners), max(c[1] for c in corners)]
    params = {
        'virtual_wall': [round(v, 4) for v in wall],
        'tags': {'ids': ids, 'x': [round(p[0], 4) for p in pos], 'y': [round(p[1], 4) for p in pos],
                 'z': [0.12] * len(ids), 'yaw': [round(a, 4) for a in yaw]},
        'camera': {'x': 0.01, 'y': 0.0, 'z': 0.125, 'pitch_deg': 0.0},
        'ekf': {'gate': 1000.0},  # tight gate rejects every detection
        'camera_frame': 'camera_frame', 'tag_frame_prefix': 'tag_', 'waypoints_file': '',
        'max_blind_time': 300.0, 'start_delay': 4.0, 'start_sigma': [0.05, 0.05, 0.05], 'rate': 20.0, 'min_cmd': 0.30, 'deadband': 0.10,
        'min_turn_cmd': 0.38, 'turn_tol_deg': 5.0, 'reaim_tol_deg': 12.0, 'pos_tol': 0.03, 'final_checks': 2,
        'log_dir': '/home/ubuntu/hw5_logs',
    }
    with open(path, 'w') as f:
        f.write('# Tag positions are in the start frame: origin = where the robot starts, x = its facing, y = left.\n')
        yaml.safe_dump({'/**': {'ros__parameters': params}}, f, default_flow_style=None, sort_keys=False)


def main():
    world = load_world(os.path.join(CONFIG, 'hw5_world.yaml'))
    points = sweep(world)
    write_waypoints(os.path.join(CONFIG, 'hw5_sweep.txt'), waypoints(world, points))
    write_localization_yaml(os.path.join(CONFIG, 'hw5_localization.yaml'), world)
    print(f'{len(points)} waypoints, estimated time {duration(points, world.start_heading):.0f} s')


if __name__ == '__main__':
    main()

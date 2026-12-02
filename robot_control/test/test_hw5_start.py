import math
import os

import numpy as np
import yaml

from hw2_localization import ekf as E

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'hw5_localization.yaml')
SEEN_AT_START = (6, 7, 8, 10)  # the tags the real logs show in the first half second


def params():
    with open(CONFIG) as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def estimate_after_waiting(sigma0, true_pose, seconds):
    p = params()
    tags = p['tags']
    tag_map = {i: (x, y, z, yaw) for i, x, y, z, yaw in zip(tags['ids'], tags['x'], tags['y'], tags['z'], tags['yaw'])}
    ekf = E.EKF(sigma0=sigma0, tag_map=tag_map, camera=(p['camera']['x'], 0.0, p['camera']['z'], 0.0),
                noise={'gate': p['ekf']['gate']})
    for _ in range(int(seconds * 10)):  # the camera runs at 10 Hz
        for i in SEEN_AT_START:
            (r, b), _ = ekf.h(tag_map[i], true_pose)
            ekf.update(E.Detection(i, tuple(E.R_VC_LEVEL.T @ np.array([r * math.cos(b), r * math.sin(b), 0.0]))))
    return ekf.x


def test_the_robot_waits_at_the_start_with_an_uncertainty_that_matches_placing_it_by_hand():
    p = params()
    assert p['start_delay'] >= 4.0
    assert p['start_sigma'] == [0.05, 0.05, 0.05]


def test_placed_10_cm_right_of_the_mark_the_filter_finds_out_before_the_robot_moves():
    p = params()
    true_pose = (0.0, -0.10, 0.0)
    x, y, _ = estimate_after_waiting(p['start_sigma'], true_pose, p['start_delay'])
    assert math.dist((x, y), true_pose[:2]) < 0.01
    # the HW2 default of 1 cm trusts the mark so much that half the error is still there when the robot sets off
    x, y, _ = estimate_after_waiting((0.01, 0.01, 0.01), true_pose, p['start_delay'])
    assert math.dist((x, y), true_pose[:2]) > 0.03

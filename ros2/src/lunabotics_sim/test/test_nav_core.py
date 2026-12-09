import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from lunabotics_sim.nav_core import (  # noqa: E402
    PoseCorrector, ScanMatcher, compose, inverse)


def test_compose_inverse_round_trip():
    a = (1.0, -2.0, 0.7)
    b = compose(a, inverse(a))
    assert all(abs(v) < 1e-9 for v in b)


def _tag_sighting(robot, tag_xy, camera_forward=0.35):
    """forward/right of a tag as seen from a robot at the given pose."""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    cx, cy = robot[0] + camera_forward * c, robot[1] + camera_forward * s
    rx, ry = tag_xy[0] - cx, tag_xy[1] - cy
    return rx * c + ry * s, rx * s - ry * c


def test_tag_correction_pulls_toward_truth():
    truth = (-1.0, 0.3, 0.05)
    corrector = PoseCorrector((-1.2, 0.3, 0.05))   # odom 0.2 m behind
    odom = (0.0, 0.0, 0.0)
    fwd, right = _tag_sighting(truth, (0.36, 0.0))
    for _ in range(20):
        ok, _ = corrector.tag_measurement((0.36, 0.0), fwd, right, 0.05, odom)
        assert ok
    est = corrector.world_pose(odom)
    assert math.hypot(est[0] - truth[0], est[1] - truth[1]) < 0.03


def test_single_wild_tag_pose_is_rejected():
    corrector = PoseCorrector((-3.0, 0.3, 0.0))
    odom = (0.0, 0.0, 0.0)
    # sighting that would put the robot 1 m away from where we think it is
    fwd, right = _tag_sighting((-3.0, 1.3, 0.0), (0.36, 0.0))
    ok, reason = corrector.tag_measurement((0.36, 0.0), fwd, right, 0.0, odom)
    assert not ok and 'jump' in reason
    assert corrector.world_pose(odom)[:2] == (-3.0, 0.3)


def test_far_and_oblique_tags_are_ignored():
    corrector = PoseCorrector((0.0, 0.0, 0.0))
    assert not corrector.tag_measurement((9, 0), 8.0, 0.0, 0.0,
                                         (0, 0, 0))[0]
    assert not corrector.tag_measurement((9, 0), 1.0, 2.0, 0.0,
                                         (0, 0, 0))[0]


def test_consistent_drift_is_eventually_accepted():
    truth = (-1.0, 1.0, 0.0)
    corrector = PoseCorrector((-1.0, 0.0, 0.0))      # 1 m off
    fwd, right = _tag_sighting(truth, (0.36, 0.0))
    results = [corrector.tag_measurement((0.36, 0.0), fwd, right, 0.0,
                                         (0, 0, 0)) for _ in range(8)]
    assert results[-1][0] and 'relocalised' in results[-1][1]
    assert corrector.world_pose((0, 0, 0))[1] > 0.5


def _scan_from(pose, walls, n=360):
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)
    ranges = []
    for a in angles:
        dx, dy = math.cos(pose[2] + a), math.sin(pose[2] + a)
        best = math.inf
        for x0, x1, y0, y1 in walls:
            tx = [(x0 - pose[0]) / dx, (x1 - pose[0]) / dx] if dx else [-math.inf, math.inf]
            ty = [(y0 - pose[1]) / dy, (y1 - pose[1]) / dy] if dy else [-math.inf, math.inf]
            tmin = max(min(tx), min(ty))
            tmax = min(max(tx), max(ty))
            if tmax >= max(tmin, 0) and tmin > 0:
                best = min(best, tmin)
        ranges.append(best)
    return ranges, -math.pi, 2 * math.pi / n


def test_scan_matching_removes_drift():
    walls = [(-3.1, 3.1, 2.9, 3.1), (-3.1, 3.1, -3.1, -2.9),
             (-3.1, -2.9, -3.1, 3.1), (2.9, 3.1, -3.1, 3.1),
             (0.5, 0.7, -3.0, 0.5)]
    truth = (-1.0, 0.4, 0.3)
    matcher = ScanMatcher.from_walls(walls)
    corrector = PoseCorrector((-0.8, 0.25, 0.36))    # 0.25 m and 3 deg off
    ranges, amin, inc = _scan_from(truth, walls)
    for _ in range(12):
        matcher.correct(corrector, (0, 0, 0), ranges, amin, inc)
    est = corrector.world_pose((0, 0, 0))
    assert math.hypot(est[0] - truth[0], est[1] - truth[1]) < 0.05
    assert abs(est[2] - truth[2]) < math.radians(1.5)

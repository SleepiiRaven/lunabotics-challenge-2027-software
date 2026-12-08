import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from lunabotics_sim.nav_core import (  # noqa: E402
    LocalPlanner, Navigator, PoseCorrector, ScanMatcher, compose, inverse)


def wall(x0, x1, y0, y1, step=0.02):
    """Points along the outline of a rectangle, as a LiDAR would see it."""
    xs = np.arange(x0, x1 + step, step)
    ys = np.arange(y0, y1 + step, step)
    pts = [(x, y0) for x in xs] + [(x, y1) for x in xs] + \
        [(x0, y) for y in ys] + [(x1, y) for y in ys]
    return np.array(pts)


def test_compose_inverse_round_trip():
    a = (1.0, -2.0, 0.7)
    b = compose(a, inverse(a))
    assert all(abs(v) < 1e-9 for v in b)


def test_scan_points_ignore_invalid_and_self_hits():
    planner = LocalPlanner()
    ranges = [math.nan, math.inf, 0.3, 2.0, -math.inf, 0.0]
    pts = planner.scan_points(ranges, 0.0, 0.0, 0.01)
    # NaN/inf/zero dropped; 0.3 m is inside the robot footprint (self hit)
    assert pts.shape == (1, 2)
    assert abs(pts[0, 0] - 2.0) < 1e-9


def test_stops_or_turns_before_wall_ahead():
    planner = LocalPlanner()
    points = wall(0.75, 0.95, -3, 3)          # wall 0.25 m past the bumper
    v, w, info = planner.plan(points, goal=(5.0, 0.0), current=(0.0, 0.0))
    assert v is None or info['clearance'] > planner.margin
    if v is not None:
        assert v < 0.1                         # no driving into it


def test_does_not_clip_wall_beside_robot():
    """The old controller only looked straight ahead and hit side walls."""
    planner = LocalPlanner()
    # wall end 0.25 m to the left of the body, goal ahead-left behind it
    points = wall(-0.2, 3.0, 0.65, 0.9)
    v, w, info = planner.plan(points, goal=(3.0, 2.0), current=(0.2, 0.0))
    assert v is not None
    assert info['clearance'] > planner.margin
    assert planner.clearance(info['path'][None], points)[0] > planner.margin


def test_finds_way_through_gap():
    planner = LocalPlanner()
    # gate 1.5 m ahead with a 1.9 m gap centred on the robot
    points = np.vstack([wall(1.5, 1.75, 0.95, 4), wall(1.5, 1.75, -4, -0.95)])
    v, w, _ = planner.plan(points, goal=(4.0, 0.0), current=(0.0, 0.0))
    assert v is not None and v > 0.0 and abs(w) < 0.3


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


def test_waypoint_counts_once_passed():
    nav = Navigator([(0.0, 0.0), (2.0, 0.0), (4.0, 0.0)])
    nav.index = 1
    # 0.4 m to the side of waypoint 2 but already level with it
    nav.update(0.0, (2.05, 0.4, 0.0), np.zeros((0, 2)))
    assert nav.index == 2


def test_backs_up_when_no_progress():
    nav = Navigator([(10.0, 0.0)], stuck_time=3.0)
    points = wall(0.8, 1.0, -3, 3)                    # blocked ahead
    commands = [nav.update(t * 0.1, (0.0, 0.0, 0.0), points)
                for t in range(60)]
    assert nav.recoveries >= 1
    assert any(v < 0 for v, _ in commands)


def test_done_after_last_waypoint():
    nav = Navigator([(0.1, 0.0)])
    assert nav.update(0.0, (0.0, 0.0, 0.0), np.zeros((0, 2))) == (0.0, 0.0)
    assert nav.state == Navigator.DONE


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

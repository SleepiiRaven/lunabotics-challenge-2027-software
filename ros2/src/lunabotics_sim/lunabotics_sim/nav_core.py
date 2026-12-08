import math

import numpy as np


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a, b):
    """Pose a followed by pose b (both x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            wrap_angle(a[2] + b[2]))


def inverse(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-c * p[0] - s * p[1], s * p[0] - c * p[1], -p[2])


class RobotGeometry:
    """Plan-view robot shape, from robot_constants.yaml / robot.xacro."""

    def __init__(self, half_length=0.5, half_width=0.4, axle_x=0.0,
                 camera_forward=0.35):
        self.half_length = half_length   # body 1.0 m long
        self.half_width = half_width     # 0.6 m body + wheels outside
        self.axle_x = axle_x             # turning centre, ahead of body centre
        self.camera_forward = camera_forward


# --------------------------------------------------------------------------
# Localisation
# --------------------------------------------------------------------------
class PoseCorrector:
    """World pose = offset (world<-odom) composed with odometry pose."""

    def __init__(self, start_pose, geometry=None, max_range=6.0,
                 max_view_angle=math.radians(55), position_gain=0.35,
                 yaw_gain=0.15, gate_base=0.5, gate_per_metre=0.1,
                 yaw_gate=math.radians(15)):
        self.geometry = geometry or RobotGeometry()
        self.offset = tuple(start_pose)
        self.max_range = max_range
        self.max_view_angle = max_view_angle
        self.position_gain = position_gain
        self.yaw_gain = yaw_gain
        self.gate_base = gate_base
        self.gate_per_metre = gate_per_metre
        self.yaw_gate = yaw_gate
        self.travel_since_fix = 0.0
        self.last_odom = None
        self.accepted = 0
        self.rejected = 0
        self.rejected_in_row = []

    def reset(self, start_pose):
        self.__init__(start_pose, self.geometry, self.max_range,
                      self.max_view_angle, self.position_gain, self.yaw_gain,
                      self.gate_base, self.gate_per_metre, self.yaw_gate)

    def world_pose(self, odom_pose):
        if self.last_odom is not None:
            self.travel_since_fix += math.hypot(
                odom_pose[0] - self.last_odom[0],
                odom_pose[1] - self.last_odom[1])
        self.last_odom = odom_pose
        return compose(self.offset, odom_pose)

    def tag_measurement(self, tag_xy, forward, right, tag_yaw_estimate,
                        odom_pose_at_capture):
        """Use one tag sighting.

        forward/right: tag centre relative to the camera (camera optical z
        and x). tag_yaw_estimate: robot heading implied by the tag's
        orientation (noisy, can be badly wrong for far or oblique tags).
        Returns (accepted, reason).
        """
        distance = math.hypot(forward, right)
        view = math.atan2(abs(right), forward)
        if forward <= 0.2 or distance > self.max_range:
            return self._reject('too far')
        if view > self.max_view_angle:
            return self._reject('too oblique')

        predicted = compose(self.offset, odom_pose_at_capture)
        yaw = predicted[2]
        # Heading from the tag's orientation is the noisiest part of a
        # single-tag pose, so we only nudge heading slowly, and place the
        # robot using our current heading plus the tag's range and
        # bearing, which the detector measures well.
        yaw_innovation = wrap_angle(tag_yaw_estimate - yaw)
        if abs(yaw_innovation) < self.yaw_gate:
            closeness = 1.0 / (1.0 + distance / 2.0)
            yaw = wrap_angle(yaw + self.yaw_gain * closeness * yaw_innovation)

        c, s = math.cos(yaw), math.sin(yaw)
        cam_x = tag_xy[0] - (c * forward + s * right)
        cam_y = tag_xy[1] - (s * forward - c * right)
        meas_x = cam_x - c * self.geometry.camera_forward
        meas_y = cam_y - s * self.geometry.camera_forward
        error = math.hypot(meas_x - predicted[0], meas_y - predicted[1])
        gate = (self.gate_base + self.gate_per_metre * self.travel_since_fix
                + 0.05 * distance)
        if error > gate:
            # Several rejected sightings that agree with each other mean
            # odometry really has drifted: accept their average.
            self.rejected_in_row.append((meas_x, meas_y))
            recent = self.rejected_in_row[-8:]
            if len(recent) >= 8:
                mx = sum(p[0] for p in recent) / len(recent)
                my = sum(p[1] for p in recent) / len(recent)
                spread = max(math.hypot(p[0] - mx, p[1] - my)
                             for p in recent)
                if spread < 0.3:
                    self._apply(predicted, mx, my, yaw, odom_pose_at_capture,
                                gain=0.6)
                    return True, 'relocalised after drift'
            return self._reject(f'jump {error:.2f} m > {gate:.2f} m')

        gain = self.position_gain / (1.0 + distance / 4.0)
        self._apply(predicted, meas_x, meas_y, yaw, odom_pose_at_capture,
                    gain)
        return True, f'corrected {error * gain:.2f} m'

    def _apply(self, predicted, mx, my, yaw, odom_pose, gain):
        corrected = (predicted[0] + gain * (mx - predicted[0]),
                     predicted[1] + gain * (my - predicted[1]), yaw)
        self.offset = compose(corrected, inverse(odom_pose))
        self.travel_since_fix = 0.0
        self.rejected_in_row.clear()
        self.accepted += 1

    def _reject(self, reason):
        self.rejected += 1
        return False, reason


# --------------------------------------------------------------------------
# Local planner
# --------------------------------------------------------------------------
class LocalPlanner:
    """Sampling planner (the idea behind ROS's DWA/DWB controllers)."""

    def __init__(self, geometry=None, max_speed=0.35, max_turn=1.0,
                 horizon=2.2, step=0.1, margin=0.10, lidar_range=2.5,
                 max_points=300, min_spin=0.5):
        self.g = geometry or RobotGeometry()
        self.max_speed = max_speed
        self.max_turn = max_turn
        self.horizon = horizon
        self.step = step
        self.margin = margin
        self.lidar_range = lidar_range   # nothing farther can matter
        self.max_points = max_points
        speeds = np.linspace(0.0, max_speed, 8)
        turns = np.linspace(-max_turn, max_turn, 21)
        speeds, turns = [a.ravel() for a in np.meshgrid(speeds, turns)]
        # Skid steering will not turn on the spot below about min_spin:
        # the tyres grip sideways and nothing happens.
        spin_ok = (speeds > 0) | (turns == 0) | (np.abs(turns) >= min_spin)
        self.speeds, self.turns = speeds[spin_ok], turns[spin_ok]
        self.poses = self._rollout(self.speeds, self.turns, horizon)

    def _rollout(self, speeds, turns, horizon):
        """Body-centre poses (C, K, 3) for constant commands.

        Diff drive turns about the axle, so integrate the axle point.
        """
        k = int(round(horizon / self.step))
        t = self.step * np.arange(1, k + 1)
        yaw = turns[:, None] * t[None, :]
        with np.errstate(divide='ignore', invalid='ignore'):
            radius = speeds[:, None] / turns[:, None]
            ax = np.where(np.abs(turns[:, None]) > 1e-6,
                          radius * np.sin(yaw), speeds[:, None] * t)
            ay = np.where(np.abs(turns[:, None]) > 1e-6,
                          radius * (1 - np.cos(yaw)), 0.0)
        ax = ax + self.g.axle_x
        bx = ax - self.g.axle_x * np.cos(yaw)
        by = ay - self.g.axle_x * np.sin(yaw)
        return np.stack([bx, by, yaw], axis=-1)

    def scan_points(self, ranges, angle_min, angle_increment, range_min):
        """LiDAR returns as robot-frame points; ignore invalid and self hits."""
        r = np.asarray(ranges, dtype=float)
        a = angle_min + angle_increment * np.arange(r.size)
        ok = np.isfinite(r) & (r >= max(range_min, 0.05)) & \
            (r <= self.lidar_range)
        x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        inside = (np.abs(x) < self.g.half_length + 0.03) & \
            (np.abs(y) < self.g.half_width + 0.03)
        points = np.stack([x[~inside], y[~inside]], axis=1)
        if len(points) > self.max_points:   # keep the 10 Hz loop fast
            points = points[::int(math.ceil(len(points) / self.max_points))]
        return points

    def clearance(self, poses, points):
        """Smallest gap between footprint and any point, per trajectory."""
        if points.size == 0:
            return np.full(poses.shape[0], 9.0)
        px, py = points[:, 0], points[:, 1]
        bx = poses[..., 0][..., None]
        by = poses[..., 1][..., None]
        c = np.cos(poses[..., 2])[..., None]
        s = np.sin(poses[..., 2])[..., None]
        lx = c * (px - bx) + s * (py - by)
        ly = -s * (px - bx) + c * (py - by)
        dx = np.maximum(np.abs(lx) - self.g.half_length, 0.0)
        dy = np.maximum(np.abs(ly) - self.g.half_width, 0.0)
        inside = (dx == 0) & (dy == 0)
        d = np.where(inside, 0.0, np.hypot(dx, dy))
        return d.min(axis=(1, 2)) if d.ndim == 3 else d.min(axis=-1)

    def current_clearance(self, points):
        return float(self.clearance(np.zeros((1, 1, 3)), points)[0])

    def plan(self, points, goal, current=(0.0, 0.0), window=(0.25, 1.2)):
        """Choose (v, w) toward goal = (x, y) in the robot body frame.

        Returns (v, w, info) or (None, None, info) if nothing is safe.
        """
        v0, w0 = current
        in_window = (np.abs(self.speeds - v0) <= window[0] + 1e-9) & \
            (np.abs(self.turns - w0) <= window[1] + 1e-9)
        clear = self.clearance(self.poses, points)
        safe = (clear > self.margin) & in_window
        if not safe.any():
            return None, None, {'clearance': float(clear.max())}

        gx, gy = goal
        end = self.poses[:, -1, :]
        dist_now = math.hypot(gx, gy)
        dist_end = np.hypot(gx - end[:, 0], gy - end[:, 1])
        progress = dist_now - dist_end
        bearing = np.arctan2(gy - end[:, 1], gx - end[:, 0]) - end[:, 2]
        facing = np.cos(bearing)
        near_goal = min(1.0, dist_now / 1.0)
        score = (2.0 * progress
                 + 0.5 * facing
                 + 0.5 * np.minimum(clear, 0.6)
                 + 0.15 * near_goal * self.speeds / self.max_speed
                 - 0.04 * np.abs(self.turns))
        score = np.where(safe, score, -np.inf)
        best = int(np.argmax(score))
        return (float(self.speeds[best]), float(self.turns[best]),
                {'clearance': float(clear[best]),
                 'path': self.poses[best]})

    def reverse_is_clear(self, points, distance=0.5):
        poses = self._rollout(np.array([-0.15]), np.array([0.0]),
                              distance / 0.15)
        return bool(self.clearance(poses, points)[0] > self.margin * 0.5)

    def turn_is_clear(self, points, direction, angle=0.6):
        poses = self._rollout(np.array([0.0]), np.array([direction * 0.6]),
                              angle / 0.6)
        return bool(self.clearance(poses, points)[0] > self.margin * 0.5)


# --------------------------------------------------------------------------
# Waypoint following with recovery
# --------------------------------------------------------------------------
class Navigator:
    DRIVE, RECOVER, DONE = 'drive', 'recover', 'done'

    def __init__(self, waypoints, planner=None, reach_radius=0.35,
                 stuck_time=8.0, stuck_progress=0.15):
        self.waypoints = list(waypoints)
        self.planner = planner or LocalPlanner()
        self.reach_radius = reach_radius
        self.stuck_time = stuck_time
        self.stuck_progress = stuck_progress
        self.reset()

    def reset(self):
        self.index = 0
        self.state = self.DRIVE
        self.command = (0.0, 0.0)
        self.best_distance = math.inf
        self.last_progress_time = None
        self.recover_plan = []
        self.recoveries = 0
        self.events = []

    def _event(self, text):
        self.events.append(text)

    def _advance_if_reached(self, pose):
        while self.index < len(self.waypoints):
            tx, ty = self.waypoints[self.index]
            dist = math.hypot(tx - pose[0], ty - pose[1])
            passed = False
            if self.index > 0:
                # Also count a waypoint once we are level with or past it
                # along the leg (and close), so small position errors don't
                # leave the robot circling it.
                px, py = self.waypoints[self.index - 1]
                lx, ly = tx - px, ty - py
                length = math.hypot(lx, ly) or 1.0
                along = ((pose[0] - tx) * lx + (pose[1] - ty) * ly) / length
                passed = along > -0.05 and dist < 2 * self.reach_radius
            if dist < self.reach_radius or passed:
                self.index += 1
                self.best_distance = math.inf
                self._event(f'reached waypoint {self.index}/'
                            f'{len(self.waypoints)}')
                continue
            return dist
        return 0.0

    def update(self, now, pose, points):
        """Return (v, w) for the current world pose and scan points."""
        if self.state == self.DONE:
            return 0.0, 0.0
        dist = self._advance_if_reached(pose)
        if self.index >= len(self.waypoints):
            self.state = self.DONE
            self._event('Obstacle course complete.')
            self.command = (0.0, 0.0)
            return self.command

        if self.state == self.RECOVER:
            return self._recover_step(now, points)

        # progress watchdog
        if self.last_progress_time is None:
            self.last_progress_time = now
        if dist < self.best_distance - self.stuck_progress:
            self.best_distance = dist
            self.last_progress_time = now
        elif now - self.last_progress_time > self.stuck_time:
            self._start_recovery(now, points, 'no progress')
            return self._recover_step(now, points)

        tx, ty = self.waypoints[self.index]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        goal = (c * (tx - pose[0]) + s * (ty - pose[1]),
                -s * (tx - pose[0]) + c * (ty - pose[1]))
        v, w, info = self.planner.plan(points, goal, self.command)
        if v is None:
            # nothing reachable from current speed: try from a stop
            v, w, info = self.planner.plan(points, goal, (0.0, 0.0),
                                           window=(0.36, 2.0))
        if v is None:
            self._start_recovery(now, points, 'boxed in')
            return self._recover_step(now, points)
        self.command = (v, w)
        self.last_info = info
        return self.command

    def _start_recovery(self, now, points, why):
        self.recoveries += 1
        self.state = self.RECOVER
        plan = []
        if self.planner.reverse_is_clear(points):
            plan.append((now + 1.8, (-0.15, 0.0)))
            now += 1.8
        left = self.planner.turn_is_clear(points, 1)
        right = self.planner.turn_is_clear(points, -1)
        if left or right:
            plan.append((now + 1.0, (0.0, 0.6 if left else -0.6)))
        self.recover_plan = plan
        if not plan:
            action = 'no clear move, waiting'
        elif plan[0][1][0] < 0:
            action = 'backing up'
        else:
            action = 'turning'
        self._event(f'recovery #{self.recoveries} ({why}): {action}')

    def _recover_step(self, now, points):
        while self.recover_plan and now >= self.recover_plan[0][0]:
            self.recover_plan.pop(0)
        if not self.recover_plan:
            self.state = self.DRIVE
            self.best_distance = math.inf
            self.last_progress_time = now
            self.command = (0.0, 0.0)
            return self.command
        v, w = self.recover_plan[0][1]
        if v < 0 and not self.planner.reverse_is_clear(points, 0.25):
            self.recover_plan.pop(0)
            return self._recover_step(now, points)
        self.command = (v, w)
        return self.command


class ScanMatcher:
    """Corrects the pose by lining the LiDAR scan up with known walls."""

    def __init__(self, distance, origin, resolution, max_shift=0.3,
                 max_turn=math.radians(6), gain=0.5, max_points=180,
                 truncate=0.3):
        self.distance = distance
        self.origin = origin
        self.resolution = resolution
        self.max_shift = max_shift
        self.max_turn = max_turn
        self.gain = gain
        self.max_points = max_points
        self.truncate = truncate
        self.matched = 0
        self.skipped = 0

    @classmethod
    def from_walls(cls, walls, resolution=0.05, pad=1.0, **kwargs):
        """walls: (x_min, x_max, y_min, y_max) rectangles in world metres."""
        w = np.asarray(walls, dtype=float)
        x0, y0 = w[:, 0].min() - pad, w[:, 2].min() - pad
        nx = int(math.ceil((w[:, 1].max() + pad - x0) / resolution))
        ny = int(math.ceil((w[:, 3].max() + pad - y0) / resolution))
        xs = x0 + resolution * (np.arange(nx) + 0.5)
        ys = y0 + resolution * (np.arange(ny) + 0.5)
        gx, gy = np.meshgrid(xs, ys, indexing='ij')
        best = np.full(gx.shape, np.inf)
        for a, b, c, d in w:
            dx = np.maximum(np.maximum(a - gx, gx - b), 0.0)
            dy = np.maximum(np.maximum(c - gy, gy - d), 0.0)
            best = np.minimum(best, np.hypot(dx, dy))
        return cls(best, (x0, y0), resolution, **kwargs)

    def _cost(self, poses, px, py):
        c = np.cos(poses[:, 2])[:, None]
        s = np.sin(poses[:, 2])[:, None]
        wx = poses[:, 0][:, None] + c * px - s * py
        wy = poses[:, 1][:, None] + s * px + c * py
        i = np.floor((wx - self.origin[0]) / self.resolution).astype(int)
        j = np.floor((wy - self.origin[1]) / self.resolution).astype(int)
        inside = ((i >= 0) & (i < self.distance.shape[0])
                  & (j >= 0) & (j < self.distance.shape[1]))
        d = np.full(wx.shape, self.truncate)
        d[inside] = np.minimum(self.distance[i[inside], j[inside]],
                               self.truncate)
        return d.mean(axis=1), (d < 0.08).mean(axis=1)

    def _grid(self, centre, shift, turn, steps):
        offsets = np.linspace(-1.0, 1.0, steps)
        dx, dy, dt = np.meshgrid(offsets * shift, offsets * shift,
                                 offsets * turn, indexing='ij')
        return np.stack([centre[0] + dx.ravel(), centre[1] + dy.ravel(),
                         centre[2] + dt.ravel()], axis=1)

    def correct(self, corrector, odom_pose, ranges, angle_min,
                angle_increment):
        r = np.asarray(ranges, dtype=float)
        a = angle_min + angle_increment * np.arange(r.size)
        ok = np.isfinite(r) & (r > 0.7) & (r < 8.0)
        if ok.sum() < 60:
            self.skipped += 1
            return False
        r, a = r[ok], a[ok]
        step = max(1, int(math.ceil(r.size / self.max_points)))
        px, py = (r * np.cos(a))[::step], (r * np.sin(a))[::step]

        start = compose(corrector.offset, odom_pose)
        coarse = self._grid(start, self.max_shift, self.max_turn, 7)
        cost, _ = self._cost(coarse, px, py)
        best = coarse[int(np.argmin(cost))]
        fine = self._grid(best, self.max_shift / 6, self.max_turn / 6, 5)
        cost, inliers = self._cost(fine, px, py)
        k = int(np.argmin(cost))
        start_cost, _ = self._cost(np.array([start]), px, py)
        if inliers[k] < 0.6 or cost[k] > start_cost[0] - 1e-4:
            self.skipped += 1
            return False
        target = fine[k]
        corrected = (start[0] + self.gain * (target[0] - start[0]),
                     start[1] + self.gain * (target[1] - start[1]),
                     wrap_angle(start[2] + self.gain
                                * wrap_angle(target[2] - start[2])))
        corrector.offset = compose(corrected, inverse(odom_pose))
        corrector.travel_since_fix = 0.0
        self.matched += 1
        return True

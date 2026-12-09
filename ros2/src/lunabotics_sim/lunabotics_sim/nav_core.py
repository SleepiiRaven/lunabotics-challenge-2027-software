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
    """Where the camera sits on the robot (robot_sim.xacro)."""

    def __init__(self, camera_forward=0.35):
        self.camera_forward = camera_forward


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

import math
import os
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from collections import deque

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from lunabotics_sim.nav_core import (
    LocalPlanner, Navigator, PoseCorrector, RobotGeometry, ScanMatcher,
    wrap_angle)


WAYPOINTS = (
    (-3.6, 2.2),
    (-1.4, 2.2),
    (-0.6, -2.2),
    (1.6, -2.2),
    (2.4, 2.2),
    (4.6, 2.2),
    (5.4, -2.2),
    (7.6, -2.2),
    (9.0, 0.0),
)

# Upright, west-facing tags in obstacle_course.sdf (world x, y).
TAG_POSITIONS = {
    'tag36h11:0': (-2.64, 0.0),
    'tag36h11:1': (0.36, 0.0),
    'tag36h11:2': (3.36, 0.0),
    'tag36h11:3': (6.36, 0.0),
    'tag36h11:4': (9.88, 0.0),
}

AXLE_X = 0.3              # drive axle ahead of body centre (robot.xacro)
CONTROL_PERIOD = 0.1
MAX_LINEAR_ACCEL = 0.6     # m/s^2, keeps wheels from slipping
MAX_ANGULAR_ACCEL = 1.5    # rad/s^2


def load_walls(path):
    """Axis-aligned static boxes in a Gazebo world, as (x0, x1, y0, y1)."""
    walls = []
    for model in ET.parse(path).getroot().iter('model'):
        size = model.find('.//collision/geometry/box/size')
        pose = model.find('pose')
        if size is None or pose is None:
            continue
        x, y, _, _, _, yaw = [float(v) for v in pose.text.split()]
        sx, sy, _ = [float(v) for v in size.text.split()]
        if abs(math.sin(yaw)) > 0.99:
            sx, sy = sy, sx
        elif abs(math.sin(yaw)) > 0.01:
            continue
        walls.append((x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return walls


def approach(current, target, max_step):
    return current + max(-max_step, min(max_step, target - current))


class ObstacleCourseNav(Node):
    """Drive the course waypoints without hitting the walls."""

    def __init__(self):
        super().__init__('obstacle_course_nav')
        self.spawn_x = self.declare_parameter('spawn_x', -5.0).value
        self.spawn_y = self.declare_parameter('spawn_y', 0.0).value
        self.use_tags = self.declare_parameter('use_apriltags', True).value
        world_file = self.declare_parameter('world_file', '').value

        self.geometry = RobotGeometry()
        self.corrector = PoseCorrector(
            (self.spawn_x, self.spawn_y, 0.0), self.geometry)
        self.navigator = Navigator(WAYPOINTS, LocalPlanner(self.geometry))
        self.matcher = self.load_matcher(world_file)
        self.odom_history = deque(maxlen=60)
        self.odom = None
        self.scan = None
        self.scan_time = None
        self.output = (0.0, 0.0)
        self.last_clock_ns = None
        self.reset_generation = 0
        self.last_status = -math.inf
        self.tag_log = {'accepted': 0, 'rejected': 0, 'last_reason': ''}

        self.create_subscription(
            Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(TFMessage, '/apriltag/tf', self.on_tags, 10)
        self.create_subscription(
            LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/nav/status', 10)
        self.create_timer(CONTROL_PERIOD, self.navigate)

        self.get_logger().info(
            'Navigating the obstacle course: footprint-checked LiDAR planner, '
            'AprilTag correction '
            + ('on, ' if self.use_tags else 'off, ')
            + 'LiDAR map matching ' + ('on.' if self.matcher else 'off.'))

    def load_matcher(self, world_file):
        try:
            path = world_file or os.path.join(
                get_package_share_directory('lunabotics_sim'),
                'worlds', 'obstacle_course.sdf')
            walls = load_walls(path)
            if not walls:
                raise ValueError(f'no walls found in {path}')
            return ScanMatcher.from_walls(walls)
        except Exception as error:  # noqa: BLE001
            self.get_logger().warn(f'LiDAR map matching off: {error}')
            return None

    # ------------------------------------------------------------------
    # Simulation reset handling (unchanged behaviour)
    # ------------------------------------------------------------------
    def on_clock(self, message):
        """Clear navigation progress when Gazebo resets simulation time."""
        clock_ns = message.clock.sec * 1_000_000_000 + message.clock.nanosec
        if self.last_clock_ns is not None and clock_ns < self.last_clock_ns:
            self.odom = None
            self.scan = None
            self.odom_history.clear()
            self.output = (0.0, 0.0)
            self.navigator.reset()
            self.corrector.reset((self.spawn_x, self.spawn_y, 0.0))
            self.reset_generation += 1
            generation = self.reset_generation
            self.get_logger().info(
                'Simulation reset detected; restarting the robot and '
                'navigation.')
            threading.Thread(
                target=self.respawn_robot_after_reset,
                args=(generation,), daemon=True).start()
        self.last_clock_ns = clock_ns

    def respawn_robot_after_reset(self, generation):
        """Respawn the dynamically inserted robot if Gazebo removed it."""
        time.sleep(2.0)
        if generation != self.reset_generation or self.odom is not None:
            return
        command = [
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-world', 'obstacle_course',
            '-name', 'lunabotics',
            '-topic', '/robot_description',
            '-x', str(self.spawn_x),
            '-y', str(self.spawn_y),
            '-z', '0.01',
        ]
        try:
            result = subprocess.run(command, check=False, timeout=30)
        except (OSError, subprocess.TimeoutExpired) as error:
            self.get_logger().error(
                f'Could not respawn robot after reset: {error}')
            return
        if result.returncode != 0:
            self.get_logger().error(
                'Gazebo failed to respawn the robot after reset '
                f'(exit code {result.returncode}).')
        else:
            self.get_logger().info('Robot respawned at the starting pose.')

    # ------------------------------------------------------------------
    # Sensors
    # ------------------------------------------------------------------
    @staticmethod
    def stamp_seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def now_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def odom_pose(message):
        """Body-centre pose from wheel odometry about the front drive axle."""
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (p.x + AXLE_X * (1.0 - math.cos(yaw)),
                p.y - AXLE_X * math.sin(yaw), yaw)

    def on_odom(self, message):
        self.odom = message
        self.odom_history.append(
            (self.stamp_seconds(message.header.stamp),
             self.odom_pose(message)))

    def on_scan(self, message):
        self.scan = message
        self.scan_time = self.now_seconds()

    def on_tags(self, message):
        """Feed each plausible AprilTag sighting to the pose corrector."""
        if not self.use_tags or not self.odom_history:
            return
        now = self.now_seconds()
        for tag in sorted(message.transforms,
                          key=lambda item: item.transform.translation.z):
            if (tag.child_frame_id not in TAG_POSITIONS
                    or tag.header.frame_id != 'camera_optical_frame'):
                continue
            stamp = self.stamp_seconds(tag.header.stamp)
            if not 0.0 <= now - stamp <= 0.5:
                continue
            odom_stamp, odom_pose = min(
                self.odom_history, key=lambda sample: abs(sample[0] - stamp))
            if abs(odom_stamp - stamp) > 0.06:
                continue
            p, q = tag.transform.translation, tag.transform.rotation
            if not all(math.isfinite(v) for v in
                       (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
                continue
            norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
            if not 0.99 <= norm <= 1.01 or not 0.2 <= p.z <= 9.0:
                continue
            qx, qy, qz, qw = (q.x / norm, q.y / norm, q.z / norm, q.w / norm)
            # apriltag_ros pnp: tag +Z faces out of the marker toward camera.
            normal_x = 2.0 * (qx * qz + qw * qy)
            normal_y = 2.0 * (qy * qz - qw * qx)
            normal_z = 1.0 - 2.0 * (qx * qx + qy * qy)
            if abs(normal_y) > 0.35 or abs(p.y + 0.10) > 0.25:
                continue  # Course tags are upright, 0.10 m above the camera.
            tag_yaw = wrap_angle(math.pi - math.atan2(-normal_x, normal_z))
            accepted, reason = self.corrector.tag_measurement(
                TAG_POSITIONS[tag.child_frame_id], p.z, p.x, tag_yaw,
                odom_pose)
            self.tag_log['accepted' if accepted else 'rejected'] += 1
            self.tag_log['last_reason'] = (
                f'{tag.child_frame_id}: {reason}')
            if reason.startswith('relocalised'):
                self.get_logger().info(f'AprilTag: {reason}.')

    # ------------------------------------------------------------------
    # Control loop
    # ------------------------------------------------------------------
    def publish(self, v, w):
        v = approach(self.output[0], v, MAX_LINEAR_ACCEL * CONTROL_PERIOD)
        w = approach(self.output[1], w, MAX_ANGULAR_ACCEL * CONTROL_PERIOD)
        self.output = (v, w)
        command = Twist()
        command.linear.x = v
        command.angular.z = w
        self.cmd_pub.publish(command)

    def navigate(self):
        now = self.now_seconds()
        if (self.odom is None or self.scan is None
                or self.scan_time is None or now - self.scan_time > 0.5):
            self.publish(0.0, 0.0)
            return

        odom_pose = self.odom_pose(self.odom)
        if self.matcher is not None:
            self.matcher.correct(
                self.corrector, odom_pose, self.scan.ranges,
                self.scan.angle_min, self.scan.angle_increment)
        pose = self.corrector.world_pose(odom_pose)
        planner = self.navigator.planner
        points = planner.scan_points(
            self.scan.ranges, self.scan.angle_min,
            self.scan.angle_increment, self.scan.range_min)
        v, w = self.navigator.update(now, pose, points)
        self.navigator.command = (self.output[0], self.output[1]) \
            if self.navigator.state == Navigator.DRIVE else (v, w)
        self.publish(v, w)

        for event in self.navigator.events:
            self.get_logger().info(event)
        self.navigator.events.clear()

        if now - self.last_status >= 2.0:
            self.last_status = now
            text = (
                f'wp {min(self.navigator.index + 1, len(WAYPOINTS))}/'
                f'{len(WAYPOINTS)} | {self.navigator.state} | '
                f'pose ({pose[0]:.2f}, {pose[1]:.2f}, '
                f'{math.degrees(pose[2]):.0f} deg) | '
                f'nearest wall {planner.current_clearance(points):.2f} m | '
                f'cmd ({self.output[0]:.2f} m/s, {self.output[1]:.2f} rad/s) '
                f'| tags ok/rejected {self.tag_log["accepted"]}/'
                f'{self.tag_log["rejected"]} | lidar fixes '
                f'{self.matcher.matched if self.matcher else 0}')
            self.status_pub.publish(String(data=text))
            self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleCourseNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

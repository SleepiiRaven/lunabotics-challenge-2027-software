import math
import os
import subprocess
import threading
import time
from collections import deque

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

from lunabotics_sim.course_map import load_walls
from lunabotics_sim.nav_core import (
    PoseCorrector, RobotGeometry, ScanMatcher, wrap_angle)


# Upright, west-facing tags in obstacle_course.sdf (world x, y).
TAG_POSITIONS = {
    'tag36h11:0': (-2.64, 0.0),
    'tag36h11:1': (0.36, 0.0),
    'tag36h11:2': (3.36, 0.0),
    'tag36h11:3': (6.36, 0.0),
    'tag36h11:4': (9.88, 0.0),
}

UPDATE_PERIOD = 0.1


class CourseLocalizer(Node):
    """Tells Nav2 where the robot is on the course (map -> odom).

    Wheel odometry, corrected by lining the LiDAR scan up with the known
    course walls and by filtered AprilTag sightings.
    """

    def __init__(self):
        super().__init__('course_localizer')
        self.spawn_x = self.declare_parameter('spawn_x', -5.0).value
        self.spawn_y = self.declare_parameter('spawn_y', 0.0).value
        self.use_tags = self.declare_parameter('use_apriltags', True).value
        world_file = self.declare_parameter('world_file', '').value

        self.geometry = RobotGeometry()
        self.corrector = PoseCorrector(
            (self.spawn_x, self.spawn_y, 0.0), self.geometry)
        self.matcher = self.load_matcher(world_file)
        self.odom_history = deque(maxlen=60)
        self.odom = None
        self.scan = None
        self.scan_time = None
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
        self.tf_broadcaster = TransformBroadcaster(self)
        self.status_pub = self.create_publisher(String, '/nav/status', 10)
        self.create_timer(UPDATE_PERIOD, self.localise)

        self.get_logger().info(
            'Localising for Nav2: AprilTag correction '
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
        """Reset localisation when Gazebo resets simulation time."""
        clock_ns = message.clock.sec * 1_000_000_000 + message.clock.nanosec
        if self.last_clock_ns is not None and clock_ns < self.last_clock_ns:
            self.odom = None
            self.scan = None
            self.odom_history.clear()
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
        """Planar pose of base_footprint in the odom frame."""
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (p.x, p.y, yaw)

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
    # Localisation
    # ------------------------------------------------------------------
    def publish_map_to_odom(self):
        x, y, yaw = self.corrector.offset
        t = TransformStamped()
        # Future-dated a little, as AMCL does, so lookups at "now" succeed.
        stamp = self.get_clock().now().nanoseconds + 200_000_000
        t.header.stamp.sec = stamp // 1_000_000_000
        t.header.stamp.nanosec = stamp % 1_000_000_000
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_broadcaster.sendTransform(t)

    def localise(self):
        now = self.now_seconds()
        if self.odom is None:
            return
        odom_pose = self.odom_pose(self.odom)
        scan_fresh = (self.scan is not None and self.scan_time is not None
                      and now - self.scan_time <= 0.5)
        if scan_fresh and self.matcher is not None:
            self.matcher.correct(
                self.corrector, odom_pose, self.scan.ranges,
                self.scan.angle_min, self.scan.angle_increment)
        pose = self.corrector.world_pose(odom_pose)
        self.publish_map_to_odom()
        if now - self.last_status >= 2.0:
            self.last_status = now
            text = (
                f'pose ({pose[0]:.2f}, {pose[1]:.2f}, '
                f'{math.degrees(pose[2]):.0f} deg) | tags ok/rejected '
                f'{self.tag_log["accepted"]}/{self.tag_log["rejected"]} | '
                f'lidar fixes {self.matcher.matched if self.matcher else 0}')
            self.status_pub.publish(String(data=text))
            self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = CourseLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

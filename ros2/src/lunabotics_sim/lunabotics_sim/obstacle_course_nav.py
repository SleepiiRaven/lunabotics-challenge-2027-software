"""Waypoint navigation with a simple lidar obstacle-avoidance behavior."""

import math
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan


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


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ObstacleCourseNav(Node):
    """Drive a known course while steering away from nearby obstacles."""

    def __init__(self):
        super().__init__('obstacle_course_nav')
        self.spawn_x = self.declare_parameter('spawn_x', -5.0).value
        self.spawn_y = self.declare_parameter('spawn_y', 0.0).value
        self.odom = None
        self.scan = None
        self.waypoint_index = 0
        self.avoid_direction = 0
        self.last_clock_ns = None
        self.reset_generation = 0

        self.create_subscription(
            Clock, '/clock', self.on_clock, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(
            LaserScan,
            '/scan',
            self.on_scan,
            qos_profile_sensor_data,
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.1, self.navigate)

        self.get_logger().info(
            'Following the obstacle-course waypoints; lidar avoidance enabled.'
        )

    def on_clock(self, message):
        """Clear navigation progress when Gazebo resets simulation time."""
        clock_ns = (
            message.clock.sec * 1_000_000_000
            + message.clock.nanosec
        )
        if self.last_clock_ns is not None and clock_ns < self.last_clock_ns:
            self.odom = None
            self.scan = None
            self.waypoint_index = 0
            self.avoid_direction = 0
            self.reset_generation += 1
            generation = self.reset_generation
            self.get_logger().info(
                'Simulation reset detected; restarting the robot and navigation.'
            )
            threading.Thread(
                target=self.respawn_robot_after_reset,
                args=(generation,),
                daemon=True,
            ).start()
        self.last_clock_ns = clock_ns

    def respawn_robot_after_reset(self, generation):
        """Respawn the dynamically inserted robot if Gazebo removed it."""
        # Let Gazebo finish resetting the world before asking it to create the
        # robot again. If odometry resumes, the robot was retained by Gazebo.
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
            self.get_logger().error(f'Could not respawn robot after reset: {error}')
            return

        if result.returncode != 0:
            self.get_logger().error(
                'Gazebo failed to respawn the robot after reset '
                f'(exit code {result.returncode}).'
            )
        else:
            self.get_logger().info('Robot respawned at the starting pose.')

    def on_odom(self, message):
        self.odom = message

    def on_scan(self, message):
        self.scan = message

    def sector_distance(self, center_angle, half_width):
        """Return the nearest range so narrow obstacles are not missed."""
        if self.scan is None or not self.scan.ranges:
            return 0.0

        samples = []
        for index, distance in enumerate(self.scan.ranges):
            angle = self.scan.angle_min + index * self.scan.angle_increment
            if abs(wrap_angle(angle - center_angle)) > half_width:
                continue
            if distance == math.inf:
                samples.append(self.scan.range_max)
            elif math.isfinite(distance) and distance >= self.scan.range_min:
                samples.append(min(distance, self.scan.range_max))
            else:
                return 0.0

        return min(samples, default=0.0)

    def navigate(self):
        command = Twist()
        if self.odom is None or self.scan is None:
            self.cmd_pub.publish(command)
            return

        if self.waypoint_index >= len(WAYPOINTS):
            self.cmd_pub.publish(command)
            return

        position = self.odom.pose.pose.position
        orientation = self.odom.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (orientation.w * orientation.z
                   + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y
                         + orientation.z * orientation.z),
        )

        # Odometry starts at zero; the body center is 0.3 m ahead of
        # the drive axle in robot.xacro and swings around it during turns.
        world_x = self.spawn_x + position.x + 0.3 * (math.cos(yaw) - 1.0)
        world_y = self.spawn_y + position.y + 0.3 * math.sin(yaw)

        target_x, target_y = WAYPOINTS[self.waypoint_index]
        dx = target_x - world_x
        dy = target_y - world_y
        distance_to_waypoint = math.hypot(dx, dy)
        if distance_to_waypoint < 0.18:
            self.waypoint_index += 1
            if self.waypoint_index >= len(WAYPOINTS):
                self.get_logger().info('Obstacle course complete.')
                self.cmd_pub.publish(command)
                return
            target_x, target_y = WAYPOINTS[self.waypoint_index]
            dx = target_x - world_x
            dy = target_y - world_y
            distance_to_waypoint = math.hypot(dx, dy)

        heading_error = wrap_angle(math.atan2(dy, dx) - yaw)
        front_distance = self.sector_distance(0.0, math.radians(22.0))

        # When something is close ahead, turn toward the clearer front quarter.
        if front_distance < 1.2 and self.avoid_direction == 0:
            left_clearance = self.sector_distance(
                math.radians(48.0), math.radians(28.0))
            right_clearance = self.sector_distance(
                math.radians(-48.0), math.radians(28.0))
            self.avoid_direction = 1 if left_clearance >= right_clearance else -1
        elif front_distance > 1.7:
            self.avoid_direction = 0

        if self.avoid_direction:
            heading_error = self.avoid_direction * math.radians(55.0)
            command.linear.x = 0.0
        else:
            # Turn in place for large heading changes; otherwise keep moving.
            command.linear.x = 0.32 if abs(heading_error) < 0.65 else 0.0

        command.angular.z = clamp(1.8 * heading_error, -1.2, 1.2)
        self.cmd_pub.publish(command)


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

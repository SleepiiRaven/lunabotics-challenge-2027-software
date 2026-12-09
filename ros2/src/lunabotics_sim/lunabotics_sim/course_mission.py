import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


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


def pose_at(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def course_poses(navigator, start=(-5.0, 0.0)):
    """Waypoints in the map frame, each facing along its leg."""
    poses = []
    previous = start
    for x, y in WAYPOINTS:
        yaw = math.atan2(y - previous[1], x - previous[0])
        poses.append(pose_at(navigator, x, y, yaw))
        previous = (x, y)
    return poses


def main(args=None):
    rclpy.init(args=args)
    navigator = BasicNavigator('course_mission')
    # Localisation comes from course_localizer, not AMCL.
    navigator.waitUntilNav2Active(localizer='robot_localization')

    poses = course_poses(navigator)
    navigator.info(f'Sending {len(poses)} course waypoints to Nav2.')
    navigator.goThroughPoses(poses)

    remaining = None
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback and feedback.number_of_poses_remaining != remaining:
            remaining = feedback.number_of_poses_remaining
            navigator.info(
                f'wp {len(poses) - remaining + 1}/{len(poses)} | '
                f'{feedback.distance_remaining:.1f} m to go')
        time.sleep(0.2)

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.info('Obstacle course complete.')
    else:
        navigator.error(f'Course not finished: {result}.')
    navigator.destroy_node()
    rclpy.shutdown()

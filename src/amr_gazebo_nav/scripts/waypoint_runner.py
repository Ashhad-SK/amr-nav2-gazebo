#!/usr/bin/env python3
"""Send the robot through the waypoints in config/waypoints.yaml using Nav2."""
import math
import os
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        get_package_share_directory('amr_gazebo_nav'), 'config', 'waypoints.yaml')
    with open(path) as f:
        waypoints = yaml.safe_load(f)['waypoints']

    nav = BasicNavigator()
    # Localization is provided by SLAM Toolbox, so only wait for the navigation lifecycle.
    nav.waitUntilNav2Active(localizer='slam_toolbox')

    goals = [make_pose(nav, w['x'], w['y'], w['yaw']) for w in waypoints]
    nav.get_logger().info(f'Following {len(goals)} waypoints')
    nav.followWaypoints(goals)

    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb:
            nav.get_logger().info(
                f'Heading to waypoint {fb.current_waypoint + 1}/{len(goals)}', throttle_duration_sec=2.0)

    result = nav.getResult()
    names = {TaskResult.SUCCEEDED: 'succeeded', TaskResult.CANCELED: 'was canceled',
             TaskResult.FAILED: 'failed'}
    nav.get_logger().info(f'Waypoint run {names.get(result, "returned an unknown result")}')
    rclpy.shutdown()
    sys.exit(0 if result == TaskResult.SUCCEEDED else 1)


if __name__ == '__main__':
    main()

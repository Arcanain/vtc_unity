#!/usr/bin/env python3
"""Drives the simulated robot back to the start with the ground truth.

Run it only while the autonomous nodes are stopped: it publishes /cmd_vel.
It stops when the LiDAR sees something in front.

Usage: return_to_start.py [--origin YAML]
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from course import load_origin, pose_from_msg, to_map, wrap

ROS2_DIR = Path(__file__).resolve().parent.parent
QUEUE_DEPTH = 10
PERIOD = 0.05            # [s]
MAX_SPEED = 0.8          # [m/s]
MAX_ACCELERATION = 0.4   # [m/s^2]
MAX_TURN = 0.6           # [rad/s]
TURN_GAIN = 1.5
LATERAL_GAIN = 0.5
SLOWDOWN = 0.6           # speed per remaining distance [1/s]
MIN_SPEED = 0.1          # [m/s]
POSITION_TOLERANCE = 0.05    # [m]
YAW_TOLERANCE = math.radians(0.5)
FACING_TOLERANCE = math.radians(5.0)
ROBOT_RANGE = 0.4        # [m], drops the robot's own posts
STOP_DISTANCE = 2.0      # [m]
STOP_HALF_WIDTH = 0.5    # [m]
SETTLE_STEPS = 10


def clamp(value, limit):
    return max(-limit, min(limit, value))


class ReturnToStart(Node):
    """Turns to face the start, drives there and turns to the start heading."""

    def __init__(self, origin):
        super().__init__('return_to_start')
        self.origin = origin
        self.pose = None
        self.is_blocked = None
        self.speed = 0.0
        self.phase = 'face'
        self.result = None
        qos = QoSProfile(depth=QUEUE_DEPTH, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', qos)
        self.create_subscription(Odometry, '/sim/ground_truth', self.truth_callback, qos)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos)
        self.create_timer(PERIOD, self.update)

    def truth_callback(self, msg):
        self.pose = to_map(self.origin, pose_from_msg(msg.pose.pose))

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges > ROBOT_RANGE)
        x, y = ranges[valid] * np.cos(angles[valid]), ranges[valid] * np.sin(angles[valid])
        self.is_blocked = bool(
            ((x > 0.0) & (x < STOP_DISTANCE) & (np.abs(y) < STOP_HALF_WIDTH)).any())

    def update(self):
        if self.pose is None or self.is_blocked is None or self.result is not None:
            return
        command = Twist()
        distance = math.hypot(self.pose.x, self.pose.y)
        to_start = wrap(math.atan2(-self.pose.y, -self.pose.x) - self.pose.yaw)

        if self.phase == 'face':
            if distance < POSITION_TOLERANCE:
                self.phase = 'align'
            elif abs(to_start) < FACING_TOLERANCE:
                self.phase = 'drive'
                self.heading = wrap(math.atan2(-self.pose.y, -self.pose.x))
            else:
                command.angular.z = clamp(TURN_GAIN * to_start, MAX_TURN)
        elif self.phase == 'drive':
            if self.is_blocked:
                self.result = 'blocked'
            c, s = math.cos(self.heading), math.sin(self.heading)
            remaining = -(self.pose.x * c + self.pose.y * s)
            lateral = -self.pose.x * s + self.pose.y * c
            if remaining < POSITION_TOLERANCE:
                self.phase = 'align'
            elif not self.is_blocked:
                self.speed = min(MAX_SPEED, self.speed + MAX_ACCELERATION * PERIOD,
                                 max(MIN_SPEED, SLOWDOWN * remaining))
                command.linear.x = self.speed
                command.angular.z = clamp(
                    TURN_GAIN * wrap(self.heading - self.pose.yaw) - LATERAL_GAIN * lateral,
                    MAX_TURN)
        elif self.phase == 'align':
            if abs(self.pose.yaw) < YAW_TOLERANCE:
                self.result = 'done'
            else:
                command.angular.z = clamp(-TURN_GAIN * self.pose.yaw, MAX_TURN)
        self.publisher.publish(command)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--origin', default=ROS2_DIR / 'maps' / 'walkway_50m_origin.yaml')
    args = parser.parse_args()
    rclpy.init()
    node = ReturnToStart(load_origin(args.origin))
    try:
        while node.result is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.result = 'interrupted'
    finally:
        for _ in range(SETTLE_STEPS):
            node.publisher.publish(Twist())
            rclpy.spin_once(node, timeout_sec=PERIOD)
    print(f'{node.result}: x {node.pose.x:.3f}, y {node.pose.y:.3f}, '
          f'yaw {math.degrees(node.pose.yaw):.2f} deg')
    sys.exit(0 if node.result == 'done' else 1)


if __name__ == '__main__':
    main()

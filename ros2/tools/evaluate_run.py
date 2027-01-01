#!/usr/bin/env python3
"""Records one run and compares /mcl_pose with /sim/ground_truth.

Usage: evaluate_run.py OUT_CSV [--origin YAML] [--path CSV] [--timeout SEC]
The run ends when the robot has passed the goal, because pure pursuit only stops
within 0.1 m of it and otherwise keeps circling. Exit code 0 means goal passed.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from course import load_origin, pose_from_msg, to_map, wrap

ROS2_DIR = Path(__file__).resolve().parent.parent
QUEUE_DEPTH = 50
GOAL_RADIUS = 1.0      # [m]
PASSED_MARGIN = 0.05   # [m] moving away again means the goal was passed
MAX_TIME_GAP = 0.1     # [s] between an estimate and the nearest ground truth


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Recorder(Node):
    def __init__(self, origin, goal):
        super().__init__('evaluate_run')
        self.origin = origin
        self.goal = goal
        self.truth = []
        self.estimate = []
        self.closest = math.inf
        self.is_passed = False
        qos = QoSProfile(depth=QUEUE_DEPTH, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, '/sim/ground_truth', self.truth_callback, qos)
        self.create_subscription(
            PoseWithCovarianceStamped, '/mcl_pose', self.estimate_callback, qos)

    def truth_callback(self, msg):
        pose = to_map(self.origin, pose_from_msg(msg.pose.pose))
        self.truth.append((stamp(msg), pose.x, pose.y, pose.yaw))
        distance = math.hypot(pose.x - self.goal[0], pose.y - self.goal[1])
        self.closest = min(self.closest, distance)
        self.is_passed |= (self.closest < GOAL_RADIUS
                           and distance > self.closest + PASSED_MARGIN)

    def estimate_callback(self, msg):
        pose = pose_from_msg(msg.pose.pose)
        self.estimate.append((stamp(msg), pose.x, pose.y, pose.yaw))


def distance_to_path(points, path):
    """Distance from each point to the polyline."""
    start, segment = path[:-1], np.diff(path, axis=0)
    offset = points[:, None, :] - start[None, :, :]
    ratio = np.clip((offset * segment).sum(axis=2) / (segment ** 2).sum(axis=1), 0.0, 1.0)
    return np.hypot(*np.moveaxis(offset - ratio[..., None] * segment, 2, 0)).min(axis=1)


def summarize(name, values, unit):
    print(f'{name}: mean {values.mean():.3f}, 95% {np.percentile(values, 95):.3f}, '
          f'max {values.max():.3f} {unit}')


def report(node, path, out):
    truth, estimate = np.array(node.truth), np.array(node.estimate)
    nearest = np.abs(estimate[:, None, 0] - truth[None, :, 0]).min(axis=1)
    estimate = estimate[nearest < MAX_TIME_GAP]
    true_x, true_y, true_yaw = (
        np.interp(estimate[:, 0], truth[:, 0], column)
        for column in (truth[:, 1], truth[:, 2], np.unwrap(truth[:, 3])))
    position_error = np.hypot(estimate[:, 1] - true_x, estimate[:, 2] - true_y)
    yaw_error = np.array([wrap(a) for a in estimate[:, 3] - true_yaw])
    path_error = distance_to_path(np.column_stack([true_x, true_y]), path)

    with open(out, 'w', newline='') as file:
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(['time', 'true_x', 'true_y', 'true_yaw', 'mcl_x', 'mcl_y', 'mcl_yaw',
                         'position_error', 'yaw_error', 'path_error'])
        for row in zip(estimate[:, 0], true_x, true_y, true_yaw, estimate[:, 1],
                       estimate[:, 2], estimate[:, 3], position_error, yaw_error, path_error):
            writer.writerow([f'{value:.4f}' for value in row])

    summarize('position error', position_error, 'm')
    summarize('yaw error', np.degrees(np.abs(yaw_error)), 'deg')
    summarize('distance from path', path_error, 'm')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out')
    parser.add_argument('--origin', default=ROS2_DIR / 'maps' / 'walkway_50m_origin.yaml')
    parser.add_argument('--path', default=ROS2_DIR / 'paths' / 'walkway_50m.csv')
    parser.add_argument('--timeout', type=float, default=180.0)
    args = parser.parse_args()

    path = np.loadtxt(args.path, delimiter=',', skiprows=1, usecols=(0, 1))
    rclpy.init()
    node = Recorder(load_origin(args.origin), path[-1])
    start = node.get_clock().now()
    try:
        while (node.get_clock().now() - start).nanoseconds * 1e-9 < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.is_passed:
                break
    except KeyboardInterrupt:
        pass
    if not node.truth or not node.estimate:
        sys.exit('No data. Are Unity, rosbridge and emcl2 running?')

    result = 'PASSED' if node.is_passed else 'NOT REACHED'
    print(f'{result}: closest {node.closest:.2f} m from the goal')
    report(node, path, args.out)
    sys.exit(0 if node.is_passed else 1)


if __name__ == '__main__':
    main()

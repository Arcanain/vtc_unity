#!/usr/bin/env python3
"""Builds a map and a path from a rosbag of /scan and /sim/ground_truth.

Positions come from the ground truth, so the map has no SLAM error.

Usage: make_map.py BAG_DIR ORIGIN_YAML OUT_MAP OUT_PATH_CSV [--reverse-path]
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

from course import load_origin, pose_from_msg, to_map

RESOLUTION = 0.05          # [m], same as the real map
LIDAR_X = -0.13            # [m], measured mounting position in arcanain_robot
MIN_RANGE = 0.3            # [m], drops the robot's own posts
MARGIN = 31.0              # [m], just over the LiDAR range
SCAN_STEP = 2
MIN_HITS = 3
MIN_VIEWS = 2
OCCUPIED_RATIO = 0.5       # rays hitting the sloped ground stay below this
PATH_SPACING = 0.5         # [m]
UNKNOWN, FREE, OCCUPIED = 205, 254, 0


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def read_bag(bag, origin):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/sim/ground_truth']))
    poses, scans = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/scan':
            scans.append(deserialize_message(data, LaserScan))
        else:
            msg = deserialize_message(data, Odometry)
            pose = to_map(origin, pose_from_msg(msg.pose.pose))
            poses.append((stamp(msg), pose.x, pose.y, pose.yaw))
    poses = np.array(poses)
    poses[:, 3] = np.unwrap(poses[:, 3])
    return poses, scans


def build_grid(poses, scans):
    low = poses[:, 1:3].min(axis=0) - MARGIN
    size = np.ceil((poses[:, 1:3].max(axis=0) + MARGIN - low) / RESOLUTION).astype(int)
    hits = np.zeros((size[1], size[0]), np.int32)
    passes = np.zeros_like(hits)
    steps = np.arange(0.0, MARGIN, 0.9 * RESOLUTION)

    for scan in scans[::SCAN_STEP]:
        time = stamp(scan)
        if not poses[0, 0] <= time <= poses[-1, 0]:
            continue
        x, y, yaw = (np.interp(time, poses[:, 0], poses[:, i]) for i in (1, 2, 3))
        x += LIDAR_X * math.cos(yaw)
        y += LIDAR_X * math.sin(yaw)
        ranges = np.array(scan.ranges)
        angles = yaw + scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = np.isfinite(ranges) & (ranges > MIN_RANGE)
        ranges, angles = ranges[valid], angles[valid]

        hit = np.zeros_like(hits, bool)
        column = ((x + ranges * np.cos(angles) - low[0]) / RESOLUTION).astype(int)
        row = ((y + ranges * np.sin(angles) - low[1]) / RESOLUTION).astype(int)
        hit[row, column] = True

        before = steps[None, :] < (ranges[:, None] - RESOLUTION)
        column = ((x + steps * np.cos(angles)[:, None] - low[0]) / RESOLUTION).astype(int)
        row = ((y + steps * np.sin(angles)[:, None] - low[1]) / RESOLUTION).astype(int)
        passed = np.zeros_like(hit)
        passed[row[before], column[before]] = True

        hits += hit
        passes += passed & ~hit

    views = hits + passes
    ratio = hits / np.maximum(views, 1)
    image = np.full(hits.shape, UNKNOWN, np.uint8)
    image[(views >= MIN_VIEWS) & (ratio < OCCUPIED_RATIO)] = FREE
    image[(hits >= MIN_HITS) & (ratio >= OCCUPIED_RATIO)] = OCCUPIED
    return image, low


def save_map(image, low, path):
    path = Path(path)
    header = f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode()
    path.with_suffix('.pgm').write_bytes(header + image[::-1].tobytes())
    path.with_suffix('.yaml').write_text(
        f'image: {path.stem}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
        f'origin: [{low[0]:.4f}, {low[1]:.4f}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def save_path(poses, path, reverse):
    """Same columns as path_smoother/path/*.csv.

    w0..w3 is a quaternion (x, y, z, w). z is not a height but the curvature that
    pure pursuit uses to slow down. It is left at zero, so this suits straight
    courses; pass the path through path_smoother for curved ones.
    """
    points = poses[::-1, 1:3] if reverse else poses[:, 1:3]
    kept = [points[0]]
    for point in points:
        if np.hypot(*(point - kept[-1])) >= PATH_SPACING:
            kept.append(point)
    kept = np.array(kept)
    delta = np.diff(kept, axis=0)
    yaw = np.arctan2(delta[:, 1], delta[:, 0])
    yaw = np.append(yaw, yaw[-1])
    with open(path, 'w', newline='') as file:
        writer = csv.writer(file, lineterminator='\n')
        writer.writerow(['x', 'y', 'z', 'w0', 'w1', 'w2', 'w3'])
        for (x, y), angle in zip(kept, yaw):
            writer.writerow([f'{x:.4f}', f'{y:.4f}', 0, 0, 0,
                             f'{math.sin(angle / 2):.6f}', f'{math.cos(angle / 2):.6f}'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag')
    parser.add_argument('origin')
    parser.add_argument('map')
    parser.add_argument('path')
    parser.add_argument('--reverse-path', action='store_true')
    args = parser.parse_args()

    poses, scans = read_bag(args.bag, load_origin(args.origin))
    image, low = build_grid(poses, scans)
    save_map(image, low, args.map)
    save_path(poses, args.path, args.reverse_path)
    print(f'{len(scans)} scans, {np.count_nonzero(image == OCCUPIED)} occupied cells')


if __name__ == '__main__':
    main()

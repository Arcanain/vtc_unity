"""Shared helpers: the course frame ("map") and ground truth access."""
import math
from dataclasses import dataclass

import yaml


@dataclass
class Pose:
    x: float
    y: float
    yaw: float


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def load_origin(path):
    """Pose of the map frame in sim_world, stored next to the map."""
    with open(path) as file:
        origin = yaml.safe_load(file)['sim_world_to_map']
    return Pose(origin['x'], origin['y'], math.radians(origin['yaw_deg']))


def to_map(origin, pose):
    dx, dy = pose.x - origin.x, pose.y - origin.y
    c, s = math.cos(origin.yaw), math.sin(origin.yaw)
    return Pose(c * dx + s * dy, -s * dx + c * dy, wrap(pose.yaw - origin.yaw))


def pose_from_msg(pose):
    return Pose(pose.position.x, pose.position.y, yaw_of(pose.orientation))

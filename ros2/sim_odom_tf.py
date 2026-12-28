#!/usr/bin/env python3
"""Broadcasts odom -> base_link from the simulated /odrive_odom.

On the real robot odrive_odom_pub.py sends this transform together with the
topic. Unity only sends the topic, so this node adds the transform.
"""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import TransformBroadcaster

QUEUE_DEPTH = 10


class SimOdomTf(Node):
    def __init__(self):
        super().__init__('sim_odom_tf')
        self.broadcaster = TransformBroadcaster(self)
        qos = QoSProfile(depth=QUEUE_DEPTH, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, 'odrive_odom', self.odom_callback, qos)

    def odom_callback(self, msg):
        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = msg.pose.pose.position.x
        transform.transform.translation.y = msg.pose.pose.position.y
        transform.transform.rotation = msg.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = SimOdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

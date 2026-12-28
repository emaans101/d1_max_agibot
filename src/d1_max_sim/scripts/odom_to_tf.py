#!/usr/bin/env python3
"""Split 3D odometry into odom -> base_footprint (x, y, yaw) -> BASE_LINK (height, tilt)."""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomToTf(Node):
    def __init__(self):
        super().__init__('odom_to_tf')
        self.tf = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Odometry, '/odom_raw', self.on_odom, 10)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        cz, sz = math.cos(yaw / 2), math.sin(yaw / 2)
        a, b = TransformStamped(), TransformStamped()
        a.header.stamp = b.header.stamp = m.header.stamp
        a.header.frame_id, a.child_frame_id = 'odom', 'base_footprint'
        a.transform.translation.x, a.transform.translation.y = p.x, p.y
        a.transform.rotation.z, a.transform.rotation.w = sz, cz
        b.header.frame_id, b.child_frame_id = 'base_footprint', 'BASE_LINK'
        b.transform.translation.z = p.z
        r = b.transform.rotation                 # inverse(yaw) * full rotation
        r.w, r.x = cz * q.w + sz * q.z, cz * q.x + sz * q.y
        r.y, r.z = cz * q.y - sz * q.x, cz * q.z - sz * q.w
        self.tf.sendTransform([a, b])
        m.header.frame_id, m.child_frame_id = 'odom', 'base_footprint'
        m.pose.pose.position.z = 0.0
        q.x, q.y, q.z, q.w = 0.0, 0.0, sz, cz
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(OdomToTf())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

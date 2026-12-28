#!/usr/bin/env python3
"""Merge /front_lidar and /rear_lidar into one 360 degree /scan in base_footprint.

The topic names and QoS match the real robot (guide, Table 22), so the same node
can be used there once the robot's TF tree is known.
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class CloudsToScan(Node):
    def __init__(self):
        super().__init__('clouds_to_scan')
        self.frame = self.declare_parameter('target_frame', 'base_footprint').value
        self.zmin = self.declare_parameter('min_height', 0.15).value
        self.zmax = self.declare_parameter('max_height', 1.0).value
        self.rmin = self.declare_parameter('range_min', 0.55).value   # skips the robot itself
        self.rmax = self.declare_parameter('range_max', 20.0).value
        self.bins = 720
        self.pair_dt = self.declare_parameter('max_pair_dt', 0.06).value
        self.latest = {}
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/rear_lidar',
                                 lambda m: self.on_cloud('rear', m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/front_lidar',
                                 lambda m: self.on_cloud('front', m), qos_profile_sensor_data)

    def points(self, msg):
        off = {f.name: f.offset for f in msg.fields}
        dt = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                       'offsets': [off['x'], off['y'], off['z']], 'itemsize': msg.point_step})
        a = np.frombuffer(msg.data, dt, count=msg.width * msg.height)
        p = np.stack([a['x'], a['y'], a['z']], axis=1).astype(np.float64)
        p = p[np.isfinite(p).all(axis=1)]
        t = self.buf.lookup_transform(self.frame, msg.header.frame_id, Time()).transform
        return p @ rotation(t.rotation).T + [t.translation.x, t.translation.y, t.translation.z]

    def on_cloud(self, name, msg):
        # Only merge clouds taken at (nearly) the same moment: pairing an old one
        # with a new one smears the walls while the robot turns.
        self.latest[name] = msg
        if len(self.latest) < 2:
            return
        front, rear = self.latest['front'], self.latest['rear']
        gap = Time.from_msg(front.header.stamp) - Time.from_msg(rear.header.stamp)
        if abs(gap.nanoseconds) > self.pair_dt * 1e9:
            return
        self.latest = {}
        try:
            clouds = [self.points(front), self.points(rear)]
        except Exception as e:  # TF is not ready during the first seconds
            self.get_logger().warn(str(e), throttle_duration_sec=5.0)
            return
        p = np.concatenate(clouds)
        p = p[(p[:, 2] > self.zmin) & (p[:, 2] < self.zmax)]
        r = np.hypot(p[:, 0], p[:, 1])
        keep = (r > self.rmin) & (r < self.rmax)
        p, r = p[keep], r[keep]
        step = 2 * math.pi / self.bins
        idx = ((np.arctan2(p[:, 1], p[:, 0]) + math.pi) / step).astype(int) % self.bins
        out = np.full(self.bins, np.inf, dtype=np.float32)
        np.minimum.at(out, idx, r.astype(np.float32))
        s = LaserScan()
        s.header.stamp, s.header.frame_id = msg.header.stamp, self.frame
        s.angle_min, s.angle_max = -math.pi + step / 2, math.pi - step / 2
        s.angle_increment, s.scan_time = step, 0.1
        s.range_min, s.range_max = float(self.rmin), float(self.rmax)
        s.ranges = out.tolist()
        self.pub.publish(s)


def main():
    rclpy.init()
    try:
        rclpy.spin(CloudsToScan())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

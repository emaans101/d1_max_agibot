#!/usr/bin/env python3
"""Runs ON THE ROBOT's navigation computer (Orin NX). Turns both 3D LiDARs into one small flat scan.

The full LiDAR data is too much for Wi-Fi; the flat scan is about 0.3 Mbit/s. It only reads the
LiDARs and publishes /scan_robot. It never moves the robot.

    python3 dog_scan.py --calibrate    once: find out how each LiDAR is mounted
    python3 dog_scan.py                afterwards: publish the scan until Ctrl+C

The LiDARs are read on the robot's own ROS domain (24). The scan goes out on domain 25, so
nothing on the laptop can mix with the robot's own programs.
"""
import argparse
import itertools
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2

SETTINGS = os.path.expanduser('~/dog_scan.json')
# LiDAR positions on the body (guide, Table 20), and the side of the robot each one looks at.
MOUNTS = {'front': (np.array([0.4043, 0.0, -0.0377]), 1), 'rear': (np.array([-0.4043, 0.0, -0.0377]), -1)}
BODY = (0.56, 0.34)               # points inside this half length and half width are the robot
BINS = 720


def read_points(msg):
    offset = {f.name: f.offset for f in msg.fields}
    kind = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4'] * 3,
                     'offsets': [offset['x'], offset['y'], offset['z']],
                     'itemsize': msg.point_step})
    a = np.frombuffer(msg.data, kind, count=msg.width * msg.height)
    p = np.stack([a['x'], a['y'], a['z']], axis=1)
    r = np.abs(p).max(axis=1)                   # NaN fails both comparisons
    return p[(r > 0.05) & (r < 60.0)]


def find_floor(points, rng):
    """The plane 0.25 to 0.75 m from the LiDAR with the most points: the floor under a standing robot.

    Returns its unit normal, pointing up at the LiDAR, the distance, and the share of points on it.
    """
    p = points[np.linalg.norm(points, axis=1) < 5.0]
    if len(p) < 500:
        return None
    p = p[rng.choice(len(p), min(len(p), 6000), replace=False)]
    best = None
    for _ in range(600):
        a, b, c = p[rng.choice(len(p), 3, replace=False)]
        n = np.cross(b - a, c - a)
        size = np.linalg.norm(n)
        if size < 1e-3:
            continue
        n = n / size
        d = -float(n @ a)
        if d < 0:
            n, d = -n, -d
        if not 0.25 < d < 0.75:
            continue
        share = float(np.mean(np.abs(p @ n + d) < 0.02))
        if best is None or share > best[2]:
            best = (n, d, share)
    if best is None:
        return None
    on = p[np.abs(p @ best[0] + best[1]) < 0.03]
    centre = on.mean(axis=0)
    n = np.linalg.svd(on - centre, full_matrices=False)[2][2]
    if n @ best[0] < 0:
        n = -n
    return n, float(-n @ centre), best[2]


def find_mounting(points, side, rng):
    """Rotation from LiDAR axes to robot axes (x forward, y left, z up) and the LiDAR's height.

    'Up' is measured from the floor. 'Forward' is the LiDAR axis that the half-dome looks along.
    """
    floor = find_floor(points, rng)
    if floor is None or floor[2] < 0.08:
        return None
    up, height, share = floor
    axes = [np.array(a, float) * s for a, s in itertools.product(np.eye(3), (1, -1))]
    level = [a for a in axes if abs(a @ up) < 0.5]
    unit = points / np.linalg.norm(points, axis=1, keepdims=True)
    unit = unit[rng.choice(len(unit), min(len(unit), 20000), replace=False)]
    # Nothing is visible behind a half-dome, so its axis has the fewest points behind it.
    behind = [float(np.mean(unit @ a < -0.05)) for a in level]
    order = np.argsort(behind)
    looks = level[order[0]]
    x = side * (looks - (looks @ up) * up)
    x /= np.linalg.norm(x)
    sure = behind[order[1]] - behind[order[0]]
    return np.stack([x, np.cross(up, x), up]), height, share, sure


class Clouds:
    """Receives both LiDARs on the robot's own ROS domain."""

    def __init__(self, domain, on_cloud):
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('dog_scan_reader', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        for name in MOUNTS:
            self.node.create_subscription(PointCloud2, f'/{name}_lidar',
                                          lambda m, n=name: on_cloud(n, m),
                                          qos_profile_sensor_data)


def calibrate(domain):
    print('The robot must be STANDING on a flat floor, at least 1.5 m from walls and people.')
    clouds = {name: [] for name in MOUNTS}
    reader = Clouds(domain, lambda n, m: clouds[n].append(read_points(m)))
    end = time.monotonic() + 30
    while time.monotonic() < end and min(len(c) for c in clouds.values()) < 5:
        reader.executor.spin_once(timeout_sec=0.2)
    settings, good = {}, True
    rng = np.random.default_rng(0)
    for name, (_, side) in MOUNTS.items():
        if not clouds[name]:
            print(f'{name}: no data from /{name}_lidar')
            good = False
            continue
        result = find_mounting(np.concatenate(clouds[name][:5]), side, rng)
        if result is None:
            print(f'{name}: floor not found. Is the robot standing, on an open floor?')
            good = False
            continue
        rotation, height, share, sure = result
        fine = sure > 0.05
        good &= fine
        print(f'{name}: {height:.2f} m above the floor, {share:.0%} of nearby points on the floor, '
              f'direction {"clear" if fine else "NOT CLEAR, move away from walls and repeat"}')
        settings[name] = {'rotation': rotation.tolist(), 'height': height}
    if good and abs(settings['front']['height'] - settings['rear']['height']) > 0.1:
        print('The two heights differ by more than 10 cm, so one of them is wrong.')
        good = False
    if not good:
        print('NOT saved.')
        return 1
    with open(SETTINGS, 'w') as f:
        json.dump(settings, f, indent=1)
    print(f'Saved to {SETTINGS}. Now check it: the walls must line up in RViz.')
    return 0


class Scanner:
    def __init__(self, domain, out_domain, settings, low, high):
        self.low, self.high, self.latest = low, high, {}
        self.mounts = {}
        for name, (position, _) in MOUNTS.items():
            s = settings[name]
            self.mounts[name] = (np.array(s['rotation'], np.float32),
                                 np.array([position[0], position[1], s['height']], np.float32))
        self.context = Context()
        rclpy.init(context=self.context, domain_id=out_domain)
        self.out = rclpy.create_node('dog_scan', context=self.context)
        self.pub = self.out.create_publisher(LaserScan, '/scan_robot', qos_profile_sensor_data)
        self.reader = Clouds(domain, self.on_cloud)
        self.count, self.since = 0, time.monotonic()

    def on_cloud(self, name, msg):
        now = time.monotonic()
        stamp = self.out.get_clock().now()
        rotation, position = self.mounts[name]
        p = read_points(msg) @ rotation.T + position
        p = p[(p[:, 2] > self.low) & (p[:, 2] < self.high)]
        p = p[(np.abs(p[:, 0]) > BODY[0]) | (np.abs(p[:, 1]) > BODY[1])]
        self.latest[name] = (now, stamp, p)
        # Each LiDAR sends 10 clouds a second. Publish when both are fresh, using each cloud once.
        if len(self.latest) == 2:
            first = min(self.latest.values(), key=lambda v: v[0])
            if now - first[0] < 0.08:
                self.publish(first[1], np.concatenate([v[2] for v in self.latest.values()]))
                self.latest = {}
        if now - self.since > 10:
            print(f'{self.count / (now - self.since):.1f} scans a second', flush=True)
            self.count, self.since = 0, now

    def publish(self, stamp, p):
        r = np.hypot(p[:, 0], p[:, 1])
        step = 2 * math.pi / BINS
        index = ((np.arctan2(p[:, 1], p[:, 0]) + math.pi) / step).astype(int) % BINS
        ranges = np.full(BINS, np.inf, dtype=np.float32)
        np.minimum.at(ranges, index, r.astype(np.float32))
        s = LaserScan()
        s.header.stamp, s.header.frame_id = stamp.to_msg(), 'base_footprint'
        s.angle_min, s.angle_max = -math.pi + step / 2, math.pi - step / 2
        s.angle_increment, s.scan_time = step, 0.1
        s.range_min, s.range_max = 0.3, 25.0
        s.ranges = ranges.tolist()
        self.pub.publish(s)
        self.count += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--calibrate', action='store_true')
    parser.add_argument('--domain', type=int, default=24, help="the robot's ROS domain")
    parser.add_argument('--out-domain', type=int, default=25, help="the laptop's ROS domain")
    parser.add_argument('--low', type=float, default=0.12, help='ignore points below this height, m')
    parser.add_argument('--high', type=float, default=1.0, help='ignore points above this height, m')
    args = parser.parse_args()
    if args.calibrate:
        return calibrate(args.domain)
    if not os.path.exists(SETTINGS):
        sys.exit('Run this once first:  python3 dog_scan.py --calibrate')
    with open(SETTINGS) as f:
        scanner = Scanner(args.domain, args.out_domain, json.load(f), args.low, args.high)
    print('Publishing /scan_robot. Press Ctrl+C to stop.', flush=True)
    try:
        scanner.reader.executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())

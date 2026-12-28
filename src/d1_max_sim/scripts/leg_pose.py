#!/usr/bin/env python3
"""Hold the legs in a pose. Input: /body_pose (Vector3: x=roll, y=pitch, z=height)."""
import math

import rclpy
from geometry_msgs.msg import Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

L1, L2, D = 0.26, 0.28, 0.1424          # thigh, shank, hip-to-wheel side offset (from max.urdf)
WHEEL_RADIUS = 0.096
HIPS = {'FBL': (0.3295, 0.065, 1, 1), 'FAR': (0.3295, -0.065, -1, 1),
        'RBL': (-0.3295, 0.065, 1, -1), 'RAR': (-0.3295, -0.065, -1, -1)}
LIMITS = {'roll': 0.25, 'pitch': 0.25, 'height': (0.25, 0.58)}


def leg_angles(leg, roll, pitch, height):
    """Joint angles that keep the wheel under its hip while the body tilts."""
    hx, hy, side, front = HIPS[leg]
    # wheel centre relative to body centre, world axes
    px, py, pz = hx, hy + side * D, WHEEL_RADIUS - height
    # rotate into the body frame (inverse of pitch, then roll)
    cp, sp, cr, sr = math.cos(pitch), math.sin(pitch), math.cos(roll), math.sin(roll)
    bx, bz = cp * px - sp * pz, sp * px + cp * pz
    by, bz = cr * py + sr * bz, -sr * py + cr * bz
    x, y, z = bx - hx, by - hy, bz
    reach = math.sqrt(max(y * y + z * z - D * D, 1e-6))
    abad = math.atan2(z, y) - math.atan2(-reach, side * D)
    abad = math.atan2(math.sin(abad), math.cos(abad))
    dist = min(math.hypot(x, reach), L1 + L2 - 0.005)
    knee = -front * (math.pi - math.acos((L1**2 + L2**2 - dist**2) / (2 * L1 * L2)))
    hip = math.atan2(-x, reach) - math.atan2(L2 * math.sin(knee), L1 + L2 * math.cos(knee))
    return abad, hip, knee


class LegPose(Node):
    def __init__(self):
        super().__init__('leg_pose')
        self.goal = [0.0, 0.0, 0.45]
        self.now = [0.0, 0.0, 0.60]     # spawned with nearly straight legs, then settles
        self.pubs = {(leg, part): self.create_publisher(Float64, f'/leg/{leg}_{part}_JOINT', 1)
                     for leg in HIPS for part in ('ABAD', 'HIP', 'KNEE')}
        self.create_subscription(Vector3, '/body_pose', self.on_pose, 1)
        self.create_timer(0.02, self.step)

    def on_pose(self, m):
        def clip(v, lo, hi):
            return max(lo, min(hi, v))
        self.goal = [clip(m.x, -LIMITS['roll'], LIMITS['roll']),
                     clip(m.y, -LIMITS['pitch'], LIMITS['pitch']),
                     clip(m.z, *LIMITS['height'])]

    def step(self):
        for i, rate in enumerate((0.4, 0.4, 0.15)):     # rad/s, rad/s, m/s
            d = self.goal[i] - self.now[i]
            self.now[i] += max(-rate * 0.02, min(rate * 0.02, d))
        for leg in HIPS:
            for part, angle in zip(('ABAD', 'HIP', 'KNEE'), leg_angles(leg, *self.now)):
                self.pubs[leg, part].publish(Float64(data=angle))


def main():
    rclpy.init()
    try:
        rclpy.spin(LegPose())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Show how far the robot says it moved, to compare with a tape measure. Press Enter to reset."""
import math
import select
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException


def main():
    rclpy.init()
    node = rclpy.create_node('measure')
    state = {'pose': None, 'start': None, 'turned': 0.0}

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        if state['pose']:
            state['turned'] += math.remainder(yaw - state['pose'][2], 2 * math.pi)
        state['pose'] = (p.x, p.y, yaw)
        state['start'] = state['start'] or state['pose']

    node.create_subscription(Odometry, '/odom', on_odom, 20)
    print('Press Enter to start again from zero, Ctrl+C to quit.')
    waited = 0
    try:
        while rclpy.ok():
            end = node.get_clock().now().nanoseconds + 200_000_000
            while node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0)[0] and sys.stdin.readline():
                state['start'], state['turned'] = state['pose'], 0.0
            if not state['pose']:
                waited += 1
                if waited == 25:
                    print('No position yet. Is position.launch.py running?')
                continue
            x, y = (state['pose'][i] - state['start'][i] for i in (0, 1))
            print(f'\rdistance from start {math.hypot(x, y):6.2f} m    '
                  f'turned {math.degrees(state["turned"]):7.1f} degrees   ', end='', flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        print()


if __name__ == '__main__':
    main()

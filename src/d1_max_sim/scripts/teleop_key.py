#!/usr/bin/env python3
"""Drive the D1 Max and change its body pose from the keyboard."""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.signals import SignalHandlerOptions

HELP = '''
 Move (hold the key)          Body pose
   w / s  forward / back        r / f  higher / lower
   a / d  turn left / right     i / k  nose down / nose up
   space  stop                  j / l  lean left / right
 Speed                          1  stand   2  crouch   0  level
   + / -  faster / slower     Ctrl+C  quit
'''
MOVE = {'w': (1, 0), 's': (-1, 0), 'a': (0, 1), 'd': (0, -1)}
POSE = {'r': (2, .02), 'f': (2, -.02), 'i': (1, .03), 'k': (1, -.03), 'j': (0, -.03), 'l': (0, .03)}
LIMIT = [(-.25, .25), (-.25, .25), (.25, .58)]


def main():
    # Handle Ctrl+C here, so the final stop command can still be sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('teleop_key')
    vel = node.create_publisher(Twist, '/cmd_vel', 1)
    pose_pub = node.create_publisher(Vector3, '/body_pose', 1)
    speed, pose = 0.4, [0.0, 0.0, 0.45]
    direction, last, moving = (0, 0), 0.0, False
    old = termios.tcgetattr(sys.stdin)
    print(HELP)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = sys.stdin.read(1) if select.select([sys.stdin], [], [], 0.05)[0] else ''
            if key in MOVE and key:
                direction, last = MOVE[key], time.time()
            elif key == ' ':
                last = 0.0
            elif key and key in '+=-':
                speed = max(0.1, min(1.0, speed + (-0.1 if key == '-' else 0.1)))
                print(f'speed {speed:.1f} m/s')
            elif key and (key in POSE or key in '120'):
                if key in POSE:
                    i, d = POSE[key]
                    pose[i] = max(LIMIT[i][0], min(LIMIT[i][1], pose[i] + d))
                else:
                    pose = {'1': [0., 0., .45], '2': [0., 0., .25], '0': [0., 0., pose[2]]}[key]
                pose_pub.publish(Vector3(x=pose[0], y=pose[1], z=pose[2]))
                print('roll %.2f  pitch %.2f  height %.2f' % tuple(pose))
            # Terminals do not report key release, so stop 0.6 s after the last key press.
            active = time.time() - last < 0.6
            if active or moving:
                t = Twist()
                if active:
                    t.linear.x = direction[0] * speed
                    t.angular.z = direction[1] * min(1.0, speed * 1.5)
                vel.publish(t)
            moving = active
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        vel.publish(Twist())
        time.sleep(0.2)
        rclpy.shutdown()


if __name__ == '__main__':
    main()

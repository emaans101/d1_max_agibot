#!/usr/bin/env python3
"""Drive the real D1 Max from the keyboard. Needs drive.launch.py running."""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

HELP = '''
 Hold a key to move, let go to stop
   w / s   forward / back          + / -   faster / slower
   a / d   turn left / right       space   stop
 One press
   1  stand up     2  lie down
   x  EMERGENCY STOP     c  release the emergency stop
 Ctrl+C  quit
'''
MOVE = {'w': (1, 0), 's': (-1, 0), 'a': (0, 1), 'd': (0, -1)}
ACTIONS = {'1': '/stand_up', '2': '/lie_down', 'x': '/emergency_stop', 'c': '/release_stop'}


def main():
    # Handle Ctrl+C here, so the final stop command can still be sent.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('lab_teleop')
    vel = node.create_publisher(Twist, '/cmd_vel', 1)
    clients = {k: node.create_client(Trigger, name) for k, name in ACTIONS.items()}
    speed, direction, last, moving, waiting = 0.15, (0, 0), 0.0, False, []
    old = termios.tcgetattr(sys.stdin)
    print(HELP + f'\nspeed {speed:.2f} m/s')
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = sys.stdin.read(1) if select.select([sys.stdin], [], [], 0.05)[0] else ''
            if key and key in MOVE:
                direction, last = MOVE[key], time.time()
            elif key == ' ':
                last = 0.0
            elif key and key in '+=-':
                speed = max(0.05, min(0.3, speed + (-0.05 if key == '-' else 0.05)))
                print(f'speed {speed:.2f} m/s')
            elif key in clients:
                last = 0.0
                if clients[key].service_is_ready():
                    waiting.append((ACTIONS[key], clients[key].call_async(Trigger.Request())))
                else:
                    print('The drive program is not running')
            rclpy.spin_once(node, timeout_sec=0)
            for item in [w for w in waiting if w[1].done()]:
                waiting.remove(item)
                print(f'{item[0]}: {item[1].result().message}')
            # Terminals do not report key release, so stop 0.6 s after the last key press.
            active = time.time() - last < 0.6
            if active or moving:
                t = Twist()
                if active:
                    t.linear.x = direction[0] * speed
                    t.angular.z = direction[1] * speed * 2.0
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

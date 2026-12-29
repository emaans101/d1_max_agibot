#!/usr/bin/env python3
"""Put things into the running simulation that are not on the map. Simulation only.

    surprise.py chair 2.5 0      a chair at x 2.5, y 0
    surprise.py box 2.5 0        a cardboard box
    surprise.py person           a person walking to and fro across the open floor, until Ctrl+C
    surprise.py person 2 -1.8 2 0.8        the same between two other points
    surprise.py clear            remove everything this program added

The person stops when the robot is less than 0.7 m away, as most people would, and walks on when it has
passed. At the end you see how close the robot really came.
"""
import argparse
import math
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions

WORLD = 'd1_world'


def part(shape, xyz, colour):
    if len(shape) == 3:
        g = '<box><size>{} {} {}</size></box>'.format(*shape)
    else:
        g = '<cylinder><radius>{}</radius><length>{}</length></cylinder>'.format(*shape)
    return ('{} {} {} 0 0 0'.format(*xyz), g, colour)


BLUE, SKIN, BLACK, BROWN = '.1 .3 .7 1', '.8 .6 .5 1', '.1 .1 .1 1', '.7 .5 .3 1'
THINGS = {
    'chair': [part((0.03, 0.40), (0, 0, 0.25), BLACK), part((0.48, 0.48, 0.07), (0, 0, 0.47), BLACK),
              part((0.05, 0.44, 0.45), (-0.24, 0, 0.76), BLACK), part((0.28, 0.05), (0, 0, 0.05), BLACK)],
    'box': [part((0.5, 0.4, 0.5), (0, 0, 0.25), BROWN)],
    'person': [part((0.07, 0.8), (0, 0.11, 0.42), BLACK), part((0.07, 0.8), (0, -0.11, 0.42), BLACK),
               part((0.17, 0.6), (0, 0, 1.12), BLUE), part((0.11, 0.24), (0, 0, 1.57), SKIN)],
}


def sdf(kind, name):
    body = ''
    for i, (pose, geometry, colour) in enumerate(THINGS[kind]):
        shape = f'<pose>{pose}</pose><geometry>{geometry}</geometry>'
        body += (f'<collision name="c{i}">{shape}</collision><visual name="v{i}">{shape}<material>'
                 f'<ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual>')
    walks = kind == 'person'
    plugins = ('<plugin filename="ignition-gazebo-velocity-control-system" '
               'name="ignition::gazebo::systems::VelocityControl"/>'
               '<plugin filename="ignition-gazebo-odometry-publisher-system" '
               'name="ignition::gazebo::systems::OdometryPublisher">'
               '<robot_base_frame>link</robot_base_frame><odom_frame>world</odom_frame>'
               '<odom_publish_frequency>20</odom_publish_frequency></plugin>') if walks else ''
    link = f'<link name="link">{"<gravity>false</gravity>" if walks else ""}'
    link += ('<inertial><mass>70</mass><inertia><ixx>1e5</ixx><iyy>1e5</iyy><izz>1e5</izz>'
             '</inertia></inertial>') if walks else ''
    return (f'<sdf version="1.8"><model name="{name}"><static>{str(not walks).lower()}</static>'
            f'{link}{body}</link>{plugins}</model></sdf>')


def add(kind, name, x, y, z=0.0):
    out = subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', WORLD, '-name', name,
                          '-string', sdf(kind, name), '-x', str(x), '-y', str(y), '-z', str(z)],
                         capture_output=True, text=True, timeout=20)
    if out.returncode or 'OK creation' not in out.stdout + out.stderr:
        sys.exit('Could not add it. Is the simulation running?')
    print(f'Added {name} at x {x}, y {y}')


def names():
    out = subprocess.run(['ign', 'model', '--list'], capture_output=True, text=True, timeout=20)
    return [line.strip(' -\t') for line in out.stdout.splitlines()
            if line.strip(' -\t').startswith('surprise_')]


def remove(name):
    subprocess.run(['ign', 'service', '-s', f'/world/{WORLD}/remove', '--reqtype',
                    'ignition.msgs.Entity', '--reptype', 'ignition.msgs.Boolean', '--timeout',
                    '3000', '--req', f'name: "{name}" type: MODEL'],
                   capture_output=True, timeout=20)
    print(f'Removed {name}')


def walk(ax, ay, bx, by, speed):
    name = 'surprise_person'
    if name in names():
        sys.exit('There is already a person. Run  surprise.py clear  first.')
    add('person', name, ax, ay, 0.02)
    bridge = subprocess.Popen(
        ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
         f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
         f'/model/{name}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('surprise_person')
    state = {}

    def remember(key):
        def store(m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            state[key] = p.x, p.y, 2 * math.atan2(q.z, q.w)
        return store

    def gap_to_robot(x, y):
        """Distance from the person's body to the robot's outline."""
        if 'robot' not in state:
            return math.inf
        rx, ry, yaw = state['robot']
        dx, dy = x - rx, y - ry
        ahead = abs(dx * math.cos(yaw) + dy * math.sin(yaw)) - 0.465
        beside = abs(dy * math.cos(yaw) - dx * math.sin(yaw)) - 0.24
        return math.hypot(max(ahead, 0), max(beside, 0)) - 0.18

    node.create_subscription(Odometry, f'/model/{name}/odometry', remember('person'), 5)
    node.create_subscription(Odometry, '/odom_raw', remember('robot'), 5)
    pub = node.create_publisher(Twist, f'/model/{name}/cmd_vel', 1)
    # The person's odometry starts at zero where the person was added.
    ends, target, waiting, closest = [(ax, ay), (bx, by)], 1, False, math.inf
    print('Walking. Ctrl+C removes the person.', flush=True)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            if 'person' not in state:
                continue
            px, py = ax + state['person'][0], ay + state['person'][1]
            tx, ty = ends[target]
            left = math.hypot(tx - px, ty - py)
            if left < 0.1:
                target = 1 - target
                continue
            twist = Twist()
            gap = gap_to_robot(px, py)
            closest = min(closest, gap)
            if (gap < (0.9 if waiting else 0.7)) != waiting:
                waiting = not waiting
                print('The robot is close, waiting' if waiting else 'Walking on', flush=True)
            if not waiting:
                twist.linear.x, twist.linear.y = speed * (tx - px) / left, speed * (ty - py) / left
            pub.publish(twist)
    except KeyboardInterrupt:
        print(f'\nThe robot came within {max(closest, 0):.2f} m of the person'
              + (' and TOUCHED them' if closest <= 0.02 else ''))
    finally:
        bridge.terminate()
        remove(name)
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('thing', choices=['chair', 'box', 'person', 'clear'])
    parser.add_argument('at', nargs='*', type=float, help='x y, or x1 y1 x2 y2 for a person')
    parser.add_argument('--speed', type=float, default=0.5, help='walking speed, m/s')
    args = parser.parse_args()
    if args.thing == 'clear':
        found = names()
        for name in found:
            remove(name)
        if not found:
            print('Nothing to remove')
    elif args.thing == 'person':
        if len(args.at) not in (0, 4):
            parser.error('a person needs x1 y1 x2 y2')
        walk(*(args.at or (2.2, -1.9, 2.2, 0.8)), max(0.1, min(1.5, args.speed)))
    else:
        if len(args.at) != 2:
            parser.error(f'where? For example: surprise.py {args.thing} 2.5 0')
        add(args.thing, f'surprise_{args.thing}_{int(time.time())}', *args.at)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Send the robot to named places. Navigation must be running.

    go.py desks                          go to one place
    go.py screen bench desks start       visit several, one after the other
    go.py --patrol screen bench desks    repeat until Ctrl+C (add --rounds 2 to stop after 2)
    go.py --save sofa                    give the robot's present position a name
    go.py --list                         show the places

The places are in places/lab_sim.yaml. For another map use --map NAME.
Ctrl+C cancels the goal and the robot stops.
"""
import argparse
import math
import os
import re
import sys
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def load(path):
    if not os.path.exists(path):
        return {}
    with open(path) as f:
        places = yaml.safe_load(f) or {}
    for name, value in places.items():
        if not (isinstance(value, list) and len(value) == 3
                and all(isinstance(v, (int, float)) and math.isfinite(v) for v in value)):
            sys.exit(f'{path}: "{name}" must be [x, y, degrees]')
    return places


def save(node, path, name):
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_-]*', name):
        sys.exit('Use letters, numbers, - and _ in a name, starting with a letter')
    if name in load(path):
        sys.exit(f'"{name}" exists already. Remove its line from {path} first.')
    buffer = Buffer()
    TransformListener(buffer, node)
    end = time.monotonic() + 10
    while not buffer.can_transform('map', 'base_footprint', Time()):
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.monotonic() > end:
            sys.exit('The robot does not know its position. Is navigation running?')
    t = buffer.lookup_transform('map', 'base_footprint', Time()).transform
    degrees = math.degrees(2 * math.atan2(t.rotation.z, t.rotation.w))
    line = (f'{name}: [{t.translation.x:.2f}, {t.translation.y:.2f}, '
            f'{math.remainder(degrees, 360):.0f}]\n')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'a') as f:
        f.write(line)
    print('Saved ' + line, end='')


def go(node, client, name, place):
    """Drive to one place. Returns True when the robot arrives."""
    x, y, degrees = place
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
    goal.pose.pose.orientation.z = math.sin(math.radians(degrees) / 2)
    goal.pose.pose.orientation.w = math.cos(math.radians(degrees) / 2)
    print(f'Going to {name} ...', flush=True)
    start, handle = time.monotonic(), None
    request = client.send_goal_async(goal)
    try:
        rclpy.spin_until_future_complete(node, request, timeout_sec=10)
        handle = request.result() if request.done() else None
        if handle is None or not handle.accepted:
            print('  not accepted. Is navigation ready ("Managed nodes are active" twice)?')
            return False
        result = handle.get_result_async()
        while not result.done():
            rclpy.spin_until_future_complete(node, result, timeout_sec=1)
            if not client.server_is_ready():
                sys.exit('Navigation was closed')
    except KeyboardInterrupt:
        if handle is None:                       # interrupted before the answer came
            rclpy.spin_until_future_complete(node, request, timeout_sec=3)
            handle = request.result() if request.done() else None
        if handle is not None and handle.accepted:
            rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=3)
        print('\nStopped.')
        raise
    arrived = result.result().status == GoalStatus.STATUS_SUCCEEDED
    print(f'  {"arrived" if arrived else "could not get there"} after '
          f'{time.monotonic() - start:.0f} s', flush=True)
    return arrived


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('places', nargs='*')
    parser.add_argument('--patrol', action='store_true', help='repeat the list')
    parser.add_argument('--rounds', type=int, help='stop the patrol after this many rounds')
    parser.add_argument('--wait', type=float, default=2.0, help='seconds to wait at each place')
    parser.add_argument('--save', metavar='NAME')
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--map', default='lab_sim', help='which file in places/ to use')
    args = parser.parse_args()
    path = os.path.join('/ws/places', os.path.basename(args.map) + '.yaml')
    places = load(path)
    if args.list or not (args.places or args.save):
        print(f'Places in {path}:')
        for name, (x, y, degrees) in places.items():
            print(f'  {name:12} x {x:6.2f}  y {y:6.2f}  facing {degrees:.0f}')
        return 0
    unknown = [p for p in args.places if p not in places]
    if unknown:
        sys.exit(f'Unknown place: {", ".join(unknown)}. Known: {", ".join(places)}')

    # Ctrl+C is handled in go(), so that the goal can still be cancelled.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('go')
    missed = 0
    try:
        if args.save:
            save(node, path, args.save)
            return 0
        client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        if not client.wait_for_server(timeout_sec=10):
            sys.exit('Navigation is not running')
        rounds = (args.rounds or math.inf) if args.patrol else 1
        done = 0
        while done < rounds:
            if args.patrol:
                print(f'Round {done + 1}')
            arrivals = 0
            for name in args.places:
                if go(node, client, name, places[name]):
                    arrivals += 1
                else:
                    missed += 1
                time.sleep(args.wait)
            if not arrivals:
                print('No place could be reached, so this stops here.')
                break
            done += 1
        print('Finished' + (f', {missed} place(s) missed' if missed else ''))
    except KeyboardInterrupt:
        return 130
    finally:
        rclpy.shutdown()
    return 1 if missed else 0


if __name__ == '__main__':
    sys.exit(main())

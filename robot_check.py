#!/usr/bin/env python3
"""Check the connection to a real D1 Max. This only listens: it never sends a motion command.

Run it inside `./d1.sh robot`:
    python3 robot_check.py                 check the sensors and write robot_report.txt
    python3 robot_check.py --rviz front    the same, then show the front LiDAR in RViz
    python3 robot_check.py --rviz rear     the same with the rear LiDAR (Ctrl+C to finish)
"""
import argparse
import os
import signal
import socket
import subprocess
import sys
import time

MOTION_IP = '192.168.168.168'
SENSORS = {
    '/front_lidar': 'PointCloud2', '/rear_lidar': 'PointCloud2',
    '/imu_driver/imu_central': 'Imu', '/front_lidar/imu': 'Imu', '/rear_lidar/imu': 'Imu',
    '/uss_driver/uss_left/range': 'Range', '/uss_driver/uss_right/range': 'Range',
}
report = []


def say(line=''):
    print(line, flush=True)
    report.append(line)


def port_open(ip, port):
    try:
        with socket.create_connection((ip, port), timeout=3):
            return True
    except OSError:
        return False


def start_router(ip):
    if port_open('127.0.0.1', 7447):
        say('Zenoh router: one is already running on this laptop, using it')
        return None
    env = dict(os.environ, ZENOH_CONFIG_OVERRIDE=f'connect/endpoints=["tcp/{ip}:7447"];'
                                                 'listen/endpoints=["tcp/0.0.0.0:7447"]')
    log = open('/tmp/zenoh_router.log', 'w')
    proc = subprocess.Popen(['ros2', 'run', 'rmw_zenoh_cpp', 'rmw_zenohd'], env=env,
                            stdout=log, stderr=log, start_new_session=True)
    for _ in range(20):
        time.sleep(0.5)
        if port_open('127.0.0.1', 7447):
            say('Zenoh router: started')
            time.sleep(2)
            return proc
    say('Zenoh router: did NOT start, see /tmp/zenoh_router.log')
    return proc


def listen(seconds):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs import msg as sensor_msgs
    rclpy.init()
    node = rclpy.create_node('d1_robot_check')
    seen = {name: [] for name in SENSORS}      # arrival times
    last = {}

    def on_message(name, message):
        seen[name].append(time.monotonic())
        last[name] = message

    ready = time.monotonic() + 12            # finding the robot's topics takes a few seconds
    while time.monotonic() < ready and not any(node.count_publishers(n) for n in SENSORS):
        rclpy.spin_once(node, timeout_sec=0.2)
    time.sleep(2)
    # The small sensors together, then one LiDAR at a time: both at once can swamp Wi-Fi.
    small = [n for n, kind in SENSORS.items() if kind != 'PointCloud2']
    for group in [small] + [[n] for n in SENSORS if n not in small]:
        print('  ' + ', '.join(group), flush=True)
        subscriptions = [node.create_subscription(
            getattr(sensor_msgs, SENSORS[n]), n, lambda m, n=n: on_message(n, m),
            qos_profile_sensor_data, raw=True) for n in group]      # raw: unpacking is slow
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
    last = {n: deserialize_message(m, getattr(sensor_msgs, SENSORS[n])) for n, m in last.items()}
    topics = sorted(t for t in node.get_topic_names_and_types() if node.count_publishers(t[0]))
    node.destroy_node()
    rclpy.shutdown()
    return seen, last, topics


def show(seen, last, topics):
    say()
    for name, kind in SENSORS.items():
        times = seen[name]
        if not times:
            if name in dict(topics):
                say(f'  SLOW {name}: the robot sends it, but nothing arrived in time')
            else:
                say(f'  --   {name}: not sent by the robot')
            continue
        rate = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 else 0.0
        m = last[name]
        slow = kind == 'PointCloud2' and rate < 5
        text = (f'  {"SLOW" if slow else "OK  "} {name}: {rate:.1f} Hz ({len(times)} messages), '
                f'frame "{m.header.frame_id}"')
        if kind == 'PointCloud2':
            megabits = rate * len(m.data) * 8 / 1e6
            text += f', {m.width * m.height} points, {megabits:.0f} Mbit/s'
            text += f'\n         fields: {", ".join(f.name for f in m.fields)}'
        elif kind == 'Range':
            text += f', {m.range:.2f} m'
        if slow:
            text += '\n         The data arrives, but the connection is too slow for all of it'
        say(text)
    say()
    say(f'All topics ({len(topics)}):')
    for name, types in topics:
        say(f'  {name}  [{", ".join(types)}]')


def rviz_config(name, cloud):
    """RViz settings that show one LiDAR in its own frame, so no robot model or TF is needed."""
    text = f"""Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: "{cloud.header.frame_id}"
    Frame Rate: 30
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
    - Class: rviz_default_plugins/PointCloud2
      Name: {name}
      Enabled: true
      Topic:
        Value: {name}
        Reliability Policy: Best Effort
        Depth: 5
      Style: Points
      Size (Pixels): 2
      Color Transformer: AxisColor
      Axis: Z
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 10
Window Geometry:
  Width: 1200
  Height: 800
"""
    path = '/tmp/robot_lidar.rviz'
    with open(path, 'w') as f:
        f.write(text)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--ip', default='192.168.168.100', help="the robot's navigation computer")
    parser.add_argument('--seconds', type=float, default=8.0)
    parser.add_argument('--rviz', choices=['front', 'rear'])
    args = parser.parse_args()
    if os.environ.get('RMW_IMPLEMENTATION') != 'rmw_zenoh_cpp':
        sys.exit('Open the robot terminal first:  ./d1.sh robot')

    say('D1 Max connection check (listens only, sends no motion command)')
    if not port_open(args.ip, 7447):
        reachable = port_open(args.ip, 22)
        say(f'Navigation computer {args.ip}: '
            + ('reachable, but its ROS 2 link (port 7447) does not answer' if reachable
               else 'NOT reachable. Is the laptop on the robot\'s Wi-Fi, and was the route added?'))
        code = 1
    else:
        say(f'Navigation computer {args.ip}: OK')
        say(f'Motion computer {MOTION_IP}: '
            + ('OK' if port_open(MOTION_IP, 22) else 'no answer on port 22'))
        router = start_router(args.ip)
        try:
            say(f'Listening, {args.seconds:.0f} seconds for each group:')
            seen, last, topics = listen(args.seconds)
            show(seen, last, topics)
            lidars = [n for n in ('/front_lidar', '/rear_lidar') if n in last]
            say()
            say(f'Result: {len(lidars)} of 2 LiDARs received')
            if any(line.startswith('  SLOW') for line in report):
                say('The connection works but is too slow for all the sensor data.')
            code = 0 if len(lidars) == 2 else 1
            save()
            shown = f'/{args.rviz}_lidar'
            if shown in last:
                print('Opening RViz. Press Ctrl+C here to finish.', flush=True)
                signal.signal(signal.SIGINT, signal.SIG_IGN)       # RViz gets it and closes
                subprocess.call(['rviz2', '-d', rviz_config(shown, last[shown])],
                                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        finally:
            if router:
                os.killpg(router.pid, signal.SIGTERM)
    save()
    return code


def save():
    with open('robot_report.txt', 'w') as f:
        f.write('\n'.join(report) + '\n')
    if not getattr(save, 'done', False):
        print('Saved to robot_report.txt', flush=True)
        save.done = True


if __name__ == '__main__':
    sys.exit(main())

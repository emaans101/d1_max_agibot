"""Let the laptop drive: THE ROBOT CAN MOVE. For the keyboard test with lab_teleop.py.

  sdk:=0.2.1 | 0.1.1    AGIBOT's SDK version that fits the robot's software
  ip:=ADDRESS           the robot's motion computer
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sdk, ip = LaunchConfiguration('sdk'), LaunchConfiguration('ip')
    return LaunchDescription([
        DeclareLaunchArgument('sdk', default_value='0.2.1'),
        DeclareLaunchArgument('ip', default_value='192.168.168.168'),
        Node(package='d1_max_real', executable=['bridge_', sdk], name='d1_bridge',
             output='screen', emulate_tty=True, parameters=[{'ip': ip, 'drive': True}],
             on_exit=Shutdown()),
    ])

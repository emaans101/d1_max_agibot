"""Build a map while someone drives with the remote. Sends no motion commands.

  sdk:=0.2.1 | 0.1.1    AGIBOT's SDK version that fits the robot's software
  ip:=ADDRESS           the robot's motion computer
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('d1_max_real')
    sdk, ip = LaunchConfiguration('sdk'), LaunchConfiguration('ip')
    return LaunchDescription([
        DeclareLaunchArgument('sdk', default_value='0.2.1'),
        DeclareLaunchArgument('ip', default_value='192.168.168.168'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='d1_max_real', executable=['bridge_', sdk], name='d1_bridge',
             output='screen', emulate_tty=True, parameters=[{'ip': ip, 'drive': False}],
             on_exit=Shutdown()),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', parameters=[os.path.join(share, 'config', 'slam.yaml')]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'lab.rviz'), '-f', 'map'],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

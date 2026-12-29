"""Navigate on a saved map with Nav2.

  map:=/ws/maps/lab.yaml
  drive:=false | true   false only shows the position on the map; true lets THE ROBOT MOVE
  sdk:=0.2.1 | 0.1.1    AGIBOT's SDK version that fits the robot's software
  ip:=ADDRESS           the robot's motion computer
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('d1_max_real')
    sdk, ip = LaunchConfiguration('sdk'), LaunchConfiguration('ip')
    return LaunchDescription([
        DeclareLaunchArgument('sdk', default_value='0.2.1'),
        DeclareLaunchArgument('ip', default_value='192.168.168.168'),
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('drive', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='d1_max_real', executable=['bridge_', sdk], name='d1_bridge',
             output='screen', emulate_tty=True,
             parameters=[{'ip': ip, 'drive': ParameterValue(LaunchConfiguration('drive'),
                                                            value_type=bool)}],
             on_exit=Shutdown()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'), 'use_sim_time': 'false',
                              'params_file': os.path.join(share, 'config', 'nav2.yaml'),
                              'use_composition': 'False'}.items()),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', 'lab.rviz'), '-f', 'map'],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

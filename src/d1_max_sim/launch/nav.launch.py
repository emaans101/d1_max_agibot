"""Step 7: drive to goals on a saved map with Nav2.  map:=/full/path/to/map.yaml"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    params = os.path.join(get_package_share_directory('d1_max_sim'), 'config', 'nav2.yaml')
    bringup = os.path.join(get_package_share_directory('nav2_bringup'), 'launch',
                           'bringup_launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={'map': LaunchConfiguration('map'), 'params_file': params,
                              'use_sim_time': LaunchConfiguration('use_sim_time'),
                              'use_composition': 'False'}.items()),
    ])

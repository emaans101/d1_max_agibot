"""Step 1: AGIBOT's robot model in RViz, no simulation."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    urdf = os.path.join(get_package_share_directory('max_description'), 'urdf', 'max.urdf')
    rviz = os.path.join(get_package_share_directory('d1_max_sim'), 'rviz', 'display.rviz')
    with open(urdf) as f:
        description = f.read()
    if description.startswith('<?xml'):     # some parsers reject the declaration in a string
        description = description[description.index('?>') + 2:]
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz]),
    ])

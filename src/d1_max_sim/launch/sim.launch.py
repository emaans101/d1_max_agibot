"""Steps 2 and 3: the D1 Max in Gazebo Fortress.

  world:=blank | room     which world to load
  meshes:=false | true    true draws AGIBOT's detailed model (needs a stronger GPU)
  gui:=true | false       false runs Gazebo without its window
  rviz:=true | false      open RViz with the sensors
  view:=sim | map         use map together with SLAM or Nav2
"""
import os
import subprocess
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LEG_JOINTS = [f'{leg}_{part}_JOINT' for leg in ('FBL', 'FAR', 'RBL', 'RAR')
              for part in ('ABAD', 'HIP', 'KNEE')]


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    pkg = get_package_share_directory('d1_max_sim')
    model = get_package_share_directory('max_description')
    cmd = [sys.executable,
           os.path.join(get_package_prefix('d1_max_sim'), 'lib', 'd1_max_sim', 'sim_model.py'),
           os.path.join(model, 'urdf', 'max.urdf')]
    if arg('meshes') != 'true':
        cmd.append('--simple')
    description = subprocess.check_output(cmd, text=True)

    world = os.path.join(pkg, 'worlds', arg('world') + '.sdf')
    gz_args = f'-r {world}' if arg('gui') == 'true' else f'-r -s {world}'
    sim_time = {'use_sim_time': True}
    bridge = ['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
              '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
              '/odom_raw@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
              '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
              '/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU',
              '/front_camera@sensor_msgs/msg/Image[ignition.msgs.Image',
              '/front_lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked',
              '/rear_lidar/points@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked']
    bridge += [f'/leg/{j}@std_msgs/msg/Float64]ignition.msgs.Double' for j in LEG_JOINTS]

    def node(executable):
        return Node(package='d1_max_sim', executable=executable, parameters=[sim_time],
                    output='screen')

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}, sim_time]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'd1_max', '-topic', 'robot_description', '-z', '0.64']),
        # The real robot's topic names from the guide are used on the ROS side.
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge,
             parameters=[sim_time],
             remappings=[('/front_lidar/points', '/front_lidar'),
                         ('/rear_lidar/points', '/rear_lidar'),
                         ('/imu', '/imu_driver/imu_central')]),
        node('leg_pose.py'), node('odom_to_tf.py'), node('clouds_to_scan.py'),
        Node(package='rviz2', executable='rviz2', parameters=[sim_time],
             arguments=['-d', os.path.join(pkg, 'rviz', arg('view') + '.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    meshes = os.path.dirname(get_package_share_directory('max_description'))
    path = os.pathsep.join(filter(None, [meshes, os.environ.get('IGN_GAZEBO_RESOURCE_PATH')]))
    return LaunchDescription([
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', path),
        DeclareLaunchArgument('world', default_value='blank'),
        DeclareLaunchArgument('meshes', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('view', default_value='sim'),
        OpaqueFunction(function=setup),
    ])

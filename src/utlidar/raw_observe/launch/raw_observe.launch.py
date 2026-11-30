"""
定义body：+x前，+y左，+z上
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('raw_observe')
    rviz_config = os.path.join(
        pkg_share, 'rviz', 'raw_observe.rviz'
    )

    use_rviz = LaunchConfiguration('rviz')
    publish_static_tf = LaunchConfiguration('publish_static_tf')
    lidar_height = LaunchConfiguration('lidar_height')
    lidar_pitch = LaunchConfiguration('lidar_pitch')
    lidar_yaw = LaunchConfiguration('lidar_yaw')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Start RViz2',
        ),
        DeclareLaunchArgument(
            'publish_static_tf',
            default_value='true',
            description='Publish map -> lidar and map -> imu static TF',
        ),
        DeclareLaunchArgument(
            'lidar_height',
            default_value='0.30',
            description='Sensor height above the map ground in meters',
        ),
        DeclareLaunchArgument(
            'lidar_pitch',
            default_value='2.83198',  # '-2.87804794'
            description='LiDAR pitch in radians (2.87804794 rad = 164.9 deg)',
        ),
        DeclareLaunchArgument(
            'lidar_yaw',
            default_value='-0.0',  #'2.617995',
            description='LiDAR pitch in radians (0.523598 rad = 30 deg)',
        ),

        # map -> utlidar_lidar.
        # Foxy positional args: x y z yaw pitch roll parent child.
        # The LiDAR is mounted upside down / tilted, so this rotation must
        # contain the real mounting pitch.  If the ground tilts the other
        # way, pass a negative lidar_pitch.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_lidar_tf',
            arguments=[
                '0.0', '0.0', lidar_height,
                '0.0', lidar_pitch, lidar_yaw,
                'map', 'utlidar_lidar',
            ],
            condition=IfCondition(publish_static_tf),
            output='screen',
        ),

        # map -> utlidar_imu (direct; no lidar -> imu edge).
        # The IMU axes are parallel to the LiDAR axes, so the same
        # mounting pitch is used.  The small LiDAR/IMU lever arm
        # (~1.8 cm) is ignored for this axis visualization.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_imu_tf',
            arguments=[
                '0.0', '0.0', lidar_height,
                '0.0', lidar_pitch, '0.0',
                'map', 'utlidar_imu',
            ],
            condition=IfCondition(publish_static_tf),
            output='screen',
        ),

        Node(
            package='raw_observe',
            executable='raw_observe',
            name='raw_observe',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz),
            output='screen',
        ),
    ])
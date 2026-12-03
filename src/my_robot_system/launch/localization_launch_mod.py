import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    map_path_config = LaunchConfiguration('map_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_path',
            default_value='/home/radxa/Projects/robot_ws/maps/radxa4',
            description='Full path to map file to load'
        ),

        Node(
            package='slam_toolbox',
            executable='localization_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                get_package_share_directory("slam_toolbox") + '/config/mapper_params_localization.yaml',
                {
                    'use_lifecycle_manager': True,
                    'base_frame': 'base_link',
                    'odom_frame': 'odom',
                    'map_frame': 'map',
                    'scan_topic': '/scan',
                    'map_file_name': map_path_config,
                    'map_start_at_dock': True
                }
            ]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['slam_toolbox'],
                'bond_timeout': 0.0
            }]
        )
    ])
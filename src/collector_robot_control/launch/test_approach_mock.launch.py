#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('collector_robot_control')
    default_params = os.path.join(pkg_share, 'config', 'approach_controller.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    part_x = LaunchConfiguration('part_x')
    part_y = LaunchConfiguration('part_y')
    part_z = LaunchConfiguration('part_z')
    simulate_camera_fov = LaunchConfiguration('simulate_camera_fov')
    simulate_occlusion = LaunchConfiguration('simulate_occlusion')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (/clock) when true',
        ),
        DeclareLaunchArgument(
            'part_x',
            default_value='-1.10',
            description='World/odom X coordinate of target part (default: part_red_1)',
        ),
        DeclareLaunchArgument(
            'part_y',
            default_value='0.80',
            description='World/odom Y coordinate of target part (default: part_red_1)',
        ),
        DeclareLaunchArgument(
            'part_z',
            default_value='0.025',
            description='World/odom Z coordinate of target part center',
        ),
        DeclareLaunchArgument(
            'simulate_camera_fov',
            default_value='true',
            description='Only broadcast part_frame while within simulated camera FOV',
        ),
        DeclareLaunchArgument(
            'simulate_occlusion',
            default_value='false',
            description='Inject close-range suction occlusion bias (< 0.235 m) to test odom lock',
        ),
        Node(
            package='collector_robot_control',
            executable='mock_part_tf_publisher',
            name='mock_part_tf_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'part_x': part_x,
                'part_y': part_y,
                'part_z': part_z,
                'simulate_camera_fov': simulate_camera_fov,
                'simulate_occlusion': simulate_occlusion,
            }],
        ),
        Node(
            package='collector_robot_control',
            executable='approach_controller',
            name='approach_controller',
            output='screen',
            parameters=[
                default_params,
                {
                    'use_sim_time': use_sim_time,
                    'auto_start': True,
                },
            ],
        ),
    ])

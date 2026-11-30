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
    auto_start = LaunchConfiguration('auto_start')
    params_file = LaunchConfiguration('params_file')
    target_frame = LaunchConfiguration('target_frame')
    input_mode = LaunchConfiguration('input_mode')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (/clock) when true',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='false',
            description='Start approaching immediately without waiting for set_enabled(true)',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to YAML parameter file for approach_controller',
        ),
        DeclareLaunchArgument(
            'target_frame',
            default_value='part_frame',
            description='TF2 frame published by vision node for detected part',
        ),
        DeclareLaunchArgument(
            'input_mode',
            default_value='auto',
            description='Target input source: tf, pose_topic, or auto',
        ),
        Node(
            package='collector_robot_control',
            executable='approach_controller',
            name='approach_controller',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'auto_start': auto_start,
                    'target_frame': target_frame,
                    'input_mode': input_mode,
                },
            ],
        ),
    ])

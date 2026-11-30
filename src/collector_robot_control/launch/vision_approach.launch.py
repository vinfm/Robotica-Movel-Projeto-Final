#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    vision_pkg_share = get_package_share_directory('collector_robot_vision')
    control_pkg_share = get_package_share_directory('collector_robot_control')

    default_vision_params = os.path.join(
        vision_pkg_share, 'config', 'vision_params.yaml'
    )
    default_control_params = os.path.join(
        control_pkg_share, 'config', 'approach_controller.yaml'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    auto_start = LaunchConfiguration('auto_start')
    input_mode = LaunchConfiguration('input_mode')
    target_frame = LaunchConfiguration('target_frame')
    rviz = LaunchConfiguration('rviz')
    vision_params_file = LaunchConfiguration('vision_params_file')
    control_params_file = LaunchConfiguration('control_params_file')

    vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(vision_pkg_share, 'launch', 'vision.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': vision_params_file,
            'rviz': rviz,
        }.items(),
    )

    approach_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(control_pkg_share, 'launch', 'approach_control.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'auto_start': auto_start,
            'params_file': control_params_file,
            'target_frame': target_frame,
            'input_mode': input_mode,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock (/clock) when true',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='Start approaching immediately without waiting for set_enabled(true)',
        ),
        DeclareLaunchArgument(
            'input_mode',
            default_value='auto',
            description='Target input source for approach_controller: tf, pose_topic, or auto',
        ),
        DeclareLaunchArgument(
            'target_frame',
            default_value='part_frame',
            description='TF2 frame published by /vision_node for the detected part',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Launch RViz2 with vision and approach debug markers when true',
        ),
        DeclareLaunchArgument(
            'vision_params_file',
            default_value=default_vision_params,
            description='Path to YAML parameter file for /vision_node',
        ),
        DeclareLaunchArgument(
            'control_params_file',
            default_value=default_control_params,
            description='Path to YAML parameter file for approach_controller',
        ),
        vision_launch,
        approach_launch,
    ])

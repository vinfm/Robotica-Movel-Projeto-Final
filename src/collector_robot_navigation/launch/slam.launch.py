#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_SNAP_PATH_VARS = (
    'GTK_PATH',
    'GTK_EXE_PREFIX',
    'GTK_DATA_PREFIX',
    'GTK_IM_MODULE_FILE',
    'GIO_MODULE_DIR',
    'GSETTINGS_SCHEMA_DIR',
    'LOCPATH',
    'GDK_PIXBUF_MODULEDIR',
    'GDK_PIXBUF_MODULE_FILE',
    'QT_PLUGIN_PATH',
    'LIBGL_DRIVERS_PATH',
)

_SNAP_LIST_VARS = (
    'LD_LIBRARY_PATH',
    'XDG_DATA_DIRS',
    'XDG_CONFIG_DIRS',
)


def _clean_snap_env():
    """Remove variaveis /snap/* herdadas de editores Snap que quebram o rviz2."""
    env = os.environ.copy()
    for key in list(env.keys()):
        if key.startswith('SNAP'):
            env.pop(key, None)

    for key in _SNAP_PATH_VARS:
        if '/snap/' in env.get(key, ''):
            env.pop(key, None)

    for key in _SNAP_LIST_VARS:
        val = env.get(key)
        if not val or '/snap/' not in val:
            continue
        cleaned = [
            entry for entry in val.split(os.pathsep)
            if entry and '/snap/' not in entry
        ]
        if cleaned:
            env[key] = os.pathsep.join(cleaned)
        else:
            env.pop(key, None)

    return env


def generate_launch_description():
    pkg_share = get_package_share_directory('collector_robot_navigation')
    default_params = os.path.join(
        pkg_share, 'config', 'mapper_params_online_async.yaml'
    )
    default_rviz_config = os.path.join(pkg_share, 'rviz', 'slam.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    _map = LaunchConfiguration('map')  # Mantido para simetria de contrato

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )
    declare_map = DeclareLaunchArgument(
        'map',
        default_value='',
        description='Optional map path argument (unused during SLAM mapping)',
    )
    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Full path to the slam_toolbox YAML parameters file',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 preconfigured for SLAM inspection if true',
    )
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config,
        description='Full path to the RViz2 config file for SLAM',
    )

    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_slam',
        output='screen',
        env=_clean_snap_env(),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map,
        declare_params_file,
        declare_rviz,
        declare_rviz_config,
        slam_toolbox_node,
        rviz_node,
    ])

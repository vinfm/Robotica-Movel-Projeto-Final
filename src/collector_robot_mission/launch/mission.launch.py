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
    """Remove variáveis /snap/* herdadas de editores Snap que quebram o rviz2."""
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
            entry for entry in val.split(os.pathsep) if entry and '/snap/' not in entry
        ]
        if cleaned:
            env[key] = os.pathsep.join(cleaned)
        else:
            env.pop(key, None)

    return env


def generate_launch_description():
    pkg_share = get_package_share_directory('collector_robot_mission')
    default_params = os.path.join(pkg_share, 'config', 'mission_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'mission.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    auto_start = LaunchConfiguration('auto_start')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Usa o clock simulado (/clock) do Gazebo quando true',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Caminho para o YAML de parâmetros do /mission_controller',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='Inicia a patrulha automaticamente quando Nav2 e TF estiverem prontos',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='false',
            description='Abre o RViz2 unificado com mission.rviz quando true',
        ),
        Node(
            package='collector_robot_mission',
            executable='mission_controller',
            name='mission_controller',
            output='screen',
            parameters=[
                params_file,
                {
                    'use_sim_time': use_sim_time,
                    'auto_start': auto_start,
                },
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_mission',
            output='screen',
            env=_clean_snap_env(),
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz),
        ),
    ])

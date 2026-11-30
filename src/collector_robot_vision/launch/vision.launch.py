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
        cleaned = [entry for entry in val.split(os.pathsep) if entry and '/snap/' not in entry]
        if cleaned:
            env[key] = os.pathsep.join(cleaned)
        else:
            env.pop(key, None)

    return env


def generate_launch_description():
    pkg_share = get_package_share_directory('collector_robot_vision')
    default_params = os.path.join(pkg_share, 'config', 'vision_params.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'vision_inspection.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Usa o clock simulado do Gazebo quando true',
    )
    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Caminho para o arquivo YAML de parametros do vision_node',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Abre o RViz2 pre-configurado para inspecao de visao e TF2',
    )

    vision_node = Node(
        package='collector_robot_vision',
        executable='vision_node',
        name='vision_node',
        output='screen',
        additional_env={'PYTHONNOUSERSITE': '1'},
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_vision',
        output='screen',
        env=_clean_snap_env(),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params_file,
        declare_rviz,
        vision_node,
        rviz_node,
    ])

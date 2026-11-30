#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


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
    nav2_bringup_share = get_package_share_directory('nav2_bringup')

    default_map = os.path.join(pkg_share, 'maps', 'collector_house_map.yaml')
    default_keepout_mask = os.path.join(pkg_share, 'maps', 'keepout_mask.yaml')
    default_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    default_rviz_config = os.path.join(pkg_share, 'rviz', 'navigation.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    keepout_mask = LaunchConfiguration('keepout_mask')
    use_keepout_filter = LaunchConfiguration('use_keepout_filter')
    params_file = LaunchConfiguration('params_file')
    rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Full path to map yaml file to load',
    )
    declare_keepout_mask = DeclareLaunchArgument(
        'keepout_mask',
        default_value=default_keepout_mask,
        description='Full path to keepout filter mask yaml file',
    )
    declare_use_keepout_filter = DeclareLaunchArgument(
        'use_keepout_filter',
        default_value='true',
        description='Enable Nav2 KeepoutFilter mask and info servers if true',
    )
    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Full path to the Nav2 + AMCL parameters file',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Launch RViz2 preconfigured for Nav2 inspection if true',
    )
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config,
        description='Full path to the RViz2 config file for Nav2',
    )
    declare_autostart = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the Nav2 lifecycle stack',
    )
    declare_use_composition = DeclareLaunchArgument(
        'use_composition',
        default_value='True',
        description='Whether to use composed Nav2 bringup',
    )
    declare_use_respawn = DeclareLaunchArgument(
        'use_respawn',
        default_value='False',
        description='Whether to respawn if a Nav2 node crashes',
    )
    declare_log_level = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Log level for Nav2 nodes',
    )

    configured_filter_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            param_rewrites={
                'use_sim_time': use_sim_time,
                'yaml_filename': keepout_mask,
            },
            convert_types=True,
        ),
        allow_substs=True,
    )

    nav2_bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_bringup_share, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'slam': 'False',
            'map': map_yaml_file,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': use_composition,
            'use_respawn': use_respawn,
            'log_level': log_level,
        }.items(),
    )

    keepout_filter_group = GroupAction(
        condition=IfCondition(use_keepout_filter),
        actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='filter_mask_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_filter_params],
                arguments=['--ros-args', '--log-level', log_level],
            ),
            Node(
                package='nav2_map_server',
                executable='costmap_filter_info_server',
                name='costmap_filter_info_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_filter_params],
                arguments=['--ros-args', '--log-level', log_level],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_costmap_filters',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[
                    {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
                    {'autostart': ParameterValue(autostart, value_type=bool)},
                    {'node_names': ['filter_mask_server', 'costmap_filter_info_server']},
                ],
            ),
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_navigation',
        output='screen',
        env=_clean_snap_env(),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map,
        declare_keepout_mask,
        declare_use_keepout_filter,
        declare_params_file,
        declare_rviz,
        declare_rviz_config,
        declare_autostart,
        declare_use_composition,
        declare_use_respawn,
        declare_log_level,
        nav2_bringup_cmd,
        keepout_filter_group,
        rviz_node,
    ])

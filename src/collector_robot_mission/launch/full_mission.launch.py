#!/usr/bin/env python3

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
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


def _build_navigation_action(context):
    launch_nav = LaunchConfiguration('launch_navigation').perform(context).strip().lower()
    if launch_nav not in ('true', '1', 'yes', 'on'):
        return []

    try:
        nav_pkg_share = get_package_share_directory('collector_robot_navigation')
    except PackageNotFoundError as exc:
        raise RuntimeError(
            "Pacote 'collector_robot_navigation' não encontrado no ambiente. "
            'Compile e execute source install/setup.bash antes de rodar '
            'full_mission.launch.py (ou passe launch_navigation:=false).'
        ) from exc

    nav_launch_path = os.path.join(nav_pkg_share, 'launch', 'navigation.launch.py')
    if not os.path.isfile(nav_launch_path):
        raise RuntimeError(
            f'Launch de navegação esperado não encontrado em: {nav_launch_path}'
        )

    default_map = os.path.join(nav_pkg_share, 'maps', 'collector_house_map.yaml')
    default_nav_params = os.path.join(nav_pkg_share, 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    map_path = LaunchConfiguration('map').perform(context).strip()
    nav_params = LaunchConfiguration('nav_params_file').perform(context).strip()
    use_composition = LaunchConfiguration('use_composition').perform(context)
    nav_delay = float(LaunchConfiguration('nav_start_delay').perform(context))

    nav_args = {
        'use_sim_time': use_sim_time,
        'map': map_path if map_path else default_map,
        'params_file': nav_params if nav_params else default_nav_params,
        'use_composition': use_composition,
        'rviz': 'false',
    }

    nav_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch_path),
        launch_arguments=nav_args.items(),
    )
    nav_group = GroupAction(scoped=True, actions=[nav_include])
    if nav_delay > 0.0:
        return [TimerAction(period=nav_delay, actions=[nav_group])]
    return [nav_group]


def _build_mission_action(context):
    use_sim_time = LaunchConfiguration('use_sim_time')
    mission_params_file = LaunchConfiguration('mission_params_file')
    auto_start = LaunchConfiguration('auto_start')
    mission_delay = float(LaunchConfiguration('mission_start_delay').perform(context))

    mission_node = Node(
        package='collector_robot_mission',
        executable='mission_controller',
        name='mission_controller',
        output='screen',
        parameters=[
            mission_params_file,
            {
                'use_sim_time': use_sim_time,
                'auto_start': auto_start,
            },
        ],
    )
    if mission_delay > 0.0:
        return [TimerAction(period=mission_delay, actions=[mission_node])]
    return [mission_node]


def _build_rviz_action(context):
    launch_rviz = LaunchConfiguration('rviz').perform(context).strip().lower()
    if launch_rviz not in ('true', '1', 'yes', 'on'):
        return []

    mission_share = get_package_share_directory('collector_robot_mission')
    default_rviz_config = os.path.join(mission_share, 'rviz', 'mission.rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_delay = float(LaunchConfiguration('rviz_start_delay').perform(context))

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_mission',
        output='screen',
        env=_clean_snap_env(),
        arguments=['-d', default_rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    if rviz_delay > 0.0:
        return [TimerAction(period=rviz_delay, actions=[rviz_node])]
    return [rviz_node]


def generate_launch_description():
    mission_share = get_package_share_directory('collector_robot_mission')
    sim_share = get_package_share_directory('collector_robot_sim')
    vision_share = get_package_share_directory('collector_robot_vision')
    control_share = get_package_share_directory('collector_robot_control')

    default_mission_params = os.path.join(mission_share, 'config', 'mission_params.yaml')
    default_vision_params = os.path.join(vision_share, 'config', 'vision_params.yaml')
    default_control_params = os.path.join(control_share, 'config', 'approach_controller.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    launch_simulation = LaunchConfiguration('launch_simulation')
    launch_vision = LaunchConfiguration('launch_vision')
    launch_control = LaunchConfiguration('launch_control')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')
    yaw = LaunchConfiguration('yaw')

    simulation_include = GroupAction(
        scoped=True,
        condition=IfCondition(launch_simulation),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(sim_share, 'launch', 'simulation.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'gui': gui,
                    'rviz': 'false',
                    'x_pose': x_pose,
                    'y_pose': y_pose,
                    'z_pose': z_pose,
                    'yaw': yaw,
                }.items(),
            ),
        ],
    )

    vision_include = GroupAction(
        scoped=True,
        condition=IfCondition(launch_vision),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(vision_share, 'launch', 'vision.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': default_vision_params,
                    'rviz': 'false',
                }.items(),
            ),
        ],
    )

    control_include = GroupAction(
        scoped=True,
        condition=IfCondition(launch_control),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(control_share, 'launch', 'approach_control.launch.py')
                ),
                launch_arguments={
                    'use_sim_time': use_sim_time,
                    'params_file': default_control_params,
                    'auto_start': 'false',
                }.items(),
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Usa o clock simulado (/clock) do Gazebo quando true',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Abre a interface gráfica do Gazebo (gzclient) quando true',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Abre o RViz2 unificado com rviz/mission.rviz quando true',
        ),
        DeclareLaunchArgument(
            'launch_simulation',
            default_value='true',
            description='Inicia collector_robot_sim/simulation.launch.py',
        ),
        DeclareLaunchArgument(
            'launch_navigation',
            default_value='true',
            description='Inicia collector_robot_navigation/navigation.launch.py',
        ),
        DeclareLaunchArgument(
            'launch_vision',
            default_value='true',
            description='Inicia collector_robot_vision/vision.launch.py',
        ),
        DeclareLaunchArgument(
            'launch_control',
            default_value='true',
            description='Inicia collector_robot_control/approach_control.launch.py',
        ),
        DeclareLaunchArgument(
            'x_pose',
            default_value='-2.0',
            description='Posição inicial X do robô no Gazebo',
        ),
        DeclareLaunchArgument(
            'y_pose',
            default_value='0.8',
            description='Posição inicial Y do robô no Gazebo',
        ),
        DeclareLaunchArgument(
            'z_pose',
            default_value='0.01',
            description='Posição inicial Z do robô no Gazebo',
        ),
        DeclareLaunchArgument(
            'yaw',
            default_value='0.0',
            description='Orientação inicial yaw (rad) do robô no Gazebo',
        ),
        DeclareLaunchArgument(
            'map',
            default_value='',
            description='Caminho opcional para o mapa YAML repassado ao Nav2',
        ),
        DeclareLaunchArgument(
            'nav_params_file',
            default_value='',
            description='Caminho opcional para o YAML de parâmetros repassado ao Nav2',
        ),
        DeclareLaunchArgument(
            'use_composition',
            default_value='True',
            description='Usa composição de nós do Nav2 (component_container_isolated) quando True',
        ),
        DeclareLaunchArgument(
            'mission_params_file',
            default_value=default_mission_params,
            description='Caminho para o YAML de parâmetros do /mission_controller',
        ),
        DeclareLaunchArgument(
            'auto_start',
            default_value='true',
            description='Inicia a FSM global automaticamente após a prontidão do Nav2/TF',
        ),
        DeclareLaunchArgument(
            'nav_start_delay',
            default_value='4.0',
            description='Atraso em segundos para iniciar o Nav2 após o Gazebo',
        ),
        DeclareLaunchArgument(
            'mission_start_delay',
            default_value='8.0',
            description='Atraso em segundos para iniciar o /mission_controller',
        ),
        DeclareLaunchArgument(
            'rviz_start_delay',
            default_value='6.0',
            description='Atraso em segundos para abrir o RViz2 após o Gazebo/Nav2 iniciarem',
        ),
        simulation_include,
        vision_include,
        control_include,
        OpaqueFunction(function=_build_navigation_action),
        OpaqueFunction(function=_build_mission_action),
        OpaqueFunction(function=_build_rviz_action),
    ])

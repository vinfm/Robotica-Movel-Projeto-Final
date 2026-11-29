#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('collector_robot_sim')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    models_path = os.path.join(pkg_share, 'models')
    world_path = os.path.join(pkg_share, 'worlds', 'collector_house.world')
    xacro_path = os.path.join(pkg_share, 'urdf', 'collector_robot.urdf.xacro')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'model_inspection.rviz')

    # Garantir GAZEBO_MODEL_PATH tambem antes de incluir gzserver/gzclient
    existing_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')
    combined_model_path = os.pathsep.join(
        [p for p in [models_path, existing_model_path] if p]
    )
    os.environ['GAZEBO_MODEL_PATH'] = combined_model_path

    # Expansao do Xacro via Python evita falhas com espacos no caminho do workspace
    robot_description_xml = xacro.process_file(xacro_path).toxml()

    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    z_pose = LaunchConfiguration('z_pose')
    yaw = LaunchConfiguration('yaw')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true',
    )
    declare_gui = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch Gazebo client GUI if true',
    )
    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Launch RViz2 for robot and sensor inspection if true',
    )
    declare_x_pose = DeclareLaunchArgument(
        'x_pose',
        default_value='-2.0',
        description='Initial robot X coordinate in the world',
    )
    declare_y_pose = DeclareLaunchArgument(
        'y_pose',
        default_value='0.8',
        description='Initial robot Y coordinate in the world',
    )
    declare_z_pose = DeclareLaunchArgument(
        'z_pose',
        default_value='0.01',
        description='Initial robot Z coordinate in the world',
    )
    declare_yaw = DeclareLaunchArgument(
        'yaw',
        default_value='0.0',
        description='Initial robot yaw orientation (rad) in the world',
    )

    set_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=combined_model_path,
    )

    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world_path}.items(),
    )

    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        ),
        condition=IfCondition(gui),
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description_xml,
        }],
    )

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_collector_robot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'collector_robot',
            '-x', x_pose,
            '-y', y_pose,
            '-z', z_pose,
            '-Y', yaw,
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_gui,
        declare_rviz,
        declare_x_pose,
        declare_y_pose,
        declare_z_pose,
        declare_yaw,
        set_model_path,
        gzserver_cmd,
        gzclient_cmd,
        robot_state_publisher_node,
        spawn_entity_node,
        rviz_node,
    ])

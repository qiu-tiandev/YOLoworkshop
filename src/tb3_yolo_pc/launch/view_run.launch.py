import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():

    ld = LaunchDescription()

    # Paths ==========================================================
    pkg_tb3_yolo_pc = FindPackageShare("tb3_yolo_pc")

    # Launch Arguments / Configs ==========================================================
    # Saved map shown by default. Pass map:=<path> to use another map.
    default_map = PathJoinSubstitution([
        pkg_tb3_yolo_pc,
        'maps',
        'map_walls.yaml'
    ])
    map_yaml = LaunchConfiguration('map')
    arg_map = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Path to the saved map YAML to display')
    ld.add_action(arg_map)

    # The robot publishes /map while localizing. Set use_map_server:=false in
    # that case so only one map_server owns the /map topic.
    use_map_server = LaunchConfiguration('use_map_server')
    arg_use_map_server = DeclareLaunchArgument(
        'use_map_server',
        default_value='true',
        description='Start a local map_server for the saved map')
    ld.add_action(arg_use_map_server)

    # Nodes ==========================================================
    node_map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'yaml_filename': map_yaml,
            'use_sim_time': False,
        }],
        condition=IfCondition(use_map_server),
    )
    ld.add_action(node_map_server)

    node_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
            'use_sim_time': False,
        }],
        condition=IfCondition(use_map_server),
    )
    ld.add_action(node_lifecycle_manager)

    node_viewer = Node(
        package='tb3_yolo_camera',
        executable='tb3_yolo_viewer',
        name='tb3_yolo_viewer',
        parameters=[{'topic': '/yolo/image/compressed', 'window': 'view_yolo'}],
        output='screen',
    )
    ld.add_action(node_viewer)

    node_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d', 
            PathJoinSubstitution([
                pkg_tb3_yolo_pc,
                'rviz',
                'run.rviz'
            ])
        ],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )
    ld.add_action(node_rviz)

    return ld

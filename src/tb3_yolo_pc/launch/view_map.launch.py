import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # Resolve paths relative to this launch file so it also works when the
    # package is launched directly from the source tree.
    launch_file = os.path.realpath(__file__)
    pkg_dir = os.path.dirname(os.path.dirname(launch_file))
    workspace = os.path.dirname(os.path.dirname(pkg_dir))

    default_map = os.path.join(workspace, "map.yaml")
    default_rviz = os.path.join(pkg_dir, "rviz", "view_map.rviz")
    annotations_script = os.path.join(pkg_dir, "scripts", "map_annotations.py")

    map_yaml = LaunchConfiguration("map")
    rviz_config = LaunchConfiguration("rviz_config")
    use_rviz = LaunchConfiguration("use_rviz")
    annotations = LaunchConfiguration("annotations")

    arg_map = DeclareLaunchArgument(
        "map",
        default_value=default_map,
        description="Path to the map YAML file to display")
    arg_rviz_config = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_rviz,
        description="Path to the RViz config file")
    arg_use_rviz = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Open RViz with the static map view")
    arg_annotations = DeclareLaunchArgument(
        "annotations",
        default_value="false",
        description="Overlay the red map annotations")

    node_map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "yaml_filename": map_yaml,
            "use_sim_time": False,
        }])

    node_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[{
            "autostart": True,
            "node_names": ["map_server"],
            "use_sim_time": False,
        }])

    node_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": False}],
        condition=IfCondition(use_rviz),
        output="screen")

    node_annotations = ExecuteProcess(
        cmd=["python3", annotations_script],
        condition=IfCondition(annotations),
        output="screen")

    return LaunchDescription([
        arg_map,
        arg_rviz_config,
        arg_use_rviz,
        arg_annotations,
        node_map_server,
        node_lifecycle_manager,
        node_rviz,
        node_annotations,
    ])

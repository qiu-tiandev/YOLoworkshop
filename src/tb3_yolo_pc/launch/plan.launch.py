"""Standalone A* planning demo / planner bring-up.

``demo:=true`` (the default) also starts a local ``map_server`` and RViz with
``run.rviz``, so the planner can be tried without the robot:

    ./plan.sh
    ./plan.sh explore_drive:=true
    ./plan.sh map:=$HOME/tb3_yolo/map.yaml

During a real run the robot already publishes ``/map`` and AMCL, so start only
the planner (and optionally the explorer) on the PC:

    ./plan.sh demo:=false explore:=false

If the robot's ``run.sh`` already starts its own planner, remap this node so
the two do not both publish ``/path``:

    ./plan.sh demo:=false explore:=false path_topic:=astar_path
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    pkg = FindPackageShare("tb3_yolo_pc")

    # Arguments ==========================================================
    declared = [
        DeclareLaunchArgument(
            "map",
            default_value=PathJoinSubstitution([pkg, "maps", "map_walls.yaml"]),
            description="Saved map YAML used by the planner and the demo map_server",
        ),
        DeclareLaunchArgument(
            "demo",
            default_value="true",
            description="Start a local map_server and RViz",
        ),
        DeclareLaunchArgument(
            "explore",
            default_value="true",
            description="Start the explorer that tours every end of the map",
        ),
        DeclareLaunchArgument(
            "explore_drive",
            default_value="false",
            description="Publish the tour on /path so the controller would drive it",
        ),
        DeclareLaunchArgument("start_x", default_value="0.0"),
        DeclareLaunchArgument("start_y", default_value="0.0"),
        DeclareLaunchArgument("clearance", default_value="0.10"),
        DeclareLaunchArgument(
            "safety_margin",
            default_value="0.02",
            description="Extra planning clearance for controller tracking error",
        ),
        DeclareLaunchArgument(
            "relax_radius",
            default_value="0.06",
            description="Endpoint relaxation radius for near-wall starts/goals",
        ),
        DeclareLaunchArgument(
            "path_spacing",
            default_value="0.05",
            description="Maximum waypoint spacing on the published path",
        ),
        DeclareLaunchArgument("preferred_clearance", default_value="0.25"),
        DeclareLaunchArgument("cost_weight", default_value="3.0"),
        DeclareLaunchArgument(
            "request_topic", default_value="path_request", description="Planner input topic"
        ),
        DeclareLaunchArgument(
            "path_topic", default_value="path", description="Planner output topic"
        ),
    ]
    for argument in declared:
        ld.add_action(argument)

    map_yaml = LaunchConfiguration("map")
    demo = LaunchConfiguration("demo")
    explore = LaunchConfiguration("explore")
    explore_drive = LaunchConfiguration("explore_drive")
    path_topic = LaunchConfiguration("path_topic")

    # Demo map server ====================================================
    ld.add_action(
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": map_yaml, "use_sim_time": False}],
            condition=IfCondition(demo),
        )
    )
    ld.add_action(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map",
            output="screen",
            parameters=[{"autostart": True, "node_names": ["map_server"], "use_sim_time": False}],
            condition=IfCondition(demo),
        )
    )

    # A* planner =========================================================
    ld.add_action(
        Node(
            package="tb3_yolo_pc",
            executable="planner.py",
            name="astar_planner",
            output="screen",
            parameters=[
                {
                    "map_yaml": map_yaml,
                    "robot_radius": ParameterValue(
                        LaunchConfiguration("clearance"), value_type=float
                    ),
                    "safety_margin": ParameterValue(
                        LaunchConfiguration("safety_margin"), value_type=float
                    ),
                    "relax_radius": ParameterValue(
                        LaunchConfiguration("relax_radius"), value_type=float
                    ),
                    "path_spacing": ParameterValue(
                        LaunchConfiguration("path_spacing"), value_type=float
                    ),
                    "preferred_clearance": ParameterValue(
                        LaunchConfiguration("preferred_clearance"), value_type=float
                    ),
                    "cost_weight": ParameterValue(
                        LaunchConfiguration("cost_weight"), value_type=float
                    ),
                    "request_topic": LaunchConfiguration("request_topic"),
                    "path_topic": path_topic,
                    "publish_costmap": True,
                }
            ],
        )
    )

    # Explorer ===========================================================
    ld.add_action(
        Node(
            package="tb3_yolo_pc",
            executable="explore.py",
            name="map_explorer",
            output="screen",
            parameters=[
                {
                    "map_yaml": map_yaml,
                    "start_x": ParameterValue(LaunchConfiguration("start_x"), value_type=float),
                    "start_y": ParameterValue(LaunchConfiguration("start_y"), value_type=float),
                    "robot_radius": ParameterValue(
                        LaunchConfiguration("clearance"), value_type=float
                    ),
                    "safety_margin": ParameterValue(
                        LaunchConfiguration("safety_margin"), value_type=float
                    ),
                    "relax_radius": ParameterValue(
                        LaunchConfiguration("relax_radius"), value_type=float
                    ),
                    "path_spacing": ParameterValue(
                        LaunchConfiguration("path_spacing"), value_type=float
                    ),
                    "separation": 0.55,
                    "min_geodesic": 0.40,
                    "publish_to_path": ParameterValue(
                        LaunchConfiguration("explore_drive"), value_type=bool
                    ),
                    "path_topic": path_topic,
                }
            ],
            condition=IfCondition(explore),
        )
    )

    # RViz ===============================================================
    ld.add_action(
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", PathJoinSubstitution([pkg, "rviz", "run.rviz"])],
            parameters=[{"use_sim_time": False}],
            condition=IfCondition(demo),
            output="screen",
        )
    )

    return ld

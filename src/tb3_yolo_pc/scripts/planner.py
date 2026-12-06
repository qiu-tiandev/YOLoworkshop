#!/usr/bin/env python3
"""ROS 2 A* path planner for the TurtleBot3 YOLO workshop.

This node fills the gap between ``tasks/behavior.py`` (which publishes
``path_request``) and ``tasks/controller.py`` (which subscribes to ``path``).

* Loads a saved SLAM map (``nav2_map_server`` YAML + PGM) once at start-up.
* For every ``nav_msgs/Path`` request, treats the first pose as the start and
  every following pose as a goal (normally there is exactly one goal).
* Plans with the dependency-free A* implementation in ``astar.py``:
  hard robot clearance, soft wall-avoidance cost, no corner cutting and
  line-of-sight smoothing.
* Adds a small ``safety_margin`` to the physical radius so the pure-pursuit
  controller can track the path without clipping wall corners.
* Densifies the smoothed polyline (``path_spacing``) before publishing, which
  keeps the controller's 0.15 m lookahead on the path.
* Publishes the smoothed path on ``path`` with the requested goal yaw on the
  final pose, so ``controller.py`` can rotate the robot correctly.
* Optionally publishes the inflated traversal cost as ``custom_costmap`` so
  RViz shows what the planner is avoiding.

Topic names can be remapped with the ``request_topic`` and ``path_topic``
parameters, in case another planner is already running in the workspace.
"""

from __future__ import annotations

import math
import os
import sys

# Make ``astar.py`` importable both when running from the source tree and when
# installed into ``lib/tb3_yolo_pc`` by ament_cmake.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from astar import (  # noqa: E402
    OccupancyMap,
    densify_path,
    quaternion_to_yaw,
    yaw_to_quaternion,
)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path  # noqa: E402


def _default_map_path() -> str:
    """Best guess for the saved map shipped with ``tb3_yolo_pc``."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.append(
            os.path.join(
                get_package_share_directory("tb3_yolo_pc"), "maps", "map_walls.yaml"
            )
        )
    except Exception:  # pragma: no cover - ament is not available offline
        pass

    here = os.path.dirname(os.path.realpath(__file__))
    candidates.extend(
        [
            os.path.join(here, "..", "maps", "map_walls.yaml"),
            os.path.expanduser("~/tb3_yolo/map.yaml"),
            os.path.abspath("map.yaml"),
        ]
    )
    for candidate in candidates:
        if os.path.isfile(candidate):
            return os.path.abspath(candidate)
    return candidates[0]


class AStarPlannerNode(Node):
    """Plans paths between consecutive poses of each ``path_request``."""

    def __init__(self) -> None:
        super().__init__("astar_planner")

        map_yaml = str(self.declare_parameter("map_yaml", "").value)
        if not map_yaml:
            map_yaml = _default_map_path()

        self._frame_id = str(self.declare_parameter("frame_id", "map").value)
        self._smooth = bool(self.declare_parameter("smooth", True).value)
        self._relax_radius = float(self.declare_parameter("relax_radius", 0.06).value)
        self._path_spacing = float(self.declare_parameter("path_spacing", 0.05).value)
        self._max_start_snap = float(self.declare_parameter("max_start_snap", 0.25).value)
        self._max_goal_snap = float(self.declare_parameter("max_goal_snap", 0.04).value)
        self._max_expansions = int(self.declare_parameter("max_expansions", 400_000).value)
        self._publish_costmap = bool(self.declare_parameter("publish_costmap", True).value)

        request_topic = str(self.declare_parameter("request_topic", "path_request").value)
        path_topic = str(self.declare_parameter("path_topic", "path").value)
        costmap_topic = str(self.declare_parameter("costmap_topic", "custom_costmap").value)

        physical_radius = float(self.declare_parameter("robot_radius", 0.10).value)
        safety_margin = float(self.declare_parameter("safety_margin", 0.02).value)
        planning_radius = physical_radius + max(0.0, safety_margin)

        self._map = OccupancyMap(
            map_yaml,
            robot_radius=planning_radius,
            preferred_clearance=float(
                self.declare_parameter("preferred_clearance", 0.25).value
            ),
            cost_weight=float(self.declare_parameter("cost_weight", 3.0).value),
            unknown_is_obstacle=bool(
                self.declare_parameter("unknown_is_obstacle", True).value
            ),
        )

        self.get_logger().info(f"Loaded map {map_yaml}")
        self.get_logger().info(f"  {self._map.describe()}")
        self.get_logger().info(
            f"Planning clearance {planning_radius:.3f} m "
            f"(robot {physical_radius:.3f} + margin {max(0.0, safety_margin):.3f})"
        )

        self._path_pub = self.create_publisher(Path, path_topic, 2)
        self._sub = self.create_subscription(Path, request_topic, self._on_request, 2)

        if self._publish_costmap:
            costmap_qos = QoSProfile(
                depth=1,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._costmap_pub = self.create_publisher(
                OccupancyGrid, costmap_topic, costmap_qos
            )
            self._publish_costmap_grid()
        else:
            self._costmap_pub = None

        self.get_logger().info(
            f"A* planner ready: {request_topic} -> {path_topic} (frame {self._frame_id})"
        )

    # -- publishing ----------------------------------------------------------

    def _publish_costmap_grid(self) -> None:
        if self._costmap_pub is None:
            return
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = self._frame_id
        grid.info.resolution = self._map.resolution
        grid.info.width = self._map.width
        grid.info.height = self._map.height
        grid.info.origin.position.x = self._map.origin_x
        grid.info.origin.position.y = self._map.origin_y
        grid.info.origin.orientation.w = 1.0
        grid.data = self._map.to_occupancy_grid()
        self._costmap_pub.publish(grid)

    def _publish_path(self, points, goal_yaw: float) -> None:
        message = Path()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._frame_id

        count = len(points)
        for index, (x, y) in enumerate(points):
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)

            if index < count - 1:
                next_x, next_y = points[index + 1]
                yaw = math.atan2(next_y - y, next_x - x)
            else:
                yaw = goal_yaw

            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            message.poses.append(pose)

        self._path_pub.publish(message)

    # -- request handling ----------------------------------------------------

    def _on_request(self, message: Path) -> None:
        if len(message.poses) < 2:
            return

        waypoints = [
            (float(pose.pose.position.x), float(pose.pose.position.y))
            for pose in message.poses
        ]
        last = message.poses[-1].pose.orientation
        goal_yaw = quaternion_to_yaw(last.x, last.y, last.z, last.w)

        points: list[tuple[float, float]] = []
        length = 0.0
        expanded = 0
        elapsed = 0.0

        for start, goal in zip(waypoints, waypoints[1:]):
            result = self._map.plan(
                start,
                goal,
                smooth=self._smooth,
                relax_radius=self._relax_radius,
                max_start_snap=self._max_start_snap,
                max_goal_snap=self._max_goal_snap,
                max_expansions=self._max_expansions,
            )
            if not result.reached:
                self.get_logger().warning(
                    f"A* failed ({start[0]:.2f},{start[1]:.2f}) -> "
                    f"({goal[0]:.2f},{goal[1]:.2f}): {result.message}",
                    throttle_duration_sec=2.0,
                )
                return

            length += result.length_m
            expanded += result.expanded
            elapsed += result.elapsed_s

            for point in result.path:
                if not points or math.hypot(point[0] - points[-1][0], point[1] - points[-1][1]) > 1e-9:
                    points.append(point)

        if not points:
            return

        points = densify_path(points, self._path_spacing)
        self._publish_path(points, goal_yaw)
        self.get_logger().info(
            f"A*: {waypoints[0]} -> {waypoints[-1]} | {length:.2f} m, "
            f"{len(points)} poses, {expanded} expanded, {elapsed * 1000.0:.1f} ms",
            throttle_duration_sec=2.0,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AStarPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

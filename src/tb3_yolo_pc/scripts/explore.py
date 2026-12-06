#!/usr/bin/env python3
"""ROS 2 map explorer: plan a tour through every reachable end of the map.

This node uses the same ``astar.py`` core as the path planner:

1. compute a breadth-first geodesic distance field from the start pose over
   the hard-clearance cells;
2. detect local maxima of that field (corridor ends, alcoves, room corners)
   and suppress nearby duplicates;
3. order the ends with nearest-neighbour + 2-opt and plan an A* leg to each.

The result is published for RViz, and can optionally be sent to the
``path`` topic so ``controller.py`` can drive the whole tour in one go.

Note: only run this while ``behavior.py`` is not publishing plans, otherwise
both nodes fight over the ``path`` topic.
"""

from __future__ import annotations

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from astar import OccupancyMap, densify_path, yaw_to_quaternion  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from planner import _default_map_path  # noqa: E402


class MapExplorerNode(Node):
    """Detects map extremities and publishes a tour that visits all of them."""

    def __init__(self) -> None:
        super().__init__("map_explorer")

        map_yaml = str(self.declare_parameter("map_yaml", "").value)
        if not map_yaml:
            map_yaml = _default_map_path()

        start_x = float(self.declare_parameter("start_x", 0.0).value)
        start_y = float(self.declare_parameter("start_y", 0.0).value)
        self._separation = float(self.declare_parameter("separation", 0.55).value)
        self._min_geodesic = float(self.declare_parameter("min_geodesic", 0.40).value)
        self._max_ends = int(self.declare_parameter("max_ends", 12).value)
        self._relax_radius = float(self.declare_parameter("relax_radius", 0.06).value)
        self._path_spacing = float(self.declare_parameter("path_spacing", 0.05).value)
        self._frame_id = str(self.declare_parameter("frame_id", "map").value)
        self._publish_to_path = bool(self.declare_parameter("publish_to_path", False).value)
        period = float(self.declare_parameter("publish_period", 2.0).value)

        ends_topic = str(self.declare_parameter("ends_topic", "explore_ends").value)
        tour_topic = str(self.declare_parameter("tour_topic", "tour_path").value)
        path_topic = str(self.declare_parameter("path_topic", "path").value)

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
        self.get_logger().info(f"Planning clearance {planning_radius:.3f} m")

        self._start = (start_x, start_y)
        self._ends = self._map.find_ends(
            self._start,
            separation=self._separation,
            min_geodesic=self._min_geodesic,
            max_ends=self._max_ends,
        )
        self._tour = self._map.plan_tour(
            self._start,
            ends=self._ends,
            separation=self._separation,
            min_geodesic=self._min_geodesic,
            max_ends=self._max_ends,
            relax_radius=self._relax_radius,
        )

        self.get_logger().info(
            f"Found {len(self._ends)} map ends, tour length {self._tour.length_m:.2f} m"
        )
        for index, point in enumerate(self._tour.order):
            self.get_logger().info(f"  [{index}] ({point[0]:.3f}, {point[1]:.3f})")
        for point, message in self._tour.failed:
            self.get_logger().warning(
                f"Could not plan to ({point[0]:.3f}, {point[1]:.3f}): {message}"
            )

        self._marker_pub = self.create_publisher(MarkerArray, ends_topic, 2)
        self._tour_pub = self.create_publisher(Path, tour_topic, 2)
        self._path_pub = self.create_publisher(Path, path_topic, 2) if self._publish_to_path else None

        self._tour_message = self._make_path_message(
            densify_path(self._tour.path, self._path_spacing)
        )
        self._markers = self._make_markers()

        self._timer = self.create_timer(max(0.5, period), self._publish)
        self._publish()

    def _stamp(self):
        return self.get_clock().now().to_msg()

    def _make_path_message(self, points) -> Path:
        message = Path()
        message.header.frame_id = self._frame_id
        for index, (x, y) in enumerate(points):
            pose = PoseStamped()
            pose.header.frame_id = self._frame_id
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            if index < len(points) - 1:
                nx, ny = points[index + 1]
                yaw = math.atan2(ny - y, nx - x)
            else:
                yaw = 0.0
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            message.poses.append(pose)
        return message

    def _make_markers(self) -> MarkerArray:
        markers = MarkerArray()
        for index, point in enumerate(self._tour.order):
            sphere = Marker()
            sphere.header.frame_id = self._frame_id
            sphere.ns = "map_ends"
            sphere.id = index
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = float(point[0])
            sphere.pose.position.y = float(point[1])
            sphere.pose.position.z = 0.05
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.10
            sphere.color.r = 1.0
            sphere.color.g = 0.55
            sphere.color.b = 0.0
            sphere.color.a = 1.0
            markers.markers.append(sphere)

            label = Marker()
            label.header.frame_id = self._frame_id
            label.ns = "map_end_labels"
            label.id = index
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(point[0])
            label.pose.position.y = float(point[1])
            label.pose.position.z = 0.20
            label.pose.orientation.w = 1.0
            label.scale.z = 0.12
            label.color.r = 1.0
            label.color.g = 0.85
            label.color.b = 0.2
            label.color.a = 1.0
            label.text = f"end {index}"
            markers.markers.append(label)
        return markers

    def _publish(self) -> None:
        stamp = self._stamp()
        for marker in self._markers.markers:
            marker.header.stamp = stamp
        self._marker_pub.publish(self._markers)

        self._tour_message.header.stamp = stamp
        for pose in self._tour_message.poses:
            pose.header.stamp = stamp
        self._tour_pub.publish(self._tour_message)

        if self._path_pub is not None:
            self._path_pub.publish(self._tour_message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

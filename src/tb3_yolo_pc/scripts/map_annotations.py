#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


# Red line segments from the annotated map image, converted to map-frame
# coordinates (metres). Each entry is (x1, y1, x2, y2).
SEGMENTS = [
    (-0.319, 2.616, 0.241, 2.616),
    (0.081, 2.256, 0.801, 2.256),
    (0.081, 2.256, 0.081, 2.136),
    (0.781, 2.256, 0.781, 1.856),
    (0.801, 1.416, 0.801, 1.256),
    (1.161, 0.536, 1.481, 0.536),
    (1.161, 0.536, 1.161, 0.336),
]


class MapAnnotations(Node):

    def __init__(self):
        super().__init__("map_annotations")

        self.declare_parameter("line_width", 0.04)
        self.declare_parameter("topic", "/map_annotations")
        self.declare_parameter("frame_id", "map")

        self._line_width = self.get_parameter("line_width").value
        self._frame_id = self.get_parameter("frame_id").value
        topic = self.get_parameter("topic").value

        self._publisher = self.create_publisher(MarkerArray, topic, 1)
        self._markers = self._make_markers()
        self._timer = self.create_timer(1.0, self._publish)

        self.get_logger().info(
            f"Publishing {len(SEGMENTS)} map annotations on {topic}")

    def _make_markers(self):
        markers = MarkerArray()
        for index, (x1, y1, x2, y2) in enumerate(SEGMENTS):
            marker = Marker()
            marker.header.frame_id = self._frame_id
            marker.ns = "annotations"
            marker.id = index
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = self._line_width
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 1.0

            start = Point()
            start.x = x1
            start.y = y1
            start.z = 0.01
            end = Point()
            end.x = x2
            end.y = y2
            end.z = 0.01
            marker.points = [start, end]
            markers.markers.append(marker)
        return markers

    def _publish(self):
        stamp = self.get_clock().now().to_msg()
        for marker in self._markers.markers:
            marker.header.stamp = stamp
        self._publisher.publish(self._markers)


def main(args=None):
    rclpy.init(args=args)
    node = MapAnnotations()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

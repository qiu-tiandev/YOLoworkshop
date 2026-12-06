#!/usr/bin/env python3
"""ROS 2 I/O bridge for the TurtleBot3 mission-control GUI.

The GUI itself never imports rclpy.  This node looks up ``map -> base_link``,
feeds the pose to :class:`gui_nav.NavigationHost`, and publishes the approved
commands on ``cmd_vel`` -- the same topic used by ``teleop.sh`` and
``tasks/controller.py``.

Both message flavours are supported because TurtleBot3 images differ: newer
ROS 2 releases use ``geometry_msgs/TwistStamped`` (what ``controller.py`` uses)
while older ``turtlebot3_teleop`` releases publish ``geometry_msgs/Twist``.
``cmd_vel_type=auto`` inspects the existing subscribers on the topic.
"""

from __future__ import annotations

import json
import threading
import time
from typing import Dict, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int64MultiArray, String
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from astar import quaternion_to_yaw
from gui_nav import NavigationHost, Phase


class RosBridge(Node):
    """Small rclpy node that moves the session forward at 20 Hz."""

    def __init__(
        self,
        host: NavigationHost,
        *,
        cmd_vel_topic: str = "cmd_vel",
        cmd_vel_type: str = "auto",
        map_frame: str = "map",
        base_frame: str = "base_link",
        mission_event_topic: str = "nav_gui/mission_event",
        detection_topic: str = "yolo/result",
        class_names: Optional[Dict[int, str]] = None,
        rate_hz: float = 20.0,
    ) -> None:
        super().__init__("nav_gui")
        self.host = host
        self._topic = cmd_vel_topic
        self._requested_type = cmd_vel_type
        self._map_frame = map_frame
        self._base_frame = base_frame

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._publisher_type: Optional[str] = None
        self._publisher = None
        self._publisher_lock = threading.Lock()
        self._pose_ok = False
        self._last_phase = host.phase
        self._event_topic = mission_event_topic
        self._event_publisher = self.create_publisher(
            String, mission_event_topic, 10
        )

        # tasks/yolo.py publishes Int64MultiArray([class_id]) on yolo/result,
        # with -1 when nothing is seen.
        self._detection_topic = detection_topic
        self._class_names = dict(class_names or {})
        self._last_class_id = -2
        self.create_subscription(
            Int64MultiArray, detection_topic, self._on_detection, 10
        )
        self._hold_zero_until = 0.0
        self._closing = False
        self._last_tf_warning = 0.0
        self._start_time = time.monotonic()

        self._timer = self.create_timer(1.0 / max(5.0, rate_hz), self._tick)
        self.get_logger().info(
            f"Mission Control ready: map={map_frame}, base={base_frame}, "
            f"cmd_vel=/{cmd_vel_topic} ({cmd_vel_type})"
        )

    # -- cmd_vel publisher ---------------------------------------------------

    def _resolved_topic(self) -> str:
        try:
            return self.resolve_topic_name(self._topic)
        except Exception:
            return "/" + self._topic.lstrip("/")

    def _detect_cmd_vel_type(self) -> Optional[str]:
        seen = set()
        topic = self._resolved_topic()
        for name in ("get_subscriptions_info_by_topic", "get_publishers_info_by_topic"):
            getter = getattr(self, name, None)
            if getter is None:
                continue
            try:
                infos = getter(topic)
            except Exception:
                continue
            for info in infos:
                topic_type = str(info.topic_type)
                if topic_type.endswith("TwistStamped"):
                    seen.add("twist_stamped")
                elif topic_type.endswith("Twist"):
                    seen.add("twist")
        if "twist_stamped" in seen:
            return "twist_stamped"
        if "twist" in seen:
            return "twist"
        return None

    def _ensure_publisher(self) -> None:
        with self._publisher_lock:
            if self._publisher is not None:
                return
            self._create_publisher_locked()

    def _create_publisher_locked(self) -> None:
        chosen = self._requested_type
        if chosen == "auto":
            chosen = self._detect_cmd_vel_type() or "twist_stamped"
        if chosen not in ("twist", "twist_stamped"):
            chosen = "twist_stamped"
        if chosen == "twist":
            self._publisher = self.create_publisher(Twist, self._topic, 10)
        else:
            self._publisher = self.create_publisher(TwistStamped, self._topic, 10)
        self._publisher_type = chosen
        self.get_logger().info(
            f"Publishing {'geometry_msgs/Twist' if chosen == 'twist' else 'geometry_msgs/TwistStamped'} "
            f"on {self._resolved_topic()}"
        )

    def _publish(self, linear: float, angular: float) -> None:
        self._ensure_publisher()
        if self._publisher is None:
            return
        stamp = self.get_clock().now().to_msg()
        if self._publisher_type == "twist":
            message = Twist()
            message.linear.x = float(linear)
            message.angular.z = float(angular)
        else:
            message = TwistStamped()
            # Match tasks/controller.py: stamp only, no frame_id.
            message.header.stamp = stamp
            message.twist.linear.x = float(linear)
            message.twist.angular.z = float(angular)
        self._publisher.publish(message)

    # -- pose ----------------------------------------------------------------

    def _lookup_pose(self) -> Optional[Tuple[float, float, float]]:
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, Time()
            )
        except Exception:
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = quaternion_to_yaw(rotation.x, rotation.y, rotation.z, rotation.w)
        return float(translation.x), float(translation.y), float(yaw)

    # -- camera detections ---------------------------------------------------

    def _on_detection(self, msg: Int64MultiArray) -> None:
        data = list(msg.data)
        if not data:
            return
        class_id = int(data[0])
        name = (
            self._class_names.get(class_id, f"class {class_id}")
            if class_id >= 0
            else ""
        )
        self.host.set_detection(class_id, name)
        if class_id != self._last_class_id:
            self._last_class_id = class_id
            self.get_logger().info(f"Camera: {name or 'nothing detected'}")

    # -- 20 Hz loop ----------------------------------------------------------

    def _tick(self) -> None:
        if self._closing:
            return
        now = time.monotonic()
        # Give ROS discovery a few seconds to reveal the robot's cmd_vel type
        # before falling back to TwistStamped.
        if self._publisher is None and now - self._start_time > 3.0:
            self._ensure_publisher()
        pose = self._lookup_pose()

        if pose is None:
            if self._pose_ok:
                self._pose_ok = False
                self.host.set_pose_ok(False)
                if self.host.phase in (Phase.DRIVING, Phase.DWELL):
                    # A dwell countdown freezes with the pose so the next leg
                    # is never planned from a stale location.
                    self.host.pause("Paused: robot TF was lost.")
                    self._hold_zero_until = now + 1.0
            if now - self._last_tf_warning > 5.0:
                self._last_tf_warning = now
                self.get_logger().warn(
                    f"Waiting for TF {self._map_frame} -> {self._base_frame}"
                )
        else:
            if not self._pose_ok:
                self.get_logger().info(
                    f"Robot pose available: ({pose[0]:.2f}, {pose[1]:.2f}, "
                    f"{pose[2]:.2f} rad)"
                )
            self._pose_ok = True
            self.host.set_pose_ok(True)
            self.host.set_pose(*pose)

        linear, angular = self.host.tick(now)
        phase = self.host.phase

        if phase != self._last_phase:
            if phase in (
                Phase.DWELL,
                Phase.WAITING,
                Phase.PAUSED,
                Phase.ARRIVED,
                Phase.ERROR,
                Phase.IDLE,
            ) and (
                self._last_phase
                in (Phase.DRIVING, Phase.MANUAL, Phase.TURNING)
            ):
                # Entering a stop must command zero -- the last driving
                # message must not be left as the robot's active command.
                self._hold_zero_until = now + 1.0
            self.get_logger().info(f"Navigation phase: {phase.value}")
            self._last_phase = phase

        for event in self.host.pop_events():
            message = String()
            message.data = json.dumps(event, sort_keys=True)
            self._event_publisher.publish(message)
            self.get_logger().info(f"Mission event: {message.data}")

        active = phase in (Phase.DRIVING, Phase.MANUAL, Phase.TURNING)
        # Stopped states keep publishing zero so a stale turn command can
        # never outlive the movement that produced it.
        holding = phase in (Phase.DWELL, Phase.WAITING) or (
            now < self._hold_zero_until
        )
        if active or holding:
            self._publish(linear if active else 0.0, angular if active else 0.0)

    # -- GUI-facing status ---------------------------------------------------

    def extra_status(self) -> Dict[str, object]:
        return {
            "ros": True,
            "cmd_vel_topic": self._resolved_topic(),
            "cmd_vel_type": self._publisher_type or self._requested_type,
            "robot_tf": self._pose_ok,
            "mission_event_topic": self.resolve_topic_name(self._event_topic),
            "detection_topic": self.resolve_topic_name(self._detection_topic),
        }

    def close(self) -> None:
        """Stop the robot immediately; called from the Tk close handler."""
        if self._closing:
            return
        self._closing = True
        self.host.cancel()
        try:
            self._publish(0.0, 0.0)
        except Exception:
            pass
        self._hold_zero_until = 0.0

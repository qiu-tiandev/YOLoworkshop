#!/usr/bin/env python3
"""Navigation state for the TurtleBot3 mission-control GUI.

This module deliberately imports no ROS and no GUI toolkit.  It owns the map,
the approved goal, the A* preview, the pure-pursuit controller and the safety
checks, so the whole navigation session can be unit-tested offline.  The ROS
node in ``gui_ros.py`` and the Tkinter window in ``nav_gui.py`` are thin I/O
shells around :class:`NavigationHost`.
"""

from __future__ import annotations

import math
import os
import re
import sys
import threading
import time
from dataclasses import dataclass, replace
from enum import Enum
from typing import Dict, List, Optional, Sequence, Tuple

from astar import OccupancyMap, ang_diff, densify_path

try:
    import yaml
except ImportError:  # ROS 2 and ultralytics both install PyYAML in practice
    yaml = None

Point = Tuple[float, float]


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(frozen=True)
class PlannerParams:
    """Parameters that change the occupancy map / A* search."""

    robot_radius: float = 0.10
    safety_margin: float = 0.02
    preferred_clearance: float = 0.25
    cost_weight: float = 3.0
    unknown_is_obstacle: bool = True
    relax_radius: float = 0.06
    max_start_snap: float = 0.25
    max_goal_snap: float = 0.04
    path_spacing: float = 0.05

    @property
    def planning_radius(self) -> float:
        return max(0.01, self.robot_radius + max(0.0, self.safety_margin))

    def sanitized(self) -> "PlannerParams":
        robot = _clamp(float(self.robot_radius), 0.02, 0.50)
        margin = _clamp(float(self.safety_margin), 0.0, 0.30)
        return replace(
            self,
            robot_radius=robot,
            safety_margin=margin,
            preferred_clearance=_clamp(
                float(self.preferred_clearance), robot + margin, 1.0
            ),
            cost_weight=_clamp(float(self.cost_weight), 0.0, 20.0),
            relax_radius=_clamp(float(self.relax_radius), 0.0, 0.50),
            max_start_snap=_clamp(float(self.max_start_snap), 0.01, 1.0),
            max_goal_snap=_clamp(float(self.max_goal_snap), 0.005, 0.30),
            path_spacing=_clamp(float(self.path_spacing), 0.01, 0.50),
        )


@dataclass(frozen=True)
class ControllerParams:
    """Parameters that change tracking or the safety envelope."""

    max_linear: float = 0.22
    max_angular: float = 1.0
    lookahead: float = 0.15
    angle_threshold_deg: float = 15.0
    distance_lo: float = 0.02
    distance_hi: float = 0.05
    arrival_tolerance: float = 0.05
    final_angle_tolerance_deg: float = 2.0
    replan_period: float = 0.5
    max_replan_failures: int = 3
    collision_guard: float = 0.06
    collision_guard_exclude: float = 0.25
    stuck_timeout: float = 15.0

    def sanitized(self) -> "ControllerParams":
        lo = _clamp(float(self.distance_lo), 0.005, 0.10)
        hi = _clamp(float(self.distance_hi), lo, 0.20)
        return replace(
            self,
            max_linear=_clamp(float(self.max_linear), 0.02, 0.60),
            max_angular=_clamp(float(self.max_angular), 0.10, 3.0),
            lookahead=_clamp(float(self.lookahead), 0.05, 0.60),
            angle_threshold_deg=_clamp(
                float(self.angle_threshold_deg), 1.0, 90.0
            ),
            distance_lo=lo,
            distance_hi=hi,
            arrival_tolerance=_clamp(float(self.arrival_tolerance), 0.01, 0.50),
            final_angle_tolerance_deg=_clamp(
                float(self.final_angle_tolerance_deg), 0.2, 45.0
            ),
            replan_period=_clamp(float(self.replan_period), 0.1, 5.0),
            max_replan_failures=max(1, int(self.max_replan_failures)),
            collision_guard=_clamp(float(self.collision_guard), 0.0, 0.30),
            collision_guard_exclude=_clamp(
                float(self.collision_guard_exclude), 0.0, 1.0
            ),
            stuck_timeout=_clamp(float(self.stuck_timeout), 2.0, 120.0),
        )


class Phase(str, Enum):
    IDLE = "idle"
    PREVIEW = "preview"
    DRIVING = "driving"
    DWELL = "dwell"
    TURNING = "turning"
    WAITING = "waiting"
    PAUSED = "paused"
    ARRIVED = "arrived"
    ERROR = "error"
    MANUAL = "manual"


# ---------------------------------------------------------------------------
# Controller helpers (kept identical to tasks/controller.py)
# ---------------------------------------------------------------------------


def wrap_angle(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Waypoint:
    """One stop in a multi-waypoint mission.

    ``dwell`` is how long the robot stays stopped at the stop before the next
    leg.  ``action`` is a free-form tag (for example ``"photo"`` or
    ``"detect"``) that is included in the arrival event so an external ROS node
    can perform work during the dwell.  The GUI never invents actions itself.
    """

    x: float
    y: float
    yaw: float = 0.0
    dwell: float = 0.0
    action: str = ""
    label: str = ""

    def sanitized(self) -> "Waypoint":
        return Waypoint(
            x=float(self.x),
            y=float(self.y),
            yaw=wrap_angle(float(self.yaw)),
            dwell=_clamp(float(self.dwell), 0.0, 3600.0),
            action=str(self.action or ""),
            label=str(self.label or ""),
        )


# Fallback class names, used only when the dataset YAML cannot be read.  The
# real names come from the YOLO dataset (``names:`` in ``train_yolo/datasets.yaml``)
# because ``/yolo/result`` carries only the class id.
DEFAULT_CLASS_NAMES = {0: "bottle", 1: "duster", 2: "box"}
CLASSES_FILE = os.path.join("train_yolo", "datasets.yaml")


def _class_name_paths() -> List[str]:
    here = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.dirname(os.path.dirname(os.path.dirname(here)))
    return [
        os.path.join(repo_root, CLASSES_FILE),
        os.path.join(os.getcwd(), CLASSES_FILE),
    ]


def _clean_scalar(value: str) -> str:
    value = value.strip()
    if len(value) >= 2 and value[0] == value[-1] and value[0] in "'\"":
        return value[1:-1]
    return value.split(" #", 1)[0].strip()


def _parse_names_text(text: str) -> Dict[int, str]:
    """Read the ``names:`` block without PyYAML (simple map or list)."""
    lines = text.splitlines()
    for index, line in enumerate(lines):
        match = re.match(r"^(\s*)names\s*:\s*(.*)$", line)
        if match is None:
            continue
        base_indent = len(match.group(1))
        inline = match.group(2).strip()
        if inline.startswith("[") and inline.endswith("]"):
            items = inline[1:-1].split(",")
            return {
                position: _clean_scalar(item)
                for position, item in enumerate(items)
                if item.strip()
            }
        names: Dict[int, str] = {}
        for entry in lines[index + 1 :]:
            if not entry.strip() or entry.lstrip().startswith("#"):
                continue
            indent = len(entry) - len(entry.lstrip())
            if indent <= base_indent:
                break
            keyed = re.match(r"^\s+(\d+)\s*:\s*(.+?)\s*$", entry)
            if keyed is not None:
                names[int(keyed.group(1))] = _clean_scalar(keyed.group(2))
                continue
            item = re.match(r"^\s*-\s*(.+?)\s*$", entry)
            if item is not None:
                names[len(names)] = _clean_scalar(item.group(1))
        return names
    return {}


def _names_from_data(data: object) -> Dict[int, str]:
    if not isinstance(data, dict):
        return {}
    names = data.get("names")
    if isinstance(names, dict):
        try:
            return {int(key): str(value) for key, value in names.items()}
        except (TypeError, ValueError):
            return {}
    if isinstance(names, list):
        return {index: str(value) for index, value in enumerate(names)}
    return {}


def load_class_names(path: Optional[str] = None) -> Dict[int, str]:
    """Return ``{class id: name}`` from a YOLO dataset YAML.

    With no *path*, ``train_yolo/datasets.yaml`` is looked for at the repository
    root and in the current directory.  The built-in ``DEFAULT_CLASS_NAMES`` is
    only returned when no file provides a ``names:`` section.
    """
    candidates = [path] if path else _class_name_paths()
    for candidate in candidates:
        try:
            with open(candidate, encoding="utf-8") as handle:
                text = handle.read()
        except OSError:
            continue
        names: Dict[int, str] = {}
        if yaml is not None:
            try:
                names = _names_from_data(yaml.safe_load(text))
            except Exception:
                names = {}
        if not names:
            names = _parse_names_text(text)
        if names:
            return dict(sorted(names.items()))
    if path:
        print(
            f"warning: no class names found in {path}; using built-in names",
            file=sys.stderr,
        )
    return dict(DEFAULT_CLASS_NAMES)


@dataclass(frozen=True)
class RuleStep:
    """One action in a rule: rotate by degrees or wait for seconds."""

    kind: str = "turn"  # "turn" or "delay"
    value: float = 90.0  # turn: signed degrees; delay: seconds

    def sanitized(self) -> "RuleStep":
        kind = str(self.kind).strip().lower()
        if kind in ("delay", "wait", "sleep", "pause"):
            return RuleStep("delay", _clamp(float(self.value), 0.0, 600.0))
        return RuleStep("turn", _clamp(float(self.value), -1080.0, 1080.0))

    def describe(self) -> str:
        if self.kind == "delay":
            return f"wait {self.value:.1f} s"
        return f"turn {self.value:+.0f} deg"


@dataclass(frozen=True)
class Rule:
    """One block-code rule: when the camera sees ``detect``, run ``steps``.

    ``detect`` matches a class name (case-insensitive), a numeric class id as
    a string, or ``"any"``.  ``steps`` is an ordered sequence of
    :class:`RuleStep` actions (turn or delay).  Each stop is fully finished
    first (arrival and dwell), then the camera's current view picks the rule
    and the steps run in order.
    """

    detect: str = "any"
    steps: Tuple[RuleStep, ...] = (RuleStep(),)
    enabled: bool = True

    def sanitized(self) -> "Rule":
        raw = self.steps
        if isinstance(raw, (int, float)):
            raw = (raw,)
        steps = []
        for step in raw:
            if isinstance(step, RuleStep):
                steps.append(step.sanitized())
            else:
                steps.append(RuleStep("turn", float(step)).sanitized())
        return Rule(
            detect=str(self.detect or "any").strip() or "any",
            steps=tuple(steps)[:12],
            enabled=bool(self.enabled),
        )

    def matches(self, class_id: int, name: str) -> bool:
        target = self.detect.strip().lower()
        if target in ("", "any", "*"):
            return class_id >= 0
        if target == str(class_id):
            return True
        return bool(name) and target == name.strip().lower()


def lookahead_point(
    path: Sequence[Point],
    x: float,
    y: float,
    lookahead_distance: float,
) -> Tuple[Point, bool]:
    """Return ``(point, is_final_point)`` exactly like ``controller.py``.

    The controller finds the closest path point and then takes the first point
    farther than the lookahead distance.  Densified paths make this follow the
    polyline instead of aiming around corners.
    """
    if not path:
        return (x, y), True

    best_index = len(path) - 1
    best_distance = math.inf
    for index, point in enumerate(path):
        distance = math.hypot(point[0] - x, point[1] - y)
        if distance < best_distance:
            best_distance = distance
            best_index = index

    for index in range(best_index, len(path)):
        point = path[index]
        if math.hypot(point[0] - x, point[1] - y) > lookahead_distance:
            return point, index == len(path) - 1
    return path[-1], True


# ---------------------------------------------------------------------------
# Navigation host
# ---------------------------------------------------------------------------


class NavigationHost:
    """Thread-safe navigation session shared by the GUI and the ROS node."""

    def __init__(
        self,
        map_yaml: str,
        planner: Optional[PlannerParams] = None,
        controller: Optional[ControllerParams] = None,
        *,
        execution_enabled: bool = True,
        initial_pose: Point = (0.0, 0.0),
        initial_yaw: float = 0.0,
        pose_ok: bool = False,
        detection_timeout: float = 2.5,
    ) -> None:
        self._lock = threading.RLock()
        self.map_yaml = map_yaml
        self.planner = (planner or PlannerParams()).sanitized()
        self.controller = (controller or ControllerParams()).sanitized()
        self.execution_enabled = bool(execution_enabled)
        self.mode = "ros" if execution_enabled else "offline"

        self.occupancy = OccupancyMap(
            self.map_yaml,
            robot_radius=self.planner.planning_radius,
            preferred_clearance=self.planner.preferred_clearance,
            cost_weight=self.planner.cost_weight,
            unknown_is_obstacle=self.planner.unknown_is_obstacle,
        )
        self.map_version = 0

        self.phase = Phase.IDLE
        self.message = "Set a goal on the map to preview a path."
        self.pose: Point = (float(initial_pose[0]), float(initial_pose[1]))
        self.pose_yaw = wrap_angle(initial_yaw)
        self.pose_ok = bool(pose_ok)

        self.goal: Optional[Point] = None
        self.goal_yaw = 0.0
        self.snapped_goal: Optional[Point] = None
        self.path: List[Point] = []
        self.path_length = 0.0
        self.mission_length = 0.0
        self.path_min_clearance = 0.0
        self.plan_ms = 0.0
        self.plan_expanded = 0
        self.start_shift = 0.0
        self.goal_shift = 0.0

        self.replans = 0
        self.failed_replans = 0
        self.elapsed = 0.0
        self.driven = 0.0
        self.trail: List[Point] = []

        # Multi-waypoint mission state.  The queue survives STOP so the
        # operator can inspect or re-run it; only the active run is cleared.
        self.waypoints: List[Waypoint] = []
        self.mission_index = 0
        self.mission_leg_lengths: List[float] = []
        self.mission_total_length = 0.0
        self.mission_dwell_total = 0.0
        self.mission_preview_path: List[Point] = []
        self._mission_mode = False
        self._preview_is_mission = False
        self._dwell_until = 0.0
        self._dwell_total = 0.0
        self._dwell_remaining = 0.0
        self._pause_was_dwell = False
        self._events: List[Dict[str, object]] = []

        # Camera rules: WHEN <detected class> THEN rotate <degrees>.  The
        # detection is fed by the ROS bridge (``/yolo/result``) and is only
        # trusted for ``detection_timeout`` seconds.
        self.rules: List[Rule] = []
        self.detection_timeout = _clamp(float(detection_timeout), 0.5, 30.0)
        self._detection: Optional[Tuple[int, str, float]] = None  # id, name, seen
        self.last_rule: Optional[Rule] = None
        self._stop_started_at = 0.0
        self._rule_steps: List[RuleStep] = []
        self._rule_step_index = 0
        self._turn_step_deg = 0.0
        self._turn_target: Optional[float] = None
        self._turn_deadline = 0.0
        self._wait_total = 0.0
        self._wait_until = 0.0
        self._wait_remaining = 0.0

        self._next_replan = 0.0
        self._last_tick = 0.0
        self._distance_threshold = self.controller.distance_lo
        self._last_progress_time = 0.0
        self._best_remaining = math.inf
        self._manual = (0.0, 0.0)

    # -- construction --------------------------------------------------------

    def _rebuild_map(self) -> None:
        self.occupancy = OccupancyMap(
            self.map_yaml,
            robot_radius=self.planner.planning_radius,
            preferred_clearance=self.planner.preferred_clearance,
            cost_weight=self.planner.cost_weight,
            unknown_is_obstacle=self.planner.unknown_is_obstacle,
        )

    # -- simple accessors ----------------------------------------------------

    @property
    def lock(self) -> threading.RLock:
        return self._lock

    def set_pose(self, x: float, y: float, yaw: float) -> None:
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            return
        with self._lock:
            self.pose = (float(x), float(y))
            self.pose_yaw = wrap_angle(yaw)
            self.pose_ok = True

    def set_pose_ok(self, ok: bool) -> None:
        with self._lock:
            self.pose_ok = bool(ok)

    # -- camera rules --------------------------------------------------------

    def set_detection(
        self,
        class_id: int,
        name: str = "",
        seen_at: Optional[float] = None,
    ) -> None:
        """Record the latest YOLO result.  ``class_id < 0`` means nothing seen."""
        with self._lock:
            seen = time.monotonic() if seen_at is None else float(seen_at)
            self._detection = (int(class_id), str(name or ""), seen)

    def set_rules(self, rules: Sequence[Rule]) -> Tuple[bool, str]:
        """Replace the rule blocks.  Not allowed while the robot is active."""
        with self._lock:
            if self.phase in (
                Phase.DRIVING,
                Phase.DWELL,
                Phase.TURNING,
                Phase.WAITING,
                Phase.PAUSED,
                Phase.MANUAL,
            ):
                return False, "Stop the robot before changing rules."
            self.rules = [rule.sanitized() for rule in rules]
            self.message = f"{len(self.rules)} camera rule(s) active."
            return True, self.message

    def _matching_rule(self, now: float) -> Optional[Rule]:
        """Return the first enabled rule matching a fresh detection."""
        if not self.rules or self._detection is None:
            return None
        class_id, name, seen = self._detection
        if class_id < 0 or now - seen > self.detection_timeout:
            return None
        # Only what the camera sees at this stop counts.  A sighting from
        # while the robot was driving does not trigger a rule.
        if seen < self._stop_started_at:
            return None
        for rule in self.rules:
            if rule.enabled and rule.matches(class_id, name):
                return rule
        return None

    # -- planning ------------------------------------------------------------

    def _plan_from(
        self, start: Point, goal: Point
    ) -> Tuple[bool, str, List[Point], float, float, float, float, float]:
        """Plan from an explicit start. Caller must hold the lock."""
        result = self.occupancy.plan(
            start,
            goal,
            relax_radius=self.planner.relax_radius,
            max_start_snap=self.planner.max_start_snap,
            max_goal_snap=self.planner.max_goal_snap,
        )
        self.plan_ms = result.elapsed_s * 1000.0
        self.plan_expanded = result.expanded
        self.start_shift = result.start_shift_m
        self.goal_shift = result.goal_shift_m
        if not result.reached:
            return (
                False,
                result.message or "goal is unreachable",
                [],
                0.0,
                0.0,
                result.start_shift_m,
                result.goal_shift_m,
                0.0,
            )
        dense = densify_path(result.path, self.planner.path_spacing)
        clearance = self._path_min_clearance(dense)
        return (
            True,
            "reached",
            dense,
            result.length_m,
            clearance,
            result.start_shift_m,
            result.goal_shift_m,
            result.elapsed_s * 1000.0,
        )

    def _plan_to(
        self, goal: Point
    ) -> Tuple[bool, str, List[Point], float, float, float, float, float]:
        """Plan from the current pose. Caller must hold the lock."""
        return self._plan_from(self.pose, goal)

    def _path_min_clearance(self, path: Sequence[Point]) -> float:
        if not path:
            return 0.0
        step = max(0.01, self.occupancy.resolution * 0.75)
        best = math.inf
        for first, second in zip(path, path[1:]):
            distance = math.hypot(second[0] - first[0], second[1] - first[1])
            count = max(1, int(math.ceil(distance / step)))
            for index in range(count + 1):
                t = index / count
                x = first[0] + (second[0] - first[0]) * t
                y = first[1] + (second[1] - first[1]) * t
                best = min(best, self.occupancy.clearance_at(x, y))
        best = min(best, self.occupancy.clearance_at(*path[0]))
        best = min(best, self.occupancy.clearance_at(*path[-1]))
        return best

    def preview(
        self,
        goal: Point,
        goal_yaw: float,
        *,
        auto_yaw: bool = True,
    ) -> Tuple[bool, str]:
        """Plan a path but do not move. This is the approval gate."""
        with self._lock:
            if self.phase in (
                Phase.DRIVING,
                Phase.DWELL,
                Phase.TURNING,
                Phase.WAITING,
                Phase.PAUSED,
                Phase.MANUAL,
            ):
                return False, "Stop the robot before planning a new goal."
            if not self.pose_ok:
                return False, "Robot pose is not available yet (waiting for TF)."
            if not all(math.isfinite(value) for value in (goal[0], goal[1])):
                return False, "Goal coordinates must be finite numbers."
            if self.occupancy.world_to_cell(goal[0], goal[1]) is None:
                self.phase = Phase.ERROR
                self.goal = (float(goal[0]), float(goal[1]))
                self.path = []
                self.message = "Goal is outside the map."
                return False, self.message

            self.goal = (float(goal[0]), float(goal[1]))
            self.goal_yaw = wrap_angle(goal_yaw)
            self.path = []
            self.path_length = 0.0
            self.mission_length = 0.0
            self.path_min_clearance = 0.0
            self.snapped_goal = None
            self.replans = 0
            self.failed_replans = 0
            self.elapsed = 0.0
            self.driven = 0.0
            self.trail = []
            self._events = []
            self._reset_mission_run()

            ok, message, path, length, clearance, _, _, _ = self._plan_to(self.goal)
            if not ok:
                self.phase = Phase.ERROR
                self.message = f"Plan failed: {message}"
                return False, self.message

            self.path = path
            self.path_length = length
            self.mission_length = length
            self.path_min_clearance = clearance
            self.snapped_goal = path[-1]
            if auto_yaw:
                self.goal_yaw = self._heading_into_goal()
            self.phase = Phase.PREVIEW
            self.message = (
                f"Path ready: {length:.2f} m, min clearance {clearance:.2f} m. "
                "Review, then approve."
            )
            return True, self.message

    def _reset_mission_run(self) -> None:
        """Clear the active/previewed mission but keep the waypoint queue."""
        self._mission_mode = False
        self._preview_is_mission = False
        self.mission_index = 0
        self.mission_leg_lengths = []
        self.mission_total_length = 0.0
        self.mission_dwell_total = 0.0
        self.mission_preview_path = []
        self._dwell_until = 0.0
        self._dwell_total = 0.0
        self._dwell_remaining = 0.0
        self._pause_was_dwell = False
        self._stop_started_at = 0.0
        self._rule_steps = []
        self._rule_step_index = 0
        self._turn_step_deg = 0.0
        self._turn_target = None
        self._turn_deadline = 0.0
        self._wait_total = 0.0
        self._wait_until = 0.0
        self._wait_remaining = 0.0

    def preview_mission(
        self,
        waypoints: Optional[Sequence[Waypoint]] = None,
        *,
        auto_yaw: bool = True,
    ) -> Tuple[bool, str]:
        """Plan every mission leg without moving, for operator approval.

        Each leg is planned from the previous leg's snapped endpoint, so the
        preview is continuous.  With ``auto_yaw`` the robot will face along the
        final segment of each leg on arrival; otherwise each waypoint's stored
        yaw is used.  As with :meth:`preview`, nothing is published here.
        """
        with self._lock:
            if self.phase in (
                Phase.DRIVING,
                Phase.DWELL,
                Phase.TURNING,
                Phase.WAITING,
                Phase.PAUSED,
                Phase.MANUAL,
            ):
                return False, "Stop the robot before planning a new mission."
            if not self.pose_ok:
                return False, "Robot pose is not available yet (waiting for TF)."
            if waypoints is not None:
                self.waypoints = [waypoint.sanitized() for waypoint in waypoints]
            if not self.waypoints:
                return False, "Add at least one waypoint to the mission."

            self._reset_mission_run()
            self.path = []
            self.path_length = 0.0
            self.mission_length = 0.0
            self.path_min_clearance = 0.0
            self.snapped_goal = None
            self.trail = []
            self._events = []

            start: Point = self.pose
            full_path: List[Point] = []
            legs: List[float] = []
            resolved: List[Waypoint] = []
            total = 0.0
            min_clearance = math.inf

            for index, waypoint in enumerate(self.waypoints):
                point = (waypoint.x, waypoint.y)
                if not all(math.isfinite(value) for value in point):
                    self.phase = Phase.ERROR
                    self.message = f"Waypoint {index + 1} has invalid coordinates."
                    return False, self.message
                if self.occupancy.world_to_cell(point[0], point[1]) is None:
                    self.phase = Phase.ERROR
                    self.message = f"Waypoint {index + 1} is outside the map."
                    return False, self.message

                ok, message, path, length, clearance, _, _, _ = self._plan_from(
                    start, point
                )
                if not ok:
                    self.phase = Phase.ERROR
                    self.message = (
                        f"Waypoint {index + 1} "
                        f"({waypoint.x:.2f}, {waypoint.y:.2f}) is unreachable: "
                        f"{message}."
                    )
                    return False, self.message

                yaw = waypoint.yaw
                if auto_yaw:
                    if len(path) >= 2:
                        yaw = math.atan2(
                            path[-1][1] - path[-2][1],
                            path[-1][0] - path[-2][0],
                        )
                    else:
                        yaw = math.atan2(
                            waypoint.y - start[1], waypoint.x - start[0]
                        )
                resolved.append(
                    Waypoint(
                        x=waypoint.x,
                        y=waypoint.y,
                        yaw=wrap_angle(yaw),
                        dwell=waypoint.dwell,
                        action=waypoint.action,
                        label=waypoint.label,
                    )
                )
                legs.append(length)
                total += length
                min_clearance = min(min_clearance, clearance)
                if full_path:
                    full_path.extend(path[1:])
                else:
                    full_path.extend(path)
                # The next leg starts where this one actually ends (snapped).
                start = path[-1]

            self.waypoints = resolved
            self.goal = (resolved[-1].x, resolved[-1].y)
            self.goal_yaw = resolved[-1].yaw
            self.snapped_goal = full_path[-1]
            self.path = full_path
            self.path_length = total
            self.mission_length = total
            self.path_min_clearance = min_clearance if min_clearance < math.inf else 0.0
            self.mission_leg_lengths = legs
            self.mission_total_length = total
            self.mission_dwell_total = sum(w.dwell for w in resolved)
            self.mission_preview_path = list(full_path)
            self.mission_index = 0
            self.replans = 0
            self.failed_replans = 0
            self.elapsed = 0.0
            self.driven = 0.0
            self.trail = []
            self._mission_mode = True
            self._preview_is_mission = True
            self.phase = Phase.PREVIEW
            self.message = (
                f"Mission ready: {len(resolved)} stops, {total:.2f} m, "
                f"{self.mission_dwell_total:.1f} s of dwell, "
                f"min clearance {self.path_min_clearance:.2f} m. "
                "Review, then approve."
            )
            return True, self.message

    def _heading_into_goal(self) -> float:
        if len(self.path) >= 2:
            return wrap_angle(
                math.atan2(
                    self.path[-1][1] - self.path[-2][1],
                    self.path[-1][0] - self.path[-2][0],
                )
            )
        if self.goal is not None:
            return wrap_angle(
                math.atan2(
                    self.goal[1] - self.pose[1], self.goal[0] - self.pose[0]
                )
            )
        return self.goal_yaw

    def set_goal_yaw(self, yaw: float) -> None:
        with self._lock:
            if self.phase in (
                Phase.DRIVING,
                Phase.DWELL,
                Phase.TURNING,
                Phase.WAITING,
                Phase.MANUAL,
            ):
                return
            self.goal_yaw = wrap_angle(yaw)

    # -- execution -----------------------------------------------------------

    def approve(self, now: Optional[float] = None) -> Tuple[bool, str]:
        with self._lock:
            if not self.execution_enabled:
                return False, "Offline preview mode: execution is disabled."
            if self.phase != Phase.PREVIEW:
                return False, "Plan a path first; approval is only for a preview."
            if not self.pose_ok:
                return False, "Robot pose is not available yet."

            now = time.monotonic() if now is None else float(now)
            if self._preview_is_mission and self.waypoints:
                return self._start_mission(now)
            if not self.path or self.goal is None:
                return False, "Plan a path first; approval is only for a preview."

            ok, message, path, length, clearance, _, _, _ = self._plan_to(self.goal)
            if not ok:
                self.phase = Phase.ERROR
                self.message = f"Approval replan failed: {message}"
                return False, self.message

            self.path = path
            self.path_length = length
            self.mission_length = length
            self.path_min_clearance = clearance
            self.snapped_goal = path[-1]
            self.phase = Phase.DRIVING
            self.message = "Approved. Driving to the goal."
            self.replans = 1
            self.failed_replans = 0
            self.elapsed = 0.0
            self.driven = 0.0
            self.trail = [self.pose]
            self._distance_threshold = self.controller.distance_lo
            self._next_replan = now + self.controller.replan_period
            self._last_tick = now
            self._last_progress_time = now
            self._best_remaining = self._remaining_distance()
            self._manual = (0.0, 0.0)
            return True, self.message

    def _start_mission(self, now: float) -> Tuple[bool, str]:
        """Begin the approved queue at waypoint 1."""
        self._mission_mode = True
        self._preview_is_mission = True
        self.mission_index = 0
        self.replans = 0
        self.failed_replans = 0
        self.elapsed = 0.0
        self.driven = 0.0
        self.trail = [self.pose]
        self._manual = (0.0, 0.0)
        ok, _ = self._start_leg(now)
        if not ok:
            return False, self.message
        self.replans = 1
        self._events.append(
            {"event": "mission_started", "count": len(self.waypoints)}
        )
        self.message = (
            f"Mission approved: {len(self.waypoints)} stops. "
            "Driving to waypoint 1."
        )
        return True, self.message

    def _start_leg(self, now: float) -> Tuple[bool, str]:
        """Plan and activate the leg to the current waypoint."""
        waypoint = self.waypoints[self.mission_index]
        ok, message, path, length, clearance, _, _, _ = self._plan_from(
            self.pose, (waypoint.x, waypoint.y)
        )
        if not ok:
            self.phase = Phase.PAUSED
            self.message = (
                f"Paused: waypoint {self.mission_index + 1}/"
                f"{len(self.waypoints)} is unreachable ({message})."
            )
            return False, self.message

        self.goal = (waypoint.x, waypoint.y)
        self.goal_yaw = waypoint.yaw
        self.path = path
        self.path_length = length
        self.path_min_clearance = clearance
        self.snapped_goal = path[-1]
        if self.mission_index < len(self.mission_leg_lengths):
            self.mission_leg_lengths[self.mission_index] = length
        self.phase = Phase.DRIVING
        self.failed_replans = 0
        self._distance_threshold = self.controller.distance_lo
        self._next_replan = now + self.controller.replan_period
        self._last_tick = now
        self._last_progress_time = now
        self._best_remaining = self._remaining_distance()
        label = f" ({waypoint.label})" if waypoint.label else ""
        self.message = (
            f"Driving to waypoint {self.mission_index + 1}/"
            f"{len(self.waypoints)}{label}."
        )
        return True, self.message

    def _reach_waypoint(self, now: float) -> Tuple[float, float]:
        """Called on arrival; start a dwell or continue immediately."""
        index = self.mission_index
        waypoint = self.waypoints[index]
        count = len(self.waypoints)
        # The waypoint is finished before the camera decides anything: only
        # sightings from now on belong to this stop.
        self._stop_started_at = now
        self._events.append(
            {
                "event": "waypoint",
                "index": index,
                "count": count,
                "x": waypoint.x,
                "y": waypoint.y,
                "label": waypoint.label,
                "action": waypoint.action,
                "dwell": waypoint.dwell,
            }
        )

        # A dwell is honoured on every stop, including the final one, so an
        # action tag on the last waypoint still gets its work window.
        if waypoint.dwell > 1e-9:
            self.phase = Phase.DWELL
            self._dwell_total = waypoint.dwell
            self._dwell_until = now + waypoint.dwell
            self._dwell_remaining = waypoint.dwell
            action = f" ({waypoint.action})" if waypoint.action else ""
            self.message = (
                f"At waypoint {index + 1}/{count}{action}: stopped for "
                f"{waypoint.dwell:.1f} s."
            )
            return 0.0, 0.0

        return self._finish_stop(now)

    def _finish_stop(self, now: float) -> Tuple[float, float]:
        """Run the camera rules for this stop, then continue or finish."""
        if self._start_rule(now):
            return 0.0, 0.0
        self._advance_after_stop(now)
        return 0.0, 0.0

    def _advance_after_stop(self, now: float) -> None:
        count = len(self.waypoints)
        if self.mission_index + 1 >= count:
            self.phase = Phase.ARRIVED
            self.message = (
                f"Mission complete: {count} waypoints reached. Robot stopped."
            )
            self._events.append({"event": "mission_done", "count": count})
            return
        self.mission_index += 1
        self._start_leg(now)

    def _leave_dwell(self, now: float) -> Tuple[float, float]:
        """Leave a dwell: apply the camera rules, then advance."""
        self._events.append({"event": "dwell_end", "index": self.mission_index})
        return self._finish_stop(now)

    # -- camera rule execution ----------------------------------------------

    def _start_rule(self, now: float) -> bool:
        """Start the matched rule's step sequence for this stop."""
        rule = self._matching_rule(now)
        if rule is None:
            return False
        steps = [
            step
            for step in rule.steps
            if (step.kind == "delay" and step.value > 1e-9)
            or (step.kind == "turn" and abs(step.value) > 1e-6)
        ]
        if not steps:
            return False
        detection = self._detection
        name = detection[1] if detection is not None else ""
        self.last_rule = rule
        self._rule_steps = list(steps)
        self._rule_step_index = 0
        self._events.append(
            {
                "event": "rule",
                "index": self.mission_index,
                "detect": rule.detect,
                "class": name,
                "steps": [
                    {"kind": step.kind, "value": step.value} for step in steps
                ],
            }
        )
        seen = f"{name} " if name else "an object "
        self.message = f"Camera sees {seen}- running a {len(steps)}-step rule."
        self._start_rule_step(now)
        return True

    def _start_rule_step(self, now: float) -> None:
        """Begin one step (turn or delay) of the current rule."""
        step = self._rule_steps[self._rule_step_index]
        index = self._rule_step_index
        count = len(self._rule_steps)

        if step.kind == "delay":
            self._wait_total = step.value
            self._wait_until = now + step.value
            self._wait_remaining = step.value
            self.phase = Phase.WAITING
            self._events.append(
                {
                    "event": "delay_step",
                    "index": index,
                    "count": count,
                    "seconds": step.value,
                }
            )
            self.message = (
                f"Camera rule step {index + 1}/{count}: waiting "
                f"{step.value:.1f} s."
            )
            return

        self._turn_step_deg = step.value
        self._turn_target = wrap_angle(
            self.pose_yaw + math.radians(step.value)
        )
        rate = max(0.05, float(self.controller.max_angular))
        self._turn_deadline = now + max(
            5.0, abs(math.radians(step.value)) / rate * 1.5 + 3.0
        )
        self.phase = Phase.TURNING
        self._events.append(
            {
                "event": "turn_step",
                "index": index,
                "count": count,
                "turn_deg": step.value,
            }
        )
        self.message = (
            f"Camera rule step {index + 1}/{count}: rotating "
            f"{step.value:+.0f} deg."
        )

    def _tick_turn(self, now: float) -> Tuple[float, float]:
        """Rotate in place toward the current step's target yaw."""
        if not self.pose_ok or self._turn_target is None:
            self.phase = Phase.PAUSED
            self.message = "Paused: robot pose is unavailable while rotating."
            return 0.0, 0.0
        error = ang_diff(self._turn_target, self.pose_yaw)
        if abs(error) <= math.radians(1.0):
            return self._finish_rule_step(now)
        if now >= self._turn_deadline:
            self._finish_rule_step(now, timed_out=True)
            return 0.0, 0.0
        angular = _clamp(
            2.0 * error,
            -self.controller.max_angular,
            self.controller.max_angular,
        )
        return 0.0, float(angular)

    def _tick_wait(self, now: float) -> Tuple[float, float]:
        """Wait out a delay step; zero velocity until it elapses."""
        if now + 1e-9 >= self._wait_until:
            return self._finish_rule_step(now)
        self._wait_remaining = max(0.0, self._wait_until - now)
        return 0.0, 0.0

    def _finish_rule_step(
        self, now: float, timed_out: bool = False
    ) -> Tuple[float, float]:
        """End one step; chain the next one or return to the mission."""
        index = self._rule_step_index
        count = len(self._rule_steps)
        step = self._rule_steps[index]
        event: Dict[str, object] = {
            "event": (
                "turn_step_done" if step.kind == "turn" else "delay_step_done"
            ),
            "index": index,
            "timed_out": timed_out,
        }
        if step.kind == "turn":
            event["turn_deg"] = step.value
        else:
            event["seconds"] = step.value
        self._events.append(event)

        if not timed_out and index + 1 < count:
            self._rule_step_index = index + 1
            self._start_rule_step(now)
            return 0.0, 0.0

        steps = list(self._rule_steps)
        self._rule_steps = []
        self._rule_step_index = 0
        self._turn_step_deg = 0.0
        self._turn_target = None
        self._turn_deadline = 0.0
        self._wait_total = 0.0
        self._wait_until = 0.0
        self._wait_remaining = 0.0
        self._events.append(
            {
                "event": "rule_done",
                "steps": [
                    {"kind": item.kind, "value": item.value}
                    for item in steps
                ],
                "timed_out": timed_out,
            }
        )
        self._advance_after_stop(now)
        if timed_out:
            self.message = (
                "Camera rule stopped at the rotation timeout. Check the robot."
            )
        return 0.0, 0.0

    def pause(
        self, reason: str = "Paused by operator.", now: Optional[float] = None
    ) -> Tuple[bool, str]:
        with self._lock:
            now = time.monotonic() if now is None else float(now)
            if self.phase == Phase.DWELL:
                self._dwell_remaining = max(0.0, self._dwell_until - now)
                self._pause_was_dwell = True
                self.phase = Phase.PAUSED
                self.message = reason
                return True, reason
            if self.phase != Phase.DRIVING:
                return False, "Robot is not driving."
            self._pause_was_dwell = False
            self.phase = Phase.PAUSED
            self.message = reason
            return True, reason

    def resume(self, now: Optional[float] = None) -> Tuple[bool, str]:
        with self._lock:
            if self.phase != Phase.PAUSED:
                return False, "Robot is not paused."
            now = time.monotonic() if now is None else float(now)
            if self._pause_was_dwell:
                self._pause_was_dwell = False
                self.phase = Phase.DWELL
                self._dwell_until = now + max(0.0, self._dwell_remaining)
                self._last_tick = now
                self.message = (
                    f"Resumed dwell at waypoint {self.mission_index + 1}/"
                    f"{len(self.waypoints)}."
                )
                return True, self.message
            if self._mission_mode and self.waypoints:
                ok, _ = self._start_leg(now)
                if not ok:
                    return False, self.message
                self.message = (
                    f"Resumed. Driving to waypoint {self.mission_index + 1}/"
                    f"{len(self.waypoints)}."
                )
                return True, self.message
            if self.goal is None:
                return False, "No goal to resume."
            ok, message, path, length, clearance, _, _, _ = self._plan_to(self.goal)
            if not ok:
                self.phase = Phase.ERROR
                self.message = f"Resume replan failed: {message}"
                return False, self.message
            self.path = path
            self.path_length = length
            self.path_min_clearance = clearance
            self.snapped_goal = path[-1]
            self.phase = Phase.DRIVING
            self.message = "Resumed. Driving to the goal."
            self.failed_replans = 0
            self._distance_threshold = self.controller.distance_lo
            self._last_tick = now
            self._next_replan = now + self.controller.replan_period
            self._last_progress_time = now
            self._best_remaining = self._remaining_distance()
            return True, self.message

    def pause_resume(self, now: Optional[float] = None) -> Tuple[bool, str]:
        with self._lock:
            if self.phase in (Phase.DRIVING, Phase.DWELL):
                return self.pause(now=now)
            if self.phase == Phase.PAUSED:
                return self.resume(now)
            return False, "Nothing to pause or resume."

    def cancel(self) -> Tuple[bool, str]:
        with self._lock:
            self._reset_mission_run()
            self.phase = Phase.IDLE
            self.message = "Stopped. No velocity commands are being sent."
            self.path = []
            self.goal = None
            self.snapped_goal = None
            self.path_length = 0.0
            self.mission_length = 0.0
            self.path_min_clearance = 0.0
            self.trail = []
            self._manual = (0.0, 0.0)
            self._distance_threshold = self.controller.distance_lo
            self._next_replan = 0.0
            return True, self.message

    def jog(self, linear: float, angular: float) -> Tuple[bool, str]:
        with self._lock:
            if self.phase in (
                Phase.DRIVING,
                Phase.DWELL,
                Phase.TURNING,
                Phase.WAITING,
            ):
                return False, "Stop the approved path before manual jogging."
            linear = _clamp(float(linear), -self.controller.max_linear, self.controller.max_linear)
            angular = _clamp(float(angular), -self.controller.max_angular, self.controller.max_angular)
            if abs(linear) < 1e-9 and abs(angular) < 1e-9:
                if self.phase == Phase.MANUAL:
                    self.phase = Phase.IDLE
                    self.message = "Manual jog stopped."
                self._manual = (0.0, 0.0)
                return True, self.message
            if self.phase != Phase.MANUAL:
                self._reset_mission_run()
                self.phase = Phase.MANUAL
                self.path = []
                self.goal = None
                self.snapped_goal = None
                self.message = "Manual jog active. Release the key/button to stop."
            self._manual = (linear, angular)
            return True, self.message

    def _remaining_distance(self) -> float:
        if not self.path:
            return 0.0
        x, y = self.pose
        best_index = 0
        best_distance = math.inf
        for index, point in enumerate(self.path):
            distance = math.hypot(point[0] - x, point[1] - y)
            if distance < best_distance:
                best_distance = distance
                best_index = index
        remaining = best_distance
        for first, second in zip(self.path[best_index:], self.path[best_index + 1:]):
            remaining += math.hypot(second[0] - first[0], second[1] - first[1])
        return remaining

    def tick(self, now: Optional[float] = None) -> Tuple[float, float]:
        """Return ``(linear, angular)`` for this 20 Hz control tick."""
        with self._lock:
            now = time.monotonic() if now is None else float(now)
            if self.phase == Phase.MANUAL:
                return self._manual
            if self.phase == Phase.DWELL:
                if now + 1e-9 >= self._dwell_until:
                    return self._leave_dwell(now)
                return 0.0, 0.0
            if self.phase == Phase.TURNING:
                return self._tick_turn(now)
            if self.phase == Phase.WAITING:
                return self._tick_wait(now)
            if self.phase != Phase.DRIVING:
                return 0.0, 0.0

            dt = _clamp(now - self._last_tick, 0.0, 0.20) if self._last_tick else 0.0
            self._last_tick = now
            self.elapsed += dt

            if not self.pose_ok or not self.path or self.goal is None:
                return 0.0, 0.0

            # -- safety guard against the static map -------------------------
            if (
                self.controller.collision_guard > 0.0
                and self.snapped_goal is not None
                and math.hypot(
                    self.snapped_goal[0] - self.pose[0],
                    self.snapped_goal[1] - self.pose[1],
                )
                > self.controller.collision_guard_exclude
            ):
                clearance = self.occupancy.clearance_at(*self.pose)
                if clearance < self.controller.collision_guard:
                    self.phase = Phase.PAUSED
                    self.message = (
                        f"Safety pause: static-map clearance {clearance:.2f} m is "
                        f"below the {self.controller.collision_guard:.2f} m guard."
                    )
                    return 0.0, 0.0

            # -- periodic replanning ----------------------------------------
            if now + 1e-9 >= self._next_replan:
                ok, message, path, length, clearance, _, _, _ = self._plan_to(self.goal)
                self.replans += 1
                if ok:
                    self.path = path
                    self.path_length = length
                    self.path_min_clearance = clearance
                    self.snapped_goal = path[-1]
                    self.failed_replans = 0
                    if (
                        self._mission_mode
                        and self.mission_index < len(self.mission_leg_lengths)
                    ):
                        self.mission_leg_lengths[self.mission_index] = length
                else:
                    self.failed_replans += 1
                    if self.failed_replans >= self.controller.max_replan_failures:
                        self.phase = Phase.PAUSED
                        self.message = f"Paused: replanning keeps failing ({message})."
                        return 0.0, 0.0
                self._next_replan = now + self.controller.replan_period

            # -- pure-pursuit controller (same maths as controller.py) ------
            point, at_final = lookahead_point(
                self.path, self.pose[0], self.pose[1], self.controller.lookahead
            )
            delta_x = point[0] - self.pose[0]
            delta_y = point[1] - self.pose[1]
            distance = math.hypot(delta_x, delta_y)
            desired_yaw = self.goal_yaw if at_final else 0.0

            if distance > self._distance_threshold:
                self._distance_threshold = self.controller.distance_lo
                heading_error = ang_diff(math.atan2(delta_y, delta_x), self.pose_yaw)
                angular = _clamp(
                    0.5 * heading_error,
                    -self.controller.max_angular,
                    self.controller.max_angular,
                )
                linear = _clamp(distance, -self.controller.max_linear, self.controller.max_linear)
                if abs(heading_error) > math.radians(self.controller.angle_threshold_deg):
                    linear = 0.0
            else:
                self._distance_threshold = self.controller.distance_hi
                angular = _clamp(
                    ang_diff(desired_yaw, self.pose_yaw),
                    -self.controller.max_angular,
                    self.controller.max_angular,
                )
                linear = 0.0

            # -- arrival -----------------------------------------------------
            if self.snapped_goal is not None:
                goal_distance = math.hypot(
                    self.snapped_goal[0] - self.pose[0],
                    self.snapped_goal[1] - self.pose[1],
                )
                yaw_error = abs(ang_diff(self.goal_yaw, self.pose_yaw))
                if (
                    goal_distance <= self.controller.arrival_tolerance
                    and yaw_error <= math.radians(self.controller.final_angle_tolerance_deg)
                ):
                    if self._mission_mode and self.waypoints:
                        return self._reach_waypoint(now)
                    self.phase = Phase.ARRIVED
                    self.message = (
                        f"Arrived within {goal_distance * 100:.1f} cm and "
                        f"{math.degrees(yaw_error):.1f} deg. Robot stopped."
                    )
                    return 0.0, 0.0

            # -- progress / stuck watchdog ----------------------------------
            self.driven += abs(linear) * dt
            remaining = self._remaining_distance()
            if remaining < self._best_remaining - 0.03:
                self._best_remaining = remaining
                self._last_progress_time = now
            if (
                self.controller.stuck_timeout > 0.0
                and now - self._last_progress_time > self.controller.stuck_timeout
            ):
                self.phase = Phase.PAUSED
                self.message = (
                    "Paused: no progress for "
                    f"{self.controller.stuck_timeout:.0f} s. Check the robot."
                )
                return 0.0, 0.0

            if not self.trail or math.hypot(
                self.pose[0] - self.trail[-1][0], self.pose[1] - self.trail[-1][1]
            ) > 0.03:
                self.trail.append(self.pose)
                if len(self.trail) > 5000:
                    del self.trail[:2500]

            return float(linear), float(angular)

    # -- parameters ----------------------------------------------------------

    def apply_params(
        self,
        planner: PlannerParams,
        controller: ControllerParams,
    ) -> Tuple[bool, str]:
        with self._lock:
            if self.phase in (
                Phase.DRIVING,
                Phase.DWELL,
                Phase.TURNING,
                Phase.WAITING,
                Phase.PAUSED,
                Phase.MANUAL,
            ):
                return False, "Stop the robot before applying new parameters."
            planner = planner.sanitized()
            controller = controller.sanitized()
            old_radius = self.planner.planning_radius
            self.planner = planner
            self.controller = controller
            try:
                self._rebuild_map()
            except Exception as error:  # pragma: no cover - corrupt map file
                return False, f"Could not rebuild the map: {error}"
            self.map_version += 1
            self._reset_mission_run()
            self.phase = Phase.IDLE
            self.path = []
            self.goal = None
            self.snapped_goal = None
            self.path_length = 0.0
            self.mission_length = 0.0
            self.path_min_clearance = 0.0
            self.trail = []
            self._distance_threshold = controller.distance_lo
            self.message = (
                f"Parameters applied. Planning clearance "
                f"{old_radius:.2f} -> {planner.planning_radius:.2f} m. "
                "Preview the mission again before approving."
            )
            return True, self.message

    # -- snapshots -----------------------------------------------------------

    def _mission_remaining(self) -> float:
        remaining = self._remaining_distance()
        if self.mission_index + 1 < len(self.mission_leg_lengths):
            remaining += sum(self.mission_leg_lengths[self.mission_index + 1 :])
        return remaining

    def snapshot(self, now: Optional[float] = None) -> Dict[str, object]:
        with self._lock:
            now = time.monotonic() if now is None else float(now)
            remaining = (
                self._remaining_distance()
                if self.phase in (Phase.DRIVING, Phase.DWELL)
                else 0.0
            )
            mission_remaining = (
                self._mission_remaining() if self._mission_mode else remaining
            )
            dwell_remaining = (
                max(0.0, self._dwell_until - now)
                if self.phase == Phase.DWELL
                else 0.0
            )
            return {
                "phase": self.phase.value,
                "message": self.message,
                "pose": (self.pose[0], self.pose[1], self.pose_yaw),
                "pose_ok": self.pose_ok,
                "goal": self.goal,
                "goal_yaw": self.goal_yaw,
                "snapped_goal": self.snapped_goal,
                "path": list(self.path),
                "trail": list(self.trail),
                "path_length": self.path_length,
                "mission_length": self.mission_length,
                "remaining": remaining,
                "min_clearance": self.path_min_clearance,
                "replans": self.replans,
                "failed_replans": self.failed_replans,
                "elapsed": self.elapsed,
                "driven": self.driven,
                "plan_ms": self.plan_ms,
                "plan_expanded": self.plan_expanded,
                "start_shift": self.start_shift,
                "goal_shift": self.goal_shift,
                "planning_radius": self.planner.planning_radius,
                "robot_radius": self.planner.robot_radius,
                "map_version": self.map_version,
                "mode": self.mode,
                "execution_enabled": self.execution_enabled,
                "waypoints": [
                    {
                        "x": waypoint.x,
                        "y": waypoint.y,
                        "yaw": waypoint.yaw,
                        "dwell": waypoint.dwell,
                        "action": waypoint.action,
                        "label": waypoint.label,
                    }
                    for waypoint in self.waypoints
                ],
                "mission_index": self.mission_index,
                "mission_count": len(self.waypoints),
                "mission_legs": list(self.mission_leg_lengths),
                "mission_total_length": self.mission_total_length,
                "mission_dwell_total": self.mission_dwell_total,
                "mission_remaining": mission_remaining,
                "mission_path": list(self.mission_preview_path),
                "mission_mode": self._mission_mode,
                "dwell_remaining": dwell_remaining,
                "dwell_total": self._dwell_total,
                "detection": (
                    {
                        "id": self._detection[0],
                        "name": self._detection[1],
                        "age": max(0.0, now - self._detection[2]),
                        "fresh": (
                            self._detection[0] >= 0
                            and now - self._detection[2]
                            <= self.detection_timeout
                        ),
                    }
                    if self._detection is not None
                    else None
                ),
                "rule_count": len(self.rules),
                "last_rule": (
                    {
                        "detect": self.last_rule.detect,
                        "steps": [
                            {"kind": step.kind, "value": step.value}
                            for step in self.last_rule.steps
                        ],
                    }
                    if self.last_rule is not None
                    else None
                ),
                "rule_step": (
                    self._rule_step_index + 1
                    if self.phase in (Phase.TURNING, Phase.WAITING)
                    else 0
                ),
                "rule_steps": len(self._rule_steps),
                "wait_remaining": (
                    self._wait_remaining
                    if self.phase == Phase.WAITING
                    else 0.0
                ),
                "turn_remaining": (
                    ang_diff(self._turn_target, self.pose_yaw)
                    if self.phase == Phase.TURNING
                    and self._turn_target is not None
                    else 0.0
                ),
            }

    def pop_events(self) -> List[Dict[str, object]]:
        """Drain arrival/dwell events for the ROS bridge to publish."""
        with self._lock:
            events = self._events
            self._events = []
            return events

    def map_snapshot(self) -> Dict[str, object]:
        with self._lock:
            return {
                "width": self.occupancy.width,
                "height": self.occupancy.height,
                "resolution": self.occupancy.resolution,
                "origin_x": self.occupancy.origin_x,
                "origin_y": self.occupancy.origin_y,
                "occ": bytes(self.occupancy.occ),
                "allowed": bytes(self.occupancy.hard_allowed),
                "version": self.map_version,
                "yaml": self.map_yaml,
            }

    # -- coordinates ---------------------------------------------------------

    def world_to_cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        with self._lock:
            return self.occupancy.world_to_cell(x, y)

    def cell_to_world(self, cx: int, cy: int) -> Point:
        with self._lock:
            return self.occupancy.cell_to_world(cx, cy)

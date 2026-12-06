#!/usr/bin/env python3
"""Dependency-free A* path planning on ROS-style occupancy maps.

This module intentionally imports nothing outside the Python standard library
so it can be unit-tested offline against the saved SLAM maps in this
repository, and then used unchanged by the ROS 2 node in ``planner.py``.

Map conventions match ``nav2_map_server``:

* cell ``(0, 0)`` is the top-left pixel of the PGM image;
* ``world_x = origin_x + (cell_x + 0.5) * resolution``;
* ``world_y = origin_y + (height - cell_y - 0.5) * resolution``;
* a PGM pixel becomes ``p = (255 - value) / 255`` (or ``value / 255`` when
  ``negate`` is set). ``p > occupied_thresh`` is occupied, ``p < free_thresh``
  is free, everything else is unknown.

The planner uses:

* a hard clearance constraint (``robot_radius``) so the robot never plans
  through a gap it cannot physically fit through;
* a soft clearance cost that keeps the path away from walls when there is
  room, while still allowing narrow doorways;
* 8-connected A* with an octile heuristic and no corner cutting;
* greedy line-of-sight smoothing for a shorter, controller-friendly path;
* geodesic farthest-point detection to find "all ends" of a maze, plus a
  nearest-neighbour + 2-opt tour through them.

Usage (offline, no ROS required)::

    python3 astar.py --map ../../map_walls.yaml --start 0,0 --goal 1.5,2.5
    python3 astar.py --map ../../map_walls.yaml --start 0,0 --tour --svg tour.svg
"""

from __future__ import annotations

import argparse
import array
import heapq
import json
import math
import os
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

OCCUPIED = 100
FREE = 0
UNKNOWN = -1

INF = float("inf")
SQRT2 = math.sqrt(2.0)

# (dx, dy, step length in cells)
NEIGHBOURS = (
    (-1, 0, 1.0),
    (1, 0, 1.0),
    (0, -1, 1.0),
    (0, 1, 1.0),
    (-1, -1, SQRT2),
    (-1, 1, SQRT2),
    (1, -1, SQRT2),
    (1, 1, SQRT2),
)

Point = Tuple[float, float]


# ---------------------------------------------------------------------------
# Small geometry helpers
# ---------------------------------------------------------------------------


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Return ``(x, y, z, w)`` for a planar rotation about z."""
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Return the yaw of a quaternion. Only z/w are used, as in the repo."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def ang_diff(goal_angle: float, initial_angle: float) -> float:
    """Shortest signed angular difference in ``[-pi, pi)``."""
    diff = float(goal_angle) - float(initial_angle)
    return (diff + math.pi) % (2.0 * math.pi) - math.pi


def euclid(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def densify_path(points: Sequence[Point], spacing: float) -> List[Point]:
    """Insert intermediate waypoints so no segment is longer than ``spacing``.

    The lookahead controller in ``tasks/controller.py`` picks the first path
    point more than ``LOOKAHEAD_DISTANCE`` (0.15 m) away. With only a handful of
    smoothed A* vertices it can aim around a corner and clip it. Publishing a
    denser polyline makes the lookahead land on the path itself and keeps the
    robot much closer to the collision-free plan.

    The first and last points are preserved exactly.
    """
    if not points:
        return []
    spacing = max(1e-3, float(spacing))
    dense: List[Point] = [points[0]]
    for start, end in zip(points, points[1:]):
        distance = euclid(start, end)
        if distance <= spacing:
            if euclid(dense[-1], end) > 1e-9:
                dense.append(end)
            continue
        count = int(math.ceil(distance / spacing))
        for step in range(1, count + 1):
            if step == count:
                point = end
            else:
                t = step / count
                point = (
                    start[0] + (end[0] - start[0]) * t,
                    start[1] + (end[1] - start[1]) * t,
                )
            if euclid(dense[-1], point) > 1e-9:
                dense.append(point)
    return dense


# ---------------------------------------------------------------------------
# Map IO
# ---------------------------------------------------------------------------


def parse_map_yaml(path: str) -> Dict[str, object]:
    """Parse the handful of keys ``nav2_map_server`` needs from a map YAML.

    ``PyYAML`` is deliberately not required: map YAML files are flat key/value
    documents, so a small parser keeps the module dependency-free.
    """
    meta: Dict[str, object] = {
        "image": None,
        "resolution": 0.05,
        "origin": [0.0, 0.0, 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
        "mode": "trinary",
    }

    with open(path, "r", encoding="utf-8") as handle:
        for raw in handle:
            line = raw.split("#", 1)[0].strip()
            if not line or ":" not in line:
                continue
            key, value = line.split(":", 1)
            key = key.strip()
            value = value.strip()
            if not value:
                continue
            if key == "image":
                meta["image"] = value.strip("'\"")
            elif key == "resolution":
                meta["resolution"] = float(value)
            elif key == "origin":
                parts = [float(part) for part in value.strip("[]").split(",") if part.strip()]
                parts += [0.0] * (3 - len(parts))
                meta["origin"] = parts[:3]
            elif key == "negate":
                meta["negate"] = int(float(value))
            elif key in ("occupied_thresh", "free_thresh"):
                meta[key] = float(value)
            elif key == "mode":
                meta["mode"] = value.strip("'\"")

    if not meta["image"]:
        raise ValueError(f"{path}: map YAML has no 'image' entry")

    image = str(meta["image"])
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(path)), image)
    meta["image"] = image
    return meta


def read_pgm(path: str) -> Tuple[int, int, bytes]:
    """Read a binary/ASCII PGM (P5/P2) into 8-bit pixel values."""
    with open(path, "rb") as handle:
        data = handle.read()

    magic = data[:2]
    if magic not in (b"P5", b"P2"):
        raise ValueError(f"{path}: only PGM P5/P2 images are supported")

    index = 2
    tokens: List[int] = []
    while len(tokens) < 3:
        while index < len(data) and data[index:index + 1].isspace():
            index += 1
        if index >= len(data):
            raise ValueError(f"{path}: truncated PGM header")
        if data[index:index + 1] == b"#":
            while index < len(data) and data[index:index + 1] not in (b"\n", b"\r"):
                index += 1
            continue
        start = index
        while index < len(data) and not data[index:index + 1].isspace():
            index += 1
        tokens.append(int(data[start:index]))

    width, height, maxval = tokens

    if magic == b"P2":
        values: List[int] = []
        while len(values) < width * height:
            while index < len(data) and data[index:index + 1].isspace():
                index += 1
            if index >= len(data):
                raise ValueError(f"{path}: truncated PGM raster")
            if data[index:index + 1] == b"#":
                while index < len(data) and data[index:index + 1] not in (b"\n", b"\r"):
                    index += 1
                continue
            start = index
            while index < len(data) and not data[index:index + 1].isspace():
                index += 1
            values.append(int(data[start:index]))
        return width, height, bytes(min(value, 255) for value in values)

    # Binary raster: exactly one whitespace character follows the maxval.
    if data[index:index + 2] == b"\r\n":
        index += 2
    else:
        index += 1

    count = width * height
    if maxval < 256:
        raster = data[index:index + count]
        if len(raster) != count:
            raise ValueError(f"{path}: truncated PGM raster")
        return width, height, raster

    raster = data[index:index + count * 2]
    if len(raster) != count * 2:
        raise ValueError(f"{path}: truncated 16-bit PGM raster")
    values = [(raster[2 * i] << 8) | raster[2 * i + 1] for i in range(count)]
    return width, height, bytes(min(value, 255) for value in values)


# ---------------------------------------------------------------------------
# Distance transform used for clearance and soft costs
# ---------------------------------------------------------------------------


def _edt_1d(f: Sequence[float], n: int) -> List[float]:
    """Exact 1-D squared Euclidean distance transform (Felzenszwalb)."""
    d = [0.0] * n
    v = [0] * n
    z = [0.0] * (n + 1)
    k = 0
    v[0] = 0
    z[0] = -INF
    z[1] = INF
    for q in range(1, n):
        s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        while s <= z[k]:
            k -= 1
            s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k])
        k += 1
        v[k] = q
        z[k] = s
        z[k + 1] = INF
    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        d[q] = (q - v[k]) * (q - v[k]) + f[v[k]]
    return d


def distance_transform(lethal: bytearray, width: int, height: int) -> List[float]:
    """Squared distance (in cells) from every cell to the nearest lethal cell."""
    large = 1e12
    f = [0.0 if lethal[index] else large for index in range(width * height)]

    for y in range(height):
        base = y * width
        f[base:base + width] = _edt_1d(f[base:base + width], width)

    column = [0.0] * height
    for x in range(width):
        for y in range(height):
            column[y] = f[y * width + x]
        transformed = _edt_1d(column, height)
        for y in range(height):
            f[y * width + x] = transformed[y]

    return f


def _sliding_max(values: Sequence[float], n: int, radius: int) -> List[float]:
    """Centered sliding-window maximum in O(n) using a monotonic deque."""
    out = [0.0] * n
    if n == 0:
        return out
    dq: deque = deque()
    nxt = 0
    radius = max(0, radius)
    for i in range(n):
        high = min(n, i + radius + 1)
        while nxt < high:
            while dq and values[dq[-1]] <= values[nxt]:
                dq.pop()
            dq.append(nxt)
            nxt += 1
        while dq and dq[0] < i - radius:
            dq.popleft()
        out[i] = values[dq[0]]
    return out


def _max_filter_2d(values: Sequence[float], width: int, height: int, radius: int) -> List[float]:
    """Square-window maximum filter (separable horizontal then vertical)."""
    rows = [0.0] * (width * height)
    for y in range(height):
        base = y * width
        rows[base:base + width] = _sliding_max(values[base:base + width], width, radius)

    out = [0.0] * (width * height)
    column = [0.0] * height
    for x in range(width):
        for y in range(height):
            column[y] = rows[y * width + x]
        filtered = _sliding_max(column, height, radius)
        for y in range(height):
            out[y * width + x] = filtered[y]
    return out


# ---------------------------------------------------------------------------
# Results
# ---------------------------------------------------------------------------


@dataclass
class PlanResult:
    """Outcome of a single start -> goal A* query."""

    reached: bool
    path: List[Point] = field(default_factory=list)
    length_m: float = 0.0
    expanded: int = 0
    elapsed_s: float = 0.0
    start_cell: Optional[Tuple[int, int]] = None
    goal_cell: Optional[Tuple[int, int]] = None
    start_shift_m: float = 0.0
    goal_shift_m: float = 0.0
    message: str = ""
    raw_cells: List[Tuple[int, int]] = field(default_factory=list)


@dataclass
class TourResult:
    """Outcome of planning a tour through every detected end of the map."""

    ends: List[Point] = field(default_factory=list)
    order: List[Point] = field(default_factory=list)
    legs: List[PlanResult] = field(default_factory=list)
    path: List[Point] = field(default_factory=list)
    length_m: float = 0.0
    failed: List[Tuple[Point, str]] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Occupancy map
# ---------------------------------------------------------------------------


class OccupancyMap:
    """A trinary occupancy grid with clearance, cost and connectivity data."""

    def __init__(
        self,
        yaml_path: str,
        *,
        robot_radius: float = 0.10,
        preferred_clearance: float = 0.25,
        cost_weight: float = 3.0,
        unknown_is_obstacle: bool = True,
    ) -> None:
        meta = parse_map_yaml(yaml_path)
        width, height, pixels = read_pgm(str(meta["image"]))

        self.yaml_path = os.path.abspath(yaml_path)
        self.width = width
        self.height = height
        self.resolution = float(meta["resolution"])
        origin = list(meta["origin"])  # type: ignore[arg-type]
        self.origin_x = float(origin[0])
        self.origin_y = float(origin[1])
        self.negate = int(meta["negate"])
        self.occupied_thresh = float(meta["occupied_thresh"])
        self.free_thresh = float(meta["free_thresh"])
        self.mode = str(meta["mode"])

        self.robot_radius = float(robot_radius)
        self.preferred_clearance = float(preferred_clearance)
        self.cost_weight = float(cost_weight)
        self.unknown_is_obstacle = bool(unknown_is_obstacle)

        self.occ = array.array("b", bytes(width * height))
        for index, value in enumerate(pixels):
            if self.negate:
                probability = value / 255.0
            else:
                probability = (255.0 - value) / 255.0
            if probability > self.occupied_thresh:
                self.occ[index] = OCCUPIED
            elif probability < self.free_thresh:
                self.occ[index] = FREE
            else:
                self.occ[index] = UNKNOWN

        self.lethal = bytearray(width * height)
        self.hard_allowed = bytearray(width * height)
        self.cost: List[float] = [1.0] * (width * height)
        self.clearance: List[float] = [0.0] * (width * height)
        self._build()

    # -- construction helpers ------------------------------------------------

    def _build(self) -> None:
        for index, value in enumerate(self.occ):
            if value == OCCUPIED or (value == UNKNOWN and self.unknown_is_obstacle):
                self.lethal[index] = 1

        squared = distance_transform(self.lethal, self.width, self.height)
        wall_pixels = sum(self.lethal)
        free_pixels = len(self.occ) - wall_pixels

        for index, d2 in enumerate(squared):
            clearance = math.sqrt(d2) * self.resolution
            self.clearance[index] = clearance
            if clearance + 1e-9 >= self.robot_radius and not self.lethal[index]:
                self.hard_allowed[index] = 1
            if clearance >= self.preferred_clearance:
                self.cost[index] = 1.0
            else:
                ratio = (self.preferred_clearance - clearance) / self.preferred_clearance
                self.cost[index] = 1.0 + self.cost_weight * ratio * ratio

        self.free_cells = free_pixels
        self.lethal_cells = wall_pixels
        self.allowed_cells = sum(self.hard_allowed)

    @classmethod
    def from_ascii(
        cls,
        rows: Sequence[str],
        *,
        resolution: float = 1.0,
        origin: Point = (0.0, 0.0),
        robot_radius: float = 0.0,
        preferred_clearance: float = 0.0,
        cost_weight: float = 0.0,
    ) -> "OccupancyMap":
        """Build a map from rows of ``.`` (free), ``#`` (wall), ``?`` (unknown).

        Mainly useful for unit tests.
        """
        obj = cls.__new__(cls)
        obj.yaml_path = "<ascii>"
        obj.height = len(rows)
        obj.width = max((len(row) for row in rows), default=0)
        obj.resolution = float(resolution)
        obj.origin_x, obj.origin_y = float(origin[0]), float(origin[1])
        obj.negate = 0
        obj.occupied_thresh = 0.65
        obj.free_thresh = 0.196
        obj.mode = "trinary"
        obj.robot_radius = float(robot_radius)
        obj.preferred_clearance = float(preferred_clearance)
        obj.cost_weight = float(cost_weight)
        obj.unknown_is_obstacle = True
        obj.occ = array.array("b", [0]) * (obj.width * obj.height)
        for y, row in enumerate(rows):
            for x, char in enumerate(row):
                if char == "#":
                    obj.occ[y * obj.width + x] = OCCUPIED
                elif char in "?u":
                    obj.occ[y * obj.width + x] = UNKNOWN
                else:
                    obj.occ[y * obj.width + x] = FREE
        obj.lethal = bytearray(obj.width * obj.height)
        obj.hard_allowed = bytearray(obj.width * obj.height)
        obj.cost = [1.0] * (obj.width * obj.height)
        obj.clearance = [0.0] * (obj.width * obj.height)
        obj._build()
        return obj

    # -- coordinates ---------------------------------------------------------

    def world_to_cell(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        """Return ``(cell_x, cell_y)`` containing world ``(x, y)``, or None."""
        cx = int(math.floor((x - self.origin_x) / self.resolution))
        cy = self.height - 1 - int(math.floor((y - self.origin_y) / self.resolution))
        if 0 <= cx < self.width and 0 <= cy < self.height:
            return cx, cy
        return None

    def cell_to_world(self, cx: int, cy: int) -> Point:
        """Return the world coordinates of the center of cell ``(cx, cy)``."""
        x = self.origin_x + (cx + 0.5) * self.resolution
        y = self.origin_y + (self.height - cy - 0.5) * self.resolution
        return x, y

    # -- inspection ----------------------------------------------------------

    def describe(self) -> str:
        return (
            f"{self.width}x{self.height} cells @ {self.resolution:.3f} m/px, "
            f"origin ({self.origin_x:.3f}, {self.origin_y:.3f}), "
            f"free={self.free_cells}, walls={self.lethal_cells}, "
            f"hard-allowed={self.allowed_cells}"
        )

    def is_free(self, x: float, y: float) -> bool:
        cell = self.world_to_cell(x, y)
        return cell is not None and self.occ[cell[1] * self.width + cell[0]] == FREE

    def clearance_at(self, x: float, y: float) -> float:
        cell = self.world_to_cell(x, y)
        if cell is None:
            return 0.0
        return self.clearance[cell[1] * self.width + cell[0]]

    # -- planning internals --------------------------------------------------

    def _snap(
        self,
        point: Point,
        allowed: bytearray,
        max_distance: float,
    ) -> Tuple[Optional[Tuple[int, int]], float]:
        """Find the nearest allowed cell within ``max_distance`` metres."""
        width = self.width
        cell = self.world_to_cell(point[0], point[1])
        if cell is None:
            return None, 0.0
        if allowed[cell[1] * width + cell[0]]:
            return cell, 0.0

        max_radius = int(math.ceil(max(0.0, max_distance) / self.resolution))
        best: Optional[Tuple[int, int]] = None
        best_sq = INF
        radius = 1
        while radius <= max_radius:
            for dx in range(-radius, radius + 1):
                for dy in (-radius, radius) if radius else (0,):
                    cx = cell[0] + dx
                    cy = cell[1] + dy
                    if not (0 <= cx < self.width and 0 <= cy < self.height):
                        continue
                    if not allowed[cy * width + cx]:
                        continue
                    sq = dx * dx + dy * dy
                    if sq < best_sq:
                        best_sq = sq
                        best = (cx, cy)
            if radius > 1:
                for dy in range(-radius + 1, radius):
                    for dx in (-radius, radius):
                        cx = cell[0] + dx
                        cy = cell[1] + dy
                        if not (0 <= cx < self.width and 0 <= cy < self.height):
                            continue
                        if not allowed[cy * width + cx]:
                            continue
                        sq = dx * dx + dy * dy
                        if sq < best_sq:
                            best_sq = sq
                            best = (cx, cy)
            if best is not None and radius > math.sqrt(best_sq):
                break
            radius += 1

        if best is None:
            return None, 0.0
        return best, math.sqrt(best_sq) * self.resolution

    def _relax_around(self, allow: bytearray, point: Point, radius: float) -> None:
        """Allow free cells near ``point`` even if their clearance is low.

        This lets the robot start next to a wall and reach a goal that sits
        close to an object, without opening up the rest of the map.
        """
        cell = self.world_to_cell(point[0], point[1])
        if cell is None:
            return
        index = cell[1] * self.width + cell[0]
        # Never relax around a lethal endpoint: a goal inside a wall must fail
        # rather than quietly snapping to the far side of it.
        if self.lethal[index]:
            return
        radius_cells = int(math.ceil(max(0.0, radius) / self.resolution))
        x0 = max(0, cell[0] - radius_cells)
        x1 = min(self.width - 1, cell[0] + radius_cells)
        y0 = max(0, cell[1] - radius_cells)
        y1 = min(self.height - 1, cell[1] + radius_cells)
        width = self.width
        for cy in range(y0, y1 + 1):
            base = cy * width
            for cx in range(x0, x1 + 1):
                index = base + cx
                if self.occ[index] == FREE:
                    allow[index] = 1
                elif self.occ[index] == UNKNOWN and not self.unknown_is_obstacle:
                    allow[index] = 1

    def _segment_clear(self, allow: bytearray, a: Point, b: Point) -> bool:
        """True if the straight segment ``a -> b`` stays on allowed cells.

        Uses an Amanatides-Woo grid traversal (supercover line), so every cell
        the segment touches is checked. When the segment passes exactly through
        a grid corner, both orthogonal cells must be allowed as well; this is
        what stops the smoother from cutting through a wall corner.
        """
        width = self.width
        height = self.height
        resolution = self.resolution

        x0 = (a[0] - self.origin_x) / resolution
        y0 = height - (a[1] - self.origin_y) / resolution
        x1 = (b[0] - self.origin_x) / resolution
        y1 = height - (b[1] - self.origin_y) / resolution

        cx = int(math.floor(x0))
        cy = int(math.floor(y0))
        end_x = int(math.floor(x1))
        end_y = int(math.floor(y1))

        if not (0 <= cx < width and 0 <= cy < height):
            return False
        if not allow[cy * width + cx]:
            return False
        if cx == end_x and cy == end_y:
            return True

        dx = x1 - x0
        dy = y1 - y0
        step_x = 1 if dx > 0 else (-1 if dx < 0 else 0)
        step_y = 1 if dy > 0 else (-1 if dy < 0 else 0)

        if dx != 0:
            t_max_x = ((cx + 1 - x0) / dx) if dx > 0 else ((cx - x0) / dx)
            t_delta_x = abs(1.0 / dx)
        else:
            t_max_x = INF
            t_delta_x = INF
        if dy != 0:
            t_max_y = ((cy + 1 - y0) / dy) if dy > 0 else ((cy - y0) / dy)
            t_delta_y = abs(1.0 / dy)
        else:
            t_max_y = INF
            t_delta_y = INF

        guard = 0
        guard_limit = 2 * (width + height) + 8
        while cx != end_x or cy != end_y:
            guard += 1
            if guard > guard_limit:
                return False

            if t_max_x < t_max_y - 1e-12:
                cx += step_x
                t_max_x += t_delta_x
            elif t_max_y < t_max_x - 1e-12:
                cy += step_y
                t_max_y += t_delta_y
            else:
                # Exact corner crossing: both side cells must be allowed.
                side_x = 0 <= cx + step_x < width and allow[cy * width + cx + step_x]
                side_y = 0 <= cy + step_y < height and allow[(cy + step_y) * width + cx]
                if not side_x or not side_y:
                    return False
                cx += step_x
                cy += step_y
                t_max_x += t_delta_x
                t_max_y += t_delta_y

            if not (0 <= cx < width and 0 <= cy < height):
                return False
            if not allow[cy * width + cx]:
                return False

        return True

    def _octile(self, cx: int, cy: int, gx: int, gy: int) -> float:
        dx = abs(cx - gx)
        dy = abs(cy - gy)
        return (dx + dy) + (SQRT2 - 2.0) * min(dx, dy)

    # -- A* ------------------------------------------------------------------

    def plan(
        self,
        start: Point,
        goal: Point,
        *,
        smooth: bool = True,
        relax_radius: float = 0.10,
        max_start_snap: float = 0.25,
        max_goal_snap: float = 0.04,
        max_expansions: int = 400_000,
    ) -> PlanResult:
        """Plan an A* path from ``start`` to ``goal`` in the map frame.

        ``relax_radius`` lets the first and last ``relax_radius`` metres of the
        path use free-but-tight cells, which is needed when the robot or the
        goal is close to a wall. Everywhere else the hard clearance
        (``robot_radius``) is enforced.
        """
        began = time.perf_counter()
        width = self.width
        height = self.height

        allow = bytearray(self.hard_allowed)
        self._relax_around(allow, start, relax_radius)
        self._relax_around(allow, goal, relax_radius)

        start_cell, start_shift = self._snap(start, allow, max_start_snap)
        if start_cell is None:
            return PlanResult(
                reached=False,
                elapsed_s=time.perf_counter() - began,
                message="start is not on a traversable cell",
            )
        goal_cell, goal_shift = self._snap(goal, allow, max_goal_snap)
        if goal_cell is None:
            return PlanResult(
                reached=False,
                elapsed_s=time.perf_counter() - began,
                start_cell=start_cell,
                start_shift_m=start_shift,
                message="goal is not on a traversable cell",
            )

        start_index = start_cell[1] * width + start_cell[0]
        goal_index = goal_cell[1] * width + goal_cell[0]

        if start_index == goal_index:
            return PlanResult(
                reached=True,
                path=[start],
                start_cell=start_cell,
                goal_cell=goal_cell,
                start_shift_m=start_shift,
                goal_shift_m=goal_shift,
                elapsed_s=time.perf_counter() - began,
                message="start and goal are in the same cell",
            )

        total = width * height
        g_score = [INF] * total
        came_from = [-1] * total
        closed = bytearray(total)
        g_score[start_index] = 0.0

        start_x, start_y = start_cell
        goal_x, goal_y = goal_cell
        open_heap: List[Tuple[float, float, int]] = [
            (self._octile(start_x, start_y, goal_x, goal_y), 0.0, start_index)
        ]
        expanded = 0
        found = False

        while open_heap:
            _, neg_g, node = heapq.heappop(open_heap)
            if closed[node]:
                continue
            if node == goal_index:
                found = True
                break
            closed[node] = 1
            expanded += 1
            if expanded > max_expansions:
                return PlanResult(
                    reached=False,
                    expanded=expanded,
                    elapsed_s=time.perf_counter() - began,
                    start_cell=start_cell,
                    goal_cell=goal_cell,
                    start_shift_m=start_shift,
                    goal_shift_m=goal_shift,
                    message=f"expansion limit ({max_expansions}) reached",
                )

            cx = node % width
            cy = node // width
            base_g = g_score[node]

            for dx, dy, step in NEIGHBOURS:
                nx = cx + dx
                ny = cy + dy
                if not (0 <= nx < width and 0 <= ny < height):
                    continue
                neighbour = ny * width + nx
                if not allow[neighbour] or closed[neighbour]:
                    continue
                # No corner cutting: both orthogonal cells must be allowed.
                if dx and dy and not (allow[cy * width + nx] and allow[ny * width + cx]):
                    continue
                tentative = base_g + step * self.cost[neighbour]
                if tentative < g_score[neighbour]:
                    g_score[neighbour] = tentative
                    came_from[neighbour] = node
                    estimate = tentative + self._octile(nx, ny, goal_x, goal_y)
                    heapq.heappush(open_heap, (estimate, -tentative, neighbour))

        if not found:
            return PlanResult(
                reached=False,
                expanded=expanded,
                elapsed_s=time.perf_counter() - began,
                start_cell=start_cell,
                goal_cell=goal_cell,
                start_shift_m=start_shift,
                goal_shift_m=goal_shift,
                message="goal is unreachable",
            )

        cells: List[Tuple[int, int]] = []
        node = goal_index
        while node != -1:
            cells.append((node % width, node // width))
            if node == start_index:
                break
            node = came_from[node]
        cells.reverse()

        points = [self.cell_to_world(cx, cy) for cx, cy in cells]
        if smooth and len(points) > 2:
            points = self._smooth(allow, points)

        # Prefer the exact requested coordinates at both ends so that the
        # behavior state machine's 5 cm arrival check succeeds.
        if len(points) == 1:
            points = [start]
        else:
            if len(points) == 2 or self._segment_clear(allow, start, points[1]):
                points[0] = start
            if len(points) == 2 or self._segment_clear(allow, points[-2], goal):
                points[-1] = goal

        length = sum(euclid(points[i], points[i + 1]) for i in range(len(points) - 1))
        return PlanResult(
            reached=True,
            path=points,
            length_m=length,
            expanded=expanded,
            elapsed_s=time.perf_counter() - began,
            start_cell=start_cell,
            goal_cell=goal_cell,
            start_shift_m=start_shift,
            goal_shift_m=goal_shift,
            message="reached",
            raw_cells=cells,
        )

    def _smooth(self, allow: bytearray, points: List[Point]) -> List[Point]:
        """Greedy line-of-sight shortcutting of a grid path."""
        smoothed = [points[0]]
        index = 0
        count = len(points)
        while index < count - 1:
            best = index + 1
            candidate = index + 2
            while candidate < count and self._segment_clear(allow, points[index], points[candidate]):
                best = candidate
                candidate += 1
            smoothed.append(points[best])
            index = best
        return smoothed

    # -- ends of the map -----------------------------------------------------

    def find_ends(
        self,
        start: Point,
        *,
        separation: float = 0.55,
        min_geodesic: float = 0.40,
        max_ends: int = 12,
    ) -> List[Point]:
        """Return the reachable extremities ("ends") of the map.

        A breadth-first geodesic distance field is computed from ``start`` over
        the hard-clearance cells. Cells that are the maximum of their
        neighbourhood (a square window of ``separation`` metres) are the ends
        of corridors, alcoves and rooms. A greedy non-maximum suppression pass
        keeps the list spread out, and results are ordered by distance from
        ``start``.
        """
        width = self.width
        height = self.height
        start_cell, _ = self._snap(start, self.hard_allowed, 0.5)
        if start_cell is None:
            return []

        total = width * height
        dist = [-1] * total
        start_index = start_cell[1] * width + start_cell[0]
        dist[start_index] = 0
        queue = deque([start_index])
        while queue:
            node = queue.popleft()
            cx = node % width
            cy = node // width
            next_distance = dist[node] + 1
            for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                nx = cx + dx
                ny = cy + dy
                if 0 <= nx < width and 0 <= ny < height:
                    neighbour = ny * width + nx
                    if dist[neighbour] == -1 and self.hard_allowed[neighbour]:
                        dist[neighbour] = next_distance
                        queue.append(neighbour)

        # Unreachable cells must not win the max filter, or every dead end
        # next to a wall would be rejected.
        field = [float(value) if value >= 0 else -1.0 for value in dist]
        radius = max(1, int(round(separation / self.resolution)))
        local_max = _max_filter_2d(field, width, height, radius)

        candidates: List[Tuple[int, int]] = []
        for index, value in enumerate(dist):
            if value <= 0:
                continue
            if value * self.resolution < min_geodesic:
                continue
            if field[index] >= local_max[index] - 1e-9:
                candidates.append((value, index))

        candidates.sort(reverse=True)
        ends: List[Point] = []
        for _, index in candidates:
            point = self.cell_to_world(index % width, index // width)
            if all(euclid(point, other) >= separation for other in ends):
                ends.append(point)
                if len(ends) >= max_ends:
                    break
        return ends

    # -- tour ----------------------------------------------------------------

    def plan_tour(
        self,
        start: Point,
        ends: Optional[Sequence[Point]] = None,
        *,
        separation: float = 0.55,
        min_geodesic: float = 0.40,
        max_ends: int = 12,
        **plan_kwargs: object,
    ) -> TourResult:
        """Plan a path that visits every end of the map, starting at ``start``."""
        if ends is None:
            ends = self.find_ends(
                start,
                separation=separation,
                min_geodesic=min_geodesic,
                max_ends=max_ends,
            )
        ends = list(ends)
        if not ends:
            return TourResult()

        order = _order_points(start, ends)
        legs: List[PlanResult] = []
        failed: List[Tuple[Point, str]] = []
        path: List[Point] = [start]
        total = 0.0
        current = start

        for target in order:
            result = self.plan(current, target, **plan_kwargs)  # type: ignore[arg-type]
            legs.append(result)
            if not result.reached:
                failed.append((target, result.message))
                continue
            for point in result.path:
                if euclid(point, path[-1]) > 1e-9:
                    path.append(point)
            total += result.length_m
            current = target

        return TourResult(
            ends=list(ends),
            order=order,
            legs=legs,
            path=path,
            length_m=total,
            failed=failed,
        )

    # -- visualisation -------------------------------------------------------

    def to_occupancy_grid(self) -> List[int]:
        """Return ``nav_msgs/OccupancyGrid``-style data (row-major, 0..100)."""
        data: List[int] = []
        for index, value in enumerate(self.occ):
            if value == OCCUPIED:
                data.append(100)
            elif value == UNKNOWN:
                data.append(-1)
            else:
                clearance = self.clearance[index]
                if clearance >= self.preferred_clearance:
                    data.append(0)
                else:
                    ratio = (self.preferred_clearance - clearance) / self.preferred_clearance
                    data.append(min(99, int(round(99.0 * ratio))))
        return data

    def render_svg(
        self,
        path: str,
        *,
        paths: Optional[Sequence[Sequence[Point]]] = None,
        ends: Optional[Sequence[Point]] = None,
        start: Optional[Point] = None,
        goal: Optional[Point] = None,
        scale: int = 4,
    ) -> None:
        """Write a self-contained SVG preview of the map, path(s) and ends."""
        width = self.width
        height = self.height
        pixel_w = width * scale
        pixel_h = height * scale
        lines: List[str] = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{pixel_w}" height="{pixel_h}" '
            f'viewBox="0 0 {pixel_w} {pixel_h}">',
            '<rect width="100%" height="100%" fill="#cfcfcf"/>',
        ]

        def colour(index: int) -> str:
            value = self.occ[index]
            if value == OCCUPIED:
                return "#1a1a1a"
            if value == UNKNOWN:
                return "#cfcfcf"
            if self.hard_allowed[index]:
                return "#ffffff"
            return "#ffc9c9"

        for row in range(height):
            base = row * width
            column = 0
            while column < width:
                index = base + column
                fill = colour(index)
                end = column
                while end + 1 < width and colour(base + end + 1) == fill:
                    end += 1
                lines.append(
                    f'<rect x="{column * scale}" y="{row * scale}" '
                    f'width="{(end - column + 1) * scale}" height="{scale}" fill="{fill}"/>'
                )
                column = end + 1

        def to_pixels(point: Point) -> Tuple[float, float]:
            px = (point[0] - self.origin_x) / self.resolution * scale
            py = (height - 0.5 - (point[1] - self.origin_y) / self.resolution) * scale
            return px, py

        for segment in paths or ():
            if len(segment) < 2:
                continue
            points = " ".join(f"{px:.2f},{py:.2f}" for px, py in (to_pixels(p) for p in segment))
            lines.append(
                f'<polyline points="{points}" fill="none" stroke="#1f6feb" '
                f'stroke-width="{max(1.5, scale * 0.5):.1f}" stroke-linejoin="round" '
                f'stroke-linecap="round"/>'
            )

        if ends:
            for number, point in enumerate(ends):
                px, py = to_pixels(point)
                lines.append(f'<circle cx="{px:.2f}" cy="{py:.2f}" r="{scale * 1.6:.1f}" '
                             f'fill="#ff8c00" stroke="#7a3d00" stroke-width="1"/>')
                lines.append(
                    f'<text x="{px + scale * 2.2:.2f}" y="{py - scale * 2.0:.2f}" '
                    f'font-family="sans-serif" font-size="{scale * 3.2:.1f}" '
                    f'fill="#7a3d00">{number}</text>'
                )

        if start is not None:
            px, py = to_pixels(start)
            lines.append(f'<circle cx="{px:.2f}" cy="{py:.2f}" r="{scale * 1.8:.1f}" '
                         f'fill="#2da44e" stroke="#1a5c2a" stroke-width="1"/>')
        if goal is not None:
            px, py = to_pixels(goal)
            lines.append(f'<rect x="{px - scale * 1.6:.2f}" y="{py - scale * 1.6:.2f}" '
                         f'width="{scale * 3.2:.1f}" height="{scale * 3.2:.1f}" '
                         f'fill="#8250df" stroke="#4c2889" stroke-width="1"/>')

        lines.append("</svg>")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write("\n".join(lines))


def _order_points(start: Point, points: Sequence[Point]) -> List[Point]:
    """Order ``points`` with nearest-neighbour followed by 2-opt."""
    remaining = list(points)
    route: List[Point] = []
    current = start
    while remaining:
        nearest = min(range(len(remaining)), key=lambda i: euclid(current, remaining[i]))
        current = remaining.pop(nearest)
        route.append(current)

    def route_length(candidate: Sequence[Point]) -> float:
        total = 0.0
        previous = start
        for point in candidate:
            total += euclid(previous, point)
            previous = point
        return total

    best = route_length(route)
    improved = True
    while improved:
        improved = False
        for i in range(0, len(route) - 1):
            for j in range(i + 1, len(route)):
                candidate = route[:i] + list(reversed(route[i:j + 1])) + route[j + 1:]
                length = route_length(candidate)
                if length < best - 1e-9:
                    route = candidate
                    best = length
                    improved = True
                    break
            if improved:
                break
    return route


# ---------------------------------------------------------------------------
# Command line interface
# ---------------------------------------------------------------------------


def _parse_point(text: str) -> Point:
    parts = text.replace("(", "").replace(")", "").split(",")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("expected X,Y")
    return float(parts[0]), float(parts[1])


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--map", required=True, help="path to the map YAML file")
    parser.add_argument("--start", type=_parse_point, default=(0.0, 0.0), help="start pose X,Y (default 0,0)")
    parser.add_argument("--goal", type=_parse_point, help="goal pose X,Y")
    parser.add_argument("--ends", action="store_true", help="print all ends of the map")
    parser.add_argument("--tour", action="store_true", help="plan a tour through all ends")
    parser.add_argument("--svg", help="write an SVG preview to this path")
    parser.add_argument("--json", action="store_true", help="emit machine-readable JSON")
    parser.add_argument("--clearance", type=float, default=0.12, help="planning clearance in metres (physical radius plus tracking margin)")
    parser.add_argument("--preferred", type=float, default=0.25, help="preferred clearance in metres")
    parser.add_argument("--cost-weight", type=float, default=3.0, help="soft wall-avoidance weight")
    parser.add_argument("--separation", type=float, default=0.55, help="minimum distance between map ends")
    parser.add_argument("--min-geodesic", type=float, default=0.40, help="ignore ends closer than this along corridors")
    parser.add_argument("--max-ends", type=int, default=12)
    parser.add_argument("--no-smooth", action="store_true", help="disable line-of-sight smoothing")
    args = parser.parse_args(argv)

    occupancy = OccupancyMap(
        args.map,
        robot_radius=args.clearance,
        preferred_clearance=args.preferred,
        cost_weight=args.cost_weight,
    )

    summary: Dict[str, object] = {
        "map": occupancy.yaml_path,
        "width": occupancy.width,
        "height": occupancy.height,
        "resolution": occupancy.resolution,
        "origin": [occupancy.origin_x, occupancy.origin_y],
        "free_cells": occupancy.free_cells,
        "lethal_cells": occupancy.lethal_cells,
        "allowed_cells": occupancy.allowed_cells,
        "start": list(args.start),
    }

    if not args.json:
        print(f"Map: {occupancy.describe()}")

    ends = occupancy.find_ends(
        args.start,
        separation=args.separation,
        min_geodesic=args.min_geodesic,
        max_ends=args.max_ends,
    ) if (args.ends or args.tour or not args.goal) else []

    if args.ends or (not args.goal and not args.tour):
        summary["ends"] = [list(point) for point in ends]
        if not args.json:
            print(f"Ends of the map ({len(ends)}):")
            for number, point in enumerate(ends):
                print(f"  [{number}] ({point[0]:.3f}, {point[1]:.3f})")

    svg_paths: List[List[Point]] = []

    if args.goal is not None:
        result = occupancy.plan(args.start, args.goal, smooth=not args.no_smooth)
        summary["plan"] = {
            "reached": result.reached,
            "message": result.message,
            "length_m": result.length_m,
            "expanded": result.expanded,
            "elapsed_ms": result.elapsed_s * 1000.0,
            "goal_shift_m": result.goal_shift_m,
            "path": [list(point) for point in result.path],
        }
        if result.reached:
            svg_paths.append(result.path)
        if not args.json:
            print(
                f"Plan {args.start} -> {args.goal}: reached={result.reached} "
                f"({result.message}), length={result.length_m:.2f} m, "
                f"nodes={len(result.path)}, expanded={result.expanded}, "
                f"{result.elapsed_s * 1000.0:.1f} ms"
            )

    if args.tour:
        tour = occupancy.plan_tour(
            args.start,
            ends=ends,
            separation=args.separation,
            min_geodesic=args.min_geodesic,
            max_ends=args.max_ends,
            smooth=not args.no_smooth,
        )
        summary["tour"] = {
            "order": [list(point) for point in tour.order],
            "length_m": tour.length_m,
            "failed": [[list(point), message] for point, message in tour.failed],
            "legs": [
                {
                    "reached": leg.reached,
                    "message": leg.message,
                    "length_m": leg.length_m,
                    "path": [list(point) for point in leg.path],
                }
                for leg in tour.legs
            ],
        }
        if tour.path:
            svg_paths.append(tour.path)
        if not args.json:
            print(f"Tour through {len(tour.order)} ends: length={tour.length_m:.2f} m, "
                  f"failed={len(tour.failed)}")
            for number, point in enumerate(tour.order):
                print(f"  {number}: ({point[0]:.3f}, {point[1]:.3f})")

    if args.svg:
        occupancy.render_svg(
            args.svg,
            paths=svg_paths,
            ends=ends if (args.ends or args.tour) else None,
            start=args.start,
            goal=args.goal,
        )
        if not args.json:
            print(f"Wrote {args.svg}")

    if args.json:
        print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Closed-loop 2-D simulation of the tour on the saved SLAM map.

This is not Gazebo: it integrates the same kinematic controller as
``tasks/controller.py`` (0.05 s steps, 0.15 m lookahead, 0.22 m/s and
1.0 rad/s limits) and replans with the same A* core every 0.5 s, exactly like
``behavior.py`` + ``planner.py`` + ``controller.py`` running together.

It is useful for checking that the planned route is actually drivable before
putting the robot on the floor:

    python3 tools/simulate_tour.py --sheet /tmp/tour.png --gif /tmp/tour.gif

Rendering needs Pillow; the simulation itself only needs the standard library.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src", "tb3_yolo_pc", "scripts"))

from astar import OccupancyMap, ang_diff, densify_path  # noqa: E402

try:  # optional, only used for --sheet/--gif
    from PIL import Image, ImageDraw, ImageFont
except ImportError:  # pragma: no cover
    Image = None
    ImageDraw = None
    ImageFont = None


Point = Tuple[float, float]


@dataclass
class SimState:
    t: float
    x: float
    y: float
    yaw: float
    leg: int
    target: Point
    path: List[Point]
    clearance: float
    driven: float


@dataclass
class LegReport:
    index: int
    target: Point
    arrived: bool
    seconds: float
    driven: float
    final_distance: float
    final_yaw_error_deg: float
    replans: int
    failed_replans: int


@dataclass
class SimResult:
    states: List[SimState]
    legs: List[LegReport]
    ends: List[Point]
    tour_length: float
    total_time: float
    total_driven: float
    replans: int
    failed_replans: int
    wall_samples: int
    min_clearance: float
    min_clearance_mid: float
    min_clearance_mid_at: Optional[Tuple[float, Point]]


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def lookahead(
    path: Sequence[Point], x: float, y: float, lookahead_distance: float
) -> Tuple[Point, bool]:
    """Return ``(point, is_final_point)`` exactly like controller.py."""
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


def simulate(
    occupancy: OccupancyMap,
    ends: Sequence[Point],
    *,
    start: Point = (0.0, 0.0),
    dt: float = 0.05,
    plan_period: float = 0.5,
    lookahead_distance: float = 0.15,
    path_spacing: float = 0.05,
    relax_radius: float = 0.06,
    max_goal_snap: float = 0.04,
    max_time: float = 300.0,
) -> SimResult:
    """Drive ``start`` -> every end, replanning while moving."""
    # Same limits and thresholds as tasks/controller.py.
    max_linear = 0.22
    max_angular = 1.0
    angle_threshold = math.radians(15.0)
    distance_lo = 0.02
    distance_hi = 0.05
    final_angle_threshold = math.radians(2.0)

    x, y = start
    yaw = 0.0
    distance_threshold = distance_lo
    t = 0.0
    driven = 0.0
    replans = 0
    failed_replans = 0
    wall_samples = 0
    min_clearance = math.inf
    min_clearance_mid = math.inf
    min_clearance_mid_at: Optional[Tuple[float, Point]] = None

    states: List[SimState] = []
    legs: List[LegReport] = []

    for leg_index, target in enumerate(ends):
        goal_yaw = 0.0
        result = occupancy.plan(
            (x, y),
            target,
            relax_radius=relax_radius,
            max_goal_snap=max_goal_snap,
        )
        replans += 1
        if not result.reached:
            failed_replans += 1
            legs.append(
                LegReport(
                    index=leg_index,
                    target=target,
                    arrived=False,
                    seconds=0.0,
                    driven=0.0,
                    final_distance=math.hypot(target[0] - x, target[1] - y),
                    final_yaw_error_deg=math.degrees(ang_diff(goal_yaw, yaw)),
                    replans=replans,
                    failed_replans=failed_replans,
                )
            )
            break

        path = densify_path(result.path, path_spacing)
        next_plan = t + plan_period
        leg_start_time = t
        leg_start_distance = driven
        leg_steps = 0

        while True:
            if t + 1e-9 >= next_plan:
                replanned = occupancy.plan(
                    (x, y),
                    target,
                    relax_radius=relax_radius,
                    max_goal_snap=max_goal_snap,
                )
                replans += 1
                if replanned.reached:
                    path = densify_path(replanned.path, path_spacing)
                else:
                    failed_replans += 1
                next_plan += plan_period

            (look_x, look_y), at_final = lookahead(path, x, y, lookahead_distance)
            delta_x = look_x - x
            delta_y = look_y - y
            distance = math.hypot(delta_x, delta_y)

            if distance > distance_threshold:
                distance_threshold = distance_lo
                angular = clamp(0.5 * ang_diff(math.atan2(delta_y, delta_x), yaw), -max_angular, max_angular)
                linear = clamp(1.0 * distance, -max_linear, max_linear)
                if abs(ang_diff(math.atan2(delta_y, delta_x), yaw)) > angle_threshold:
                    linear = 0.0
            else:
                distance_threshold = distance_hi
                angular = clamp(1.0 * ang_diff(goal_yaw, yaw), -max_angular, max_angular)
                linear = 0.0

            x += linear * math.cos(yaw) * dt
            y += linear * math.sin(yaw) * dt
            yaw += angular * dt
            t += dt
            driven += abs(linear) * dt
            leg_steps += 1

            cell = occupancy.world_to_cell(x, y)
            if cell is None:
                clearance = 0.0
                wall_samples += 1
            else:
                index = cell[1] * occupancy.width + cell[0]
                clearance = occupancy.clearance[index]
                if occupancy.occ[index] != 0:
                    wall_samples += 1

            min_clearance = min(min_clearance, clearance)
            from_start = math.hypot(x - start[0], y - start[1])
            to_target = math.hypot(target[0] - x, target[1] - y)
            if (
                from_start > 0.20
                and to_target > 0.20
                and clearance < min_clearance_mid
            ):
                min_clearance_mid = clearance
                min_clearance_mid_at = (t, (x, y))

            states.append(
                SimState(
                    t=t,
                    x=x,
                    y=y,
                    yaw=yaw,
                    leg=leg_index,
                    target=target,
                    path=path,
                    clearance=clearance,
                    driven=driven,
                )
            )

            final_distance = math.hypot(target[0] - x, target[1] - y)
            final_yaw_error = abs(ang_diff(goal_yaw, yaw))
            arrived = (
                final_distance <= distance_hi
                and final_yaw_error <= final_angle_threshold
            )
            if arrived or t >= max_time or leg_steps > int(max_time / dt):
                legs.append(
                    LegReport(
                        index=leg_index,
                        target=target,
                        arrived=arrived,
                        seconds=t - leg_start_time,
                        driven=driven - leg_start_distance,
                        final_distance=final_distance,
                        final_yaw_error_deg=math.degrees(final_yaw_error),
                        replans=replans,
                        failed_replans=failed_replans,
                    )
                )
                break

        if t >= max_time:
            break

    return SimResult(
        states=states,
        legs=legs,
        ends=list(ends),
        tour_length=0.0,
        total_time=t,
        total_driven=driven,
        replans=replans,
        failed_replans=failed_replans,
        wall_samples=wall_samples,
        min_clearance=min_clearance,
        min_clearance_mid=min_clearance_mid,
        min_clearance_mid_at=min_clearance_mid_at,
    )


# ---------------------------------------------------------------------------
# Rendering (optional, Pillow)
# ---------------------------------------------------------------------------


def _require_pillow() -> None:
    if Image is None:
        raise SystemExit(
            "Pillow is required for --sheet/--gif. Install it with:\n"
            "  python3 -m pip install --user --break-system-packages pillow\n"
            "or run with --no-render."
        )


def _font(size: int):
    for path in (
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
    ):
        if os.path.isfile(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def _world_to_pixel(occupancy: OccupancyMap, point: Point, scale: int) -> Point:
    return (
        (point[0] - occupancy.origin_x) / occupancy.resolution * scale,
        (occupancy.height - (point[1] - occupancy.origin_y) / occupancy.resolution)
        * scale,
    )


def _base_image(occupancy: OccupancyMap, scale: int):
    image = Image.new("RGB", (occupancy.width, occupancy.height))
    pixels = []
    for value, allowed in zip(occupancy.occ, occupancy.hard_allowed):
        if value == 100:
            pixels.append((26, 26, 26))
        elif value == -1:
            pixels.append((205, 205, 205))
        elif allowed:
            pixels.append((255, 255, 255))
        else:
            pixels.append((255, 205, 205))
    image.putdata(pixels)
    return image.resize(
        (occupancy.width * scale, occupancy.height * scale),
        Image.Resampling.NEAREST,
    )


def _draw_frame(
    occupancy: OccupancyMap,
    base,
    state: SimState,
    trail: Sequence[SimState],
    ends: Sequence[Point],
    full_path: Sequence[Point],
    *,
    scale: int,
    robot_radius: float,
    index: int,
    total: int,
):
    image = base.copy()
    draw = ImageDraw.Draw(image)
    font = _font(14)
    small = _font(12)

    if len(full_path) > 1:
        draw.line(
            [_world_to_pixel(occupancy, p, scale) for p in full_path],
            fill=(160, 190, 235),
            width=2,
            joint="curve",
        )

    if len(state.path) > 1:
        draw.line(
            [_world_to_pixel(occupancy, p, scale) for p in state.path],
            fill=(30, 90, 220),
            width=3,
            joint="curve",
        )

    if len(trail) > 1:
        draw.line(
            [_world_to_pixel(occupancy, (s.x, s.y), scale) for s in trail],
            fill=(0, 150, 120),
            width=3,
            joint="curve",
        )

    for end_index, end in enumerate(ends):
        ex, ey = _world_to_pixel(occupancy, end, scale)
        radius = 6
        draw.ellipse(
            [ex - radius, ey - radius, ex + radius, ey + radius],
            fill=(255, 150, 0),
            outline=(120, 60, 0),
        )
        draw.text((ex + 8, ey - 8), str(end_index), fill=(120, 60, 0), font=small)

    tx, ty = _world_to_pixel(occupancy, state.target, scale)
    radius = 9
    draw.ellipse(
        [tx - radius, ty - radius, tx + radius, ty + radius],
        outline=(120, 40, 200),
        width=3,
    )

    rx, ry = _world_to_pixel(occupancy, (state.x, state.y), scale)
    radius = max(3, int(round(robot_radius / occupancy.resolution * scale)))
    safe = state.clearance >= robot_radius - 1e-9
    body = (230, 110, 20) if safe else (210, 30, 30)
    draw.ellipse(
        [rx - radius, ry - radius, rx + radius, ry + radius],
        fill=body,
        outline=(80, 30, 0),
        width=2,
    )
    heading = radius + 10
    draw.line(
        [
            (rx, ry),
            (
                rx + heading * math.cos(state.yaw),
                ry - heading * math.sin(state.yaw),
            ),
        ],
        fill=(40, 20, 0),
        width=3,
    )

    box = [6, 6, 250, 82]
    draw.rectangle(box, fill=(15, 15, 15))
    draw.text(
        (12, 10),
        f"t={state.t:5.1f}s  leg {state.leg + 1}/{len(ends)}  frame {index}/{total}",
        fill=(255, 255, 255),
        font=font,
    )
    draw.text(
        (12, 30),
        f"clearance {state.clearance:0.3f} m   driven {state.driven:0.2f} m",
        fill=(220, 220, 220),
        font=small,
    )
    draw.text(
        (12, 47),
        f"goal ({state.target[0]:0.2f}, {state.target[1]:0.2f})",
        fill=(220, 220, 220),
        font=small,
    )
    draw.text(
        (12, 64),
        "green = safe, red = inside clearance limit",
        fill=(170, 220, 170),
        font=small,
    )
    return image


def _sample_states(states: Sequence[SimState], count: int) -> List[SimState]:
    if len(states) <= count:
        return list(states)
    step = (len(states) - 1) / (count - 1)
    return [states[int(round(i * step))] for i in range(count)]


def render_sheet(
    occupancy: OccupancyMap,
    result: SimResult,
    full_path: Sequence[Point],
    path: str,
    *,
    robot_radius: float,
    scale: int = 2,
    columns: int = 4,
    rows: int = 3,
) -> None:
    _require_pillow()
    frames = _sample_states(result.states, columns * rows)
    base = _base_image(occupancy, scale)
    rendered = [
        _draw_frame(
            occupancy,
            base,
            state,
            result.states[: result.states.index(state) + 1],
            result.ends,
            full_path,
            scale=scale,
            robot_radius=robot_radius,
            index=i + 1,
            total=len(frames),
        )
        for i, state in enumerate(frames)
    ]

    panel_w, panel_h = rendered[0].size
    margin, gap, header = 14, 8, 46
    sheet = Image.new(
        "RGB",
        (
            margin * 2 + columns * panel_w + (columns - 1) * gap,
            margin * 2 + header + rows * panel_h + (rows - 1) * gap,
        ),
        (245, 245, 245),
    )
    draw = ImageDraw.Draw(sheet)
    draw.text(
        (margin, 12),
        "TurtleBot3 A* tour - closed-loop simulation on map_walls.pgm",
        fill=(20, 20, 20),
        font=_font(24),
    )
    for i, image in enumerate(rendered):
        col, row = i % columns, i // columns
        x = margin + col * (panel_w + gap)
        y = margin + header + row * (panel_h + gap)
        sheet.paste(image, (x, y))
    sheet.save(path)


def render_gif(
    occupancy: OccupancyMap,
    result: SimResult,
    full_path: Sequence[Point],
    path: str,
    *,
    robot_radius: float,
    scale: int = 2,
    step: float = 0.4,
    fps: int = 20,
) -> None:
    _require_pillow()
    if not result.states:
        return
    selected: List[SimState] = []
    next_time = 0.0
    for state in result.states:
        if state.t + 1e-9 >= next_time:
            selected.append(state)
            next_time += step
    if selected[-1] is not result.states[-1]:
        selected.append(result.states[-1])

    base = _base_image(occupancy, scale)
    frames = []
    for i, state in enumerate(selected):
        frame = _draw_frame(
            occupancy,
            base,
            state,
            result.states[: result.states.index(state) + 1],
            result.ends,
            full_path,
            scale=scale,
            robot_radius=robot_radius,
            index=i + 1,
            total=len(selected),
        )
        frames.append(frame.convert("P", palette=Image.Palette.ADAPTIVE, colors=64))
    frames[0].save(
        path,
        save_all=True,
        append_images=frames[1:],
        duration=max(20, int(1000 / fps)),
        loop=0,
        optimize=True,
        disposal=2,
    )


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def parse_point(value: str) -> Point:
    parts = value.replace(";", ",").split(",")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("expected X,Y")
    return float(parts[0]), float(parts[1])


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", default=os.path.join(ROOT, "map_walls.yaml"))
    parser.add_argument("--start", type=parse_point, default=(0.0, 0.0))
    parser.add_argument("--clearance", type=float, default=0.10, help="physical robot radius")
    parser.add_argument("--safety-margin", type=float, default=0.02)
    parser.add_argument("--relax-radius", type=float, default=0.06)
    parser.add_argument("--path-spacing", type=float, default=0.05)
    parser.add_argument("--dt", type=float, default=0.05)
    parser.add_argument("--plan-period", type=float, default=0.5)
    parser.add_argument("--lookahead", type=float, default=0.15)
    parser.add_argument("--separation", type=float, default=0.55)
    parser.add_argument("--min-geodesic", type=float, default=0.40)
    parser.add_argument("--max-ends", type=int, default=12)
    parser.add_argument("--max-time", type=float, default=300.0)
    parser.add_argument("--sheet", default="")
    parser.add_argument("--gif", default="")
    parser.add_argument("--scale", type=int, default=2)
    parser.add_argument("--gif-step", type=float, default=0.4)
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--no-render", action="store_true")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)

    planning_radius = args.clearance + max(0.0, args.safety_margin)
    occupancy = OccupancyMap(args.map, robot_radius=planning_radius)
    ends = occupancy.find_ends(
        args.start,
        separation=args.separation,
        min_geodesic=args.min_geodesic,
        max_ends=args.max_ends,
    )
    tour = occupancy.plan_tour(
        args.start,
        ends=ends,
        separation=args.separation,
        min_geodesic=args.min_geodesic,
        max_ends=args.max_ends,
        relax_radius=args.relax_radius,
    )

    result = simulate(
        occupancy,
        tour.order,
        start=args.start,
        dt=args.dt,
        plan_period=args.plan_period,
        lookahead_distance=args.lookahead,
        path_spacing=args.path_spacing,
        relax_radius=args.relax_radius,
        max_time=args.max_time,
    )
    result.tour_length = tour.length_m

    summary = {
        "map": args.map,
        "planning_clearance": planning_radius,
        "ends": [list(point) for point in tour.order],
        "tour_length_m": tour.length_m,
        "sim_time_s": result.total_time,
        "driven_m": result.total_driven,
        "replans": result.replans,
        "failed_replans": result.failed_replans,
        "wall_or_unknown_samples": result.wall_samples,
        "min_clearance_m": result.min_clearance,
        "min_clearance_mid_route_m": result.min_clearance_mid,
        "min_clearance_mid_route_at": (
            list(result.min_clearance_mid_at[1])
            if result.min_clearance_mid_at
            else None
        ),
        "legs": [
            {
                "index": leg.index,
                "target": list(leg.target),
                "arrived": leg.arrived,
                "seconds": leg.seconds,
                "driven_m": leg.driven,
                "final_distance_m": leg.final_distance,
                "final_yaw_error_deg": leg.final_yaw_error_deg,
                "failed_replans": leg.failed_replans,
            }
            for leg in result.legs
        ],
    }

    if args.json:
        print(json.dumps(summary, indent=2))
    else:
        print(f"Map: {args.map}")
        print(
            f"Planning clearance {planning_radius:.3f} m "
            f"(robot {args.clearance:.3f} + margin {args.safety_margin:.3f})"
        )
        print(
            "Ends: " + ", ".join(f"({x:.3f}, {y:.3f})" for x, y in tour.order)
        )
        print(f"Planned tour length: {tour.length_m:.2f} m")
        for leg in result.legs:
            print(
                f"  leg {leg.index}: end=({leg.target[0]:.2f},{leg.target[1]:.2f}) "
                f"arrived={leg.arrived} time={leg.seconds:.1f}s "
                f"driven={leg.driven:.2f}m "
                f"final_dist={leg.final_distance:.3f}m "
                f"yaw_err={leg.final_yaw_error_deg:.1f}deg"
            )
        print(
            f"Simulated {result.total_time:.1f}s, drove {result.total_driven:.2f}m, "
            f"{result.replans} plans ({result.failed_replans} failed)"
        )
        print(
            f"Min clearance: {result.min_clearance:.3f}m overall, "
            f"{result.min_clearance_mid:.3f}m away from start/goal"
        )
        if result.min_clearance_mid_at:
            point = result.min_clearance_mid_at[1]
            print(
                f"  tightest mid-route point: ({point[0]:.3f}, {point[1]:.3f}) "
                f"at t={result.min_clearance_mid_at[0]:.1f}s"
            )
        print(f"Wall/unknown samples: {result.wall_samples}")

    if not args.no_render and (args.sheet or args.gif):
        full_path = densify_path(tour.path, args.path_spacing)
        if args.sheet:
            render_sheet(
                occupancy,
                result,
                full_path,
                args.sheet,
                robot_radius=args.clearance,
                scale=args.scale,
            )
            print(f"Wrote contact sheet {args.sheet}")
        if args.gif:
            render_gif(
                occupancy,
                result,
                full_path,
                args.gif,
                robot_radius=args.clearance,
                scale=args.scale,
                step=args.gif_step,
                fps=args.fps,
            )
            print(f"Wrote animation {args.gif}")

    return 0 if all(leg.arrived for leg in result.legs) else 1


if __name__ == "__main__":
    raise SystemExit(main())

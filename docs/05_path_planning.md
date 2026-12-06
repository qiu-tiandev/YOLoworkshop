5&emsp;Path Planning with A*
==============

***2026 TurtleBot3 YOLO Workshop***

*A dependency-free A\* planner that moves the robot between the workshop poses and can tour every reachable end of the SLAM map.*

# Table of Contents

[1&emsp;Background](#1background)

[2&emsp;Files Added](#2files-added)

[3&emsp;How the Planner Works](#3how-the-planner-works)

&emsp;[3.1&emsp;Occupancy Map](#31occupancy-map)

&emsp;[3.2&emsp;Clearance and Cost](#32clearance-and-cost)

&emsp;[3.3&emsp;A\* Search](#33a-search)

&emsp;[3.4&emsp;Endpoint Relaxation](#34endpoint-relaxation)

&emsp;[3.5&emsp;Line-of-Sight Smoothing](#35line-of-sight-smoothing)

&emsp;[3.6&emsp;The Published Path](#36the-published-path)

[4&emsp;All Ends of the Map](#4all-ends-of-the-map)

[5&emsp;Running the Planner](#5running-the-planner)

&emsp;[5.1&emsp;Offline, Without ROS](#51offline-without-ros)

&emsp;[5.2&emsp;Unit Tests](#52unit-tests)

&emsp;[5.3&emsp;Standalone Demo with RViz](#53standalone-demo-with-rviz)

&emsp;[5.4&emsp;Real Run with the Robot](#54real-run-with-the-robot)

&emsp;[5.5&emsp;Closed-Loop Simulation](#55closed-loop-simulation)

[6&emsp;Parameters](#6parameters)

[7&emsp;Troubleshooting](#7troubleshooting)

[8&emsp;Notes](#8notes)

# 1&emsp;Background

The workshop state machine in `tasks/behavior.py` does not drive the wheels directly. Every 0.5 s it publishes a `nav_msgs/Path` on `path_request` containing two poses:

1. the robot's current position, and
2. the next goal position with the final yaw the robot should face.

`tasks/controller.py` subscribes to `path`, follows it with a lookahead controller, and publishes `cmd_vel`. The missing piece is the node that turns a request into a collision-free path. This document describes that node: an A\* planner that uses the saved SLAM map directly.

```
behavior.py ──/path_request──▶ planner.py ──/path──▶ controller.py ──/cmd_vel──▶ robot
                                   │
                                   ├──/custom_costmap (RViz)
                                   └──/explore_ends, /tour_path (map_explorer)
```

# 2&emsp;Files Added

| File | Purpose |
|-|-|
| `src/tb3_yolo_pc/scripts/astar.py` | Pure-Python map loader, clearance/cost computation, A\*, smoothing, map-end detection, tour planning, SVG preview and CLI. No ROS or third-party imports. |
| `src/tb3_yolo_pc/scripts/planner.py` | ROS 2 node: `path_request` → A\* → `path`, plus the `custom_costmap` overlay. |
| `src/tb3_yolo_pc/scripts/explore.py` | ROS 2 node: finds every reachable end of the map and publishes a tour. |
| `src/tb3_yolo_pc/launch/plan.launch.py` | Standalone demo (map server + planner + explorer + RViz) and planner-only bring-up. |
| `plan.sh` | Convenience wrapper around the launch file (`view_map.sh` style). |
| `tests/test_astar.py` | 24 offline tests against the real maps and synthetic edge cases. |
| `tools/simulate_tour.py` | Closed-loop 2-D simulator: replans with A\* every 0.5 s, drives the tour with the same controller constants as `tasks/controller.py`, and renders a contact sheet and animated GIF. |

# 3&emsp;How the Planner Works

## 3.1&emsp;Occupancy Map

The node loads a standard `nav2_map_server` YAML + PGM pair at start-up. Pixels are converted to trinary occupancy exactly like `map_server`:

```
p = (255 - pixel) / 255          # pixel / 255 when negate is set
p > occupied_thresh  -> occupied
p < free_thresh      -> free
otherwise            -> unknown
```

Unknown cells are treated as obstacles by default (`unknown_is_obstacle:=true`), which stops the planner from routing through unmapped gaps. Coordinates use the usual map frame convention: cell `(0,0)` is the top-left pixel, and the world origin comes from the YAML.

## 3.2&emsp;Clearance and Cost

Two constraints shape the path:

* **Hard clearance** (`robot_radius`, default `0.10 m` physical): a cell is traversable only if it is not lethal and its distance to the nearest wall/unknown cell is at least the planning radius. This is what prevents the robot from planning through gaps it cannot fit through.
* **Soft clearance** (`preferred_clearance`, default `0.25 m`): cells closer than this to a wall become progressively more expensive, up to `1 + cost_weight` times the base cost. The path therefore runs down the middle of wide corridors without ever being *forbidden* from using a legitimate narrow doorway.

`planner.py` and `explore.py` plan with

```
effective_clearance = robot_radius + safety_margin = 0.10 + 0.02 = 0.12 m
```

The 2 cm margin absorbs the pure-pursuit controller's small tracking error. Without it, the 0.15 m lookahead can cut a corner by about 2 cm and bring the robot to 8 cm from a wall, which is inside the physical radius. The standalone CLI uses the same `0.12 m` default; the pure-Python `OccupancyMap` default remains `0.10 m` so library tests can exercise the tighter map.

Distance-to-obstacle is an exact Euclidean distance transform (Felzenszwalb), so the cost is smooth and cheap to precompute once per map.

## 3.3&emsp;A\* Search

* 8-connected grid, diagonal step cost `sqrt(2)`.
* Octile heuristic, which is admissible because every cell costs at least `1.0`.
* **No corner cutting**: a diagonal move is allowed only when both orthogonal cells are also traversable.
* Tie-breaking favours deeper nodes (larger `g`), which keeps paths straight and avoids exploring equal-cost plateaus.
* An expansion cap (`max_expansions`, default 400 000) guarantees the node returns even on a corrupted map.

Typical search on the workshop map expands 1 000–3 000 cells and takes **8–25 ms** in pure Python.

## 3.4&emsp;Endpoint Relaxation

The robot often starts a few centimetres from a wall, and the workshop goals are deliberately close to the objects they point at. Requiring full `0.10 m` clearance at the *endpoints* would reject those poses.

`relax_radius` (default `0.06 m` in the ROS nodes, `0.10 m` in the core library) therefore lets free cells within that radius of the requested start and goal be used even if their clearance is below the planning radius. Walls and unknown cells are **never** relaxed, so a goal placed inside a wall still fails instead of silently jumping to the other side.

The ROS default is deliberately tighter than the core default. When the behavior node replans every 0.5 s, a large start bubble moves with the robot and can let it "surf" along a wall at reduced clearance. A 6 cm bubble is enough to escape a near-wall start without opening a shortcut along the wall.

If the requested goal is on an occupied cell, the planner searches for the nearest allowed cell within `max_goal_snap` (default `0.04 m`) and plans there. The default is deliberately smaller than the behavior state machine's 5 cm arrival threshold, so a snapped goal can still be reached and accepted. Larger offsets are reported as a failure.

## 3.5&emsp;Line-of-Sight Smoothing

Raw grid paths are staircase-shaped and contain hundreds of tiny segments, which makes the lookahead controller wobble. After A\*, a greedy smoother replaces runs of cells with straight segments whenever the segment is collision-free.

The line-of-sight test is an Amanatides–Woo **supercover** traversal, so every cell the segment touches is checked. If the segment passes exactly through a grid corner, both orthogonal cells must be free; this prevents the smoother from clipping a wall corner that A\* itself carefully avoided. The requested start and goal coordinates replace the snapped cell centres when the final segment is clear, so the robot drives exactly to the goal pose.

## 3.6&emsp;The Published Path

`planner.py` builds a `nav_msgs/Path` in the map frame:

* intermediate poses point along the direction of travel (the controller ignores their yaw, since its lookahead is always ahead of them);
* the final pose carries the **goal yaw** from the incoming request, so `controller.py` rotates the robot to face the object or the next corridor.

The smoothed polyline has only a few vertices. `controller.py` looks 0.15 m ahead and aims at the first waypoint beyond that distance, so a sparse path makes it aim around a corner and clip it. Before publishing, the planner therefore **densifies** the path at `path_spacing` (default `0.05 m`). This keeps the lookahead on the collision-free polyline and is what makes the 2 cm safety margin effective in closed loop.

A request with more than two poses is planned as consecutive legs and concatenated into one densified path.

# 4&emsp;All Ends of the Map

`astar.py` can also answer "where are the ends of this map?" without any hard-coded coordinates:

1. A breadth-first search computes the **geodesic distance** (distance along free space) from the start over all hard-clearance cells.
2. A separable sliding-window maximum filter finds cells that are the local maximum of their neighbourhood. These are corridor ends, alcove bottoms and room corners — places where moving any further inward increases the distance from the start.
3. Greedy non-maximum suppression with `separation` metres removes duplicates and keeps the ends spread out. Ends closer than `min_geodesic` metres along corridors are ignored.
4. The tour is ordered with **nearest-neighbour + 2-opt**, then each leg is planned with A\*.

For `map_walls.pgm` the detector reports three ends. With the planner's 0.12 m effective clearance they are:

| End | World coordinates | What it is |
|-|-|-|
| 0 | `(0.261, 1.716)` | bottom of the left spiral corridor |
| 1 | `(1.661, 2.536)` | top-right corner of the map |
| 2 | `(1.741, 0.356)` | bottom-right alcove |

The pure core at `0.10 m` reports points about 2 cm deeper into each alcove (`0.281, 1.696`, `1.681, 2.556`, `1.761, 0.336`); both sets are the same three extremities. The resulting tour from `(0, 0)` is about **9.85 m** and visits all three without collision.

Planning at 0.13 m or more disconnects the left spiral and the bottom-right alcove from the start on this map, because the connecting passages are only about 24 cm wide. That is why the default effective clearance is 0.12 m, not a larger inflation.

To explore a different map, change `start_x` / `start_y` (the geodesic field is measured from there) or tune `separation`. `explore.py` publishes the ends as a `visualization_msgs/MarkerArray` on `explore_ends` and the full tour on `tour_path`.

# 5&emsp;Running the Planner

## 5.1&emsp;Offline, Without ROS

The core has no ROS dependency, so it can be exercised from any terminal:

```bash
cd ~/tb3_yolo

# Plan to the end pose from the workshop start pose.
python3 src/tb3_yolo_pc/scripts/astar.py \
    --map map_walls.yaml --start 0,0 --goal 1.5,2.5

# Show every detected end.
python3 src/tb3_yolo_pc/scripts/astar.py \
    --map map_walls.yaml --start 0,0 --ends

# Plan a tour through all ends and write an SVG preview.
python3 src/tb3_yolo_pc/scripts/astar.py \
    --map map_walls.yaml --start 0,0 --tour --svg /tmp/tour.svg
```

Add `--json` for machine-readable output (path points, expanded nodes, timing). The SVG uses white for hard-traversable cells, light red for inflated cells, dark grey for walls and grey for unknown space.

## 5.2&emsp;Unit Tests

```bash
cd ~/tb3_yolo
python3 -m unittest discover -s tests -v
```

The suite covers map loading/classification, all four workshop goals on all three saved maps, wall/unknown/outside goals, synthetic narrow doorways, corner cutting, endpoint relaxation, the 0.12 m safety configuration, end detection, the full tour, path densification and SVG output.

## 5.3&emsp;Standalone Demo with RViz

Build the package once, then launch the demo:

```bash
cd ~/tb3_yolo
colcon build --packages-select tb3_yolo_pc
./plan.sh
```

This starts:

* `nav2_map_server` with `maps/map_walls.yaml`,
* the A\* planner (publishing `/custom_costmap`),
* the explorer (publishing `/explore_ends` and `/tour_path`),
* RViz with `run.rviz`.

The tour is not drawn by default because `run.rviz` listens to `/path`. To see it on the existing green Path display:

```bash
./plan.sh explore_drive:=true
```

To use another map:

```bash
./plan.sh map:=$HOME/tb3_yolo/map.yaml
```

To view the end markers, add a **MarkerArray** display in RViz and set its topic to `/explore_ends`.

## 5.4&emsp;Real Run with the Robot

The robot already publishes `/map` and its AMCL transform, so start **only** the planner on the PC:

```bash
cd ~/tb3_yolo
./plan.sh demo:=false explore:=false
```

Then run the normal workshop flow: `robot.sh`, `run.sh`, and `view_run.sh`. The planner reads `maps/map_walls.yaml` by default. If the robot localizes against a different map, pass it explicitly:

```bash
./plan.sh demo:=false explore:=false map:=$HOME/tb3_yolo/map.yaml
```

> **Important:** the workshop robot image may already start its own `tb3_yolo_planner`. Two planners publishing `/path` will fight. Either do not start the built-in planner, or remap this node before launching:
>
> ```bash
> ./plan.sh demo:=false explore:=false path_topic:=astar_path
> ```
>
> and remap the controller to subscribe to `astar_path` as well. The same applies to `request_topic` if behavior publishes somewhere else.

To drive the full tour with `controller.py`, run the explorer with `publish_to_path:=true` **instead of** behavior:

```bash
./plan.sh demo:=false explore:=true explore_drive:=true
```

## 5.5&emsp;Closed-Loop Simulation

Before driving the real robot, `tools/simulate_tour.py` runs the whole stack in 2-D on the saved map. It replans with A\* every 0.5 s and integrates the same controller as `tasks/controller.py` (0.05 s steps, 0.15 m lookahead, 0.22 m/s and 1.0 rad/s limits). This is a kinematic simulation, not Gazebo: there is no wheel slip, dynamics or sensor noise, but it does catch planning/tracking problems such as clipped corners.

```bash
cd ~/tb3_yolo
python3 tools/simulate_tour.py \
    --sheet tour_sheet.png --gif tour_sim.gif
```

The run on `map_walls.pgm` from `(0, 0)` produced:

```
Planning clearance 0.120 m (robot 0.100 + margin 0.020)
Ends: (0.261, 1.716), (1.661, 2.536), (1.741, 0.356)
Planned tour length: 9.85 m
  leg 0: arrived=True time=56.5s driven=4.62m
  leg 1: arrived=True time=38.7s driven=2.62m
  leg 2: arrived=True time=28.2s driven=2.33m
Simulated 123.5s, drove 9.57m, 249 plans (0 failed)
Min clearance: 0.080m overall, 0.100m away from start/goal
Wall/unknown samples: 0
```

All three legs arrive within 1.9–2.0° of the final yaw and 2 cm of the goal. The only 8 cm clearance sample is the supplied start pose `(0, 0)` itself; once moving, the robot stays at least 10 cm from walls.

![Tour contact sheet](images/tour_contact_sheet.png)

The animated version is `docs/images/tour_simulation.gif`. The orange dot is the robot, the teal line is the driven trail, the blue line is the current A\* plan, and the purple ring is the current goal. The robot outline turns red whenever it is inside the clearance limit.

# 6&emsp;Parameters

| Parameter | Default | Meaning |
|-|-|-|
| `map_yaml` | package `maps/map_walls.yaml` | Map used by the planner/explorer. |
| `robot_radius` | `0.10` | Physical robot radius in metres (TurtleBot3 Burger is about 0.09–0.11 m). |
| `safety_margin` | `0.02` | Added to `robot_radius` for planning, giving 0.12 m effective clearance. |
| `preferred_clearance` | `0.25` | Clearance at which the soft cost drops to its minimum. |
| `cost_weight` | `3.0` | Maximum extra cost near walls (`1 + cost_weight`). |
| `relax_radius` | `0.06` | Endpoint cells within this radius may violate the planning clearance. |
| `path_spacing` | `0.05` | Maximum spacing between published waypoints. |
| `max_start_snap` | `0.25` | Largest correction applied to an invalid start pose. |
| `max_goal_snap` | `0.04` | Largest correction applied to an invalid goal pose (below the 5 cm arrival threshold). |
| `max_expansions` | `400000` | Safety cap for one A\* query. |
| `smooth` | `true` | Enable line-of-sight smoothing. |
| `publish_costmap` | `true` | Publish `/custom_costmap` for RViz. |
| `request_topic` | `path_request` | Planner input. |
| `path_topic` | `path` | Planner output / controller input. |
| `costmap_topic` | `custom_costmap` | Inflated traversal cost for RViz. |
| `start_x`, `start_y` | `0.0`, `0.0` | Explorer geodesic origin. |
| `separation` | `0.55` | Minimum spacing between detected map ends. |
| `min_geodesic` | `0.40` | Ignore ends closer than this along free space. |
| `max_ends` | `12` | Upper bound on tour stops. |
| `publish_to_path` | `false` | Explorer publishes the tour on `/path` (do not combine with behavior). |

# 7&emsp;Troubleshooting

**`goal is not on a traversable cell`**
The goal is inside a wall or unknown region, or more than `max_goal_snap` (4 cm) away from free space. Move the pose away from walls by at least a few centimetres, or lower `robot_radius` if the map is over-inflated.

**`goal is unreachable`**
The only route is narrower than `2 * (robot_radius + safety_margin)`, or the goal is in a disconnected pocket. This is exactly the error described in the behavior guide; tune the pose away from the wall, or lower `safety_margin` / `robot_radius` (do not go below the real robot radius). On this map, an effective clearance above 0.12 m disconnects the two outer ends.

**Paths hug the walls**
Increase `preferred_clearance` or `cost_weight`. This does not change which cells are allowed, only how strongly the planner prefers the centre.

**The robot clips a corner or rides along a wall**
Keep `safety_margin` at `0.02` and `path_spacing` at `0.05`. The safety margin absorbs controller tracking error; densification keeps the 0.15 m lookahead on the path instead of aiming around a corner. Disabling smoothing or setting `path_spacing` larger makes this worse.

**Robot stops just short of the goal**
The goal was snapped by up to 4 cm. Keep goals in free space or raise `max_goal_snap` only if you also relax the behavior node's 5 cm arrival check.

**Planner never receives a request**
Check the ROS graph on the PC:

```bash
ros2 topic hz /path_request
ros2 topic echo /path --once
```

Confirm `ROS_DOMAIN_ID` matches the robot (`params.sh`), and that `behavior.py` is running.

**Two planners publishing `/path`**
Remap this node (`path_topic:=astar_path`) and make the controller subscribe to the same topic, or stop the built-in planner.

**Nothing appears in RViz**
Confirm **Fixed Frame** is `map`, the **Path** display is enabled, and the topic is `/path`. The costmap overlay is the **Custom Costmap** display (`/custom_costmap`).

**Map changed after remapping**
The map is loaded once at start-up. Restart `planner.py` (and `explore.py`) after saving a new map.

# 8&emsp;Notes

* **The NPU is not used.** A\* is a graph search, not a neural network, and the whole map is only 193 × 224 cells. Planning takes ~10–25 ms on the CPU; offloading it to the Intel AI Boost NPU would add complexity with no benefit. The NPU remains useful only for OpenVINO inference of the YOLO model, which is separate from navigation.
* The planner is intentionally conservative: unknown cells are obstacles, and the hard clearance uses the physical radius plus a small controller-tracking margin. If the real robot drives well but a route is rejected, reduce `safety_margin` first (do not go below the real robot radius), rather than disabling unknown-cell blocking.
* The state machine replans every 0.5 s from the robot's current pose. Because each query is independent, a moving robot simply gets a fresh path; no persistent planner state is required.
* `tools/simulate_tour.py` is a kinematic 2-D check, not a physics simulator. It verifies planning and pure-pursuit tracking; it cannot model wheel slip, acceleration limits or sensor noise. Use Gazebo/Isaac or the real robot for those.

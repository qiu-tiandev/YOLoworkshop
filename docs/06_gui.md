6&emsp;Mission Control GUI
==============

***2026 TurtleBot3 YOLO Workshop***

*A click-to-goal Linux GUI that previews an A\* path, waits for approval, then drives the real robot.*

# Table of Contents

[1&emsp;Overview](#1overview)

[2&emsp;Install and Start](#2install-and-start)

[3&emsp;Real-Robot Workflow](#3real-robot-workflow)

[4&emsp;Controls](#4controls)

[5&emsp;Multi-Waypoint Missions](#5multi-waypoint-missions)

[6&emsp;Parameters](#6parameters)

[7&emsp;How It Works](#7how-it-works)

[8&emsp;Safety Rules](#8safety-rules)

[9&emsp;Troubleshooting](#9troubleshooting)

# 1&emsp;Overview

`gui.sh` opens **TurtleBot3 Mission Control**, a native Linux window that shows the saved SLAM map and the live robot pose. You click a goal, inspect the A\* path, and only then press **Approve & Go**. Until that button is pressed, the robot is not commanded to move.

![Mission Control](images/gui_mission_control.png)

The GUI is a complete replacement for `tasks/behavior.py` + `tasks/controller.py` when you want to choose goals by hand:

```
map YAML ──▶ A* planner ──▶ preview ──▶ [your approval] ──▶ pure pursuit ──▶ /cmd_vel
                ▲                                                              │
                └──────────────── replan every 0.5 s ◀── TF map→base_link ◀────┘
```

It publishes the same `cmd_vel` topic that `teleop.sh` and `controller.py` use, so no robot-side changes are required. The controller maths and speed limits are a copy of `tasks/controller.py`; the planner is the tested `astar.py` core from [5&emsp;Path Planning with A*](05_path_planning.md).

The GUI can also be opened without a robot:

```bash
./gui.sh --offline
```

In offline mode you can click goals and inspect paths, but **Approve & Go is disabled** and no velocity is ever published.

# 2&emsp;Install and Start

Requirements on the PC:

* ROS 2 is installed and `params.sh` contains the correct `ROS_DOMAIN_ID`.
* Tkinter is present (`sudo apt install python3-tk`).
* The workspace has been built at least once (`colcon build`) so `install/setup.bash` exists. The GUI also runs from the source tree; it only needs `rclpy` from the ROS environment.

Start it from the workspace root:

```bash
cd ~/tb3_yolo
./gui.sh
```

Useful variants:

```bash
./gui.sh --offline                       # route preview without ROS
./gui.sh --map ~/tb3_yolo/map.yaml       # a different saved map
./gui.sh --cmd-vel-type twist            # override cmd_vel message type
./gui.sh --cmd-vel-topic cmd_vel         # remapped topic
```

After a `colcon build` you can also use:

```bash
ros2 run tb3_yolo_pc nav_gui.py
```

The GUI deliberately loads a **saved map file** rather than subscribing to `/map`. It must be the same map the robot is localizing against, otherwise the pose and the plan will not line up. Pass the correct file with `--map` when needed.

# 3&emsp;Real-Robot Workflow

1. **Bring up the robot and localization** as usual (`robot.sh`, then SLAM or AMCL). The GUI needs a `map → base_link` transform.
2. **Do not start `run.sh`** while using the GUI. `run.sh` starts `behavior.py`/`controller.py`, which also publish `/cmd_vel` and `/path`. Two controllers will fight.
3. On the PC, run `./gui.sh`. The top-right status should show **TF ok** and the detected `cmd_vel` type.
4. **Click a free cell** on the map. The goal marker appears and a blue A\* path is drawn immediately. The robot has not moved.
5. Check the preview: route length, minimum clearance, and the status message. Use **right-click** to change the final heading (where the robot will look at the goal), or type a yaw in degrees.
6. Press **APPROVE & GO**. The GUI replans once from the current pose, then starts publishing `/cmd_vel` at 20 Hz, replanning every 0.5 s.
7. Press **STOP** (or `Esc`) at any time. The GUI publishes zero velocity for one second and clears the active route (a multi-stop queue is kept; see [5&emsp;Multi-Waypoint Missions](#5multi-waypoint-missions)).
8. Close the window with the title-bar button; the close handler also commands zero velocity.

If the robot's own stack must keep running, remap the GUI's topic and make sure nothing else writes to it:

```bash
./gui.sh --cmd-vel-topic nav_gui_cmd_vel
```

(Then the robot must subscribe to `nav_gui_cmd_vel` instead of `cmd_vel`.)

# 4&emsp;Controls

| Control | Action |
|-|-|
| Left click on map | Place the goal and plan a preview (or add a stop when *map click adds a stop* is ticked) |
| Right click on map | Set the final yaw to point from the goal (or last stop) toward the click |
| `Plan preview` / `P` | Replan the displayed goal |
| `APPROVE & GO` | Replan, then start driving |
| `Pause` / `Space` | Pause or resume the approved route |
| `STOP` / `Esc` | Zero velocity and clear the active route (the waypoint queue is kept) |
| `+` / `-`, Ctrl+wheel | Zoom the map |
| `W` `A` `S` `D` (Manual tab) | Hold-to-jog, release to stop |
| Manual arrow buttons | Hold-to-jog, release to stop |

Manual jogging is exactly the `teleop.sh` idea (publish `/cmd_vel`) implemented inside the GUI. Do not run `teleop.sh` at the same time. Starting a manual jog clears any approved path.

# 5&emsp;Multi-Waypoint Missions

A single goal is one leg. For a tour ("go to A, wait, do something, then go to B") use the **Waypoints** card on the Mission tab. It holds an ordered queue of stops; each stop can carry a **dwell** time in seconds and a free-form **action** tag.

![Mission Control](images/gui_mission_control.png)

## Planning a tour

1. Type x/y in the Goal card, or tick **map click adds a stop** and click the map for each stop.
2. Set **Dwell (s)** and **Action tag** *before* adding a stop; they apply to the stops you add next. A blank tag or `0` dwell is fine.
3. Press **Add goal**. The stop appears in the table with its number, coordinates, dwell and action.
4. Select a row and use **Up** / **Down** to reorder, **Remove** to delete it, or **Clear** to empty the queue.
5. Press **Plan preview** (`P`). Every leg is planned from the previous leg's snapped endpoint, so the preview is continuous and the clearance guarantees of the single-goal planner still hold for each leg.
6. Press **APPROVE & GO**. The robot drives stop 1, performs its dwell, then continues to stop 2, and so on. Approving a queue replans each leg from the live pose when it starts.

With **face travel direction** ticked, the robot turns to face along the final path segment of each leg on arrival. With it off, each stop uses its own stored yaw (right-click the map after adding a stop to aim it).

## Dwell and actions

While the robot sits at a stop, the GUI is in the `AT STOP - dwelling` phase and commands zero velocity. The status bar shows `stop k/n` and the remaining dwell time. When the dwell elapses the next leg is planned and driven automatically. A dwell on the **final** stop is honoured too, then the phase becomes `ARRIVED`.

* **Pause** during a drive pauses the leg; **Pause** during a dwell freezes the countdown and resumes it with the remaining time.
* **Stop** / `Esc` aborts the tour but keeps the queue, so you can edit it and preview again.
* Editing the queue throws away an existing preview, so you can never approve a route that no longer matches the table.
* Dwell is clamped to 0–3600 s per stop.

## Action hooks ("do some stuff")

The GUI does not know what work you want at a stop. Instead it publishes a JSON `std_msgs/String` on `/nav_gui/mission_event` (override with `--mission-event-topic`). A small node of your own subscribes to it and does the work during the dwell:

```json
{"event": "mission_started", "count": 3}
{"event": "waypoint", "index": 0, "count": 3, "x": 0.0, "y": 0.6, "label": "", "action": "photo", "dwell": 2.0}
{"event": "dwell_end", "index": 0}
{"event": "mission_done", "count": 3}
```

Watch it while testing with:

```bash
ros2 topic echo /nav_gui/mission_event
```

A typical hook takes a photo or runs YOLO detection when `event == "waypoint"` and `action == "photo"`, and must finish before the dwell time runs out — the robot leaves on schedule. Set a dwell that is long enough, or pause from the GUI if the action needs more time.

## Rule blocks (camera → rotation)

The **Rules** tab is a small block program for the workshop task: identify the object with YOLO, then rotate or pause depending on what it is. A rule holds several steps, run in order.

```
WHEN  camera sees [bottle v]   ➜   THEN
                                    1. [left v]  [60] deg
                                    2. [delay v] [1]  s
                                    3. [right v] [30] deg
```

* **Add block** appends another rule, **+ step** adds a turn to that rule, **Remove block** deletes it, and **Apply rules** (or editing a field) sends the blocks to the robot controller.
* **The waypoint is finished first, then the camera decides.** No rule fires from something seen while driving; only sightings from after the robot reaches the stop count.
* Blocks run **once per mission stop**, after the dwell and before the next leg. Set a dwell of 1–2 s or more so YOLO has time to see the object the robot is facing — with `dwell 0` there is no observation window and rules will not fire.
* Steps run in order. A `left`/`right` step turns in place until within 1 deg of its target; a `delay` step holds zero velocity for that many seconds, with the countdown in the status bar. `60 left, delay 1 s, 30 right` ends 30 deg left of where the robot stopped.
* `any` matches whatever the camera sees (but not "nothing"). The class names come from the `names:` section of `train_yolo/datasets.yaml` (looked up at the repository root or the current directory), so retraining with a new dataset updates the dropdown automatically — restart the GUI after editing it. Point at another dataset with `--classes-file path/to/datasets.yaml`; if no file can be read the built-in `bottle`, `duster`, `box` names are used. A numeric class id also works in a block, which covers a model whose names are unavailable.
* `left` is counter-clockwise, `right` is clockwise; 0–1080 deg per turn, 0–600 s per delay, up to 12 steps.
* While rotating, the phase badge shows **ROTATING** and the remaining degrees; during a delay it shows **WAITING** and the remaining seconds. Turns use `max_angular`.
* Rules cannot be edited while the robot is driving, dwelling, rotating or paused; the fields are disabled.

The camera feed is `/yolo/result` (`std_msgs/Int64MultiArray`), published by `tasks/yolo.py` (override with `--detection-topic`). The status bar shows `camera: bottle (0.2 s)` while a detection is fresh; results older than 2.5 s are ignored, and `-1` means nothing was seen. Rules emit `rule`, `turn_step`, `turn_step_done`, `delay_step`, `delay_step_done` and `rule_done` events on the mission-event topic for logging.

If a turn never converges (for example the pose stops updating), it stops at the step deadline and abandons the rest of the sequence instead of spinning forever. A delay always ends on time.

# 6&emsp;Parameters

The **Tuning** tab is live. Parameters can only be applied while the robot is stopped; changing them rebuilds the occupancy map and invalidates the preview.

![Tuning tab](images/gui_tuning.png)

Planner parameters:

| Parameter | Default | Meaning |
|-|-|-|
| Robot radius | 0.10 m | Physical TurtleBot3 radius |
| Safety margin | 0.02 m | Added to the radius for planning (`0.12 m` total) |
| Preferred clearance | 0.25 m | Where the soft wall cost reaches its minimum |
| Wall cost weight | 3 | Strength of the soft wall avoidance |
| Endpoint relax radius | 0.06 m | Allow tight cells near the start/goal only |
| Start snap | 0.25 m | Largest correction for an invalid start cell |
| Goal snap | 0.04 m | Largest correction for an invalid goal cell |
| Path spacing | 0.05 m | Waypoint spacing published to the controller |

Controller and safety parameters:

| Parameter | Default | Meaning |
|-|-|-|
| Max linear speed | 0.22 m/s | Same cap as `controller.py` |
| Max angular speed | 1.0 rad/s | Same cap as `controller.py` |
| Lookahead | 0.15 m | Same lookahead as `controller.py` |
| Turn-in-place angle | 15 deg | Stop and rotate if heading error is larger |
| Waypoint / hysteresis tolerance | 0.02 / 0.05 m | Controller distance thresholds |
| Arrival radius | 0.05 m | Goal distance considered arrived |
| Final angle tolerance | 2 deg | Goal heading tolerance |
| Replan period | 0.5 s | A\* refresh rate while driving |
| Max failed replans | 3 | Pause if replanning keeps failing |
| Collision guard | 0.06 m | Pause if static-map clearance falls below this |
| Guard exclusion near goal | 0.25 m | Do not apply the guard close to the goal |
| Stuck timeout | 15 s | Pause if no progress is made |

The **Collision guard** only checks the saved map. It is not an obstacle-avoidance sensor: people, chairs, or moved boxes are invisible to it. Keep a hand on the physical e-stop when testing.

# 7&emsp;How It Works

* **Planner.** The GUI uses `astar.py` directly: 8-connected A\*, octile heuristic, hard clearance, soft wall cost, no corner cutting and line-of-sight smoothing. The preview is densified to `path_spacing` so the 0.15 m lookahead stays on the polyline.
* **Controller.** A 20 Hz timer runs the same lookahead logic as `tasks/controller.py`: closest path point, first point more than 0.15 m ahead, rotate in place above 15 degrees, `0.22 m/s` and `1.0 rad/s` caps, final 2 degree alignment. The path is replanned every 0.5 s from the live pose.
* **Approval gate.** `NavigationHost` has an explicit `PREVIEW` phase. `tick()` returns zero velocity unless the phase is `DRIVING` (or the operator is jogging in `MANUAL`). `approve()` is the only transition into `DRIVING`.
* **Missions.** `preview_mission()` plans each `Waypoint` leg from the previous snapped endpoint and stores the leg lengths; `approve()` starts stop 1. Arrival enters `DWELL` (zero velocity) or the next leg, and each stop/action is queued as an event that `gui_ros.py` publishes on the mission-event topic. The queue survives Stop and parameter changes; only an explicit edit or Clear changes it.
* **Camera rules.** `gui_ros.py` turns `/yolo/result` into `set_detection(class_id, name)`. Arrival arms the stop, so only sightings after the waypoint is reached count. At the end of each stop `gui_nav.py` picks the first matching fresh `Rule` and runs its steps in order: `TURNING` for proportional in-place rotations with a 1 deg tolerance and per-step timeout, `WAITING` for zero-velocity delays. The same event stream reports `rule`, `turn_step`, `turn_step_done`, `delay_step`, `delay_step_done` and `rule_done`.
* **Robot I/O.** `gui_ros.py` looks up `map → base_link`, publishes `geometry_msgs/TwistStamped` (what `controller.py` uses) or `geometry_msgs/Twist` (older `turtlebot3_teleop`), and publishes mission events as JSON `std_msgs/String`. With `--cmd-vel-type auto` it inspects the existing subscribers on `/cmd_vel`.
* **No ROS in the GUI core.** `gui_nav.py` is pure Python and is covered by `tests/test_gui_nav.py`, including a closed-loop drive to the near-wall spiral end, a full three-stop mission, and dwell/pause/event behaviour.

# 8&emsp;Safety Rules

1. **Nothing moves before approval.** The preview is not a motion command.
2. **One controller only.** Stop `run.sh`, `behavior.py`, `controller.py` and `teleop.sh` before driving from the GUI. They all write `/cmd_vel`.
3. **Keep the physical e-stop reachable.** The GUI's guard uses the static map and cannot see dynamic obstacles.
4. **Localize first.** A wrong `map → base_link` transform means the plan is in the wrong place. Confirm the robot marker sits where the robot actually is.
5. **STOP or close the window** if anything looks wrong. Both publish zero velocity; the robot firmware also has a command timeout, but do not rely on it. Stop does not empty the waypoint queue.
6. **Make dwell actions fit the dwell.** The robot resumes when the dwell ends, whether or not your action node has finished. Pick generous dwell times or pause from the GUI.
7. **Check the preview clearance.** If the minimum clearance is marked *tight*, the endpoint is inside the physical radius. That is normal for goals placed close to a wall, but move the goal outward if the robot does not need to be that close.

# 9&emsp;Troubleshooting

**`Tkinter is missing`**
```bash
sudo apt install python3-tk
```
The GUI needs the Tk binding for the same Python that runs ROS (usually `/usr/bin/python3`).

**Top-right says `TF waiting`**
The robot is not publishing `map → base_link`. Start localization (SLAM or AMCL) and check:
```bash
ros2 run tf2_ros tf2_echo map base_link
```
Also confirm `ROS_DOMAIN_ID` in `params.sh` matches the robot.

**The robot turns but does not drive**
`/cmd_vel` is probably using the other message type. Check:
```bash
ros2 topic info /cmd_vel -v
```
Then restart with `./gui.sh --cmd-vel-type twist` or `--cmd-vel-type twist_stamped`.

**The plan is rejected / `goal is unreachable`**
The goal is in a wall, outside the map, or behind a passage narrower than `2 × (robot_radius + safety_margin)`. Click a free cell, reduce `safety_margin` (not below the real robot radius), or increase `endpoint relax radius` if only the endpoint is tight. On `map_walls.pgm`, a planning clearance above 0.12 m disconnects the outer ends.

**The robot does not move even though the path is approved**
Check that another node is not publishing zero on `/cmd_vel`. Stop `run.sh`/`teleop.sh`, then inspect:
```bash
ros2 topic echo /cmd_vel
```
You should see non-zero `linear.x` while the GUI says `DRIVING`.

**The robot drifts or clips a corner**
Keep `path spacing` at 0.05 m and the safety margin at 0.02 m. The preview path is collision-free at 0.12 m; if the real robot still tracks badly, lower `max linear speed`.

**Two planners / two controllers**
`run.sh` may start its own planner and controller. Use the GUI instead of `run.sh`, or remap both topics on both sides. Never leave two publishers on `/cmd_vel`.

**The GUI runs but the map is the wrong one**
Pass the map the robot is localizing against:
```bash
./gui.sh --map ~/tb3_yolo/map.yaml
```

#!/usr/bin/env python3
"""TurtleBot3 Mission Control: click a goal, preview A*, approve, drive.

This is a Tkinter application so it runs on a stock Ubuntu desktop without
pulling in a heavy GUI dependency.  The map preview and all planning happen
locally; the ROS node in ``gui_ros.py`` is only used to read TF and publish
``cmd_vel`` (the same topic as ``teleop.sh``).

Typical use on the workshop PC:

    ./gui.sh                         # real robot (ROS_DOMAIN_ID from params.sh)
    ./gui.sh --offline               # preview routes without a robot
    ./gui.sh --map ~/tb3_yolo/map.yaml --cmd-vel-type twist

Safety contract:

* a click only creates a *preview*;
* no velocity is published until **Approve & Go** is pressed;
* Stop/Close always commands zero velocity;
* parameters can only be applied when the robot is not driving.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Dict, List, Optional, Sequence, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))

from gui_nav import (  # noqa: E402
    ControllerParams,
    NavigationHost,
    Phase,
    PlannerParams,
    Rule,
    RuleStep,
    Waypoint,
    load_class_names,
)

Point = Tuple[float, float]

# ---------------------------------------------------------------------------
# Look and feel
# ---------------------------------------------------------------------------

WALL = (34, 34, 40)
UNKNOWN = (198, 198, 205)
FREE = (250, 250, 247)
TIGHT = (255, 208, 202)

BG = "#f4f5f7"
PANEL = "#ffffff"
INK = "#1d232b"
MUTED = "#5b6773"
ACCENT = "#1f6feb"

PHASE_TEXT = {
    "idle": ("IDLE", "#68707a"),
    "preview": ("PREVIEW - waiting for approval", "#1f6feb"),
    "driving": ("DRIVING", "#12805c"),
    "dwell": ("AT STOP - dwelling", "#0f766e"),
    "turning": ("ROTATING - camera rule", "#0e7490"),
    "waiting": ("WAITING - rule delay", "#6b7280"),
    "paused": ("PAUSED", "#c26a00"),
    "arrived": ("ARRIVED", "#12805c"),
    "error": ("ERROR", "#c62828"),
    "manual": ("MANUAL", "#6f42c1"),
}


# ---------------------------------------------------------------------------
# Small reusable widgets
# ---------------------------------------------------------------------------


class ScrollableFrame(ttk.Frame):
    """A vertically scrollable ttk frame (used by the Tuning tab)."""

    def __init__(self, parent) -> None:
        super().__init__(parent)
        self.canvas = tk.Canvas(self, bg=PANEL, highlightthickness=0, bd=0)
        self.scrollbar = ttk.Scrollbar(
            self, orient="vertical", command=self.canvas.yview
        )
        self.canvas.configure(yscrollcommand=self.scrollbar.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.scrollbar.pack(side="right", fill="y")

        self.inner = ttk.Frame(self.canvas, padding=10)
        self._window = self.canvas.create_window(
            (0, 0), window=self.inner, anchor="nw"
        )
        self.inner.bind("<Configure>", self._on_inner)
        self.canvas.bind("<Configure>", self._on_canvas)
        self.canvas.bind("<Button-4>", lambda _event: self.canvas.yview_scroll(-2, "units"))
        self.canvas.bind("<Button-5>", lambda _event: self.canvas.yview_scroll(2, "units"))
        self.canvas.bind(
            "<MouseWheel>",
            lambda event: self.canvas.yview_scroll(
                -1 if event.delta > 0 else 1, "units"
            ),
        )

    def _on_inner(self, _event) -> None:
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas(self, event) -> None:
        self.canvas.itemconfigure(self._window, width=event.width)


# ---------------------------------------------------------------------------
# Map canvas
# ---------------------------------------------------------------------------


class MapCanvas:
    """Occupancy-map image with robot/path overlays and click-to-goal."""

    def __init__(self, parent, on_goal, on_yaw) -> None:
        self.frame = ttk.Frame(parent, style="Card.TFrame")
        self.canvas = tk.Canvas(
            self.frame, bg="#20242b", highlightthickness=0, bd=0
        )
        self.hbar = ttk.Scrollbar(self.frame, orient="horizontal", command=self.canvas.xview)
        self.vbar = ttk.Scrollbar(self.frame, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=self.hbar.set, yscrollcommand=self.vbar.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.vbar.grid(row=0, column=1, sticky="ns")
        self.hbar.grid(row=1, column=0, sticky="ew")
        self.frame.rowconfigure(0, weight=1)
        self.frame.columnconfigure(0, weight=1)

        self._on_goal = on_goal
        self._on_yaw = on_yaw
        self.scale = 3
        self.info: Optional[Dict[str, object]] = None
        self._base: Optional[tk.PhotoImage] = None
        self._photo: Optional[tk.PhotoImage] = None
        self._ox = 0
        self._oy = 0

        self.canvas.bind("<Button-1>", lambda event: self._click(event, 1))
        self.canvas.bind("<Button-3>", lambda event: self._click(event, 3))
        self.canvas.bind("<Control-Button-4>", lambda _event: self.zoom(1))
        self.canvas.bind("<Control-Button-5>", lambda _event: self.zoom(-1))
        self.canvas.bind(
            "<Control-MouseWheel>",
            lambda event: self.zoom(1 if event.delta > 0 else -1),
        )
        self.canvas.bind("<Configure>", lambda _event: self._layout())

    # -- map image -----------------------------------------------------------

    def set_map(self, info: Dict[str, object]) -> None:
        self.info = info
        width = int(info["width"])
        height = int(info["height"])
        occ = info["occ"]
        allowed = info["allowed"]
        pixels = bytearray()
        for index, value in enumerate(occ):  # type: ignore[union-attr]
            if value == 100:
                pixels.extend(WALL)
            elif value == 255:  # array('b') -1
                pixels.extend(UNKNOWN)
            elif allowed[index]:  # type: ignore[index]
                pixels.extend(FREE)
            else:
                pixels.extend(TIGHT)
        header = f"P6\n{width} {height}\n255\n".encode("ascii")
        self._base = tk.PhotoImage(data=header + bytes(pixels), format="PPM")
        self._apply_zoom()

    def _apply_zoom(self) -> None:
        if self._base is None or self.info is None:
            return
        width = int(self.info["width"])
        height = int(self.info["height"])
        self._photo = self._base.zoom(self.scale) if self.scale > 1 else self._base
        self.canvas.delete("map")
        self.canvas.create_image(0, 0, anchor="nw", image=self._photo, tags="map")
        self.canvas.configure(
            scrollregion=(0, 0, width * self.scale, height * self.scale)
        )
        self.canvas.tag_lower("map")
        self._layout()

    def _layout(self) -> None:
        if self.info is None or self._photo is None:
            return
        width = int(self.info["width"]) * self.scale
        height = int(self.info["height"]) * self.scale
        canvas_width = max(self.canvas.winfo_width(), 1)
        canvas_height = max(self.canvas.winfo_height(), 1)
        self._ox = max(0, (canvas_width - width) // 2)
        self._oy = max(0, (canvas_height - height) // 2)
        self.canvas.coords("map", self._ox, self._oy)
        self.canvas.configure(
            scrollregion=(
                0,
                0,
                max(canvas_width, width),
                max(canvas_height, height),
            )
        )

    def zoom(self, delta: int) -> None:
        scale = max(1, min(6, self.scale + delta))
        if scale == self.scale:
            return
        self.scale = scale
        self._apply_zoom()

    # -- coordinate transforms ----------------------------------------------

    def _to_px(self, x: float, y: float) -> Tuple[float, float]:
        assert self.info is not None
        resolution = float(self.info["resolution"])
        return (
            (x - float(self.info["origin_x"])) / resolution * self.scale
            + self._ox,
            (
                int(self.info["height"])
                - (y - float(self.info["origin_y"])) / resolution
            )
            * self.scale
            + self._oy,
        )

    def _to_world(self, px: float, py: float) -> Optional[Point]:
        assert self.info is not None
        resolution = float(self.info["resolution"])
        x = float(self.info["origin_x"]) + px / self.scale * resolution
        y = float(self.info["origin_y"]) + (
            int(self.info["height"]) - py / self.scale
        ) * resolution
        if 0.0 <= px <= int(self.info["width"]) * self.scale and 0.0 <= py <= int(
            self.info["height"]
        ) * self.scale:
            return x, y
        return None

    def _click(self, event, button: int) -> None:
        if self.info is None:
            return
        px = self.canvas.canvasx(event.x) - self._ox
        py = self.canvas.canvasy(event.y) - self._oy
        world = self._to_world(px, py)
        if world is None:
            return
        if button == 1:
            self._on_goal(world)
        else:
            self._on_yaw(world)

    # -- overlays ------------------------------------------------------------

    def redraw(self, snapshot: Dict[str, object]) -> None:
        if self.info is None:
            return
        self.canvas.delete("dynamic")
        phase = str(snapshot.get("phase", "idle"))
        path = snapshot.get("path") or []
        trail = snapshot.get("trail") or []

        if len(trail) > 1:
            self.canvas.create_line(
                *[coord for point in trail for coord in self._to_px(*point)],
                fill="#0f9d87",
                width=max(2, self.scale),
                capstyle="round",
                joinstyle="round",
                tags="dynamic",
            )

        if len(path) > 1:
            if phase == "driving":
                color = "#0b8f5a"
            elif phase == "paused":
                color = "#d08a00"
            else:
                color = "#2767d8"
            self.canvas.create_line(
                *[coord for point in path for coord in self._to_px(*point)],
                fill=color,
                width=max(2, self.scale),
                capstyle="round",
                joinstyle="round",
                tags="dynamic",
            )

        waypoints = snapshot.get("waypoints") or []
        mission_active = bool(snapshot.get("mission_mode")) and phase in (
            "driving",
            "dwell",
            "paused",
            "preview",
        )
        current_index = int(snapshot.get("mission_index") or 0)
        for index, waypoint in enumerate(waypoints):
            wx, wy = self._to_px(waypoint["x"], waypoint["y"])
            highlight = mission_active and index == current_index
            fill = "#0f766e" if highlight else "#2767d8"
            self.canvas.create_oval(
                wx - 7,
                wy - 7,
                wx + 7,
                wy + 7,
                fill=fill,
                outline="white",
                width=2,
                tags="dynamic",
            )
            self.canvas.create_text(
                wx,
                wy,
                text=str(index + 1),
                fill="white",
                font=("TkDefaultFont", 8, "bold"),
                tags="dynamic",
            )

        goal = snapshot.get("goal")
        goal_yaw = float(snapshot.get("goal_yaw", 0.0))
        if goal:
            gx, gy = self._to_px(goal[0], goal[1])
            radius = 10
            outline = "#c62828" if phase == "error" else "#8e44ad"
            self.canvas.create_oval(
                gx - radius,
                gy - radius,
                gx + radius,
                gy + radius,
                outline=outline,
                width=3,
                tags="dynamic",
            )
            reach = 24
            self.canvas.create_line(
                gx,
                gy,
                gx + reach * math.cos(goal_yaw),
                gy - reach * math.sin(goal_yaw),
                fill=outline,
                width=3,
                arrow="last",
                tags="dynamic",
            )

        pose = snapshot.get("pose")
        if pose and snapshot.get("pose_ok"):
            x, y, yaw = pose
            rx, ry = self._to_px(x, y)
            radius = max(4, int(round(float(snapshot["robot_radius"]) /
                                     float(self.info["resolution"]) * self.scale)))
            cell = self._cell_at(x, y)
            body, outline = "#12805c", "#0b3d2c"
            if cell is not None:
                index = cell[1] * int(self.info["width"]) + cell[0]
                occupied = int(self.info["occ"][index]) != 0
                allowed = bool(self.info["allowed"][index])
                if occupied:
                    body, outline = "#c62828", "#701010"
                elif not allowed:
                    body, outline = "#d08a00", "#6b4500"
            self.canvas.create_oval(
                rx - radius,
                ry - radius,
                rx + radius,
                ry + radius,
                fill=body,
                outline=outline,
                width=2,
                tags="dynamic",
            )
            self.canvas.create_line(
                rx,
                ry,
                rx + (radius + 12) * math.cos(yaw),
                ry - (radius + 12) * math.sin(yaw),
                fill="#102018",
                width=max(2, self.scale // 2 + 1),
                tags="dynamic",
            )

    def _cell_at(self, x: float, y: float) -> Optional[Tuple[int, int]]:
        assert self.info is not None
        resolution = float(self.info["resolution"])
        cx = int(math.floor((x - float(self.info["origin_x"])) / resolution))
        cy = int(
            math.floor(
                (y - float(self.info["origin_y"])) / resolution
            )
        )
        cy = int(self.info["height"]) - 1 - cy
        if 0 <= cx < int(self.info["width"]) and 0 <= cy < int(self.info["height"]):
            return cx, cy
        return None


# ---------------------------------------------------------------------------
# Application
# ---------------------------------------------------------------------------


class MissionControl:
    PLANNER_FIELDS = [
        ("robot_radius", "Robot radius", "m"),
        ("safety_margin", "Safety margin", "m"),
        ("preferred_clearance", "Preferred clearance", "m"),
        ("cost_weight", "Wall cost weight", "x"),
        ("relax_radius", "Endpoint relax radius", "m"),
        ("max_start_snap", "Start snap", "m"),
        ("max_goal_snap", "Goal snap", "m"),
        ("path_spacing", "Path spacing", "m"),
    ]
    CONTROLLER_FIELDS = [
        ("max_linear", "Max linear speed", "m/s"),
        ("max_angular", "Max angular speed", "rad/s"),
        ("lookahead", "Lookahead", "m"),
        ("angle_threshold_deg", "Turn-in-place angle", "deg"),
        ("distance_lo", "Waypoint tolerance", "m"),
        ("distance_hi", "Hysteresis tolerance", "m"),
        ("arrival_tolerance", "Arrival radius", "m"),
        ("final_angle_tolerance_deg", "Final angle tolerance", "deg"),
        ("replan_period", "Replan period", "s"),
        ("max_replan_failures", "Max failed replans", ""),
        ("collision_guard", "Collision guard", "m"),
        ("collision_guard_exclude", "Guard exclusion near goal", "m"),
        ("stuck_timeout", "Stuck timeout", "s"),
    ]

    def __init__(
        self,
        root: tk.Tk,
        host: NavigationHost,
        bridge=None,
        *,
        offline: bool,
        map_name: str,
        screenshot: str = "",
        quit_after: float = 0.0,
        demo_goal: Optional[Point] = None,
        tab: str = "mission",
        class_names: Optional[Dict[int, str]] = None,
    ) -> None:
        self.root = root
        self.host = host
        self._class_names = dict(class_names) if class_names else load_class_names()
        self.bridge = bridge
        self.offline = offline
        self.map_name = map_name
        self.screenshot = screenshot
        self.quit_after = quit_after
        self.demo_goal = demo_goal
        self._closing = False
        self._map_version = -1
        self._last_message = ""
        self._snapshot: Dict[str, object] = {}
        self._extra: Dict[str, object] = {}
        self._manual_keys = set()
        self._manual_stop_job = None

        self.root.title("TurtleBot3 Mission Control")
        screen_width = self.root.winfo_screenwidth()
        screen_height = self.root.winfo_screenheight()
        width = min(1240, max(1040, screen_width - 80))
        height = min(820, max(680, screen_height - 80))
        self.root.geometry(f"{width}x{height}")
        self.root.minsize(980, 640)
        self.root.configure(bg=BG)
        self._configure_style()
        self.root.protocol("WM_DELETE_WINDOW", self.close)

        self._planner_vars = {
            name: tk.StringVar(value=self._format_value(getattr(host.planner, name)))
            for name, _, _ in self.PLANNER_FIELDS
        }
        self._controller_vars = {
            name: tk.StringVar(value=self._format_value(getattr(host.controller, name)))
            for name, _, _ in self.CONTROLLER_FIELDS
        }
        self._unknown_var = tk.BooleanVar(value=host.planner.unknown_is_obstacle)

        self._goal_x = tk.StringVar(value="")
        self._goal_y = tk.StringVar(value="")
        self._goal_yaw = tk.StringVar(value="0.0")
        self._auto_yaw = tk.BooleanVar(value=True)

        # Multi-waypoint mission queue.  The GUI owns the editable list and
        # hands it to ``NavigationHost.preview_mission`` for approval.
        self._waypoints: List[Waypoint] = []
        self._wp_dwell = tk.StringVar(value="0.0")
        self._wp_action = tk.StringVar(value="")
        self._click_adds = tk.BooleanVar(value=False)

        # Block-code rules: WHEN the camera sees <class> THEN rotate.
        self._rule_vars: List[Dict[str, tk.Variable]] = []
        self._rule_inputs: List[Tuple[tk.Widget, str]] = []
        self._rule_buttons: List[ttk.Widget] = []
        self._rules_editable: Optional[bool] = None
        self._rules_status = tk.StringVar(value="no rules active")

        self._info_vars = {
            "stops": tk.StringVar(value="-"),
            "distance": tk.StringVar(value="-"),
            "clearance": tk.StringVar(value="-"),
            "eta": tk.StringVar(value="-"),
            "planner": tk.StringVar(value="-"),
            "replans": tk.StringVar(value="-"),
        }

        self._build_ui()
        self._select_tab(tab)
        self._bind_keys()
        self.root.after(80, self._poll)
        if demo_goal is not None:
            self.root.after(500, self._load_demo_goal)
        if screenshot:
            self.root.after(1600, self._grab_screenshot)
        if quit_after > 0:
            self.root.after(int(quit_after * 1000), self.close)

    def _select_tab(self, name: str) -> None:
        names = {
            "mission": 0,
            "rules": 1,
            "tuning": 2,
            "manual": 3,
            "log": 4,
        }
        index = names.get(str(name).lower())
        if index is not None:
            self.notebook.select(index)

    # -- styling -------------------------------------------------------------

    def _configure_style(self) -> None:
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TFrame", background=BG)
        style.configure("Card.TFrame", background=PANEL)
        style.configure("TLabel", background=BG, foreground=INK, font=("TkDefaultFont", 10))
        style.configure("Card.TLabel", background=PANEL, foreground=INK)
        style.configure("Muted.TLabel", foreground=MUTED, background=BG, font=("TkDefaultFont", 9))
        style.configure("CardMuted.TLabel", foreground=MUTED, background=PANEL, font=("TkDefaultFont", 9))
        style.configure("Title.TLabel", font=("TkDefaultFont", 18, "bold"))
        style.configure("Subtitle.TLabel", font=("TkDefaultFont", 10))
        style.configure("Section.TLabel", font=("TkDefaultFont", 11, "bold"))
        style.configure("TButton", padding=(10, 6))
        style.configure("Accent.TButton", font=("TkDefaultFont", 11, "bold"))
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", padding=(14, 7), font=("TkDefaultFont", 10))
        style.configure("TLabelframe", background=PANEL, borderwidth=1, relief="solid")
        style.configure(
            "TLabelframe.Label", background=PANEL, foreground=INK, font=("TkDefaultFont", 10, "bold")
        )

    def _card(self, parent) -> ttk.Frame:
        return ttk.Frame(parent, style="Card.TFrame", padding=12)

    # -- UI ------------------------------------------------------------------

    def _build_ui(self) -> None:
        header = ttk.Frame(self.root, padding=(16, 12, 16, 6))
        header.pack(fill="x")
        header.columnconfigure(1, weight=1)
        ttk.Label(header, text="TurtleBot3 Mission Control", style="Title.TLabel").grid(
            row=0, column=0, sticky="w"
        )
        ttk.Label(
            header,
            text="Click the map -> review the A* path -> Approve & Go",
            style="Subtitle.TLabel",
            foreground=MUTED,
        ).grid(row=1, column=0, sticky="w", pady=(2, 0))

        self.connection_label = ttk.Label(header, text="starting...", style="Muted.TLabel")
        self.connection_label.grid(row=0, column=1, rowspan=2, sticky="e")

        body = ttk.Frame(self.root, padding=(16, 6, 16, 8))
        body.pack(fill="both", expand=True)
        body.columnconfigure(0, weight=1)
        body.rowconfigure(0, weight=1)

        left = ttk.Frame(body)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        left.rowconfigure(0, weight=1)
        left.columnconfigure(0, weight=1)

        self.map_canvas = MapCanvas(left, self._on_map_goal, self._on_map_yaw)
        self.map_canvas.frame.grid(row=0, column=0, sticky="nsew")

        zoom = ttk.Frame(left)
        zoom.grid(row=1, column=0, sticky="ew", pady=(6, 0))
        ttk.Label(zoom, text="Map zoom", style="Muted.TLabel").pack(side="left")
        ttk.Button(zoom, text="-", width=3, command=lambda: self.map_canvas.zoom(-1)).pack(
            side="left", padx=(8, 2)
        )
        ttk.Button(zoom, text="+", width=3, command=lambda: self.map_canvas.zoom(1)).pack(
            side="left"
        )
        ttk.Label(
            zoom,
            text="left click: goal   right click: goal yaw   ctrl+wheel: zoom",
            style="Muted.TLabel",
        ).pack(side="right")

        self.sidebar = ttk.Frame(body, width=430)
        self.sidebar.grid(row=0, column=1, sticky="nsew")
        self.sidebar.grid_propagate(False)
        self.sidebar.columnconfigure(0, weight=1)
        self.sidebar.rowconfigure(0, weight=1)

        self.notebook = ttk.Notebook(self.sidebar)
        self.notebook.grid(row=0, column=0, sticky="nsew")
        self._build_mission_tab()
        self._build_rules_tab()
        self._build_tuning_tab()
        self._build_manual_tab()
        self._build_log_tab()
        self._sync_auto_yaw()

        status = ttk.Frame(self.root, padding=(16, 4, 16, 10))
        status.pack(fill="x")
        self.phase_label = tk.Label(
            status,
            text="IDLE",
            bg="#e8eaed",
            fg="#3c444d",
            font=("TkDefaultFont", 10, "bold"),
            padx=12,
            pady=4,
        )
        self.phase_label.pack(side="left")
        self.pose_label = ttk.Label(status, text="pose: waiting for TF", style="Muted.TLabel")
        self.pose_label.pack(side="left", padx=12)
        self.camera_label = ttk.Label(
            status, text="camera: waiting for /yolo/result", style="Muted.TLabel"
        )
        self.camera_label.pack(side="left", padx=8)
        self.route_label = ttk.Label(status, text="", style="Muted.TLabel")
        self.route_label.pack(side="left", padx=8)
        self.mode_label = ttk.Label(
            status,
            text="OFFLINE PREVIEW" if self.offline else "ROS",
            style="Muted.TLabel",
        )
        self.mode_label.pack(side="right")

    def _build_mission_tab(self) -> None:
        scroll = ScrollableFrame(self.notebook)
        self.notebook.add(scroll, text="Mission")
        tab = scroll.inner
        tab.columnconfigure(0, weight=1)

        goal = ttk.LabelFrame(tab, text=" Goal ", padding=10)
        goal.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        goal.columnconfigure(1, weight=1)
        goal.columnconfigure(3, weight=1)

        ttk.Label(goal, text="x (m)").grid(row=0, column=0, sticky="w")
        self.goal_x_entry = ttk.Entry(goal, textvariable=self._goal_x, width=10)
        self.goal_x_entry.grid(row=0, column=1, sticky="ew", padx=(4, 10))
        ttk.Label(goal, text="y (m)").grid(row=0, column=2, sticky="w")
        self.goal_y_entry = ttk.Entry(goal, textvariable=self._goal_y, width=10)
        self.goal_y_entry.grid(row=0, column=3, sticky="ew", padx=(4, 0))

        ttk.Label(goal, text="Final yaw (deg)").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.goal_yaw_entry = ttk.Entry(goal, textvariable=self._goal_yaw, width=10)
        self.goal_yaw_entry.grid(row=1, column=1, sticky="ew", padx=(4, 10), pady=(8, 0))
        auto = ttk.Checkbutton(
            goal,
            text="face travel direction",
            variable=self._auto_yaw,
            command=self._sync_auto_yaw,
        )
        auto.grid(row=1, column=2, columnspan=2, sticky="w", pady=(8, 0))

        actions = ttk.Frame(goal, style="Card.TFrame")
        actions.grid(row=2, column=0, columnspan=4, sticky="ew", pady=(10, 0))
        self.plan_button = ttk.Button(
            actions, text="Plan preview  (P)", style="Accent.TButton", command=self.plan
        )
        self.plan_button.pack(side="left")
        ttk.Label(
            actions,
            text="   nothing moves until approval",
            style="CardMuted.TLabel",
        ).pack(side="left", padx=4)

        stops = ttk.LabelFrame(tab, text=" Waypoints ", padding=10)
        stops.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        stops.columnconfigure(1, weight=1)
        stops.columnconfigure(3, weight=1)

        self.waypoint_tree = ttk.Treeview(
            stops,
            columns=("n", "x", "y", "dwell", "action"),
            show="headings",
            height=4,
            selectmode="browse",
        )
        for name, label, width, anchor in (
            ("n", "#", 30, "center"),
            ("x", "x", 62, "center"),
            ("y", "y", 62, "center"),
            ("dwell", "dwell", 52, "center"),
            ("action", "action", 96, "w"),
        ):
            self.waypoint_tree.heading(name, text=label)
            self.waypoint_tree.column(
                name, width=width, anchor=anchor, stretch=(name == "action")
            )
        self.waypoint_tree.grid(row=0, column=0, columnspan=4, sticky="ew")
        self.waypoint_tree.tag_configure("current", background="#d5f0e5")
        self.waypoint_tree.tag_configure("done", foreground="#8a949e")

        ttk.Label(stops, text="Dwell (s)").grid(
            row=1, column=0, sticky="w", pady=(8, 0)
        )
        ttk.Entry(stops, textvariable=self._wp_dwell, width=7).grid(
            row=1, column=1, sticky="w", padx=(4, 10), pady=(8, 0)
        )
        ttk.Label(stops, text="Action tag").grid(
            row=1, column=2, sticky="w", pady=(8, 0)
        )
        ttk.Entry(stops, textvariable=self._wp_action, width=12).grid(
            row=1, column=3, sticky="ew", padx=(4, 0), pady=(8, 0)
        )

        edit = ttk.Frame(stops, style="Card.TFrame")
        edit.grid(row=2, column=0, columnspan=4, sticky="ew", pady=(8, 0))
        ttk.Button(
            edit,
            text="Add goal",
            command=lambda: self.add_waypoint(None),
        ).pack(side="left")
        ttk.Button(edit, text="Remove", command=self.remove_waypoint).pack(
            side="left", padx=(4, 0)
        )
        ttk.Button(edit, text="Clear", command=self.clear_waypoints).pack(
            side="left", padx=(4, 0)
        )
        ttk.Button(
            edit, text="Up", width=3, command=lambda: self.move_waypoint(-1)
        ).pack(side="right")
        ttk.Button(
            edit, text="Down", width=5, command=lambda: self.move_waypoint(1)
        ).pack(side="right", padx=(0, 4))

        ttk.Checkbutton(
            stops,
            text="map click adds a stop",
            variable=self._click_adds,
        ).grid(row=3, column=0, columnspan=4, sticky="w", pady=(8, 0))

        preview = ttk.LabelFrame(tab, text=" Preview ", padding=10)
        preview.grid(row=2, column=0, sticky="ew", pady=(0, 8))
        preview.columnconfigure(1, weight=1)
        rows = [
            ("Stops", "stops"),
            ("Route length", "distance"),
            ("Minimum clearance", "clearance"),
            ("Time (lower bound)", "eta"),
            ("Planner", "planner"),
            ("Replans / failures", "replans"),
        ]
        for row, (label, key) in enumerate(rows):
            ttk.Label(preview, text=label).grid(row=row, column=0, sticky="w", pady=1)
            ttk.Label(
                preview, textvariable=self._info_vars[key], style="Card.TLabel"
            ).grid(row=row, column=1, sticky="e", pady=1)

        self.message_label = ttk.Label(
            preview,
            text="Set a goal to preview a path.",
            style="CardMuted.TLabel",
            wraplength=360,
            justify="left",
        )
        self.message_label.grid(row=len(rows), column=0, columnspan=2, sticky="w", pady=(8, 0))

        approval = ttk.LabelFrame(tab, text=" Approval ", padding=10)
        approval.grid(row=3, column=0, sticky="ew")
        approval.columnconfigure(0, weight=1)
        approval.columnconfigure(1, weight=1)

        self.approve_button = tk.Button(
            approval,
            text="APPROVE & GO",
            bg="#12805c",
            fg="white",
            activebackground="#0d6548",
            activeforeground="white",
            disabledforeground="#c9d4cf",
            font=("TkDefaultFont", 12, "bold"),
            relief="flat",
            padx=8,
            pady=10,
            command=self.approve,
        )
        self.approve_button.grid(row=0, column=0, columnspan=2, sticky="ew", pady=(0, 6))

        self.pause_button = ttk.Button(
            approval, text="Pause  (Space)", command=self.pause_resume
        )
        self.pause_button.grid(row=1, column=0, sticky="ew", padx=(0, 4))
        self.stop_button = tk.Button(
            approval,
            text="STOP  (Esc)",
            bg="#c62828",
            fg="white",
            activebackground="#9d1f1f",
            activeforeground="white",
            font=("TkDefaultFont", 11, "bold"),
            relief="flat",
            padx=8,
            pady=7,
            command=self.stop,
        )
        self.stop_button.grid(row=1, column=1, sticky="ew", padx=(4, 0))

    def _build_rules_tab(self) -> None:
        scroll = ScrollableFrame(self.notebook)
        self.notebook.add(scroll, text="Rules")
        tab = scroll.inner
        tab.columnconfigure(0, weight=1)

        intro = ttk.LabelFrame(tab, text=" Camera rules ", padding=10)
        intro.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        intro.columnconfigure(0, weight=1)
        ttk.Label(
            intro,
            text=(
                "The waypoint finishes first, then the camera decides. Give each "
                "stop a dwell of 1 s or more so YOLO can see the object. Use "
                "+ step for a sequence such as 60 left, delay 1 s, 30 right."
            ),
            style="CardMuted.TLabel",
            wraplength=380,
            justify="left",
        ).grid(row=0, column=0, sticky="w")
        ttk.Label(
            intro, textvariable=self._rules_status, style="CardMuted.TLabel"
        ).grid(row=1, column=0, sticky="w", pady=(6, 0))

        self._rules_frame = ttk.Frame(tab)
        self._rules_frame.grid(row=1, column=0, sticky="ew")
        self._rules_frame.columnconfigure(0, weight=1)

        buttons = ttk.Frame(tab)
        buttons.grid(row=2, column=0, sticky="ew", pady=(8, 0))
        self._rule_buttons: List[ttk.Widget] = []
        add = ttk.Button(buttons, text="+ Add block", command=self.add_rule_block)
        add.pack(side="left")
        apply = ttk.Button(buttons, text="Apply rules", command=self.apply_rules)
        apply.pack(side="left", padx=(6, 0))
        self._rule_buttons.extend([add, apply])

        self._rebuild_rule_rows([("any", [("left", 90.0)])])

    # -- block-code rules ----------------------------------------------------

    def _collect_rule_values(self) -> List[Tuple[str, List[Tuple[str, float]]]]:
        values: List[Tuple[str, List[Tuple[str, float]]]] = []
        for row in self._rule_vars:
            steps: List[Tuple[str, float]] = []
            for step in row["steps"]:
                try:
                    degrees = abs(float(step["degrees"].get() or 0.0))
                except ValueError:
                    degrees = 0.0
                steps.append((step["direction"].get(), degrees))
            values.append((row["detect"].get().strip() or "any", steps))
        return values

    def _rebuild_rule_rows(
        self, values: Sequence[Tuple[str, Sequence[Tuple[str, float]]]]
    ) -> None:
        for child in self._rules_frame.winfo_children():
            child.destroy()
        self._rule_vars = []
        self._rule_inputs = []
        classes = ["any"] + list(self._class_names.values())
        for index, (detect, steps) in enumerate(values):
            self._build_rule_row(index, detect, list(steps), classes)
        self._rules_editable = None

    def _build_rule_row(
        self,
        index: int,
        detect: str,
        steps: Sequence[Tuple[str, float]],
        classes: Sequence[str],
    ) -> None:
        card = ttk.Frame(self._rules_frame, style="Card.TFrame", padding=8)
        card.grid(row=index, column=0, sticky="ew", pady=3)
        card.columnconfigure(7, weight=1)

        detect_var = tk.StringVar(value=detect)
        tk.Label(
            card,
            text="WHEN",
            bg="#2767d8",
            fg="white",
            padx=6,
            pady=2,
            font=("TkDefaultFont", 8, "bold"),
        ).grid(row=0, column=0, sticky="w")
        ttk.Label(card, text="camera sees", style="CardMuted.TLabel").grid(
            row=0, column=1, padx=(6, 2)
        )
        target = ttk.Combobox(
            card, textvariable=detect_var, values=list(classes), width=8
        )
        target.grid(row=0, column=2)
        tk.Label(card, text="\u279c", bg=PANEL).grid(row=0, column=3, padx=6)
        tk.Label(
            card,
            text="THEN",
            bg="#12805c",
            fg="white",
            padx=6,
            pady=2,
            font=("TkDefaultFont", 8, "bold"),
        ).grid(row=0, column=4, sticky="w")
        ttk.Label(card, text="turn", style="CardMuted.TLabel").grid(
            row=0, column=5, padx=(6, 2)
        )
        add_step = ttk.Button(
            card,
            text="+ step",
            command=lambda index=index: self.add_rule_step(index),
        )
        add_step.grid(row=0, column=6)
        remove = ttk.Button(
            card,
            text="Remove block",
            command=lambda index=index: self.remove_rule_block(index),
        )
        remove.grid(row=0, column=7, sticky="e")

        row_vars: Dict[str, object] = {"detect": detect_var, "steps": []}
        for step_index, (direction, degrees) in enumerate(steps):
            direction_var = tk.StringVar(value=direction)
            degrees_var = tk.StringVar(value=f"{degrees:.0f}")
            unit_var = tk.StringVar(
                value="s" if direction == "delay" else "deg"
            )
            row = 1 + step_index
            ttk.Label(card, text=f"{step_index + 1}.").grid(
                row=row, column=0, sticky="w", pady=(4, 0)
            )
            turn_dir = ttk.Combobox(
                card,
                textvariable=direction_var,
                values=["left", "right", "delay"],
                width=6,
                state="readonly",
            )
            turn_dir.grid(
                row=row,
                column=1,
                columnspan=2,
                sticky="w",
                padx=(6, 0),
                pady=(4, 0),
            )
            deg_entry = ttk.Entry(card, textvariable=degrees_var, width=5)
            deg_entry.grid(row=row, column=3, sticky="w", pady=(4, 0))
            ttk.Label(
                card, textvariable=unit_var, style="CardMuted.TLabel"
            ).grid(row=row, column=4, sticky="w", padx=(2, 0), pady=(4, 0))
            if len(steps) > 1:
                drop = ttk.Button(
                    card,
                    text="\u00d7",
                    width=2,
                    command=lambda index=index, step_index=step_index: (
                        self.remove_rule_step(index, step_index)
                    ),
                )
                drop.grid(row=row, column=5, sticky="w", pady=(4, 0))
                self._rule_inputs.append((drop, "normal"))
            row_vars["steps"].append(  # type: ignore[attr-defined]
                {"direction": direction_var, "degrees": degrees_var}
            )
            self._rule_inputs.extend([(turn_dir, "readonly"), (deg_entry, "normal")])
            turn_dir.bind(
                "<<ComboboxSelected>>",
                lambda _e, unit=unit_var, direction=direction_var: (
                    self._sync_step_unit(unit, direction)
                ),
            )
            for widget in (deg_entry,):
                widget.bind("<Return>", lambda _e: self.apply_rules(quiet=True))
                widget.bind("<FocusOut>", lambda _e: self.apply_rules(quiet=True))

        self._rule_vars.append(row_vars)  # type: ignore[arg-type]
        self._rule_inputs.extend(
            [(target, "normal"), (add_step, "normal"), (remove, "normal")]
        )
        target.bind("<<ComboboxSelected>>", lambda _e: self.apply_rules(quiet=True))
        target.bind("<Return>", lambda _e: self.apply_rules(quiet=True))
        target.bind("<FocusOut>", lambda _e: self.apply_rules(quiet=True))

    def _sync_step_unit(
        self, unit_var: tk.StringVar, direction_var: tk.StringVar
    ) -> None:
        unit_var.set("s" if direction_var.get() == "delay" else "deg")
        self.apply_rules(quiet=True)

    def add_rule_block(self) -> None:
        values = self._collect_rule_values()
        values.append(("any", [("left", 90.0)]))
        self._rebuild_rule_rows(values)
        self.apply_rules(quiet=True)

    def add_rule_step(self, index: int) -> None:
        values = self._collect_rule_values()
        if 0 <= index < len(values):
            values[index][1].append(("left", 90.0))
        self._rebuild_rule_rows(values)
        self.apply_rules(quiet=True)

    def remove_rule_step(self, index: int, step_index: int) -> None:
        values = self._collect_rule_values()
        if 0 <= index < len(values) and len(values[index][1]) > 1:
            del values[index][1][step_index]
        self._rebuild_rule_rows(values)
        self.apply_rules(quiet=True)

    def remove_rule_block(self, index: int) -> None:
        values = self._collect_rule_values()
        if 0 <= index < len(values):
            del values[index]
        self._rebuild_rule_rows(values)
        self.apply_rules(quiet=True)

    def apply_rules(self, quiet: bool = False) -> None:
        rules = [
            Rule(
                detect=detect,
                steps=tuple(
                    RuleStep("delay", value)
                    if kind == "delay"
                    else RuleStep(
                        "turn", value if kind == "left" else -value
                    )
                    for kind, value in steps
                ),
            )
            for detect, steps in self._collect_rule_values()
        ]
        ok, message = self.host.set_rules(rules)
        if ok:
            self._rules_status.set(
                f"{len(rules)} rule block(s) active" if rules else "no rules active"
            )
        else:
            self._rules_status.set(f"not applied: {message}")
        if not quiet:
            self._log(message)

    def _set_rule_editable(self, editable: bool) -> None:
        if self._rules_editable == editable:
            return
        self._rules_editable = editable
        for widget, base in self._rule_inputs:
            if widget.winfo_exists():
                widget.configure(state=base if editable else "disabled")
        for button in self._rule_buttons:
            if button.winfo_exists():
                button.configure(state="normal" if editable else "disabled")

    def _build_tuning_tab(self) -> None:
        scroll = ScrollableFrame(self.notebook)
        self.notebook.add(scroll, text="Tuning")
        tab = scroll.inner
        tab.columnconfigure(0, weight=1)

        planner = ttk.LabelFrame(tab, text=" Planner ", padding=10)
        planner.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        planner.columnconfigure(1, weight=1)
        for row, (name, label, unit) in enumerate(self.PLANNER_FIELDS):
            text = f"{label} ({unit})" if unit else label
            ttk.Label(planner, text=text).grid(row=row, column=0, sticky="w", pady=2)
            ttk.Entry(planner, textvariable=self._planner_vars[name], width=9).grid(
                row=row, column=1, sticky="e", pady=2
            )
        ttk.Checkbutton(
            planner,
            text="unknown cells are obstacles",
            variable=self._unknown_var,
        ).grid(
            row=len(self.PLANNER_FIELDS),
            column=0,
            columnspan=2,
            sticky="w",
            pady=(6, 0),
        )

        controller = ttk.LabelFrame(tab, text=" Controller & safety ", padding=10)
        controller.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        controller.columnconfigure(1, weight=1)
        for row, (name, label, unit) in enumerate(self.CONTROLLER_FIELDS):
            text = f"{label} ({unit})" if unit else label
            ttk.Label(controller, text=text).grid(row=row, column=0, sticky="w", pady=1)
            ttk.Entry(controller, textvariable=self._controller_vars[name], width=9).grid(
                row=row, column=1, sticky="e", pady=1
            )

        buttons = ttk.Frame(tab)
        buttons.grid(row=2, column=0, sticky="ew")
        ttk.Button(buttons, text="Apply parameters", command=self.apply_params).pack(
            side="left"
        )
        ttk.Button(buttons, text="Reset defaults", command=self.reset_params).pack(
            side="left", padx=6
        )
        ttk.Label(
            tab,
            text=(
                "Planning clearance = robot radius + safety margin. "
                "Parameters can only be applied while stopped."
            ),
            style="Muted.TLabel",
            wraplength=390,
        ).grid(row=3, column=0, sticky="w", pady=(8, 0))

    def _build_manual_tab(self) -> None:
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text="Manual")
        tab.columnconfigure(0, weight=1)

        ttk.Label(
            tab,
            text="Hold a button (or W/A/S/D) to jog. Release to stop.",
            style="Muted.TLabel",
            wraplength=390,
        ).grid(row=0, column=0, sticky="w", pady=(0, 8))

        speeds = ttk.LabelFrame(tab, text=" Jog speed ", padding=8)
        speeds.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        speeds.columnconfigure(1, weight=1)
        self.manual_linear = tk.DoubleVar(value=0.10)
        self.manual_angular = tk.DoubleVar(value=0.5)
        ttk.Label(speeds, text="linear (m/s)").grid(row=0, column=0, sticky="w")
        ttk.Scale(
            speeds, from_=0.03, to=0.30, variable=self.manual_linear, orient="horizontal"
        ).grid(row=0, column=1, sticky="ew", padx=6)
        ttk.Label(speeds, text="turn (rad/s)").grid(row=1, column=0, sticky="w")
        ttk.Scale(
            speeds, from_=0.15, to=1.5, variable=self.manual_angular, orient="horizontal"
        ).grid(row=1, column=1, sticky="ew", padx=6)

        pad = ttk.Frame(tab)
        pad.grid(row=2, column=0, pady=10)
        for column in range(3):
            pad.columnconfigure(column, weight=1)

        def jog_button(text, row, column, linear, angular):
            button = tk.Button(
                pad,
                text=text,
                width=6,
                height=2,
                font=("TkDefaultFont", 12, "bold"),
                relief="raised",
                bg="#e9edf2",
                activebackground="#cfd8e3",
            )
            button.grid(row=row, column=column, padx=3, pady=3)
            button.bind(
                "<ButtonPress-1>",
                lambda _event, l=linear, a=angular: self._jog_press(l, a),
            )
            button.bind("<ButtonRelease-1>", lambda _event: self._jog_release())
            return button

        jog_button("^", 0, 1, 1.0, 0.0)
        jog_button("<", 1, 0, 0.0, 1.0)
        jog_button("v", 2, 1, -1.0, 0.0)
        jog_button(">", 1, 2, 0.0, -1.0)
        ttk.Label(
            tab,
            text=(
                "Forward/back use the linear jog speed; left/right use the turn "
                "speed. Manual mode clears any approved path."
            ),
            style="Muted.TLabel",
            wraplength=390,
        ).grid(row=3, column=0, sticky="w")

    def _build_log_tab(self) -> None:
        tab = ttk.Frame(self.notebook, padding=10)
        self.notebook.add(tab, text="Log")
        tab.rowconfigure(0, weight=1)
        tab.columnconfigure(0, weight=1)
        self.log_text = tk.Text(
            tab,
            height=20,
            wrap="word",
            bg="#10151b",
            fg="#d7e0ea",
            insertbackground="#d7e0ea",
            relief="flat",
            padx=8,
            pady=8,
            font=("TkFixedFont", 9),
        )
        self.log_text.grid(row=0, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(tab, orient="vertical", command=self.log_text.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=scroll.set, state="disabled")

    # -- keyboard ------------------------------------------------------------

    def _bind_keys(self) -> None:
        self.root.bind("<KeyPress>", self._key_press)
        self.root.bind("<KeyRelease>", self._key_release)
        self.root.bind("<FocusOut>", lambda _event: self._stop_manual_safely())
        self.root.bind("<Unmap>", lambda _event: self._stop_manual_safely())

    def _typing(self) -> bool:
        widget = self.root.focus_get()
        return isinstance(widget, (tk.Entry, ttk.Entry, tk.Text, tk.Spinbox))

    def _key_press(self, event) -> None:
        key = event.keysym.lower()
        if key == "escape":
            self.stop()
            return
        if self._typing():
            return
        if key == "space":
            self.pause_resume()
            return
        if key == "p":
            self.plan()
            return
        if key in ("w", "a", "s", "d"):
            if self._snapshot.get("phase") == "driving":
                return
            if self._manual_stop_job is not None:
                self.root.after_cancel(self._manual_stop_job)
                self._manual_stop_job = None
            self._manual_keys.add(key)
            self._apply_manual_keys()

    def _apply_manual_keys(self) -> None:
        if not self._manual_keys:
            self.host.jog(0.0, 0.0)
            return
        forward = (1.0 if "w" in self._manual_keys else 0.0) - (
            1.0 if "s" in self._manual_keys else 0.0
        )
        turn = (1.0 if "a" in self._manual_keys else 0.0) - (
            1.0 if "d" in self._manual_keys else 0.0
        )
        self.host.jog(
            forward * float(self.manual_linear.get()),
            turn * float(self.manual_angular.get()),
        )

    def _key_release(self, event) -> None:
        key = event.keysym.lower()
        if key in self._manual_keys:
            self._manual_keys.discard(key)
            # X11 auto-repeat produces release/press pairs. Delay the stop so a
            # repeated press can cancel it instead of making the robot stutter.
            if self._manual_keys:
                self._apply_manual_keys()
            elif self._manual_stop_job is None:
                self._manual_stop_job = self.root.after(
                    120, self._stop_manual_if_idle
                )

    def _stop_manual_if_idle(self) -> None:
        self._manual_stop_job = None
        if not self._manual_keys and self.host.phase == Phase.MANUAL:
            self.host.jog(0.0, 0.0)

    def _stop_manual_safely(self) -> None:
        if self._manual_stop_job is not None:
            self.root.after_cancel(self._manual_stop_job)
            self._manual_stop_job = None
        self._manual_keys.clear()
        if self.host.phase == Phase.MANUAL:
            self.host.jog(0.0, 0.0)
            self._log("Manual jog stopped (focus lost).")

    # -- actions -------------------------------------------------------------

    def _sync_auto_yaw(self) -> None:
        if self._auto_yaw.get():
            self.goal_yaw_entry.configure(state="disabled")
        else:
            self.goal_yaw_entry.configure(state="normal")

    def _parse_goal(self) -> Optional[Point]:
        try:
            x = float(self._goal_x.get())
            y = float(self._goal_y.get())
        except ValueError:
            messagebox.showerror("Invalid goal", "Goal x and y must be numbers.")
            return None
        return x, y

    def _waypoints_editable(self) -> bool:
        return self.host.phase not in (
            Phase.DRIVING,
            Phase.DWELL,
            Phase.TURNING,
            Phase.WAITING,
            Phase.PAUSED,
            Phase.MANUAL,
        )

    def _refresh_waypoints(self) -> None:
        for item in self.waypoint_tree.get_children():
            self.waypoint_tree.delete(item)
        for index, waypoint in enumerate(self._waypoints):
            self.waypoint_tree.insert(
                "",
                "end",
                iid=str(index),
                values=(
                    index + 1,
                    f"{waypoint.x:.2f}",
                    f"{waypoint.y:.2f}",
                    f"{waypoint.dwell:.1f}" if waypoint.dwell else "-",
                    waypoint.action or "",
                ),
            )

    def _queue_changed(self) -> None:
        """Apply a queue edit and drop any stale mission preview."""
        self._refresh_waypoints()
        if self.host.phase == Phase.PREVIEW:
            self.host.cancel()
            self._snapshot = self.host.snapshot()
            self._log("Mission changed: preview again before approving.")

    def add_waypoint(self, point: Optional[Point]) -> None:
        if not self._waypoints_editable():
            self._log("Stop the robot before editing the mission.")
            return
        if point is None:
            point = self._parse_goal()
            if point is None:
                return
        try:
            dwell = max(0.0, float(self._wp_dwell.get() or 0.0))
        except ValueError:
            messagebox.showerror("Invalid dwell", "Dwell must be a number of seconds.")
            return
        self._waypoints.append(
            Waypoint(
                x=point[0],
                y=point[1],
                dwell=dwell,
                action=self._wp_action.get().strip(),
            )
        )
        self._queue_changed()
        self._log(
            f"Added stop {len(self._waypoints)} at "
            f"({point[0]:.2f}, {point[1]:.2f})"
            + (f", dwell {dwell:.1f} s" if dwell else "")
            + (f", action {self._wp_action.get().strip()}" if self._wp_action.get().strip() else "")
        )

    def _selected_waypoint(self) -> Optional[int]:
        selection = self.waypoint_tree.selection()
        if not selection:
            return None
        return int(selection[0])

    def remove_waypoint(self) -> None:
        if not self._waypoints_editable():
            self._log("Stop the robot before editing the mission.")
            return
        index = self._selected_waypoint()
        if index is None or index >= len(self._waypoints):
            self._log("Select a waypoint to remove.")
            return
        del self._waypoints[index]
        self._queue_changed()

    def clear_waypoints(self) -> None:
        if not self._waypoints_editable():
            self._log("Stop the robot before editing the mission.")
            return
        self._waypoints = []
        self._queue_changed()
        self._log("Mission queue cleared.")

    def move_waypoint(self, delta: int) -> None:
        if not self._waypoints_editable():
            self._log("Stop the robot before editing the mission.")
            return
        index = self._selected_waypoint()
        if index is None:
            self._log("Select a waypoint to reorder.")
            return
        target = index + delta
        if not 0 <= target < len(self._waypoints):
            return
        self._waypoints[index], self._waypoints[target] = (
            self._waypoints[target],
            self._waypoints[index],
        )
        self._queue_changed()
        if self.waypoint_tree.exists(str(target)):
            self.waypoint_tree.selection_set(str(target))

    def plan(self) -> None:
        if self._waypoints:
            self._plan_mission()
            return
        goal = self._parse_goal()
        if goal is None:
            return
        try:
            yaw = math.radians(float(self._goal_yaw.get()))
        except ValueError:
            messagebox.showerror("Invalid yaw", "Final yaw must be a number in degrees.")
            return
        self.root.configure(cursor="watch")
        self.root.update_idletasks()
        try:
            ok, message = self.host.preview(
                goal, yaw, auto_yaw=self._auto_yaw.get()
            )
        finally:
            self.root.configure(cursor="")
        snapshot = self.host.snapshot()
        if self._auto_yaw.get() and snapshot.get("goal_yaw") is not None:
            self._goal_yaw.set(f"{math.degrees(float(snapshot['goal_yaw'])):.1f}")
        if not ok:
            self._log(message)
        else:
            self._log(
                f"Preview {snapshot['mission_length']:.2f} m, "
                f"clearance {snapshot['min_clearance']:.2f} m"
            )

    def _plan_mission(self) -> None:
        self.root.configure(cursor="watch")
        self.root.update_idletasks()
        try:
            ok, message = self.host.preview_mission(
                self._waypoints, auto_yaw=self._auto_yaw.get()
            )
        finally:
            self.root.configure(cursor="")
        snapshot = self.host.snapshot()
        if not ok:
            self._log(message)
            return
        last = snapshot["waypoints"][-1]
        self._goal_x.set(f"{last['x']:.3f}")
        self._goal_y.set(f"{last['y']:.3f}")
        if self._auto_yaw.get():
            self._goal_yaw.set(f"{math.degrees(float(last['yaw'])):.1f}")
        self._log(
            f"Mission preview: {int(snapshot['mission_count'])} stops, "
            f"{float(snapshot['mission_total_length']):.2f} m, "
            f"{float(snapshot['mission_dwell_total']):.1f} s dwell"
        )

    def _on_map_goal(self, point: Point) -> None:
        if self._snapshot.get("phase") in (
            "driving",
            "dwell",
            "turning",
            "waiting",
            "paused",
            "manual",
        ):
            self._log("Stop the robot before choosing a new goal.")
            return
        self._goal_x.set(f"{point[0]:.3f}")
        self._goal_y.set(f"{point[1]:.3f}")
        if self._click_adds.get():
            self.add_waypoint(point)
            return
        if self._waypoints:
            self._log(
                "Mission queue is not empty: tick 'map click adds a stop' to "
                "append, or Clear it to plan a single goal."
            )
            return
        self.plan()

    def _on_map_yaw(self, point: Point) -> None:
        if self._waypoints:
            if not self._waypoints_editable():
                self._log("Stop the robot before editing the mission.")
                return
            last = self._waypoints[-1]
            yaw = math.atan2(point[1] - last.y, point[0] - last.x)
            self._auto_yaw.set(False)
            self._sync_auto_yaw()
            self._waypoints[-1] = Waypoint(
                x=last.x,
                y=last.y,
                yaw=yaw,
                dwell=last.dwell,
                action=last.action,
                label=last.label,
            )
            self._goal_yaw.set(f"{math.degrees(yaw):.1f}")
            self._queue_changed()
            self._log(f"Final yaw of stop {len(self._waypoints)} set to {math.degrees(yaw):.1f} deg.")
            return
        goal = self.host.snapshot().get("goal")
        if not goal:
            self._log("Left-click to place a goal before setting its yaw.")
            return
        yaw = math.atan2(point[1] - goal[1], point[0] - goal[0])
        self._auto_yaw.set(False)
        self._sync_auto_yaw()
        self._goal_yaw.set(f"{math.degrees(yaw):.1f}")
        self.host.set_goal_yaw(yaw)
        self._log(f"Final yaw set to {math.degrees(yaw):.1f} deg.")

    def approve(self) -> None:
        ok, message = self.host.approve()
        self._log(message)
        if not ok:
            messagebox.showwarning("Cannot start", message)

    def pause_resume(self) -> None:
        ok, message = self.host.pause_resume()
        self._log(message)

    def stop(self) -> None:
        self.host.cancel()
        self._log("STOP: zero velocity requested.")

    def _jog_press(self, linear: float, angular: float) -> None:
        if self._snapshot.get("phase") in (
            "driving",
            "dwell",
            "turning",
            "waiting",
        ):
            self._log("Stop the approved path before manual jogging.")
            return
        if linear:
            linear = math.copysign(float(self.manual_linear.get()), linear)
        if angular:
            angular = math.copysign(float(self.manual_angular.get()), angular)
        self.host.jog(linear, angular)

    def _jog_release(self) -> None:
        self.host.jog(0.0, 0.0)

    # -- parameters ----------------------------------------------------------

    @staticmethod
    def _format_value(value) -> str:
        if isinstance(value, bool):
            return "1" if value else "0"
        if isinstance(value, int):
            return str(value)
        return f"{float(value):g}"

    def _collect_params(self):
        try:
            planner_values = {
                name: float(self._planner_vars[name].get())
                for name, _, _ in self.PLANNER_FIELDS
            }
            planner_values["unknown_is_obstacle"] = bool(self._unknown_var.get())
            controller_values = {}
            for name, _, _ in self.CONTROLLER_FIELDS:
                raw = self._controller_vars[name].get().strip()
                if name == "max_replan_failures":
                    controller_values[name] = int(float(raw))
                else:
                    controller_values[name] = float(raw)
        except ValueError:
            messagebox.showerror(
                "Invalid parameter", "All parameter fields must be numbers."
            )
            return None
        return PlannerParams(**planner_values), ControllerParams(**controller_values)

    def apply_params(self) -> None:
        params = self._collect_params()
        if params is None:
            return
        ok, message = self.host.apply_params(*params)
        self._log(message)
        if not ok:
            messagebox.showwarning("Parameters not applied", message)
            return
        # Reflect clamped values back into the form.
        for name, _, _ in self.PLANNER_FIELDS:
            self._planner_vars[name].set(
                self._format_value(getattr(self.host.planner, name))
            )
        for name, _, _ in self.CONTROLLER_FIELDS:
            self._controller_vars[name].set(
                self._format_value(getattr(self.host.controller, name))
            )
        self._unknown_var.set(self.host.planner.unknown_is_obstacle)
        self._log(
            f"Planning clearance is now {self.host.planner.planning_radius:.2f} m."
        )

    def reset_params(self) -> None:
        planner = PlannerParams()
        controller = ControllerParams()
        for name, _, _ in self.PLANNER_FIELDS:
            self._planner_vars[name].set(self._format_value(getattr(planner, name)))
        for name, _, _ in self.CONTROLLER_FIELDS:
            self._controller_vars[name].set(self._format_value(getattr(controller, name)))
        self._unknown_var.set(True)

    # -- status loop ---------------------------------------------------------

    def _poll(self) -> None:
        if self._closing:
            return
        snapshot = self.host.snapshot()
        extra = self.bridge.extra_status() if self.bridge is not None else {}
        if self._waypoints:
            # Show stops as soon as they are added, not only after a preview.
            snapshot = dict(snapshot)
            snapshot["waypoints"] = [
                {
                    "x": waypoint.x,
                    "y": waypoint.y,
                    "yaw": waypoint.yaw,
                    "dwell": waypoint.dwell,
                    "action": waypoint.action,
                    "label": waypoint.label,
                }
                for waypoint in self._waypoints
            ]
        self._snapshot = snapshot
        self._extra = extra

        if int(snapshot["map_version"]) != self._map_version:
            self.map_canvas.set_map(self.host.map_snapshot())
            self._map_version = int(snapshot["map_version"])

        self.map_canvas.redraw(snapshot)
        self._update_ui(snapshot, extra)
        if snapshot["message"] != self._last_message:
            self._last_message = str(snapshot["message"])
            self._log(self._last_message)
        self.root.after(100, self._poll)

    def _update_ui(self, snapshot: Dict[str, object], extra: Dict[str, object]) -> None:
        phase = str(snapshot["phase"])
        text, color = PHASE_TEXT.get(phase, (phase.upper(), "#68707a"))
        self.phase_label.configure(text=text, bg=color, fg="white")

        pose = snapshot["pose"]
        if snapshot["pose_ok"]:
            self.pose_label.configure(
                text=(
                    f"pose {pose[0]:.2f}, {pose[1]:.2f}  "
                    f"yaw {math.degrees(pose[2]):.0f} deg"
                )
            )
        else:
            self.pose_label.configure(text="pose: waiting for map -> base_link TF")

        route = (
            f"route {float(snapshot['mission_length']):.2f} m"
            if snapshot["mission_length"]
            else "no route"
        )
        count = int(snapshot.get("mission_count") or 0)
        index = int(snapshot.get("mission_index") or 0)
        if phase == "turning":
            turn = float(snapshot["turn_remaining"])
            route += (
                f"   rotating {abs(math.degrees(turn)):.0f} deg "
                f"{'left' if turn >= 0 else 'right'}"
            )
        elif phase == "waiting":
            route += f"   waiting {float(snapshot['wait_remaining']):.1f} s"
        if count and phase in ("driving", "dwell", "paused", "turning", "waiting"):
            route = f"stop {index + 1}/{count}   " + route
            if phase == "dwell":
                route += f"   dwell {float(snapshot['dwell_remaining']):.0f} s left"
            elif phase == "driving":
                route += f"   remaining {float(snapshot['mission_remaining']):.2f} m"
        elif phase == "driving":
            route += f"   remaining {float(snapshot['remaining']):.2f} m"
        if snapshot["min_clearance"]:
            route += f"   clearance {float(snapshot['min_clearance']):.2f} m"
        self.route_label.configure(text=route)

        if self.offline:
            mode = "OFFLINE PREVIEW"
        elif extra:
            cmd = extra.get("cmd_vel_type", "?")
            tf = "TF ok" if extra.get("robot_tf") else "TF waiting"
            mode = f"{tf}   cmd_vel {cmd}"
        else:
            mode = "NO ROS"
        self.mode_label.configure(text=mode)
        self.connection_label.configure(
            text=f"map: {os.path.basename(self.map_name)}   |   {mode}"
        )

        detection = snapshot.get("detection")
        if detection and detection.get("fresh"):
            name = detection.get("name") or f"class {detection.get('id')}"
            self.camera_label.configure(
                text=f"camera: {name} ({float(detection['age']):.1f}s)"
            )
        elif detection:
            name = detection.get("name") or f"class {detection.get('id')}"
            self.camera_label.configure(text=f"camera: last {name}")
        else:
            self.camera_label.configure(text="camera: waiting for /yolo/result")
        self._set_rule_editable(
            phase
            not in ("driving", "dwell", "turning", "waiting", "paused", "manual")
        )

        if not count:
            self._info_vars["stops"].set("-")
        elif phase in ("driving", "dwell", "paused", "turning", "waiting"):
            self._info_vars["stops"].set(f"{index + 1} / {count}")
        else:
            self._info_vars["stops"].set(str(count))
        self._info_vars["distance"].set(
            f"{float(snapshot['mission_length']):.2f} m"
            if snapshot["mission_length"]
            else "-"
        )
        clearance = float(snapshot["min_clearance"])
        if clearance:
            warning = " (tight)" if clearance < float(snapshot["robot_radius"]) else ""
            self._info_vars["clearance"].set(f"{clearance:.2f} m{warning}")
        else:
            self._info_vars["clearance"].set("-")
        if snapshot["mission_length"]:
            eta = float(snapshot["mission_length"]) / max(
                0.01, float(self.host.controller.max_linear)
            )
            self._info_vars["eta"].set(f">= {eta:.0f} s")
        else:
            self._info_vars["eta"].set("-")
        self._info_vars["planner"].set(
            f"{float(snapshot['plan_ms']):.0f} ms, {int(snapshot['plan_expanded'])} nodes"
        )
        self._info_vars["replans"].set(
            f"{int(snapshot['replans'])} / {int(snapshot['failed_replans'])}"
        )
        self.message_label.configure(text=str(snapshot["message"]))

        if snapshot["goal"] and not self._typing():
            goal = snapshot["goal"]
            self._goal_x.set(f"{goal[0]:.3f}")
            self._goal_y.set(f"{goal[1]:.3f}")
        if self._auto_yaw.get() and snapshot["goal"] is not None:
            self._goal_yaw.set(f"{math.degrees(float(snapshot['goal_yaw'])):.1f}")

        self.plan_button.configure(
            state=(
                "normal"
                if phase
                not in ("driving", "dwell", "turning", "waiting", "paused", "manual")
                and snapshot["pose_ok"]
                else "disabled"
            )
        )
        mission_active = phase in ("driving", "dwell", "paused", "preview")
        for row_index in range(len(self._waypoints)):
            item = str(row_index)
            if not self.waypoint_tree.exists(item):
                continue
            tags: Tuple[str, ...] = ()
            if mission_active:
                if row_index < index:
                    tags = ("done",)
                elif row_index == index:
                    tags = ("current",)
            self.waypoint_tree.item(item, tags=tags)
        approve_ready = phase == "preview" and snapshot["execution_enabled"]
        self.approve_button.configure(
            state="normal" if approve_ready else "disabled",
            bg="#12805c" if approve_ready else "#aeb8b3",
            activebackground="#0d6548" if approve_ready else "#aeb8b3",
        )
        self.pause_button.configure(
            state="normal" if phase in ("driving", "dwell", "paused") else "disabled",
            text="Resume  (Space)" if phase == "paused" else "Pause  (Space)",
        )
        stop_ready = phase != "idle"
        self.stop_button.configure(
            state="normal" if stop_ready else "disabled",
            bg="#c62828" if stop_ready else "#d9b5b5",
            activebackground="#9d1f1f" if stop_ready else "#d9b5b5",
        )

    # -- demo / screenshots --------------------------------------------------

    def _load_demo_goal(self) -> None:
        if self.demo_goal is None:
            return
        self._goal_x.set(f"{self.demo_goal[0]:.3f}")
        self._goal_y.set(f"{self.demo_goal[1]:.3f}")
        self.plan()

    def _grab_screenshot(self) -> None:
        self.root.update_idletasks()
        self.root.update()
        try:
            from PIL import ImageGrab

            x = self.root.winfo_rootx()
            y = self.root.winfo_rooty()
            width = self.root.winfo_width()
            height = self.root.winfo_height()
            ImageGrab.grab(bbox=(x, y, x + width, y + height)).save(self.screenshot)
            print(f"Wrote {self.screenshot}")
        except Exception as error:  # pragma: no cover - optional helper
            print(f"Screenshot failed: {error}")

    # -- log / shutdown ------------------------------------------------------

    def _log(self, message: str) -> None:
        if not hasattr(self, "log_text"):
            return
        stamp = time.strftime("%H:%M:%S")
        self.log_text.configure(state="normal")
        self.log_text.insert("end", f"[{stamp}] {message}\n")
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 600:
            self.log_text.delete("1.0", "150.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def close(self) -> None:
        if self._closing:
            return
        self._closing = True
        try:
            self.host.cancel()
        except Exception:
            pass
        if self.bridge is not None:
            try:
                self.bridge.close()
            except Exception:
                pass
        try:
            import rclpy

            rclpy.shutdown()
        except Exception:
            pass
        self.root.destroy()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def default_map_path() -> str:
    candidates = [
        os.environ.get("TB3_GUI_MAP", ""),
        os.path.join(REPO_ROOT, "map_walls.yaml"),
        os.path.join(os.getcwd(), "map_walls.yaml"),
        os.path.expanduser("~/tb3_yolo/map_walls.yaml"),
    ]
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.append(
            os.path.join(
                get_package_share_directory("tb3_yolo_pc"),
                "maps",
                "map_walls.yaml",
            )
        )
    except Exception:
        pass
    for candidate in candidates:
        if candidate and os.path.isfile(candidate):
            return candidate
    return os.path.join(REPO_ROOT, "map_walls.yaml")


def parse_point(value: str) -> Point:
    parts = value.replace(";", ",").split(",")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("expected X,Y")
    return float(parts[0]), float(parts[1])


def parse_pose(value: str) -> Tuple[float, float, float]:
    parts = value.replace(";", ",").split(",")
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("expected X,Y,YAW")
    return float(parts[0]), float(parts[1]), float(parts[2])


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--map",
        default=default_map_path(),
        help="SLAM map YAML (default: repository / workspace map_walls.yaml)",
    )
    parser.add_argument(
        "--offline",
        action="store_true",
        help="preview routes without ROS; execution is disabled",
    )
    parser.add_argument(
        "--pose",
        type=parse_pose,
        default=(0.0, 0.0, 0.0),
        help="offline start pose X,Y,YAW",
    )
    parser.add_argument("--cmd-vel-topic", default="cmd_vel")
    parser.add_argument(
        "--mission-event-topic",
        default="nav_gui/mission_event",
        help="std_msgs/String JSON topic for waypoint/dwell events",
    )
    parser.add_argument(
        "--detection-topic",
        default="yolo/result",
        help="Int64MultiArray topic published by tasks/yolo.py",
    )
    parser.add_argument(
        "--classes-file",
        default=None,
        help="YOLO dataset YAML with the class names (default: train_yolo/datasets.yaml)",
    )
    parser.add_argument(
        "--cmd-vel-type",
        choices=["auto", "twist", "twist_stamped"],
        default="auto",
        help="message type on cmd_vel (auto inspects existing subscribers)",
    )
    parser.add_argument("--map-frame", default="map")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument("--demo-goal", type=parse_point, default=None)
    parser.add_argument(
        "--tab",
        choices=["mission", "rules", "tuning", "manual", "log"],
        default="mission",
        help="initial tab (useful for screenshots/training)",
    )
    parser.add_argument("--screenshot", default="")
    parser.add_argument("--quit-after", type=float, default=0.0)
    args, ros_args = parser.parse_known_args(argv)

    map_path = os.path.abspath(os.path.expanduser(args.map))
    if not os.path.isfile(map_path):
        parser.error(f"map not found: {map_path}")

    classes_file = (
        os.path.abspath(os.path.expanduser(args.classes_file))
        if args.classes_file
        else None
    )
    if classes_file is not None and not os.path.isfile(classes_file):
        parser.error(f"classes file not found: {classes_file}")
    class_names = load_class_names(classes_file)

    offline = bool(args.offline)
    bridge = None
    spin_thread = None

    if not offline:
        try:
            import rclpy

            from gui_ros import RosBridge
        except Exception as error:
            print(f"ROS 2 is not available ({error}); starting in preview mode.")
            offline = True

    host = NavigationHost(
        map_path,
        execution_enabled=not offline,
        pose_ok=offline,
        initial_pose=(args.pose[0], args.pose[1]),
        initial_yaw=args.pose[2],
    )

    if not offline:
        import rclpy

        from gui_ros import RosBridge

        rclpy.init(args=list(ros_args))
        bridge = RosBridge(
            host,
            cmd_vel_topic=args.cmd_vel_topic,
            cmd_vel_type=args.cmd_vel_type,
            map_frame=args.map_frame,
            base_frame=args.base_frame,
            mission_event_topic=args.mission_event_topic,
            detection_topic=args.detection_topic,
            class_names=class_names,
        )
        def _spin(node) -> None:
            try:
                rclpy.spin(node)
            except Exception:
                # ExternalShutdownException is the normal way spin stops when
                # the Tk close handler shuts ROS down; nothing to report.
                pass

        spin_thread = threading.Thread(
            target=_spin, args=(bridge,), daemon=True, name="ros-spin"
        )
        spin_thread.start()

    root = tk.Tk()
    app = MissionControl(
        root,
        host,
        bridge,
        offline=offline,
        map_name=map_path,
        screenshot=args.screenshot,
        quit_after=args.quit_after,
        demo_goal=args.demo_goal,
        tab=args.tab,
        class_names=class_names,
    )
    try:
        root.mainloop()
    finally:
        if spin_thread is not None:
            spin_thread.join(timeout=1.0)
        if bridge is not None:
            try:
                bridge.destroy_node()
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

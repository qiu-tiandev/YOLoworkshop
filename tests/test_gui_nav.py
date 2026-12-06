#!/usr/bin/env python3
"""Offline tests for the GUI navigation core (no ROS, no Tkinter)."""

from __future__ import annotations

import contextlib
import io
import math
import os
import sys
import tempfile
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "src", "tb3_yolo_pc", "scripts"))

import gui_nav  # noqa: E402
from gui_nav import (  # noqa: E402
    DEFAULT_CLASS_NAMES,
    ControllerParams,
    NavigationHost,
    Phase,
    PlannerParams,
    Rule,
    RuleStep,
    Waypoint,
    ang_diff,
    load_class_names,
    lookahead_point,
)

MAP = os.path.join(ROOT, "map_walls.yaml")
DT = 0.05


class NavigationHostTest(unittest.TestCase):
    def setUp(self):
        self.host = NavigationHost(
            MAP,
            execution_enabled=True,
            pose_ok=True,
            initial_pose=(0.0, 0.0),
        )
        self.now = time.monotonic()

    def tearDown(self):
        self.host.cancel()

    # -- helpers -------------------------------------------------------------

    def drive(self, max_time=240.0):
        x, y, yaw = self.host.pose[0], self.host.pose[1], self.host.pose_yaw
        steps = 0
        limit = int(max_time / DT)
        while self.host.phase == Phase.DRIVING and steps < limit:
            linear, angular = self.host.tick(self.now)
            x += linear * math.cos(yaw) * DT
            y += linear * math.sin(yaw) * DT
            yaw += angular * DT
            self.host.set_pose(x, y, yaw)
            self.now += DT
            steps += 1
        return steps * DT

    # -- planning gate -------------------------------------------------------

    def test_preview_does_not_move_and_approval_starts_driving(self):
        ok, _ = self.host.preview((1.5, 2.5), 0.0, auto_yaw=True)
        self.assertTrue(ok)
        self.assertEqual(self.host.phase, Phase.PREVIEW)
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))
        self.assertEqual(self.host.driven, 0.0)

        ok, _ = self.host.approve(self.now)
        self.assertTrue(ok)
        self.assertEqual(self.host.phase, Phase.DRIVING)

    def test_auto_yaw_follows_the_final_path_segment(self):
        ok, _ = self.host.preview((0.0, 1.8), 0.0, auto_yaw=True)
        self.assertTrue(ok)
        expected = math.atan2(
            self.host.path[-1][1] - self.host.path[-2][1],
            self.host.path[-1][0] - self.host.path[-2][0],
        )
        self.assertAlmostEqual(
            ang_diff(self.host.goal_yaw, expected), 0.0, places=6
        )

    def test_manual_yaw_is_kept_when_auto_is_off(self):
        ok, _ = self.host.preview((0.0, 1.8), 0.0, auto_yaw=False)
        self.assertTrue(ok)
        self.assertAlmostEqual(self.host.goal_yaw, 0.0)
        self.host.set_goal_yaw(math.pi)
        self.assertAlmostEqual(ang_diff(self.host.goal_yaw, math.pi), 0.0, places=6)

    def test_goal_inside_a_wall_is_rejected(self):
        # A cell in the map border / wall.
        ok, _ = self.host.preview((-1.17, 2.2), 0.0)
        self.assertFalse(ok)
        self.assertEqual(self.host.phase, Phase.ERROR)
        self.assertEqual(self.host.path, [])

    def test_goal_outside_the_map_is_rejected(self):
        ok, _ = self.host.preview((99.0, 99.0), 0.0)
        self.assertFalse(ok)
        self.assertEqual(self.host.phase, Phase.ERROR)
        self.assertIn("outside", self.host.message.lower())

    def test_preview_requires_pose(self):
        host = NavigationHost(MAP, execution_enabled=True, pose_ok=False)
        ok, message = host.preview((1.5, 2.5), 0.0)
        self.assertFalse(ok)
        self.assertIn("pose", message.lower())

    # -- closed-loop tracking ------------------------------------------------

    def test_approved_path_reaches_a_near_wall_end(self):
        target = (0.261, 1.716)
        ok, _ = self.host.preview(target, 0.0, auto_yaw=True)
        self.assertTrue(ok)
        ok, _ = self.host.approve(self.now)
        self.assertTrue(ok)
        self.drive()

        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertLess(
            math.hypot(
                self.host.pose[0] - self.host.snapped_goal[0],
                self.host.pose[1] - self.host.snapped_goal[1],
            ),
            self.host.controller.arrival_tolerance + 1e-6,
        )
        self.assertGreater(self.host.replans, 5)
        self.assertEqual(self.host.failed_replans, 0)
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))

    def test_approved_path_reaches_the_workshop_goal(self):
        ok, _ = self.host.preview((1.5, 2.5), 0.0, auto_yaw=True)
        self.assertTrue(ok)
        self.host.approve(self.now)
        self.drive()
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertGreater(self.host.mission_length, 2.0)
        self.assertGreater(self.host.driven, 2.0)

    def test_pause_and_resume(self):
        self.host.preview((1.5, 2.5), 0.0)
        self.host.approve(self.now)
        linear, _ = self.host.tick(self.now)
        self.assertGreaterEqual(linear, 0.0)

        ok, _ = self.host.pause_resume(self.now)
        self.assertTrue(ok)
        self.assertEqual(self.host.phase, Phase.PAUSED)
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))

        self.now += 1.0
        ok, _ = self.host.pause_resume(self.now)
        self.assertTrue(ok)
        self.assertEqual(self.host.phase, Phase.DRIVING)

    def test_cancel_stops_and_clears_the_mission(self):
        self.host.preview((1.5, 2.5), 0.0)
        self.host.approve(self.now)
        self.host.tick(self.now)
        self.host.cancel()
        self.assertEqual(self.host.phase, Phase.IDLE)
        self.assertIsNone(self.host.goal)
        self.assertEqual(self.host.path, [])
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))

    def test_collision_guard_pauses_the_robot(self):
        host = NavigationHost(
            MAP,
            controller=ControllerParams(collision_guard=0.09),
            execution_enabled=True,
            pose_ok=True,
        )
        host.preview((1.5, 2.5), 0.0)
        host.approve(self.now)
        host.tick(self.now)
        self.assertEqual(host.phase, Phase.PAUSED)
        self.assertIn("clearance", host.message)

    def test_manual_jog_releases_to_a_stop(self):
        ok, _ = self.host.jog(0.1, 0.2)
        self.assertTrue(ok)
        self.assertEqual(self.host.phase, Phase.MANUAL)
        self.assertEqual(self.host.tick(self.now), (0.1, 0.2))
        self.host.jog(0.0, 0.0)
        self.assertEqual(self.host.phase, Phase.IDLE)
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))

    # -- multi-waypoint missions --------------------------------------------

    def drive_mission(self, max_time=600.0):
        """Drive through driving *and* dwell phases, advancing the clock."""
        x, y, yaw = self.host.pose[0], self.host.pose[1], self.host.pose_yaw
        steps = 0
        limit = int(max_time / DT)
        while (
            self.host.phase
            in (Phase.DRIVING, Phase.DWELL, Phase.TURNING, Phase.WAITING)
            and steps < limit
        ):
            linear, angular = self.host.tick(self.now)
            if self.host.phase == Phase.DRIVING:
                x += linear * math.cos(yaw) * DT
                y += linear * math.sin(yaw) * DT
            yaw += angular * DT
            self.host.set_pose(x, y, yaw)
            self.now += DT
            steps += 1
        return steps * DT

    def test_mission_preview_plans_every_leg_without_moving(self):
        waypoints = [Waypoint(0.0, 1.8, dwell=1.0), Waypoint(1.5, 2.5)]
        ok, message = self.host.preview_mission(waypoints, auto_yaw=True)
        self.assertTrue(ok, message)
        self.assertEqual(self.host.phase, Phase.PREVIEW)
        self.assertEqual(len(self.host.waypoints), 2)
        self.assertEqual(len(self.host.mission_leg_lengths), 2)
        self.assertAlmostEqual(
            self.host.mission_total_length,
            sum(self.host.mission_leg_lengths),
            places=6,
        )
        self.assertAlmostEqual(self.host.mission_dwell_total, 1.0)
        self.assertGreater(len(self.host.mission_preview_path), 2)
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))
        self.assertEqual(self.host.driven, 0.0)
        self.assertIn("2 stops", self.host.message)

    def test_mission_approval_drives_to_every_stop(self):
        waypoints = [
            Waypoint(0.0, 0.6),
            Waypoint(0.0, 1.8),
            Waypoint(1.5, 2.5),
        ]
        ok, _ = self.host.preview_mission(waypoints)
        self.assertTrue(ok)
        ok, _ = self.host.approve(self.now)
        self.assertTrue(ok)
        self.drive_mission()

        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertEqual(self.host.mission_index, 2)
        self.assertEqual(self.host.failed_replans, 0)
        events = self.host.pop_events()
        reached = [
            event["index"] for event in events if event["event"] == "waypoint"
        ]
        self.assertEqual(reached, [0, 1, 2])
        self.assertIn({"event": "mission_done", "count": 3}, events)
        self.assertEqual(self.host.pop_events(), [])

    def test_dwell_stops_the_robot_and_then_continues(self):
        waypoints = [
            Waypoint(0.0, 0.6, dwell=2.0, action="photo"),
            Waypoint(1.5, 2.5),
        ]
        self.assertTrue(self.host.preview_mission(waypoints)[0])
        self.assertTrue(self.host.approve(self.now)[0])

        self.drive()
        self.assertEqual(self.host.phase, Phase.DWELL, self.host.message)
        self.assertEqual(self.host.mission_index, 0)
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))
        at_stop = [
            event
            for event in self.host.pop_events()
            if event["event"] == "waypoint"
        ]
        self.assertEqual(at_stop[0]["action"], "photo")
        self.assertAlmostEqual(at_stop[0]["dwell"], 2.0)

        self.now += 1.0
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))
        self.assertEqual(self.host.phase, Phase.DWELL)

        self.now += 1.1
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.DRIVING)
        self.assertEqual(self.host.mission_index, 1)

        self.drive_mission()
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)

    def test_dwell_on_the_last_waypoint_is_honoured(self):
        self.assertTrue(
            self.host.preview_mission(
                [Waypoint(0.0, 0.6, dwell=1.5, action="scan")]
            )[0]
        )
        self.assertTrue(self.host.approve(self.now)[0])
        self.drive()
        self.assertEqual(self.host.phase, Phase.DWELL, self.host.message)

        self.now += 1.6
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        events = self.host.pop_events()
        self.assertIn({"event": "mission_done", "count": 1}, events)

    def test_pause_during_dwell_resumes_the_same_waypoint(self):
        waypoints = [
            Waypoint(0.0, 0.6, dwell=5.0),
            Waypoint(1.5, 2.5),
        ]
        self.assertTrue(self.host.preview_mission(waypoints)[0])
        self.assertTrue(self.host.approve(self.now)[0])
        self.drive()
        self.assertEqual(self.host.phase, Phase.DWELL)

        self.now += 1.0
        ok, _ = self.host.pause_resume(self.now)
        self.assertTrue(ok)
        self.assertEqual(self.host.phase, Phase.PAUSED)
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))
        self.assertGreaterEqual(self.host._dwell_remaining, 3.94)
        self.assertLessEqual(self.host._dwell_remaining, 4.0)

        ok, _ = self.host.pause_resume(self.now)
        self.assertTrue(ok)
        self.assertEqual(self.host.phase, Phase.DWELL)
        self.assertEqual(self.host.mission_index, 0)

        self.now += 3.9
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.DWELL)
        self.now += 0.2
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.DRIVING)
        self.assertEqual(self.host.mission_index, 1)

    def test_cancel_clears_the_run_but_keeps_the_queue(self):
        self.assertTrue(
            self.host.preview_mission(
                [Waypoint(0.0, 0.6), Waypoint(0.0, 1.8)]
            )[0]
        )
        self.assertTrue(self.host.approve(self.now)[0])
        self.drive()
        self.assertTrue(self.host.cancel()[0])
        self.assertEqual(self.host.phase, Phase.IDLE)
        self.assertEqual(len(self.host.waypoints), 2)
        self.assertEqual(self.host.mission_index, 0)
        self.assertFalse(self.host.snapshot()["mission_mode"])

    def test_single_goal_preview_after_a_mission_is_single_again(self):
        self.assertTrue(
            self.host.preview_mission(
                [Waypoint(0.0, 0.6), Waypoint(0.0, 1.8)]
            )[0]
        )
        self.assertTrue(self.host.preview((1.5, 2.5), 0.0)[0])
        self.assertTrue(self.host.approve(self.now)[0])
        self.drive()
        self.assertEqual(self.host.phase, Phase.ARRIVED)
        events = self.host.pop_events()
        self.assertEqual(
            [event for event in events if event["event"] == "waypoint"], []
        )

    def test_unreachable_waypoint_aborts_the_preview(self):
        ok, message = self.host.preview_mission(
            [Waypoint(0.0, 0.6), Waypoint(99.0, 99.0)]
        )
        self.assertFalse(ok)
        self.assertEqual(self.host.phase, Phase.ERROR)
        self.assertIn("Waypoint 2", message)

    def test_mission_needs_at_least_one_waypoint(self):
        ok, message = self.host.preview_mission([])
        self.assertFalse(ok)
        self.assertIn("at least one", message.lower())

    def test_waypoints_are_sanitized_on_preview(self):
        ok, _ = self.host.preview_mission(
            [Waypoint(0.0, 0.6, yaw=7.0, dwell=-3.0, action=None)],
            auto_yaw=False,
        )
        self.assertTrue(ok)
        waypoint = self.host.waypoints[0]
        self.assertAlmostEqual(waypoint.yaw, ang_diff(7.0, 0.0), places=6)
        self.assertEqual(waypoint.dwell, 0.0)
        self.assertEqual(waypoint.action, "")

    def test_snapshot_exposes_the_waypoint_queue(self):
        self.assertTrue(self.host.preview_mission([Waypoint(0.0, 0.6)])[0])
        snapshot = self.host.snapshot(self.now)
        self.assertEqual(snapshot["mission_count"], 1)
        self.assertEqual(snapshot["waypoints"][0]["x"], 0.0)
        self.assertTrue(snapshot["mission_mode"])

    # -- camera rules --------------------------------------------------------

    def start_stop_mission(self, waypoints, rules):
        self.assertTrue(self.host.preview_mission(waypoints)[0])
        self.assertTrue(self.host.set_rules(rules)[0])
        self.assertTrue(self.host.approve(self.now)[0])
        self.drive()
        self.assertEqual(self.host.phase, Phase.DWELL, self.host.message)

    def turn_until_done(self, limit=800):
        steps = 0
        while self.host.phase == Phase.TURNING and steps < limit:
            _, angular = self.host.tick(self.now)
            self.host.set_pose(
                self.host.pose[0],
                self.host.pose[1],
                self.host.pose_yaw + angular * DT,
            )
            self.now += DT
            steps += 1
        return steps

    def test_rule_matches_by_name_id_and_any(self):
        self.assertTrue(Rule("bottle").matches(0, "bottle"))
        self.assertTrue(Rule("BOTTLE").matches(0, "bottle"))
        self.assertTrue(Rule("1").matches(1, "duster"))
        self.assertTrue(Rule("any").matches(7, "unknown"))
        self.assertTrue(Rule("*").matches(0, ""))
        self.assertFalse(Rule("bottle").matches(1, "duster"))
        self.assertFalse(Rule("any").matches(-1, ""))

    def test_rule_turns_left_after_the_dwell_then_continues(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=1.0), Waypoint(1.5, 2.5)],
            [Rule("bottle", (90.0,))],
        )
        # The waypoint is finished first; the camera is read at the stop.
        self.host.set_detection(0, "bottle", seen_at=self.now)
        turn_start = self.host.pose_yaw
        self.now += 1.1
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.TURNING, self.host.message)

        self.turn_until_done()
        self.assertEqual(self.host.phase, Phase.DRIVING, self.host.message)
        self.assertAlmostEqual(
            ang_diff(self.host.pose_yaw, turn_start), math.radians(90), places=1
        )

        self.drive_mission()
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        events = self.host.pop_events()
        names = [event["event"] for event in events]
        self.assertEqual(
            [name for name in names if name in ("rule", "turn_step", "turn_step_done", "rule_done")],
            ["rule", "turn_step", "turn_step_done", "rule_done"],
        )
        rule_event = [e for e in events if e["event"] == "rule"][0]
        self.assertEqual(rule_event["detect"], "bottle")
        self.assertEqual(rule_event["class"], "bottle")
        self.assertEqual(rule_event["steps"], [{"kind": "turn", "value": 90.0}])

    def test_rule_runs_multiple_turns_in_order(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=0.5)],
            [Rule("box", (45.0, -45.0))],
        )
        self.host.set_detection(2, "box", seen_at=self.now)
        turn_start = self.host.pose_yaw
        self.now += 0.6
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.TURNING, self.host.message)

        self.drive_mission()
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertLess(
            abs(ang_diff(self.host.pose_yaw, turn_start)), math.radians(3.0)
        )
        events = self.host.pop_events()
        steps = [e for e in events if e["event"] == "turn_step"]
        self.assertEqual([e["turn_deg"] for e in steps], [45.0, -45.0])
        self.assertEqual([e["index"] for e in steps], [0, 1])
        rule_event = [e for e in events if e["event"] == "rule"][0]
        self.assertEqual(
            rule_event["steps"],
            [{"kind": "turn", "value": 45.0}, {"kind": "turn", "value": -45.0}],
        )
        rule_done = [e for e in events if e["event"] == "rule_done"][0]
        self.assertEqual(
            rule_done["steps"],
            [{"kind": "turn", "value": 45.0}, {"kind": "turn", "value": -45.0}],
        )
        self.assertFalse(rule_done["timed_out"])

    def test_rule_runs_turn_delay_turn(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=0.5)],
            [Rule("bottle", (45.0, RuleStep("delay", 0.5), -45.0))],
        )
        self.host.set_detection(0, "bottle", seen_at=self.now)
        turn_start = self.host.pose_yaw
        self.now += 0.6
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.TURNING, self.host.message)

        steps = 0
        wait_ticks = 0
        reached_wait = False
        while (
            self.host.phase in (Phase.TURNING, Phase.WAITING)
            and steps < 800
        ):
            if self.host.phase == Phase.WAITING:
                reached_wait = True
                wait_ticks += 1
                self.assertEqual(self.host.tick(self.now), (0.0, 0.0))
            else:
                _, angular = self.host.tick(self.now)
                self.host.set_pose(
                    self.host.pose[0],
                    self.host.pose[1],
                    self.host.pose_yaw + angular * DT,
                )
            self.now += DT
            steps += 1

        self.assertTrue(reached_wait)
        self.assertGreaterEqual(wait_ticks * DT, 0.45)
        self.assertLessEqual(wait_ticks * DT, 0.65)
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertLess(
            abs(ang_diff(self.host.pose_yaw, turn_start)), math.radians(3.0)
        )

        events = self.host.pop_events()
        sequence = [
            event["event"]
            for event in events
            if event["event"]
            in (
                "turn_step",
                "turn_step_done",
                "delay_step",
                "delay_step_done",
            )
        ]
        self.assertEqual(
            sequence,
            [
                "turn_step",
                "turn_step_done",
                "delay_step",
                "delay_step_done",
                "turn_step",
                "turn_step_done",
            ],
        )
        delay = [e for e in events if e["event"] == "delay_step"][0]
        self.assertAlmostEqual(delay["seconds"], 0.5)
        rule_done = [e for e in events if e["event"] == "rule_done"][0]
        self.assertEqual(
            rule_done["steps"],
            [
                {"kind": "turn", "value": 45.0},
                {"kind": "delay", "value": 0.5},
                {"kind": "turn", "value": -45.0},
            ],
        )

    def test_rule_ignores_a_sighting_from_before_the_stop(self):
        host = NavigationHost(
            MAP,
            execution_enabled=True,
            pose_ok=True,
            initial_pose=(0.0, 0.0),
            detection_timeout=30.0,
        )
        self.addCleanup(host.cancel)
        self.assertTrue(
            host.preview_mission(
                [Waypoint(0.0, 0.6, dwell=0.5), Waypoint(1.5, 2.5)]
            )[0]
        )
        self.assertTrue(host.set_rules([Rule("bottle", (90.0,))])[0])
        self.assertTrue(host.approve(self.now)[0])

        x, y, yaw = host.pose[0], host.pose[1], host.pose_yaw
        steps = 0
        while host.phase == Phase.DRIVING and steps < 4000:
            linear, angular = host.tick(self.now)
            x += linear * math.cos(yaw) * DT
            y += linear * math.sin(yaw) * DT
            yaw += angular * DT
            host.set_pose(x, y, yaw)
            self.now += DT
            steps += 1
        self.assertEqual(host.phase, Phase.DWELL)

        # Fresh (within the 30 s timeout) but seen before the stop started.
        host.set_detection(0, "bottle", seen_at=self.now - 1.0)
        self.now += 0.6
        _, angular = host.tick(self.now)
        self.assertEqual(host.phase, Phase.DRIVING, host.message)
        self.assertEqual(angular, 0.0)
        self.assertEqual(
            [e for e in host.pop_events() if e["event"] == "rule"], []
        )

    def test_rule_on_the_last_waypoint_then_mission_done(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=1.0)],
            [Rule("duster", (30.0,))],
        )
        self.host.set_detection(1, "duster", seen_at=self.now)
        turn_start = self.host.pose_yaw
        self.now += 1.1
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.TURNING, self.host.message)

        self.drive_mission()
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertAlmostEqual(
            ang_diff(self.host.pose_yaw, turn_start),
            math.radians(30),
            places=1,
        )
        self.assertIn(
            {"event": "mission_done", "count": 1}, self.host.pop_events()
        )

    def test_no_matching_rule_continues_without_turning(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=0.5), Waypoint(1.5, 2.5)],
            [Rule("duster", (90.0,))],
        )
        self.host.set_detection(0, "bottle", seen_at=self.now)
        self.now += 0.6
        _, angular = self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.DRIVING)
        self.assertEqual(angular, 0.0)
        self.drive_mission()
        self.assertEqual(self.host.phase, Phase.ARRIVED)
        self.assertEqual(
            [e for e in self.host.pop_events() if e["event"] == "rule"], []
        )

    def test_stale_detection_is_ignored(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=0.5)],
            [Rule("any", (90.0,))],
        )
        self.host.set_detection(0, "bottle", seen_at=self.now - 10.0)
        self.now += 0.6
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertEqual(
            [e for e in self.host.pop_events() if e["event"] == "rule"], []
        )

    def test_negative_detection_does_not_match_any(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=0.5)],
            [Rule("any", (90.0,))],
        )
        self.host.set_detection(-1, "", seen_at=self.now)
        self.now += 0.6
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.ARRIVED, self.host.message)
        self.assertEqual(
            [e for e in self.host.pop_events() if e["event"] == "rule"], []
        )

    def test_rules_are_locked_while_the_robot_is_active(self):
        self.assertTrue(
            self.host.preview_mission(
                [Waypoint(0.0, 0.6, dwell=1.0), Waypoint(0.0, 1.8)]
            )[0]
        )
        self.assertTrue(self.host.approve(self.now)[0])
        ok, message = self.host.set_rules([Rule("bottle", (45.0,))])
        self.assertFalse(ok)
        self.assertIn("stop", message.lower())

    def test_rule_rotation_times_out_and_does_not_hang(self):
        self.start_stop_mission(
            [Waypoint(0.0, 0.6, dwell=0.5)],
            [Rule("bottle", (90.0,))],
        )
        self.host.set_detection(0, "bottle", seen_at=self.now)
        self.now += 0.6
        self.host.tick(self.now)
        self.assertEqual(self.host.phase, Phase.TURNING, self.host.message)
        # Jump past the deadline without turning the robot at all.
        self.now += 60.0
        self.assertEqual(self.host.tick(self.now), (0.0, 0.0))
        self.assertEqual(self.host.phase, Phase.ARRIVED)
        self.assertIn("timeout", self.host.message.lower())
        rule_done = [
            e for e in self.host.pop_events() if e["event"] == "rule_done"
        ][0]
        self.assertTrue(rule_done["timed_out"])

    def test_snapshot_reports_detection_and_rules(self):
        self.assertTrue(self.host.set_rules([Rule("bottle", (90.0,))])[0])
        self.host.set_detection(0, "bottle", seen_at=self.now)
        snapshot = self.host.snapshot(self.now)
        self.assertEqual(snapshot["rule_count"], 1)
        self.assertEqual(snapshot["detection"]["name"], "bottle")
        self.assertTrue(snapshot["detection"]["fresh"])
        self.assertLess(snapshot["detection"]["age"], 1.0)

    # -- parameters ----------------------------------------------------------

    def test_apply_parameters_rebuilds_the_map_and_clears_preview(self):
        self.host.preview((1.5, 2.5), 0.0)
        ok, message = self.host.apply_params(
            PlannerParams(robot_radius=0.10, safety_margin=0.04),
            ControllerParams(max_linear=0.15),
        )
        self.assertTrue(ok, message)
        self.assertAlmostEqual(self.host.planner.planning_radius, 0.14)
        self.assertAlmostEqual(self.host.controller.max_linear, 0.15)
        self.assertEqual(self.host.phase, Phase.IDLE)
        self.assertEqual(self.host.path, [])
        self.assertEqual(self.host.map_version, 1)

    def test_parameters_cannot_change_while_driving(self):
        self.host.preview((1.5, 2.5), 0.0)
        self.host.approve(self.now)
        ok, message = self.host.apply_params(PlannerParams(), ControllerParams())
        self.assertFalse(ok)
        self.assertIn("stop", message.lower())

    def test_parameter_clamping(self):
        host = NavigationHost(
            MAP,
            planner=PlannerParams(robot_radius=-1.0, safety_margin=9.0),
            controller=ControllerParams(max_linear=99.0, replan_period=0.0),
        )
        self.assertGreater(host.planner.planning_radius, 0.0)
        self.assertLessEqual(host.controller.max_linear, 0.60)
        self.assertGreaterEqual(host.controller.replan_period, 0.1)

    # -- helpers -------------------------------------------------------------

    def test_lookahead_matches_controller_contract(self):
        path = [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.3, 0.0)]
        point, at_final = lookahead_point(path, 0.0, 0.0, 0.15)
        self.assertEqual(point, (0.2, 0.0))
        self.assertFalse(at_final)

        point, at_final = lookahead_point(path, 0.25, 0.0, 0.15)
        self.assertEqual(point, (0.3, 0.0))
        self.assertTrue(at_final)

    def test_ang_diff_wraps(self):
        self.assertAlmostEqual(ang_diff(0.1, -0.1), 0.2, places=6)
        self.assertAlmostEqual(ang_diff(-0.1, 0.1), -0.2, places=6)
        self.assertAlmostEqual(ang_diff(math.pi - 0.1, -math.pi + 0.1), -0.2, places=6)


class ClassNamesTest(unittest.TestCase):
    """Class names come from the dataset YAML, not the source code."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self._tmp.cleanup)

    def write(self, text: str) -> str:
        path = os.path.join(self._tmp.name, "datasets.yaml")
        with open(path, "w", encoding="utf-8") as handle:
            handle.write(text)
        return path

    def test_repo_dataset_names_are_loaded(self):
        names = load_class_names()
        self.assertEqual(names, {0: "bottle", 1: "duster", 2: "box"})

    def test_mapping_form_accepts_new_classes(self):
        path = self.write("path: data\nnames:\n  0: cup\n  4: can\n")
        names = load_class_names(path)
        self.assertEqual(names, {0: "cup", 4: "can"})
        self.assertTrue(Rule("cup").matches(0, names[0]))
        self.assertFalse(Rule("bottle").matches(0, names[0]))

    def test_list_form(self):
        path = self.write("names: [cup, can]\n")
        self.assertEqual(load_class_names(path), {0: "cup", 1: "can"})

    def test_missing_file_falls_back_to_defaults(self):
        with contextlib.redirect_stderr(io.StringIO()):
            names = load_class_names(os.path.join(self._tmp.name, "missing.yaml"))
        self.assertEqual(names, DEFAULT_CLASS_NAMES)

    def test_parser_without_pyyaml_handles_indentation(self):
        path = self.write("  path: data\n  names:\n    0: cup\n    1: can\n")
        with mock.patch.object(gui_nav, "yaml", None):
            self.assertEqual(load_class_names(path), {0: "cup", 1: "can"})

    def test_repo_file_without_pyyaml(self):
        with mock.patch.object(gui_nav, "yaml", None):
            names = load_class_names()
        self.assertEqual(names, {0: "bottle", 1: "duster", 2: "box"})


if __name__ == "__main__":
    unittest.main()

# SPDX-License-Identifier: Apache-2.0
"""Tool dock and changer tests. No Gazebo and no motion."""

import unittest

from coopfab_twoarm_check.coop import NO_MOTION_JOINT_SPAN_RAD
from coopfab_twoarm_check.toolpath import in_band
from coopfab_twoarm_check.tools import (
    DOCK_Y_MAX,
    TOOLS,
    ToolChanger,
    add_follow_up,
    build_fault_report,
    build_refusal_report,
    build_swap_report,
    dock_tip_ok,
    execute_swap,
    execute_task,
    format_tool_event,
    in_left_workspace,
    iron_clearance_routes,
    object_id,
    rack_geometry,
    rank_bay_pairs,
    rotate_vector,
    route_clears_iron,
    tool_offset,
    tool_tip,
)


def _row(tip, values=(0.0, 0.0, 0.0, 0.0, 0.0)):
    return {"tip": tip, "values": values}


class ToolDefinitionTest(unittest.TestCase):
    def test_two_placeholders_have_distinct_offsets_and_boxes(self):
        gripper = TOOLS["gripper"]
        print_head = TOOLS["print_head"]
        self.assertEqual(gripper["label"], "placeholder")
        self.assertEqual(print_head["label"], "placeholder")
        self.assertNotEqual(gripper["tcp_offset_m"], print_head["tcp_offset_m"])
        self.assertNotEqual(gripper["box_m"], print_head["box_m"])
        self.assertEqual(tool_offset("gripper"), (0.0, 0.0, 0.010))
        self.assertEqual(tool_offset("print_head"), (0.0, 0.0, 0.030))
        self.assertIn("not an edit of an upstream link inertial", gripper["note"])
        self.assertEqual(object_id("gripper"), "tool_gripper")
        self.assertEqual(object_id("print_head"), "tool_print_head")

    def test_soldering_iron_is_a_distinct_placeholder(self):
        iron = TOOLS["soldering_iron"]
        self.assertEqual(iron["label"], "placeholder")
        self.assertEqual(tool_offset("soldering_iron"), (0.0, 0.0, 0.020))
        self.assertNotEqual(iron["tcp_offset_m"], TOOLS["gripper"]["tcp_offset_m"])
        self.assertNotEqual(iron["tcp_offset_m"], TOOLS["print_head"]["tcp_offset_m"])
        self.assertNotEqual(iron["box_m"], TOOLS["gripper"]["box_m"])
        self.assertNotEqual(iron["box_m"], TOOLS["print_head"]["box_m"])
        self.assertIn("not an edit of an upstream link inertial", iron["note"])
        self.assertNotIn("mass", iron)
        self.assertEqual(object_id("soldering_iron"), "tool_soldering_iron")

    def test_tip_offset_follows_the_gripper_frame(self):
        origin = (1.0, 2.0, 3.0)
        identity = (0.0, 0.0, 0.0, 1.0)
        self.assertEqual(tool_tip(origin, identity, (0.0, 0.0, 0.03)), (1.0, 2.0, 3.03))
        # 180 deg about Z sends +X to -X.
        flipped = rotate_vector((0.0, 0.0, 1.0, 0.0), (0.02, 0.0, 0.0))
        self.assertAlmostEqual(flipped[0], -0.02, places=6)
        self.assertAlmostEqual(flipped[1], 0.0, places=6)

    def test_dock_seats_and_the_rack_stay_outside_the_band(self):
        seat = (0.22, -0.12, 0.12)
        other = (0.30, -0.12, 0.12)
        self.assertTrue(dock_tip_ok(seat, strict=True))
        self.assertFalse(dock_tip_ok((0.21, 0.0, 0.20), strict=True))
        self.assertFalse(in_band(seat))
        self.assertLessEqual(seat[1], DOCK_Y_MAX)
        size, center = rack_geometry(seat, other)
        self.assertGreater(size[0], 0.0)
        self.assertLess(center[2], min(seat[2], other[2]))
        half = tuple(value / 2.0 for value in size)
        corners = []
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                for sz in (-1.0, 1.0):
                    corners.append(
                        (
                            center[0] + sx * half[0],
                            center[1] + sy * half[1],
                            center[2] + sz * half[2],
                        )
                    )
        self.assertTrue(all(not in_band(corner) for corner in corners))

    def test_rank_keeps_a_separated_left_side_pair(self):
        gripper = _row((0.20, -0.12, 0.12))
        close = _row((0.21, -0.12, 0.12))
        print_head = _row((0.30, -0.14, 0.12))
        pairs = rank_bay_pairs([gripper], [close, print_head], limit=4)
        self.assertEqual(len(pairs), 1)
        self.assertEqual(pairs[0][1]["tip"], print_head["tip"])

    def test_iron_approach_route_stays_off_the_body(self):
        # Measured dock from the r1 runs. The straight climb closes on the
        # iron while the tip is still beside the body.
        start = (0.138838, -0.408037, 0.197538)
        approach = (0.124267, -0.370539, 0.313311)
        seat = (0.124285, -0.370585, 0.2736)
        self.assertFalse(route_clears_iron([start, approach], seat))
        routes = iron_clearance_routes(start, approach, seat)
        self.assertGreaterEqual(len(routes), 1)
        for route in routes:
            self.assertTrue(route_clears_iron(route, seat), route)
            self.assertAlmostEqual(route[0][0], start[0], places=6)
            self.assertAlmostEqual(route[0][1], start[1], places=6)
            self.assertAlmostEqual(route[0][2], start[2], places=6)
            self.assertAlmostEqual(route[-1][0], approach[0], places=6)
            self.assertAlmostEqual(route[-1][1], approach[1], places=6)
            self.assertAlmostEqual(route[-1][2], approach[2], places=6)
            self.assertTrue(all(in_left_workspace(point) and not in_band(point) for point in route))
        self.assertEqual(TOOLS["gripper"]["box_m"], (0.012, 0.016, 0.012))
        self.assertEqual(TOOLS["soldering_iron"]["box_m"], (0.006, 0.006, 0.022))


class ToolChangerTest(unittest.TestCase):
    def _changer(self):
        changer = ToolChanger()
        changer.set_mounted("left", "gripper")
        changer.set_mounted("right", "none")
        return changer

    def test_wrong_tool_and_none_refuse_before_motion(self):
        changer = self._changer()
        moves = []
        result = execute_task(changer, "left", "print_head", lambda step, tool: moves.append((step, tool)))
        self.assertTrue(result["refused"])
        self.assertEqual(result["reason"], "wrong_tool")
        self.assertFalse(result["moved"])
        self.assertEqual(moves, [])
        self.assertEqual(changer.mounted["left"], "gripper")
        self.assertEqual(changer.tcp["left"], tool_offset("gripper"))
        bare = ToolChanger()
        bare.set_mounted("left", "none")
        result = execute_task(bare, "left", "print_head", lambda step, tool: moves.append((step, tool)))
        self.assertEqual(result["reason"], "none_mounted")
        self.assertEqual(moves, [])

    def test_swap_updates_mount_bay_tcp_and_logs_the_sequence(self):
        changer = self._changer()
        moves = []
        scenes = []
        result = execute_swap(
            changer,
            "left",
            "print_head",
            lambda step, bay: moves.append((step, bay)),
            lambda op, tool: scenes.append((op, tool)),
        )
        self.assertTrue(result["ok"])
        self.assertEqual(result["mounted_tool"], "print_head")
        self.assertEqual(changer.mounted["left"], "print_head")
        self.assertEqual(changer.tcp["left"], tool_offset("print_head"))
        self.assertIs(changer.bays["print_head"], False)
        self.assertIs(changer.bays["gripper"], True)
        self.assertEqual(
            moves,
            [
                ("approach", "gripper"),
                ("seat", "gripper"),
                ("clear", "gripper"),
                ("approach", "print_head"),
                ("seat", "print_head"),
                ("depart", "print_head"),
            ],
        )
        self.assertEqual(
            scenes,
            [
                ("detach", "gripper"),
                ("place", "gripper"),
                ("unplace", "print_head"),
                ("attach", "print_head"),
            ],
        )
        tos = [event["to"] for event in changer.events() if event["kind"] == "transition"]
        self.assertEqual(
            tos,
            [
                "approach_current",
                "seat_current",
                "release",
                "approach_target",
                "seat_target",
                "latch",
                "verify",
                "depart",
                "done",
            ],
        )
        kinds = [event["kind"] for event in changer.events()]
        self.assertIn("dock", kinds)
        self.assertIn("undock", kinds)
        verify = [event for event in changer.events() if event["kind"] == "verify"]
        self.assertEqual(len(verify), 1)
        self.assertTrue(verify[0]["ok"])
        self.assertEqual(verify[0]["tool_id"], "print_head")
        text = "\n".join(format_tool_event(event) for event in changer.events())
        self.assertIn("tool state from=", text)
        self.assertIn("tool dock ", text)
        self.assertIn("tool undock ", text)
        self.assertIn("tool verify ", text)

    def test_seat_fault_halts_unknown_and_refuses_the_next_task(self):
        changer = self._changer()
        moves = []
        scenes = []
        result = execute_swap(
            changer,
            "left",
            "print_head",
            lambda step, bay: moves.append((step, bay)),
            lambda op, tool: scenes.append((op, tool)),
            inject="mismatch",
        )
        self.assertFalse(result["ok"])
        self.assertEqual(result["status"], "fault")
        self.assertEqual(result["reason"], "tool_seat_mismatch")
        self.assertEqual(changer.mounted["left"], "unknown")
        self.assertIsNone(changer.tcp["left"])
        self.assertNotIn(("depart", "print_head"), moves)
        self.assertEqual(scenes[-1], ("detach_untrusted", "print_head"))
        follow_moves = []
        follow = execute_task(
            changer,
            "left",
            "print_head",
            lambda step, tool: follow_moves.append((step, tool)),
        )
        self.assertTrue(follow["refused"])
        self.assertEqual(follow["reason"], "fault")
        self.assertEqual(follow_moves, [])
        report = build_fault_report(changer, result["steps"], goals=4, dock=None)
        self.assertIs(report["pass"], False)
        self.assertEqual(report["status"], "fault")
        self.assertEqual(report["fault"], "tool_seat_mismatch")
        self.assertEqual(report["mounted_tool"]["left"], "unknown")
        self.assertIs(report["departed"], False)
        add_follow_up(report, follow["reason"], follow["refused"], span=0.0, goals=0)
        self.assertIs(report["pass"], False)
        self.assertEqual(report["status"], "fault")
        self.assertTrue(report["follow_up"]["refused"])
        self.assertEqual(report["follow_up"]["goals_sent"], 0)

    def test_dropped_seat_is_also_a_fault_before_depart(self):
        changer = self._changer()
        moves = []
        result = execute_swap(
            changer,
            "left",
            "print_head",
            lambda step, bay: moves.append((step, bay)),
            lambda op, tool: None,
            inject="dropped",
        )
        self.assertEqual(result["reason"], "tool_dropped")
        self.assertEqual(changer.mounted["left"], "unknown")
        self.assertNotIn("depart", [step for step, _bay in moves])

    def test_refusal_report_passes_only_when_the_joints_stay_inside_the_gate(self):
        changer = self._changer()
        moves = []
        result = execute_task(changer, "left", "print_head", lambda step, tool: moves.append(step))
        report = build_refusal_report(changer, "print_head", result["reason"], 0.0, 0)
        self.assertIs(report["pass"], True)
        self.assertEqual(report["status"], "refused")
        self.assertEqual(report["fault"], None)
        self.assertEqual(report["tolerance"]["label"], "sim-derived")
        self.assertEqual(report["no_motion_budget_rad"], NO_MOTION_JOINT_SPAN_RAD)
        self.assertEqual(moves, [])
        loose = build_refusal_report(changer, "print_head", result["reason"], 0.02, 0)
        self.assertIs(loose["pass"], False)
        moved = build_refusal_report(changer, "print_head", result["reason"], 0.0, 1)
        self.assertIs(moved["pass"], False)

    def test_swap_report_requires_the_attached_id_and_the_segment(self):
        changer = self._changer()
        result = execute_swap(
            changer,
            "left",
            "print_head",
            lambda step, bay: None,
            lambda op, tool: None,
        )
        tracking = {
            "peak_m": 0.0004,
            "rms_m": 0.0002,
            "samples": 8,
            "length_m": 0.02,
            "in_band": True,
        }
        report = build_swap_report(
            changer,
            result["steps"],
            [0.0003, 0.0004],
            [0.0002],
            tracking,
            object_id("print_head"),
            {"label": "placeholder"},
            goals=6,
        )
        self.assertIs(report["pass"], True)
        self.assertEqual(report["status"], "completed")
        self.assertEqual(report["attached_collision_id"], "tool_print_head")
        self.assertEqual(report["tracking"]["tcp_offset_m"], [0.0, 0.0, 0.030])
        self.assertGreaterEqual(report["sequence"]["transitions"], 9)
        missing = build_swap_report(
            changer,
            result["steps"],
            [0.0003],
            [0.0002],
            tracking,
            object_id("gripper"),
            None,
            goals=6,
        )
        self.assertIs(missing["pass"], False)


if __name__ == "__main__":
    unittest.main()

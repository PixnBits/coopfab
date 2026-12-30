# SPDX-License-Identifier: Apache-2.0
"""Overhang geometry, paired-mode gate, and report tests. No Gazebo."""

import unittest

from coopfab_twoarm_check.coop import NO_MOTION_JOINT_SPAN_RAD, ZoneLock
from coopfab_twoarm_check.overhang import (
    CANDIDATES,
    OVERHANG_CLEARANCE_GATE_M,
    OVERHANG_TRACK_PEAK_BUDGET_M,
    SUPPORT_HOLD_TOLERANCE_M,
    SUPPORT_TIP_FRAME,
    SUPPORT_TIP_OFFSET_M,
    VERTICAL_SEPARATION_MIN_M,
    PairedSupport,
    build_overhang_report,
    build_refusal_report,
    commanded_tip_gap_m,
    fault_name_for_loss,
    nominal_part,
    paired_counts,
    part_problem,
    support_loss_reason,
    unapproved_band_entries,
)
from coopfab_twoarm_check.toolpath import in_band


def _along(start, end, count):
    points = []
    for index in range(count):
        fraction = index / float(count - 1)
        points.append(tuple(start[axis] + fraction * (end[axis] - start[axis]) for axis in range(3)))
    return points


def _ready_pair():
    paired = PairedSupport()
    paired.check_ready(SUPPORT_HOLD_TOLERANCE_M, SUPPORT_HOLD_TOLERANCE_M)
    paired.grant()
    return paired


def _passing_o():
    part = nominal_part()
    lock = ZoneLock()
    lock.grant("left", False)
    lock.release("left")
    lock.grant("right", False)
    paired = _ready_pair()
    paired.release("completed")
    settle = part["support_m"]
    inside = SUPPORT_HOLD_TOLERANCE_M
    return build_overhang_report(
        "o",
        part,
        True,
        _along(part["base_start_m"], part["base_end_m"], 4),
        _along(part["overhang_start_m"], part["overhang_end_m"], 8),
        True,
        inside,
        settle,
        [inside * 0.5, inside, inside * 0.75],
        lock,
        paired,
        min_clearance_m=OVERHANG_CLEARANCE_GATE_M + 0.01,
        clearance_samples=5,
        support_loss=None,
        safe_stop=None,
    )


class PartTest(unittest.TestCase):
    def test_every_candidate_is_an_in_band_cantilever(self):
        self.assertGreaterEqual(len(CANDIDATES), 1)
        for part in CANDIDATES:
            self.assertEqual(part_problem(part), "ok", part)
            self.assertGreaterEqual(part["vertical_separation_m"], VERTICAL_SEPARATION_MIN_M)
            self.assertGreater(commanded_tip_gap_m(part), OVERHANG_CLEARANCE_GATE_M)
            self.assertGreater(part["overhang_end_m"][0], part["base_end_m"][0])
            self.assertGreater(part["support_m"][0], part["base_end_m"][0])
            for point in (
                part["base_start_m"],
                part["base_end_m"],
                part["overhang_start_m"],
                part["overhang_end_m"],
                part["support_m"],
            ):
                self.assertTrue(in_band(point), point)

    def test_support_tip_is_the_existing_placeholder_nozzle(self):
        self.assertEqual(SUPPORT_TIP_FRAME, "right_nozzle_tcp")
        self.assertEqual(SUPPORT_TIP_OFFSET_M, (0.0, 0.0, 0.01))


class GateTest(unittest.TestCase):
    def test_overhang_motion_is_refused_until_support_is_granted(self):
        paired = PairedSupport()
        self.assertFalse(paired.admit_overhang())
        self.assertEqual(paired.events[-1]["reason"], "overhang_without_support")
        self.assertFalse(paired.grant())
        self.assertEqual(paired.events[-1]["reason"], "support_not_ready")
        self.assertFalse(paired.active)
        self.assertFalse(paired.check_ready(SUPPORT_HOLD_TOLERANCE_M + 0.001, SUPPORT_HOLD_TOLERANCE_M))
        self.assertTrue(paired.check_ready(SUPPORT_HOLD_TOLERANCE_M, SUPPORT_HOLD_TOLERANCE_M))
        self.assertTrue(paired.grant())
        self.assertTrue(paired.admit_overhang())
        self.assertTrue(paired.release("completed"))
        self.assertFalse(paired.admit_overhang())
        counts = paired_counts(paired.events)
        self.assertEqual(counts["grants"], 1)
        self.assertEqual(counts["support_ready_checks"], 2)
        self.assertEqual(counts["releases"], 1)
        self.assertGreaterEqual(counts["refuses"], 1)

    def test_support_loss_trips_on_an_inactive_controller_or_drift(self):
        self.assertIsNone(
            support_loss_reason("active", SUPPORT_HOLD_TOLERANCE_M * 0.5, SUPPORT_HOLD_TOLERANCE_M)
        )
        self.assertIsNone(support_loss_reason("active", None, SUPPORT_HOLD_TOLERANCE_M))
        self.assertEqual(
            support_loss_reason("inactive", None, SUPPORT_HOLD_TOLERANCE_M),
            "controller_inactive",
        )
        self.assertEqual(
            support_loss_reason("active", SUPPORT_HOLD_TOLERANCE_M + 0.0001, SUPPORT_HOLD_TOLERANCE_M),
            "support_hold_drift",
        )
        self.assertEqual(fault_name_for_loss("controller_inactive"), "right_arm_controller_deactivated")
        self.assertEqual(fault_name_for_loss("support_hold_drift"), "support_hold_drift")

    def test_unapproved_entries_are_only_the_simultaneous_band_kind(self):
        self.assertEqual(unapproved_band_entries(["both_in_band", "left_in_band_without_lock"]), 1)
        self.assertEqual(unapproved_band_entries([]), 0)


class ReportTest(unittest.TestCase):
    def test_o_passes_when_the_overhang_stays_inside_the_gates(self):
        report = _passing_o()
        self.assertTrue(report["pass"], report["reason"])
        self.assertEqual(report["status"], "completed")
        self.assertEqual(report["check"], "O")
        self.assertEqual(report["check_kind"], "simulated_geometric_check")
        self.assertFalse(report["camera_inspection"])
        self.assertEqual(report["tolerance"]["label"], "sim-derived")
        self.assertLessEqual(report["overhang_tracking"]["peak_m"], OVERHANG_TRACK_PEAK_BUDGET_M)
        self.assertEqual(report["clearance"]["scope"], "tip_to_tip")
        self.assertEqual(report["clearance"]["planning_collision"], "moveit_full_arm")
        self.assertEqual(report["unapproved_simultaneous_band_entries"], 0)
        self.assertEqual(report["paired_mode"]["grants"], 1)
        self.assertEqual(report["paired_mode"]["support_ready_checks"], 1)
        self.assertEqual(report["paired_mode"]["releases"], 1)
        self.assertTrue(report["base_printed"])
        self.assertTrue(report["support_settled"])
        self.assertGreaterEqual(report["vertical_separation_m"], VERTICAL_SEPARATION_MIN_M)
        self.assertEqual(report["part"]["support_tip"]["frame"], "right_nozzle_tcp")
        self.assertEqual(report["part"]["support_tip"]["offset_m"], [0.0, 0.0, 0.01])

    def test_o_fails_when_the_tip_gap_is_not_above_the_gate(self):
        part = nominal_part()
        lock = ZoneLock()
        paired = _ready_pair()
        paired.release("completed")
        report = build_overhang_report(
            "o",
            part,
            True,
            _along(part["base_start_m"], part["base_end_m"], 4),
            _along(part["overhang_start_m"], part["overhang_end_m"], 8),
            True,
            0.0002,
            part["support_m"],
            [0.0002],
            lock,
            paired,
            min_clearance_m=OVERHANG_CLEARANCE_GATE_M,
            clearance_samples=3,
            support_loss=None,
            safe_stop=None,
        )
        self.assertFalse(report["pass"])
        self.assertIn("clearance", report["reason"])

    def test_p_is_interrupted_and_does_not_pass(self):
        part = nominal_part()
        lock = ZoneLock()
        paired = _ready_pair()
        paired.release("support_lost")
        report = build_overhang_report(
            "p",
            part,
            True,
            _along(part["base_start_m"], part["base_end_m"], 3),
            _along(part["overhang_start_m"], part["overhang_end_m"], 4),
            True,
            0.0003,
            part["support_m"],
            [0.0003],
            lock,
            paired,
            min_clearance_m=OVERHANG_CLEARANCE_GATE_M + 0.01,
            clearance_samples=2,
            support_loss="controller_inactive",
            safe_stop={"arm": "left", "in_band": True},
        )
        self.assertFalse(report["pass"])
        self.assertEqual(report["status"], "interrupted")
        self.assertEqual(report["fault"], "right_arm_controller_deactivated")
        self.assertIn("support_lost", report["reason"])
        self.assertEqual(report["safe_stop"]["arm"], "left")

    def test_p_that_finishes_the_overhang_is_not_interrupted(self):
        report = _passing_o()
        report_p = build_overhang_report(
            "p",
            nominal_part(),
            True,
            _along(nominal_part()["base_start_m"], nominal_part()["base_end_m"], 3),
            _along(nominal_part()["overhang_start_m"], nominal_part()["overhang_end_m"], 4),
            True,
            0.0002,
            nominal_part()["support_m"],
            [0.0002],
            ZoneLock(),
            _ready_pair(),
            min_clearance_m=OVERHANG_CLEARANCE_GATE_M + 0.01,
            clearance_samples=2,
            support_loss=None,
            safe_stop=None,
        )
        self.assertTrue(report["pass"])
        self.assertFalse(report_p["pass"])
        self.assertEqual(report_p["status"], "completed")
        self.assertIn("not_interrupted", report_p["reason"])

    def test_q_passes_only_when_the_refusal_window_does_not_move(self):
        paired = PairedSupport()
        self.assertFalse(paired.admit_overhang())
        support = nominal_part()["support_m"]
        quiet = build_refusal_report(
            paired,
            0.0,
            support,
            SUPPORT_HOLD_TOLERANCE_M + 0.01,
            False,
        )
        self.assertTrue(quiet["pass"], quiet["reason"])
        self.assertEqual(quiet["goals_sent"], 0)
        self.assertEqual(quiet["no_motion_budget_rad"], NO_MOTION_JOINT_SPAN_RAD)
        self.assertFalse(quiet["support_in_position"])
        moved = build_refusal_report(
            paired,
            NO_MOTION_JOINT_SPAN_RAD + 0.01,
            support,
            0.05,
            False,
        )
        self.assertFalse(moved["pass"])
        self.assertIn("joint_motion", moved["reason"])
        parked_on_the_pose = build_refusal_report(paired, 0.0, support, 0.0, True)
        self.assertFalse(parked_on_the_pose["pass"])
        self.assertIn("support_in_position", parked_on_the_pose["reason"])


if __name__ == "__main__":
    unittest.main()

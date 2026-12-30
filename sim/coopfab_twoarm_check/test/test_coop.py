# SPDX-License-Identifier: Apache-2.0
"""Seam, zone lock, and scheduler tests. No Gazebo."""

import unittest

from coopfab_twoarm_check.coop import (
    CLEARANCE_THRESHOLD_M,
    INTRUSION_TARGET_M,
    NO_MOTION_JOINT_SPAN_RAD,
    NOODLEPRINT_CITATION,
    SEAM,
    ZoneLock,
    bed_box,
    build_cells,
    build_coop_report,
    build_intrusion_report,
    cell_reachable,
    commanded_overlap_m,
    interlocking_reason,
    joint_span_rad,
    mark_done,
    measured_overlap_m,
    open_cells,
    pending_cells,
    plate_size_mm,
    reassign_unfinished,
    seam_coverage,
    seam_manifest,
)
from coopfab_twoarm_check.toolpath import in_band


def _finish(cells, arm, layer):
    for cell in pending_cells(cells, arm, layer):
        mark_done(cell, arm)


def _deposits_from(cells, arm):
    points = []
    for cell in cells:
        if cell.get("executed_by") == arm and cell["role"] != "unreachable":
            points.append(cell["start"])
            points.append(cell["end"])
    return points


class SeamTest(unittest.TestCase):
    def test_plate_tabs_interlock_and_stay_in_the_band(self):
        cells = build_cells()
        self.assertEqual(interlocking_reason(cells), "ok")
        self.assertGreater(commanded_overlap_m(cells), 0.0)
        for cell in cells:
            self.assertTrue(cell_reachable(cell), cell["id"])
            self.assertTrue(in_band(cell["start"]), cell["start"])
            self.assertTrue(in_band(cell["end"]), cell["end"])
        self.assertIn("NoodlePrint", NOODLEPRINT_CITATION)
        manifest = seam_manifest()
        self.assertEqual(manifest["parity"], "not_claimed")
        self.assertEqual(manifest["style"], "rectangular_tabs")
        self.assertEqual(manifest["tooth_pitch_m"], SEAM["tooth_pitch_m"])
        self.assertNotIn("VoroNoodles", manifest["note"])

    def test_a_straight_cut_is_not_interlocking(self):
        cells = build_cells()
        for cell in cells:
            if cell["role"] != "tooth":
                continue
            start = list(cell["start"])
            end = list(cell["end"])
            if cell["home"] == "left":
                end[1] = min(start[1], end[1])
            else:
                end[1] = max(start[1], end[1])
            cell["end"] = tuple(end)
        self.assertEqual(interlocking_reason(cells), "tooth_does_not_cross")

    def test_layer_shift_is_one_pitch(self):
        cells = build_cells()
        left = [cell for cell in cells if cell["role"] == "tooth" and cell["home"] == "left"]
        self.assertEqual(len(left), 2)
        self.assertAlmostEqual(abs(left[1]["end"][0] - left[0]["end"][0]), SEAM["tooth_pitch_m"])
        self.assertNotEqual(left[0]["end"][0], left[1]["end"][0])

    def test_unreachable_cell_is_outside_the_band(self):
        cells = build_cells(include_unreachable=True)
        outside = [cell for cell in cells if cell["role"] == "unreachable"]
        self.assertEqual(len(outside), 1)
        self.assertFalse(cell_reachable(outside[0]))
        self.assertFalse(in_band(outside[0]["start"]))
        self.assertEqual(interlocking_reason(cells), "ok")

    def test_bed_and_plate_match_the_seam_box(self):
        size = plate_size_mm()
        self.assertAlmostEqual(size[0], SEAM["size_x_m"] * 1000.0)
        self.assertAlmostEqual(size[1], SEAM["size_y_m"] * 1000.0)
        self.assertAlmostEqual(size[2], 0.4)
        _box, center = bed_box()
        top = center[2] + 0.001
        self.assertAlmostEqual(top, SEAM["first_layer_z_m"] - SEAM["layer_height_m"])

    def test_intrusion_target_is_inside_the_band(self):
        self.assertTrue(in_band(INTRUSION_TARGET_M))


class LockTest(unittest.TestCase):
    def test_grant_release_and_a_locked_refusal(self):
        lock = ZoneLock()
        self.assertTrue(lock.grant("left", peer_in_band=False))
        self.assertFalse(lock.admit("right", INTRUSION_TARGET_M))
        self.assertEqual(lock.holder, "left")
        self.assertEqual(lock.violations, [])
        self.assertEqual(lock.events[-1]["event"], "refuse")
        self.assertEqual(lock.events[-1]["reason"], "locked")
        lock.observe(True, False)
        self.assertEqual(lock.violations, [])
        lock.observe(True, True)
        self.assertEqual(lock.violations, ["both_in_band"])
        self.assertTrue(lock.release("left"))
        self.assertIsNone(lock.holder)
        kinds = [event["event"] for event in lock.events]
        self.assertEqual(kinds, ["grant", "refuse", "release"])

    def test_peer_in_the_band_blocks_the_grant(self):
        lock = ZoneLock()
        self.assertFalse(lock.grant("left", peer_in_band=True))
        self.assertIsNone(lock.holder)
        self.assertEqual(lock.violations, ["grant_while_peer_in_band"])

    def test_entry_without_the_lock_is_a_violation(self):
        lock = ZoneLock()
        lock.observe(True, False)
        self.assertEqual(lock.violations, ["left_in_band_without_lock"])
        lock.observe(True, False)
        self.assertEqual(len(lock.violations), 1)

    def test_paired_mode_approves_both_arms_until_it_clears(self):
        lock = ZoneLock()
        self.assertFalse(lock.paired)
        lock.paired = True
        lock.observe(True, True)
        self.assertEqual(lock.violations, [])
        lock.paired = False
        lock.observe(True, True)
        self.assertEqual(lock.violations, ["both_in_band"])


class SchedulerTest(unittest.TestCase):
    def test_reassign_keeps_reachable_cells_and_fails_the_rest(self):
        cells = build_cells(include_unreachable=True)
        _finish(cells, "left", 0)
        _finish(cells, "right", 0)
        self.assertEqual(pending_cells(cells, "right", 0), [])
        reassigned, failed = reassign_unfinished(cells, "right", "left")
        self.assertGreaterEqual(len(reassigned), 1)
        self.assertEqual([cell["id"] for cell in failed], ["L1-right-out"])
        self.assertTrue(all(cell["owner"] == "left" and cell["state"] == "reassigned" for cell in reassigned))
        self.assertEqual(failed[0]["reason"], "unreachable")
        # The survivor's own unfinished cells stay put.
        own = [cell["id"] for cell in open_cells(cells, "left") if cell["home"] == "left"]
        self.assertIn("L1-left-body", own)
        handed = [cell["id"] for cell in open_cells(cells, "left") if cell.get("reassigned_from") == "right"]
        self.assertEqual(handed, [cell["id"] for cell in reassigned])

    def test_report_passes_when_both_arms_cover_the_seam(self):
        cells = build_cells()
        for layer in (0, 1):
            _finish(cells, "left", layer)
            _finish(cells, "right", layer)
        deposits = {"left": _deposits_from(cells, "left"), "right": _deposits_from(cells, "right")}
        self.assertGreater(measured_overlap_m(deposits), 0.5 * SEAM["tooth_depth_m"])
        coverage = seam_coverage(cells, deposits)
        self.assertTrue(coverage["covered"], coverage)
        lock = ZoneLock()
        for arm in ("left", "right", "left", "right"):
            self.assertTrue(lock.grant(arm, False))
            self.assertTrue(lock.release(arm))
        report = build_coop_report(
            "l",
            cells,
            deposits,
            lock,
            min_clearance_m=CLEARANCE_THRESHOLD_M + 0.01,
            clearance_samples=4,
            safe_stop=None,
            fault=None,
        )
        self.assertTrue(report["pass"], report["reason"])
        self.assertEqual(report["check_kind"], "simulated_geometric_check")
        self.assertFalse(report["camera_inspection"])
        self.assertEqual(report["tolerance"]["label"], "sim-derived")
        self.assertEqual(report["zone_lock"]["violation_count"], 0)
        self.assertEqual(report["seam"]["parameters"]["parity"], "not_claimed")
        self.assertTrue(report["arms"]["left"]["pass"])
        self.assertTrue(report["arms"]["right"]["pass"])

    def test_fault_report_shows_reassignment_and_the_failed_cell(self):
        cells = build_cells(include_unreachable=True)
        for layer in (0, 1):
            _finish(cells, "left", layer)
        _finish(cells, "right", 0)
        reassigned, failed = reassign_unfinished(cells, "right", "left")
        for cell in reassigned:
            mark_done(cell, "left")
        deposits = {"left": _deposits_from(cells, "left"), "right": _deposits_from(cells, "right")}
        lock = ZoneLock()
        lock.grant("left", False)
        lock.release("left")
        lock.grant("right", False)
        lock.release("right")
        lock.grant("left", False)
        lock.release("left")
        report = build_coop_report(
            "m",
            cells,
            deposits,
            lock,
            min_clearance_m=CLEARANCE_THRESHOLD_M + 0.05,
            clearance_samples=3,
            safe_stop={"arm": "left", "in_band": True, "watch": "right"},
            fault="right_arm_controller_deactivated",
        )
        self.assertTrue(report["pass"], report["reason"])
        self.assertEqual(report["fault"], "right_arm_controller_deactivated")
        self.assertGreater(len(report["scheduler"]["reassigned"]), 0)
        self.assertEqual(report["scheduler"]["unreachable"][0]["id"], "L1-right-out")
        self.assertEqual(report["scheduler"]["unreachable"][0]["reason"], "unreachable")
        self.assertTrue(report["safe_stop"]["in_band"])

    def test_clearance_under_the_gate_fails(self):
        cells = build_cells()
        for layer in (0, 1):
            _finish(cells, "left", layer)
            _finish(cells, "right", layer)
        deposits = {"left": _deposits_from(cells, "left"), "right": _deposits_from(cells, "right")}
        lock = ZoneLock()
        report = build_coop_report(
            "l",
            cells,
            deposits,
            lock,
            min_clearance_m=CLEARANCE_THRESHOLD_M,
            clearance_samples=2,
            safe_stop=None,
            fault=None,
        )
        self.assertFalse(report["pass"])
        self.assertIn("clearance", report["reason"])

    def test_refusal_passes_only_when_joints_stay_put(self):
        lock = ZoneLock()
        self.assertTrue(lock.grant("left", False))
        self.assertFalse(lock.admit("right", INTRUSION_TARGET_M))
        quiet = build_intrusion_report(lock, 0.0, INTRUSION_TARGET_M, True)
        self.assertTrue(quiet["pass"], quiet["reason"])
        self.assertEqual(quiet["goals_sent"], 0)
        moved = build_intrusion_report(lock, NO_MOTION_JOINT_SPAN_RAD + 0.05, INTRUSION_TARGET_M, True)
        self.assertFalse(moved["pass"])
        self.assertIn("joint_motion", moved["reason"])


class SpanTest(unittest.TestCase):
    def test_span_is_the_largest_absolute_change(self):
        start = {"left_shoulder_pan_joint": 0.1, "right_elbow_flex_joint": -0.2}
        end = {"left_shoulder_pan_joint": 0.1, "right_elbow_flex_joint": -0.21}
        self.assertAlmostEqual(joint_span_rad(start, end), 0.01)
        self.assertIsNone(joint_span_rad(None, end))


if __name__ == "__main__":
    unittest.main()

# SPDX-License-Identifier: Apache-2.0
"""Check AH. Shared-part decisions with no Gazebo and no rclpy."""

import json
import math
import os
import tempfile
import unittest

from coopfab_twoarm_check.coop import CLEARANCE_THRESHOLD_M, interlocking_reason
from coopfab_twoarm_check.floor_geom import PRINT_SEED, dist3, fk_nozzle
from coopfab_twoarm_check.shared_align import (
    ALIGN_DISAGREEMENT_M,
    alignment_decision,
    datum_reading,
    disagreement,
    pairwise_reading,
    relative_from_datums,
    synthesize_readings,
    truth_alignment,
)
from coopfab_twoarm_check.shared_part import (
    PART_POSE,
    SHARED_FOOTPRINT_M,
    SHARED_SEAM,
    SHARED_VICINITY_M,
    CheckpointError,
    apply_nav_result,
    base_motion_decision,
    build_executed_cells,
    build_shared_layout,
    connected_joints,
    dropout_decision,
    generator_cells,
    geometry_hash,
    in_station_window,
    joint_metrics,
    record_cell_endpoint,
    injected_errors,
    load_checkpoint,
    owners_are_exclusive,
    park_pose,
    path_in_arm,
    reference_points,
    spawn_pose,
    trajectory_clearance,
    write_checkpoint,
    SharedJob,
    BASE_A_WAYPOINT,
    BASE_B_WAYPOINT,
    LEGACY_EDGE_ERROR_A,
    LEGACY_EDGE_ERROR_B,
    NOMINAL_ERROR_A,
    NOMINAL_ERROR_B,
)

COMMIT = "0123456789abcdef0123456789abcdef01234567"
IDENTITY = (0.0, 0.0, 0.0)


def _park_poses():
    layout = build_shared_layout()
    return layout["parks"]["base_a"], layout["parks"]["base_b"]


def _readings_at(pose_a, pose_b, error_a=IDENTITY, error_b=IDENTITY, error_pair=IDENTITY, stamp=10.0):
    return synthesize_readings(PART_POSE, pose_a, pose_b, error_a, error_b, error_pair, stamp)


class SharedPartUnitTest(unittest.TestCase):
    def test_part_is_connected_and_assigned_once(self):
        cells = build_executed_cells()
        self.assertEqual(interlocking_reason(generator_cells(), params=SHARED_SEAM), "ok")
        self.assertEqual(len(cells), 8)
        self.assertTrue(owners_are_exclusive(cells))
        self.assertTrue(connected_joints(cells))
        owners = {cell["owner"] for cell in cells}
        self.assertEqual(owners, {"base_a", "base_b"})
        for cell in cells:
            self.assertEqual(cell["part_id"], "shared-part")
            self.assertEqual(cell["state"], "pending")
        self.assertEqual(len(reference_points(cells)), 4)
        outer = [cell for cell in cells if cell["role"] == "outer"]
        self.assertEqual(len(outer), 2)
        self.assertLess(outer[0]["start"][0], 0.0)
        self.assertGreater(outer[1]["start"][0], 0.0)

    def test_layout_parks_and_spawns(self):
        layout = build_shared_layout()
        self.assertEqual(layout["spawns"]["base_a"][2], 0.0)
        self.assertAlmostEqual(layout["spawns"]["base_b"][2], math.pi)
        park_a = park_pose(BASE_A_WAYPOINT, 0.0)
        park_b = park_pose(BASE_B_WAYPOINT, math.pi)
        self.assertAlmostEqual(park_a[0], -0.380, places=6)
        self.assertAlmostEqual(park_b[0], 0.380, places=6)
        self.assertGreater(math.dist(layout["spawns"]["base_a"][:2], park_a[:2]), 0.20)
        self.assertGreater(math.dist(layout["spawns"]["base_b"][:2], park_b[:2]), 0.20)
        self.assertTrue(in_station_window(park_a, park_a))
        spawn_a = spawn_pose(BASE_A_WAYPOINT, 0.0)
        self.assertAlmostEqual(spawn_a[0], BASE_A_WAYPOINT[0] - 0.30, places=6)
        goals = math.dist(BASE_A_WAYPOINT, BASE_B_WAYPOINT)
        self.assertGreater(goals, SHARED_FOOTPRINT_M + SHARED_VICINITY_M)
        self.assertIn(f"vicinity: {SHARED_VICINITY_M:.2f}", layout["fleet_yaml"])

    def test_disagreement_zero_translation_yaw_and_either_source(self):
        pose_a, pose_b = _park_poses()
        points = reference_points()
        zero = _readings_at(pose_a, pose_b)
        decision = alignment_decision(zero, 10.0, points)
        self.assertTrue(decision["ok"], decision)
        self.assertLessEqual(decision["disagreement_m"], ALIGN_DISAGREEMENT_M)

        shifted = _readings_at(pose_a, pose_b, error_b=(0.0002, 0.0, 0.0))
        moved = alignment_decision(shifted, 10.0, points)
        self.assertTrue(moved["ok"])
        self.assertGreater(moved["disagreement_m"], 0.0)

        yaw_only = _readings_at(pose_a, pose_b, error_b=(0.0, 0.0, 0.01))
        refused = alignment_decision(yaw_only, 10.0, points)
        self.assertFalse(refused["ok"])
        self.assertEqual(refused["reason"], "inter_base_alignment")
        self.assertTrue(refused["immediate"])

        on_a = _readings_at(pose_a, pose_b, error_a=(0.0002, 0.0, 0.0))
        on_pair = _readings_at(pose_a, pose_b, error_pair=(0.0002, 0.0, 0.0))
        self.assertGreater(alignment_decision(on_a, 10.0, points)["disagreement_m"], 0.0)
        self.assertGreater(alignment_decision(on_pair, 10.0, points)["disagreement_m"], 0.0)

        datum_a = datum_reading(PART_POSE, pose_a, IDENTITY)
        datum_b = datum_reading(PART_POSE, pose_b, IDENTITY)
        r_hat = relative_from_datums(datum_a, datum_b)
        exact = (r_hat[0] + ALIGN_DISAGREEMENT_M, r_hat[1], r_hat[2])
        gap, _yaw = disagreement(r_hat, exact, points, datum_b)
        self.assertAlmostEqual(gap, ALIGN_DISAGREEMENT_M, places=9)
        boundary = {
            "datum_a": datum_a,
            "datum_b": datum_b,
            "pairwise": exact,
            "stamp_a": 10.0,
            "stamp_b": 10.0,
            "stamp_pair": 10.0,
        }
        on_budget = alignment_decision(boundary, 10.0, points)
        self.assertTrue(on_budget["ok"], on_budget)
        over = dict(boundary)
        over["pairwise"] = (r_hat[0] + ALIGN_DISAGREEMENT_M + 1e-4, r_hat[1], r_hat[2])
        self.assertFalse(alignment_decision(over, 10.0, points)["ok"])

    def test_gate_ignores_hidden_truth_and_path_follows_datum(self):
        pose_a, pose_b = _park_poses()
        points = reference_points()
        readings = _readings_at(pose_a, pose_b, error_a=(-0.0001, 0.0, 0.0), error_b=(0.0001, 0.0001, 0.001))
        first = alignment_decision(readings, 5.0, points)
        second = alignment_decision(readings, 5.0, points)
        self.assertEqual(first, second)
        truth_near = truth_alignment(
            readings["datum_a"], readings["datum_b"], pose_a, pose_b, PART_POSE, points
        )
        shifted = (pose_b[0] + 0.05, pose_b[1], pose_b[2])
        truth_far = truth_alignment(
            readings["datum_a"], readings["datum_b"], pose_a, shifted, PART_POSE, points
        )
        self.assertNotEqual(truth_near["disagreement_m"], truth_far["disagreement_m"])
        self.assertEqual(alignment_decision(readings, 5.0, points)["disagreement_m"], first["disagreement_m"])

        points_part = [(0.0, 0.0, 0.011631), (0.006, 0.010, 0.011631)]
        path_a = path_in_arm(readings["datum_a"], points_part)
        other = datum_reading(PART_POSE, pose_a, (0.004, 0.0, 0.0))
        path_b = path_in_arm(other, points_part)
        self.assertNotEqual(path_a, path_b)

    def test_missing_nonfinite_and_stale_readings_send_no_arm_command(self):
        points = reference_points()
        missing = alignment_decision({}, 10.0, points)
        self.assertEqual(missing["reason"], "alignment_unavailable")
        self.assertEqual(missing["arm_commands"], [])
        pose_a, pose_b = _park_poses()
        readings = _readings_at(pose_a, pose_b)
        readings["datum_b"] = (float("nan"), 0.0, 0.0)
        bad = alignment_decision(readings, 10.0, points)
        self.assertTrue(bad["immediate"])
        self.assertEqual(bad["reason"], "alignment_unavailable")
        stale = _readings_at(pose_a, pose_b, stamp=1.0)
        stale_decision = alignment_decision(stale, 4.0, points)
        self.assertFalse(stale_decision["immediate"])
        self.assertEqual(stale_decision["detail"], "stale")
        spread = _readings_at(pose_a, pose_b, stamp=10.0)
        # A future stamp is not older than now, so freshness passes and the spread fails.
        spread["stamp_pair"] = 12.5
        self.assertEqual(alignment_decision(spread, 10.0, points)["detail"], "spread")

        job = SharedJob("AE", COMMIT)
        commands = job.begin_arms(readings, 10.0)
        self.assertEqual(commands, [])
        self.assertEqual(job.arm_commands, [])
        self.assertEqual(job.status, "refused")
        self.assertEqual(job.reason, "alignment_unavailable")

    def test_later_lock_alignment_stops_and_writes_checkpoint(self):
        pose_a, pose_b = _park_poses()
        job = SharedJob("AD", COMMIT)
        ok = _readings_at(pose_a, pose_b)
        self.assertEqual(job.request_lock("base_a", False, ok, 10.0), "granted")
        bad = _readings_at(pose_a, pose_b, error_b=(0.0, 0.0, 0.01))
        self.assertEqual(job.request_lock("base_b", False, bad, 12.0), "stop")
        self.assertEqual(job.status, "interrupted")
        self.assertFalse(job.job_pass)
        self.assertTrue(job.resumable)
        document = job.snapshot(
            {"base_a": pose_a, "base_b": pose_b},
            {"base_a": PRINT_SEED, "base_b": PRINT_SEED},
            {"base_a": (0.0, 0.0, 0.0), "base_b": (0.1, 0.0, 0.0)},
            {"injection": None, "last_heartbeat": 11.0, "detection": 12.0, "stop": 12.2},
        )
        with tempfile.TemporaryDirectory() as directory:
            path = write_checkpoint(directory, document)
            loaded = load_checkpoint(path, job.geometry_hash)
        self.assertTrue(loaded["unfinished"])
        self.assertTrue(all(item["state"] != "completed" for item in loaded["unfinished"]))

    def test_lock_and_clearance_refuse(self):
        pose_a, pose_b = _park_poses()
        job = SharedJob("AD", COMMIT)
        readings = _readings_at(pose_a, pose_b)
        self.assertEqual(job.request_lock("base_a", True, readings, 3.0), "refused")
        self.assertEqual(job.lock.violations, [])
        self.assertIsNone(job.lock.holder)
        too_close = trajectory_clearance([(0.0, 0.0, 0.0)], [(0.05, 0.0, 0.0)])
        self.assertEqual(too_close["action"], "refuse")
        self.assertEqual(too_close["reason"], "clearance")
        self.assertLess(too_close["min_m"], CLEARANCE_THRESHOLD_M)
        clear = trajectory_clearance([(0.0, 0.0, 0.0)], [(0.20, 0.0, 0.0)])
        self.assertEqual(clear["action"], "allow")
        self.assertGreater(clear["min_m"], CLEARANCE_THRESHOLD_M)

    def test_base_motion_and_drift_stop_either_base(self):
        for kind in ("command", "drift"):
            for _owner in ("base_a", "base_b"):
                job = SharedJob("AF", COMMIT)
                pose_a, pose_b = _park_poses()
                job.begin_arms(_readings_at(pose_a, pose_b, error_a=(-0.0001, 0, 0), error_b=(0.0001, 0.0001, 0.001)), 1.0)
                decision = job.note_base_event(kind)
                self.assertTrue(decision["stop"])
                self.assertFalse(decision["forward"])
                self.assertFalse(decision["reassign"])
                self.assertEqual(decision["reason"], "base_motion_while_printing")
                self.assertEqual(job.status, "stopped")
                self.assertFalse(job.job_pass)
        idle = base_motion_decision(False, "command")
        self.assertFalse(idle["stop"])

    def test_dropout_checkpoint_and_stale_messages(self):
        for who in ("base_a", "base_b", "both"):
            job = SharedJob("AG", COMMIT)
            job.printing = True
            job.mark_active("base_a", "base_a-inner-0")
            before = list(job.arm_commands)
            decision = job.note_dropout(who)
            self.assertEqual(decision["status"], "interrupted")
            self.assertTrue(decision["resumable"])
            self.assertFalse(decision["move_bases"])
            self.assertFalse(decision["reassign"])
            self.assertEqual(job.arm_commands, before)
            self.assertEqual(job.cell("base_a-inner-0")["state"], "interrupted")
        retreat = SharedJob("AG", COMMIT)
        retreat.printing = True
        retreat.cell("base_a-outer")["state"] = "completed"
        retreat.note_dropout("base_b")
        self.assertEqual(retreat.status, "interrupted")
        self.assertEqual(retreat.cell("base_a-outer")["state"], "completed")
        self.assertEqual(retreat.arm_commands, [])

        pose_a, pose_b = _park_poses()
        job = SharedJob("AG", COMMIT)
        job.printing = True
        job.mark_completed("base_a-outer")
        job.mark_completed("base_b-outer")
        job.mark_active("base_a", "base_a-inner-0")
        old_generation = job.generation
        job.note_dropout("base_b")
        job.clear_lock_after_stop()
        document = job.snapshot(
            {"base_a": pose_a, "base_b": pose_b},
            {"base_a": PRINT_SEED, "base_b": PRINT_SEED},
            {"base_a": (0.0, 0.0, 0.01), "base_b": (0.2, 0.0, 0.01)},
            {"injection": 20.0, "last_heartbeat": 20.2, "detection": 21.0, "stop": 21.4},
        )
        with tempfile.TemporaryDirectory() as directory:
            path = write_checkpoint(directory, document)
            loaded = load_checkpoint(path, geometry_hash())
            self.assertNotIn("completed", {item["state"] for item in loaded["unfinished"]})
            states = {item["id"]: item for item in loaded["unfinished"]}
            self.assertNotIn("base_a-outer", states)
            self.assertEqual(states["base_a-inner-0"]["state"], "interrupted")
            self.assertTrue(states["base_a-inner-0"]["operator_review"])
            self.assertEqual(states["base_b-inner-0"]["state"], "pending")
            with open(path, encoding="utf-8") as handle:
                raw = handle.read()
            self.assertFalse(job.accept_message(old_generation, job.job_id, "stale_command"))
            self.assertFalse(job.accept_message(old_generation, job.job_id, "stale_completion"))
            with open(path, encoding="utf-8") as handle:
                self.assertEqual(handle.read(), raw)
            self.assertEqual(job.cell("base_a-inner-0")["state"], "interrupted")
            with open(os.path.join(directory, "checkpoint.json"), "w", encoding="utf-8") as handle:
                handle.write("{")
            with self.assertRaises(CheckpointError):
                load_checkpoint(os.path.join(directory, "checkpoint.json"), geometry_hash())
        wrong = dict(document)
        wrong["geometry_hash"] = "0" * 64
        with tempfile.TemporaryDirectory() as directory:
            path = write_checkpoint(directory, wrong)
            with self.assertRaises(CheckpointError):
                load_checkpoint(path, geometry_hash())
        unknown = dict(document)
        unknown["schema_version"] = 99
        with tempfile.TemporaryDirectory() as directory:
            path = write_checkpoint(directory, unknown)
            with self.assertRaises(CheckpointError):
                load_checkpoint(path, document["geometry_hash"])
        self.assertTrue(json.dumps(document))

    def test_nav_reject_and_abort_are_not_resent(self):
        for status in ("reject", "abort", "timeout"):
            decision = apply_nav_result(1, status)
            self.assertFalse(decision["ok"])
            self.assertFalse(decision["resend"])
            self.assertEqual(decision["sends"], 1)
            self.assertEqual(decision["reason"], "navigation")
        again = apply_nav_result(1, "abort")
        self.assertEqual(again["sends"], 1)
        success = apply_nav_result(1, "succeeded")
        self.assertTrue(success["ok"])
        self.assertFalse(success["resend"])

    def test_nominal_alignment_margin_and_labelled_edge(self):
        pose_a, pose_b = _park_poses()
        points = reference_points()
        errors = injected_errors("AD")
        self.assertEqual(errors["base_a"], NOMINAL_ERROR_A)
        self.assertEqual(errors["base_b"], NOMINAL_ERROR_B)
        self.assertEqual(ALIGN_DISAGREEMENT_M, 0.0005)
        nominal = alignment_decision(
            _readings_at(pose_a, pose_b, error_a=errors["base_a"], error_b=errors["base_b"]),
            10.0,
            points,
        )
        self.assertTrue(nominal["ok"], nominal)
        self.assertAlmostEqual(nominal["disagreement_m"], 0.000196521, places=9)
        self.assertLess(nominal["disagreement_m"], 0.5 * ALIGN_DISAGREEMENT_M)
        # Labelled edge: the previous nominal injection. It is the geometry of
        # a 0.001 rad yaw at the seam points, about 14 µm under the budget.
        edge = alignment_decision(
            _readings_at(
                pose_a,
                pose_b,
                error_a=LEGACY_EDGE_ERROR_A,
                error_b=LEGACY_EDGE_ERROR_B,
            ),
            10.0,
            points,
        )
        self.assertTrue(edge["ok"], edge)
        self.assertAlmostEqual(edge["disagreement_m"], 0.000486194, places=9)
        self.assertGreater(edge["disagreement_m"], 0.00045)
        self.assertLess(edge["disagreement_m"], ALIGN_DISAGREEMENT_M)

    def test_alignment_injection_override_is_opt_in(self):
        # The override replaces the table for one call. Nominal yaw stays.
        chosen = injected_errors(
            "AD",
            override={
                "base_a": (0.0, 0.0, 0.0),
                "base_b": (0.0006, 0.0, 0.0),
                "pair": (0.0, 0.0, 0.0),
            },
        )
        self.assertEqual(chosen["base_b"], (0.0006, 0.0, 0.0))
        for check in ("AD", "AF", "AG"):
            self.assertEqual(injected_errors(check)["base_b"], NOMINAL_ERROR_B)
            self.assertEqual(injected_errors(check)["base_b"][2], 0.00025)
        self.assertEqual(injected_errors("AE")["base_b"], (0.003, 0.0, 0.0))
        pose_a, pose_b = _park_poses()
        points = reference_points()
        job = SharedJob("AI", COMMIT)
        self.assertEqual(job.errors["base_a"], (0.0, 0.0, 0.0))
        self.assertEqual(job.errors["base_b"], (0.0006, 0.0, 0.0))
        self.assertEqual(job.errors["pair"], (0.0, 0.0, 0.0))
        readings = _readings_at(
            pose_a,
            pose_b,
            error_a=job.errors["base_a"],
            error_b=job.errors["base_b"],
            error_pair=job.errors["pair"],
        )
        decision = alignment_decision(readings, 10.0, points)
        self.assertFalse(decision["ok"])
        self.assertEqual(decision["reason"], "inter_base_alignment")
        self.assertAlmostEqual(decision["disagreement_m"], 0.0006, places=9)
        self.assertGreater(decision["disagreement_m"], 0.0005)
        commands = job.begin_arms(readings, 10.0)
        self.assertEqual(commands, [])
        self.assertEqual(job.arm_commands, [])
        self.assertEqual(job.status, "refused")
        self.assertEqual(job.reason, "inter_base_alignment")

    def test_stop_checkpoint_does_not_release_while_in_band(self):
        pose_a, pose_b = _park_poses()
        job = SharedJob("AG", COMMIT)
        readings = _readings_at(pose_a, pose_b)
        self.assertEqual(job.request_lock("base_a", False, readings, 1.0), "granted")
        # dev-10: stop and checkpoint while the holder is still in the band.
        self.assertEqual(job.note_band_pose("base_a", 0.0, 2.0, 1.0), "holding")
        self.assertEqual(job.clear_lock_after_stop(), "base_a")
        self.assertEqual(job.lock.holder, "base_a")
        self.assertEqual(job.holder_at_stop, "base_a")
        self.assertFalse(any(event["event"] == "release" for event in job.lock.events))
        # A command is not a release.
        self.assertTrue(job.accept_message(job.generation, job.job_id, "stale_command"))
        self.assertEqual(job.lock.holder, "base_a")
        # A timer with no retreat start is not a release.
        self.assertEqual(job.note_band_pose("base_a", 0.0, 999.0, None), "holding")
        mapped = job.lock.holder
        job.lock.holder = "left"
        try:
            job.lock.observe(True, False)
        finally:
            job.lock.holder = mapped
        self.assertEqual(job.lock.violations, [])
        self.assertEqual(job.lock.holder, "base_a")

    def test_accept1_retreat_waits_for_band_exit_before_next_grant(self):
        pose_a, pose_b = _park_poses()
        job = SharedJob("AD", COMMIT)
        readings = _readings_at(pose_a, pose_b)
        self.assertEqual(job.request_lock("base_a", False, readings, 1.0), "granted")
        self.assertEqual(job.note_band_pose("base_a", -0.140, 2.0, 1.0), "released")
        self.assertEqual(job.request_lock("base_b", False, readings, 3.0), "granted")
        # accept-1: the retreat action ended at the measured nozzle, still in band.
        self.assertEqual(job.note_band_pose("base_b", 0.072417, 10.0, 3.0), "holding")
        self.assertEqual(job.lock.holder, "base_b")
        releases = [event for event in job.lock.events if event["event"] == "release"]
        self.assertEqual([event["arm"] for event in releases], ["base_a"])
        # The peer can already be outside. The next grant waits on the exit.
        self.assertEqual(job.request_lock("base_a", False, readings, 10.0), "refused")
        self.assertEqual(job.note_band_pose("base_b", 0.140, 12.0, 3.0), "released")
        self.assertIsNone(job.lock.holder)
        self.assertEqual(job.request_lock("base_a", False, readings, 12.0), "granted")

    def test_retreat_that_never_exits_fails_within_bound(self):
        pose_a, pose_b = _park_poses()
        job = SharedJob("AD", COMMIT)
        readings = _readings_at(pose_a, pose_b)
        self.assertEqual(job.request_lock("base_b", False, readings, 0.0), "granted")
        # Literal 20 s. A mutant that changes RETREAT_EXIT_S must fail here.
        self.assertEqual(
            job.note_band_pose("base_b", 0.072417, 20.0 - 1e-9, 0.0),
            "holding",
        )
        decision = job.note_band_pose("base_b", 0.072417, 20.0, 0.0)
        self.assertEqual(decision, "seam_lock_no_exit")
        self.assertEqual(job.lock.holder, "base_b")
        self.assertFalse(any(event["event"] == "release" for event in job.lock.events))
        kinds = [item["kind"] for item in job.events if item["kind"] == "seam_lock_no_exit"]
        self.assertEqual(kinds, ["seam_lock_no_exit"])
        # A second observation does not hang, does not release, and does not repeat.
        self.assertEqual(job.note_band_pose("base_b", 0.072417, 25.0, 0.0), "seam_lock_no_exit")
        self.assertEqual(job.lock.holder, "base_b")
        kinds = [item["kind"] for item in job.events if item["kind"] == "seam_lock_no_exit"]
        self.assertEqual(kinds, ["seam_lock_no_exit"])

    def test_dropout_while_holding_records_lock_and_stops(self):
        pose_a, pose_b = _park_poses()
        job = SharedJob("AG", COMMIT)
        readings = _readings_at(pose_a, pose_b)
        job.printing = True
        self.assertEqual(job.request_lock("base_a", False, readings, 1.0), "granted")
        job.mark_completed("base_a-outer")
        job.mark_completed("base_b-outer")
        job.mark_active("base_a", "base_a-inner-0")
        before = list(job.arm_commands)
        decision = job.note_dropout("base_b")
        self.assertEqual(decision["reason"], "peer_dropout")
        self.assertEqual(decision["status"], "interrupted")
        self.assertFalse(decision["move_bases"])
        self.assertFalse(decision["reassign"])
        self.assertFalse(decision["complete_part"])
        self.assertTrue(decision["resumable"])
        self.assertEqual(job.lock.holder, "base_a")
        self.assertEqual(job.holder_at_stop, "base_a")
        self.assertEqual(job.status, "interrupted")
        self.assertTrue(job.resumable)
        self.assertFalse(job.job_pass)
        self.assertFalse(job.printing)
        self.assertEqual(job.arm_commands, before)
        self.assertFalse(any(event["event"] == "release" for event in job.lock.events))
        self.assertEqual(job.cell("base_a-inner-0")["state"], "interrupted")
        document = job.snapshot(
            {"base_a": pose_a, "base_b": pose_b},
            {"base_a": PRINT_SEED, "base_b": PRINT_SEED},
            {"base_a": (0.0, 0.0, 0.01), "base_b": (0.2, 0.0, 0.01)},
            {"injection": 20.0, "last_heartbeat": 20.2, "detection": 21.0, "stop": 21.4},
        )
        self.assertEqual(document["lock_holder_at_stop"], "base_a")
        self.assertEqual(document["seam_lock_history"][0]["event"], "grant")
        self.assertEqual(document["seam_lock_history"][0]["arm"], "base_a")
        self.assertTrue(all(item["event"] != "release" for item in document["seam_lock_history"]))

    def test_finish_pose_between_samples_is_the_scored_endpoint(self):
        # dev-13: the last 0.05 s sample of base_a-inner-0 sat 0.770 mm short
        # of the joint. The tip hold accepts a pose inside 0.5 mm of the end.
        # That pose can also sit inside 0.5 mm of the short sample. The seam
        # budget stays 1 mm, so the scored endpoint has to be the finish pose.
        nominal = [-0.006, -0.01, 0.011631130004777002]
        other_nominal = [0.006, 0.01, 0.011631130004777002]
        cells = [
            {"id": "base_a-inner-2", "owner": "base_a", "end": other_nominal},
            {"id": "base_b-inner-0", "owner": "base_b", "end": other_nominal},
            {"id": "base_b-inner-2", "owner": "base_b", "end": nominal},
            {"id": "base_a-inner-0", "owner": "base_a", "end": nominal},
        ]
        short = [-0.00676975668211429, -0.009992319014383827, 0.011668676772648288]
        # Inside the 0.5 mm tip-hold ball and inside 0.5 mm of the short sample.
        arrival = [-0.00645, -0.009992319014383827, 0.011668676772648288]
        peer = [-0.005674173711548141, -0.009802812281638967, 0.011658765125391345]
        deposits = {
            "base_a-inner-2": [other_nominal],
            "base_b-inner-0": [other_nominal],
            "base_b-inner-2": [peer],
            "base_a-inner-0": [short],
        }
        self.assertLess(dist3(short, arrival), 0.0005)
        self.assertLess(dist3(arrival, nominal), 0.0005)
        before = joint_metrics(cells, deposits)[1]
        self.assertGreater(before["gap_m"], 0.001)
        self.assertFalse(before["pass"])
        record_cell_endpoint(deposits["base_a-inner-0"], arrival)
        after = joint_metrics(cells, deposits)[1]
        self.assertEqual(after["cell_ids"], ["base_b-inner-2", "base_a-inner-0"])
        self.assertLessEqual(after["gap_m"], 0.001)
        self.assertTrue(after["pass"], after)
        record_cell_endpoint(deposits["base_a-inner-0"], arrival)
        record_cell_endpoint(deposits["base_a-inner-0"], None)
        self.assertEqual(len(deposits["base_a-inner-0"]), 2)


if __name__ == "__main__":
    unittest.main()

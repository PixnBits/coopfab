# SPDX-License-Identifier: Apache-2.0
"""Geometry checks for the mobile floor path. No Gazebo and no rclpy."""

import unittest

from coopfab_twoarm_check.floor_geom import (
    BASE_MODEL,
    LOC_XY_TOLERANCE_M,
    NO_MOTION_JOINT_SPAN_RAD,
    PRINT_SEED,
    STATION_COUNT,
    X_BIAS_M,
    base_command_policy,
    build_floor_job,
    dist3,
    fk_nozzle,
    localization_ok,
    marker_reading,
    planar_error,
    chassis_pose,
    seam_offset,
    static_reach_m,
    walk_line,
    world_to_arm,
)


class FloorPathTests(unittest.TestCase):
    def test_path_is_longer_than_one_stance(self):
        job = build_floor_job()
        reach = job["static_reach_m"]
        self.assertGreater(reach, 0.20)
        self.assertGreaterEqual(len(job["stations"]), 3)
        self.assertEqual(len(job["stations"]), STATION_COUNT)
        self.assertGreaterEqual(job["path_length_m"], 2.0 * reach)
        self.assertLess(job["segment_m"], reach)
        self.assertGreater(job["overlap_m"], 0.0)
        self.assertEqual(job["base_model"], BASE_MODEL)
        self.assertEqual(job["budgets_label"], "sim-derived")
        self.assertIn("placeholder", job["base_model_note"].lower())
        self.assertEqual(job["datum_kind"], "simulated_floor_marker")

    def test_each_segment_starts_on_the_seed(self):
        job = build_floor_job()
        tip = fk_nozzle(PRINT_SEED)
        for station in job["stations"]:
            arm_start = world_to_arm(station["pose"], station["world_start"])
            self.assertLess(dist3(arm_start, tip), 1e-6)
            self.assertAlmostEqual(
                station["world_end"][0] - station["world_start"][0],
                job["segment_m"],
                places=6,
            )

    def test_reach_matches_the_job(self):
        self.assertAlmostEqual(static_reach_m(), build_floor_job()["static_reach_m"], places=6)

    def test_marker_bias_is_above_the_localization_gate(self):
        base = (0.2, -0.01, 0.05)
        marker = (0.2, -0.01, 0.05)
        same = marker_reading(base, marker, 0.0)
        xy, yaw = planar_error(same, base)
        self.assertLess(xy, 1e-9)
        self.assertLess(yaw, 1e-9)
        self.assertTrue(localization_ok(xy, yaw))
        shifted = marker_reading(base, marker, X_BIAS_M)
        xy, yaw = planar_error(shifted, base)
        self.assertGreater(xy, LOC_XY_TOLERANCE_M)
        self.assertFalse(localization_ok(xy, yaw))
        self.assertGreater(X_BIAS_M, LOC_XY_TOLERANCE_M)

    def test_named_model_pose_is_not_the_local_link_frame(self):
        # Link poses in pose/info are parent-relative. base_link at the
        # local origin plus the two wheels is not the world chassis.
        poses = [
            ("ground", 0.0, 0.0, 0.0, 0.0),
            ("base_link", 0.0, 0.0, 0.0, 0.0),
            ("drive_left_wheel_link", 0.0, 0.12, 0.0, 0.0),
            ("drive_right_wheel_link", 0.0, -0.12, 0.0, 0.0),
            ("mobile_so101", -0.75, 0.01, 0.05, 0.02),
        ]
        chosen = chassis_pose(poses)
        self.assertEqual(chosen[0], -0.75)
        self.assertEqual(chosen[2], 0.05)
        self.assertIsNone(chassis_pose(poses[:4]))

    def test_base_command_policy(self):
        self.assertEqual(base_command_policy("printing"), "refuse")
        self.assertEqual(base_command_policy("navigating"), "forward")
        self.assertEqual(base_command_policy("approach"), "hold")
        self.assertEqual(base_command_policy("lift"), "hold")

    def test_seam_offset_on_a_shared_overlap(self):
        first = [(0.0, 0.0, 0.01), (0.30, 0.0, 0.01)]
        second = [(0.20, 0.0, 0.01), (0.50, 0.0, 0.01)]
        self.assertAlmostEqual(seam_offset(first, second, (0.20, 0.0, 0.01), (0.30, 0.0, 0.01)), 0.0)
        shifted = [(0.20, 0.004, 0.01), (0.50, 0.004, 0.01)]
        self.assertAlmostEqual(
            seam_offset(first, shifted, (0.20, 0.0, 0.01), (0.30, 0.0, 0.01)),
            0.004,
            places=6,
        )

    def test_no_motion_gate_matches_the_other_checks(self):
        self.assertEqual(NO_MOTION_JOINT_SPAN_RAD, 0.01)

    def test_nav_goal_disk_stays_inside_the_seed_approach(self):
        # nav2_floor.yaml xy_goal_tolerance is 0.02 m. A stop on the far
        # side of that disk must still walk onto the segment. The 0.04 m
        # overshoot that failed check Y does not.
        job = build_floor_job()
        station = job["stations"][0]
        tip = fk_nozzle(PRINT_SEED)
        pose = station["pose"]

        def remain(dx):
            base = (pose[0] + dx, pose[1], pose[2])
            arm_start = world_to_arm(base, station["world_start"])
            _samples, achieved = walk_line(PRINT_SEED, tip, arm_start)
            return dist3(achieved, arm_start)

        self.assertLess(remain(0.02), 0.008)
        self.assertGreater(remain(0.04), 0.008)

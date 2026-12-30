# SPDX-License-Identifier: Apache-2.0
"""Approach goal: the arm is commanded to the seed, not to the planner box."""

import unittest

from coopfab_twoarm_check.toolpath import (
    APPROACH_GOAL_TAIL_S,
    ARRIVE_JOINT_TOL_RAD,
    g_wait_outcome,
    with_exact_joint_goal,
)

# Pinned-macro FK of the first in-band grid seed
# (±0.8, -1.4, 0.91, 0.87, 0.0) is z = 0.1612 m. |dz/dq| on lift, elbow,
# and wrist flex sums to 0.5895 m/rad, so a ±0.02 rad box reaches z ≈ 0.149.
SEED_Z_M = 0.1612
FLOOR_Z_M = 0.16
Z_SENSITIVITY_M_PER_RAD = 0.1646 + 0.2707 + 0.1542
PLANNER_BOX_RAD = 0.02


class ApproachGoalTest(unittest.TestCase):
    def test_last_point_is_the_seed_not_the_planner_box(self):
        planned = [
            ((0.0, 0.0, 0.0, 0.0, 0.0), 0.0),
            ((0.82, -1.38, 0.93, 0.89, 0.02), 1.5),
        ]
        goal = (0.8, -1.4, 0.91, 0.87, 0.0)
        points = with_exact_joint_goal(planned, goal)
        self.assertEqual(points[-1][0], goal)
        self.assertEqual(points[-1][1], planned[-1][1] + APPROACH_GOAL_TAIL_S)
        self.assertEqual(points[0], planned[0])

    def test_exact_plan_is_not_extended(self):
        goal = (0.8, -1.4, 0.91, 0.87, 0.0)
        planned = [((0.0, 0.0, 0.0, 0.0, 0.0), 0.0), (goal, 1.5)]
        self.assertEqual(with_exact_joint_goal(planned, goal), planned)

    def test_arrival_tolerance_keeps_the_low_seed_above_the_floor(self):
        margin = SEED_Z_M - FLOOR_Z_M
        self.assertGreater(PLANNER_BOX_RAD * Z_SENSITIVITY_M_PER_RAD, margin)
        self.assertLess(ARRIVE_JOINT_TOL_RAD * Z_SENSITIVITY_M_PER_RAD, margin)


class PrintHeadDeathTest(unittest.TestCase):
    def test_dead_print_head_is_not_a_timeout(self):
        self.assertEqual(g_wait_outcome(["moving left to toolpath start"], True), "dead")

    def test_g_done_wins_over_a_later_exit(self):
        self.assertEqual(g_wait_outcome(["G done peak_m=0.001"], True), "done")

    def test_still_running_keeps_waiting(self):
        self.assertEqual(g_wait_outcome(["trace_begin side=left"], False), "wait")

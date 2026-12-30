# SPDX-License-Identifier: Apache-2.0
"""Retry decisions for a dropped controller_manager reply."""

import unittest

from coopfab_twoarm_check.retry_spawner import (
    ResumeError,
    controller_manager_name,
    is_dropped_reply,
    parse_controller_states,
    resume_commands,
    retry_plan,
    split_spawn_args,
)

SPAWNER = "/opt/ros/jazzy/lib/controller_manager/spawner"
FLAGS = [
    "--controller-manager",
    "/controller_manager",
    "--controller-manager-timeout",
    "180",
    "--param-file",
    "/tmp/controllers.yaml",
]
NAMES = [
    "left_joint_trajectory_controller",
    "right_joint_trajectory_controller",
    "left_gripper_controller",
    "right_gripper_controller",
]


class RetrySpawnerTest(unittest.TestCase):
    def test_dropped_reply_is_the_missing_result(self):
        text = (
            "Failed getting a result from calling "
            "/controller_manager/list_controllers in 10.0. (Attempt 3 of 3.)\n"
            "RuntimeError: Could not successfully call service "
            "/controller_manager/list_controllers after 3 attempts.\n"
        )
        self.assertTrue(is_dropped_reply(text))

    def test_other_failures_are_not_retried(self):
        samples = [
            "Failed loading controller left_joint_trajectory_controller",
            "Failed to configure controller",
            "Failed to activate controller : left_joint_trajectory_controller",
            "Could not contact service /controller_manager/list_controllers",
            "Failed to acquire lock after multiple attempts.",
            "",
        ]
        for sample in samples:
            self.assertFalse(is_dropped_reply(sample), sample)

    def test_split_keeps_the_option_tail(self):
        names, flags = split_spawn_args([*NAMES, *FLAGS])
        self.assertEqual(names, NAMES)
        self.assertEqual(flags, FLAGS)
        self.assertEqual(controller_manager_name(flags), "/controller_manager")

    def test_plan_skips_steps_that_already_took_effect(self):
        states = {
            "left_joint_trajectory_controller": "active",
            "right_joint_trajectory_controller": "inactive",
            "left_gripper_controller": "unconfigured",
        }
        spawn, activate = retry_plan(NAMES, states)
        self.assertEqual(
            spawn,
            ["left_gripper_controller", "right_gripper_controller"],
        )
        self.assertEqual(activate, ["right_joint_trajectory_controller"])
        commands = resume_commands(SPAWNER, NAMES, FLAGS, states)
        self.assertEqual(commands[0][0], SPAWNER)
        self.assertEqual(commands[0][1:3], spawn)
        self.assertEqual(commands[0][3:], FLAGS)
        joined = " ".join(commands[0])
        self.assertNotIn("left_joint_trajectory_controller", joined)
        self.assertNotIn("right_joint_trajectory_controller", joined)
        self.assertEqual(
            commands[1],
            [
                "ros2",
                "control",
                "set_controller_state",
                "right_joint_trajectory_controller",
                "active",
                "--controller-manager",
                "/controller_manager",
            ],
        )

    def test_all_active_needs_no_command(self):
        states = {name: "active" for name in NAMES}
        self.assertEqual(resume_commands(SPAWNER, NAMES, FLAGS, states), [])

    def test_list_text_parses_colored_rows_and_an_empty_manager(self):
        text = (
            "\x1b[92mleft_joint_trajectory_controller\x1b[0m "
            "joint_trajectory_controller/JointTrajectoryController  "
            "\x1b[92mactive\x1b[0m\n"
            "\x1b[96mright_gripper_controller\x1b[0m "
            "position_controllers/JointGroupPositionController  "
            "\x1b[96minactive\x1b[0m\n"
        )
        self.assertEqual(
            parse_controller_states(text),
            {
                "left_joint_trajectory_controller": "active",
                "right_gripper_controller": "inactive",
            },
        )
        self.assertEqual(
            parse_controller_states("No controllers are currently loaded!\n"),
            {},
        )

    def test_unknown_state_is_not_resumed(self):
        with self.assertRaises(ResumeError):
            retry_plan(["left_joint_state_broadcaster"], {"left_joint_state_broadcaster": "finalized"})


if __name__ == "__main__":
    unittest.main()

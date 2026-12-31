# SPDX-License-Identifier: Apache-2.0
"""Bag-wait helper. No Gazebo and no rclpy."""

import unittest

from coopfab_twoarm_check.bag_wait import (
    BagWaitError,
    closed_mcap_segments,
    topics_awaiting_message,
    wait_for_joint_arms,
    wait_for_messages,
    wait_for_subscriptions,
)


def _clock(timeout_s):
    state = {"t": 0.0}

    def now():
        return state["t"]

    def sleep(dt):
        state["t"] += dt

    return now, sleep


class BagWaitTests(unittest.TestCase):
    def test_missing_topic_times_out_naming_the_topic(self):
        now, sleep = _clock(1.0)
        log = (
            "Subscribed to topic '/joint_states'\n"
            "Subscribed to topic '/clock'\n"
        )
        with self.assertRaises(BagWaitError) as caught:
            wait_for_subscriptions(
                ("/joint_states", "/clock", "/coopfab/print_status"),
                lambda: log,
                now=now,
                sleep=sleep,
                poll_exited=lambda: False,
                timeout_s=1.0,
            )
        message = str(caught.exception)
        self.assertEqual(caught.exception.reason, "subscribe")
        self.assertEqual(caught.exception.missing, ("/coopfab/print_status",))
        self.assertIn("did not subscribe to /coopfab/print_status", message)
        self.assertNotIn("did not subscribe to /joint_states", message)
        self.assertNotIn("did not subscribe to /clock", message)

    def test_expected_silent_topic_does_not_block_stop(self):
        now, sleep = _clock(1.0)
        waiting = topics_awaiting_message(
            {"/joint_states": 4, "/coopfab/functional_test": 0},
            ("/joint_states", "/coopfab/functional_test"),
            expected_silent=("/coopfab/functional_test",),
        )
        self.assertEqual(waiting, [])
        with self.assertRaises(BagWaitError) as caught:
            wait_for_messages(
                ("/joint_states", "/coopfab/print_status"),
                lambda: {"/joint_states": 2},
                now=now,
                sleep=sleep,
                poll_exited=lambda: False,
                timeout_s=0.5,
            )
        self.assertEqual(caught.exception.reason, "message")
        self.assertIn("no message on /coopfab/print_status", str(caught.exception))
        self.assertNotIn("/joint_states", caught.exception.missing)
        now, sleep = _clock(1.0)
        wait_for_messages(
            ("/joint_states", "/coopfab/functional_test"),
            lambda: {"/joint_states": 2, "/coopfab/functional_test": 0},
            now=now,
            sleep=sleep,
            poll_exited=lambda: False,
            timeout_s=0.5,
            expected_silent=("/coopfab/functional_test",),
        )

    def test_left_only_joint_samples_time_out_naming_the_arm(self):
        now, sleep = _clock(1.0)
        with self.assertRaises(BagWaitError) as caught:
            wait_for_joint_arms(
                lambda: (
                    "left_shoulder_pan_joint",
                    "left_elbow_flex_joint",
                    "left_wrist_roll_joint",
                ),
                now=now,
                sleep=sleep,
                poll_exited=lambda: False,
                timeout_s=0.5,
            )
        message = str(caught.exception)
        self.assertEqual(caught.exception.reason, "message")
        self.assertEqual(caught.exception.missing, ("/joint_states (right arm)",))
        self.assertIn("no message on /joint_states (right arm)", message)
        self.assertNotIn("left arm", message)

    def test_follow_up_directory_names_the_split_files(self):
        names = [f"follow_up_bag_{index}.mcap" for index in range(3)]
        names.append("bag_0.mcap")
        closed = closed_mcap_segments("/tmp/run/follow_up_bag", names)
        self.assertEqual(
            closed,
            ["follow_up_bag_0.mcap", "follow_up_bag_1.mcap"],
        )
        self.assertEqual(closed_mcap_segments("/tmp/run/bag", ["bag_0.mcap"]), [])
        self.assertEqual(
            closed_mcap_segments("/tmp/run/bag", ["bag_0.mcap", "bag_1.mcap"]),
            ["bag_0.mcap"],
        )

    def test_both_arm_names_end_the_joint_wait(self):
        now, sleep = _clock(1.0)
        seen = wait_for_joint_arms(
            lambda: ("left_shoulder_pan_joint", "right_shoulder_pan_joint"),
            now=now,
            sleep=sleep,
            poll_exited=lambda: False,
            timeout_s=0.5,
        )
        self.assertIn("left_shoulder_pan_joint", seen)
        self.assertIn("right_shoulder_pan_joint", seen)


if __name__ == "__main__":
    unittest.main()

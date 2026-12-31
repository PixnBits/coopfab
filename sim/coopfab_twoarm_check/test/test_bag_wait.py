# SPDX-License-Identifier: Apache-2.0
"""Bag-wait helper. No Gazebo and no rclpy."""

import unittest

from coopfab_twoarm_check.bag_wait import (
    BagWaitError,
    EchoWatch,
    closed_mcap_segments,
    footered_segment_names,
    require_recorded_messages,
    run_retrying,
    sum_topic_counts,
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

    def test_unknown_type_echo_is_retried(self):
        unknown = (
            "WARNING: topic [/coopfab/watchdog] does not appear to be published yet\n"
            "Could not determine the type for the passed topic\n"
        )
        watch = EchoWatch()
        self.assertEqual(watch.observe(1, unknown, 0.0), "restart")
        self.assertEqual(watch.seen, 0)
        self.assertEqual(watch.restarts, 1)
        self.assertEqual(watch.observe(1, unknown, 0.0), "wait")
        self.assertEqual(watch.restarts, 1)
        self.assertEqual(watch.observe(1, unknown, watch.not_before), "restart")
        self.assertEqual(watch.observe(0, "data: OK\n", watch.not_before), "seen")
        self.assertEqual(watch.seen, 1)
        stuck = EchoWatch()
        self.assertEqual(stuck.observe(1, "usage: ros2 topic echo", 0.0), "failed")
        self.assertEqual(stuck.restarts, 0)
        calls = {"n": 0}

        def run():
            calls["n"] += 1
            if calls["n"] < 3:
                return (1, unknown)
            return (0, "Topic: /coopfab/watchdog")

        slept = []
        result = run_retrying(run, slept.append, attempts=5)
        self.assertEqual(result[0], 0)
        self.assertEqual(calls["n"], 3)
        self.assertEqual(slept, [0.2, 0.4])

    def test_closed_segment_counts_name_a_missing_topic(self):
        self.assertEqual(
            footered_segment_names("/tmp/run/bag", ["bag_0.mcap"], lambda _name: True),
            ["bag_0.mcap"],
        )
        self.assertEqual(
            closed_mcap_segments("/tmp/run/bag", ["bag_0.mcap"]),
            [],
        )
        closed = footered_segment_names(
            "/tmp/run/follow_up_bag",
            ["follow_up_bag_0.mcap", "follow_up_bag_1.mcap", "bag_0.mcap"],
            lambda name: name != "follow_up_bag_1.mcap",
        )
        self.assertEqual(closed, ["follow_up_bag_0.mcap"])
        pieces = {
            "follow_up_bag_0.mcap": {"/joint_states": 10, "/clock": 4},
            "follow_up_bag_1.mcap": {"/coopfab/watchdog": 595, "/joint_states": 2},
        }
        both = footered_segment_names(
            "/tmp/run/follow_up_bag",
            list(pieces),
            lambda _name: True,
        )
        counts = sum_topic_counts(pieces[name] for name in both)
        self.assertEqual(counts["/coopfab/watchdog"], 595)
        self.assertEqual(counts["/joint_states"], 12)
        with self.assertRaises(BagWaitError) as caught:
            require_recorded_messages(
                counts,
                ("/joint_states", "/coopfab/watchdog", "/coopfab/deposited_path"),
            )
        self.assertEqual(caught.exception.reason, "closed")
        self.assertEqual(caught.exception.missing, ("/coopfab/deposited_path",))
        self.assertIn(
            "closed bag has no message on /coopfab/deposited_path",
            str(caught.exception),
        )
        self.assertNotIn("/joint_states", caught.exception.missing)
        self.assertNotIn("/coopfab/watchdog", caught.exception.missing)


if __name__ == "__main__":
    unittest.main()

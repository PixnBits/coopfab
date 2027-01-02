# SPDX-License-Identifier: Apache-2.0
"""Launch test for checks AD, AE, AI, AF, and AG. One shared-part bring-up.

AD drives both bases and prints the part. AE, AI, AF, and AG reuse the
parked poses. AI refuses a 0.6 mm alignment injection before any arm
goal. The test injects the base-motion command and the dropout. It does
not print the part itself.
"""

import json
import os
import time
import unittest
from collections import deque

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from coopfab_twoarm_check.fleet_budget import BASE_SEPARATION_M
from coopfab_twoarm_check.fleet_geom import arm_joint_names
from coopfab_twoarm_check.floor_geom import NO_MOTION_JOINT_SPAN_RAD, SEAM_TOLERANCE_M
from coopfab_twoarm_check.shared_part import (
    ALIGN_DISAGREEMENT_M,
    COVERAGE_MIN,
    FORWARDED_MAG_M_S,
    JOINT_NOMINAL_M,
    MIN_DRIVE_M,
    STOP_TRAVEL_M,
    TRACK_PEAK_BUDGET_M,
    TRACK_RMS_BUDGET_M,
)

REPO = os.environ.get("COOPFAB_ROOT", "/ws/src/coopfab")
READY_TIMEOUT_S = 180.0
CHECK_TIMEOUT_S = 420.0

JOINT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=50,
)
STATUS_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=100,
)


def _stamp_sec(msg):
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


def _fields(line):
    parsed = {}
    for token in line.split():
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        parsed[key] = value
    return parsed


def _span_window(samples, names, t0, t1):
    base = None
    span = 0.0
    count = 0
    for stamp, positions in samples:
        if stamp < t0 or stamp > t1:
            continue
        if any(name not in positions for name in names):
            continue
        count += 1
        if base is None:
            base = positions
            continue
        span = max(span, max(abs(positions[name] - base[name]) for name in names))
    if count < 2:
        return None, count
    return span, count


def _bag_span(bag_dir, topic, names, t0, t1):
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"),
        rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    samples = []
    while reader.has_next():
        seen, data, _stamp = reader.read_next()
        if seen != topic:
            continue
        if not isinstance(data, (bytes, bytearray)):
            data = bytes(data)
        msg = deserialize_message(data, JointState)
        positions = {}
        for index, name in enumerate(msg.name):
            if name in names and index < len(msg.position):
                positions[name] = float(msg.position[index])
        samples.append((_stamp_sec(msg), positions))
    return _span_window(samples, names, t0, t1)


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    launch_path = os.path.join(share, "launch", "headless_shared_part.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_path)),
            ReadyToTest(),
        ]
    )


class TestSharedPartChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            rclpy.init()
        except RuntimeError:
            pass
        cls.node = rclpy.create_node("coopfab_shared_gz_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

    @classmethod
    def tearDownClass(cls):
        try:
            cls.executor.shutdown(timeout_sec=0.0)
        except Exception as exc:
            print(f"shared test executor shutdown failed: {exc}", flush=True)
        cls.node.destroy_node()

    def setUp(self):
        self.node = type(self).node
        self._executor = type(self).executor
        self._status = []
        self._joints = {"base_a": deque(maxlen=40000), "base_b": deque(maxlen=40000)}
        self.node.create_subscription(String, "/coopfab/shared_status", self._on_status, STATUS_QOS)
        for name in ("base_a", "base_b"):
            self.node.create_subscription(
                JointState,
                f"/{name}/joint_states",
                lambda msg, robot=name: self._on_joints(robot, msg),
                JOINT_QOS,
            )
        self._command = self.node.create_publisher(String, "/coopfab/shared_command", STATUS_QOS)
        self._inject = self.node.create_publisher(String, "/coopfab/shared_inject", STATUS_QOS)
        self._twist = self.node.create_publisher(Twist, "/base_b/cmd_vel_nav", 10)
        self._failsafe = self.node.create_publisher(String, "/base_b/coopfab/failsafe", 10)

    def _on_status(self, msg):
        self._status.append(msg.data)
        print(f"shared_status {msg.data}", flush=True)

    def _on_joints(self, robot, msg):
        names = arm_joint_names(f"{robot}_left_")
        positions = {}
        for index, name in enumerate(msg.name):
            if name in names and index < len(msg.position):
                positions[name] = float(msg.position[index])
        self._joints[robot].append((_stamp_sec(msg), positions))

    def _spin_until(self, predicate, timeout, detail):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.1)
            if predicate():
                return
        self.fail(detail + "\n" + "\n".join(self._status[-40:]))

    def _send(self, kind):
        message = String()
        message.data = kind
        for _ in range(3):
            self._command.publish(message)
            self._executor.spin_once(timeout_sec=0.05)

    def _done(self, kind):
        for line in self._status:
            if line.startswith(f"{kind} done"):
                return line
        return None

    def _load(self, kind):
        path = os.path.join(REPO, "artifacts", "shared_part", kind, "report.json")
        with open(path, encoding="utf-8") as handle:
            return json.load(handle)

    def _publish_twist(self):
        message = Twist()
        message.linear.x = 0.3
        self._twist.publish(message)

    def _publish_failsafe(self):
        message = String()
        message.data = "stop"
        self._failsafe.publish(message)

    def _publish_stale(self, op, generation, job_id):
        message = String()
        message.data = json.dumps({"op": op, "generation": generation, "job_id": job_id})
        self._inject.publish(message)

    def _assert_span(self, kind, t0, t1):
        bag = os.path.join(REPO, "artifacts", "shared_part", kind, "bag")
        for robot in ("base_a", "base_b"):
            names = arm_joint_names(f"{robot}_left_")
            span, count = _span_window(self._joints[robot], names, t0, t1)
            self.assertIsNotNone(span, f"{kind} {robot} live span missing count={count}")
            self.assertGreaterEqual(count, 2, f"{kind} {robot} live samples")
            self.assertLessEqual(span, NO_MOTION_JOINT_SPAN_RAD, f"{kind} {robot} live span {span}")
            bag_span, bag_count = _bag_span(bag, f"/{robot}/joint_states", names, t0, t1)
            self.assertIsNotNone(bag_span, f"{kind} {robot} bag span missing count={bag_count}")
            self.assertGreaterEqual(bag_count, 2, f"{kind} {robot} bag samples")
            self.assertLessEqual(bag_span, NO_MOTION_JOINT_SPAN_RAD, f"{kind} {robot} bag span {bag_span}")

    def _assert_common(self, report):
        self.assertTrue(report.get("bag_closed"), report.get("bag_error"))
        self.assertGreaterEqual(report["min_base_separation_m"], BASE_SEPARATION_M)
        self.assertGreater(report["min_nozzle_separation_m"], 0.10)
        self.assertGreaterEqual(report["min_arm_clearance_m"], 0.10)
        self.assertEqual(report["collisions"], 0)
        self.assertEqual(report["zone_violations"], 0)
        self.assertEqual(report["fallback_stops"], 0)
        self.assertEqual(report["lock_violations"], [])
        self.assertGreaterEqual(len(report["seam"]["citation"]), 10)
        self.assertEqual(report["seam"]["parity"], "not_claimed")

    def test_checks_ad_ae_ai_af_ag(self):
        self._spin_until(
            lambda: any(line == "shared ready" for line in self._status),
            READY_TIMEOUT_S,
            "shared part was not ready within 180 s",
        )
        self._send("AD")
        self._spin_until(lambda: self._done("AD"), CHECK_TIMEOUT_S, "check AD did not finish")
        self._assert_ad(self._load("AD"))

        self._send("AE")
        refused_command = {"sent": False}

        def _ae():
            if self._done("AE"):
                return True
            if refused_command["sent"]:
                return False
            start = None
            held = False
            for line in self._status:
                if line.startswith("AE start "):
                    start = line
                if line.startswith("AE refused") and "t0=" in line:
                    held = True
            if start is None or not held:
                return False
            fields = _fields(start)
            self._publish_stale("stale_command", int(fields["generation"]), fields["job"])
            refused_command["sent"] = True
            return False

        self._spin_until(_ae, CHECK_TIMEOUT_S, "check AE did not finish")
        self.assertTrue(refused_command["sent"], "AE refusal was not followed by a job command")
        self._assert_ae(self._load("AE"), self._done("AE"))

        self._send("AI")
        self._spin_until(lambda: self._done("AI"), CHECK_TIMEOUT_S, "check AI did not finish")
        self._assert_ai(self._load("AI"), self._done("AI"))

        self._send("AF")
        twisted = {"done": False}

        def _twist_or_done():
            if self._done("AF"):
                return True
            if any(line.startswith("AF both_extruding") for line in self._status):
                self._publish_twist()
                twisted["done"] = True
            return False

        self._spin_until(_twist_or_done, CHECK_TIMEOUT_S, "check AF did not finish")
        self.assertTrue(twisted["done"], "AF both_extruding was not announced")
        self._assert_af(self._load("AF"))
        self._spin_until(
            lambda: any(line.startswith("setup transition=print_seed done") for line in self._status),
            90.0,
            "print-seed setup transition did not finish",
        )

        self._send("AG")
        stale = {"sent": False}

        def _ag():
            if self._done("AG"):
                return True
            if any(line.startswith("AG inner_ready") for line in self._status) and not any(
                line.startswith("AG detected") for line in self._status
            ):
                self._publish_failsafe()
            if not stale["sent"]:
                for line in self._status:
                    if line.startswith("AG checkpoint"):
                        fields = _fields(line)
                        generation = int(fields["old"])
                        job_id = fields["job"]
                        self._publish_stale("stale_command", generation, job_id)
                        self._publish_stale("stale_completion", generation, job_id)
                        stale["sent"] = True
                        break
            return False

        self._spin_until(_ag, CHECK_TIMEOUT_S, "check AG did not finish")
        self.assertTrue(stale["sent"], "AG checkpoint was not announced")
        self._assert_ag(self._load("AG"), self._done("AG"))

    def _assert_ad(self, report):
        self._assert_common(report)
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertTrue(report["job_pass"])
        self.assertEqual(report["status"], "completed")
        self.assertEqual(report["part_id"], "shared-part")
        cells = report["cells"]
        self.assertEqual(len(cells), 8)
        self.assertTrue(all(cell["state"] == "completed" for cell in cells))
        self.assertEqual({cell["owner"] for cell in cells}, {"base_a", "base_b"})
        owners = {}
        for cell in cells:
            owners.setdefault(cell["owner"], set()).add(cell["id"])
        self.assertEqual(len(owners["base_a"]), 4)
        self.assertEqual(len(owners["base_b"]), 4)
        for cell in cells:
            self.assertTrue(cell["track_pass"], cell)
            self.assertLessEqual(cell["track_peak_m"], TRACK_PEAK_BUDGET_M)
            self.assertLessEqual(cell["track_rms_m"], TRACK_RMS_BUDGET_M)
            self.assertGreaterEqual(cell["coverage"], COVERAGE_MIN)
        self.assertLessEqual(report["alignment"]["disagreement_m"], ALIGN_DISAGREEMENT_M)
        self.assertLessEqual(report["truth_alignment"]["disagreement_m"], ALIGN_DISAGREEMENT_M)
        self.assertGreaterEqual(report["simultaneous_extrude_s"], 0.5)
        self.assertGreaterEqual(report["lock_grants"], 2)
        self.assertEqual(report["lock_grants"], report["lock_releases"])
        for name in ("base_a", "base_b"):
            self.assertGreaterEqual(report["driven_m"][name], MIN_DRIVE_M)
        self.assertEqual(len(report["joints"]), 2)
        for joint in report["joints"]:
            self.assertTrue(joint["pass"], joint)
            self.assertLessEqual(joint["gap_m"], SEAM_TOLERANCE_M)
            self.assertLessEqual(joint["left_to_nominal_m"], JOINT_NOMINAL_M)
            self.assertLessEqual(joint["right_to_nominal_m"], JOINT_NOMINAL_M)
        ys = {tooth["owner"]: tooth["mean_y_m"] for tooth in report["teeth"]}
        self.assertGreater(ys["base_a"], 0.0)
        self.assertLess(ys["base_b"], 0.0)
        for tooth in report["teeth"]:
            self.assertGreater(tooth["crossing_m"], 0.0)
        for name, xy in report["still_peak_xy_m"].items():
            self.assertLessEqual(xy, 0.005, name)
            self.assertLessEqual(report["still_peak_yaw_rad"][name], 0.02, name)

    def _assert_ae(self, report, line):
        self._assert_common(report)
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertFalse(report["job_pass"])
        self.assertEqual(report["status"], "refused")
        self.assertEqual(report["reason"], "inter_base_alignment")
        self.assertAlmostEqual(report["alignment"]["disagreement_m"], 0.003, delta=0.0001)
        self.assertEqual(report["arm_goals"], 0)
        self.assertEqual(report["arm_commands"], [])
        for cell in report["cells"]:
            self.assertEqual(cell["state"], "pending")
            self.assertEqual(cell["coverage_samples"], 0)
        fields = _fields(line)
        t0 = float(fields["t0"])
        t1 = float(fields["t1"])
        self.assertGreaterEqual(t1 - t0, 0.5)
        self._assert_span("AE", t0, t1)
        owned = [item for item in report["stale"] if item["job_id"] == report["job_id"] and item["op"] == "stale_command"]
        self.assertGreaterEqual(len(owned), 1)
        self.assertTrue(all(not item["accepted"] and not item["checkpoint_changed"] for item in owned))

    def _assert_ai(self, report, line):
        self._assert_common(report)
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertFalse(report["job_pass"])
        self.assertEqual(report["status"], "refused")
        self.assertEqual(report["reason"], "inter_base_alignment")
        gap = report["alignment"]["disagreement_m"]
        self.assertGreater(gap, 0.0005)
        self.assertAlmostEqual(gap, 0.0006, places=6)
        self.assertEqual(report["arm_goals"], 0)
        self.assertEqual(report["arm_commands"], [])
        for cell in report["cells"]:
            self.assertEqual(cell["state"], "pending")
            self.assertEqual(cell["coverage_samples"], 0)
        self.assertTrue(any(item == "AI reused_parked_poses" for item in self._status))
        fields = _fields(line)
        self.assertEqual(fields["reason"], "inter_base_alignment")
        self.assertAlmostEqual(float(fields["disagreement_m"]), 0.0006, places=6)
        self.assertEqual(int(fields["arm_goals"]), 0)
        self.assertEqual(int(fields["arm_goals"]), report["arm_goals"])

    def _assert_af(self, report):
        self._assert_common(report)
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertFalse(report["job_pass"])
        self.assertEqual(report["reason"], "base_motion_while_printing")
        self.assertIsNotNone(report["base_command"])
        self.assertLess(report["forwarded_peak_m_s"], FORWARDED_MAG_M_S)
        command_t = float(report["base_command"]["t"])
        for name, mark in report["stop_marks"].items():
            self.assertLessEqual(float(mark["stopped_t"]) - command_t, 1.0, name)
            self.assertLess(float(mark["travel_m"]), STOP_TRAVEL_M, name)
        for cell in report["cells"]:
            if cell["role"] != "outer":
                self.assertNotEqual(cell["state"], "completed", cell["id"])

    def _assert_ag(self, report, line):
        self._assert_common(report)
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertFalse(report["job_pass"])
        self.assertEqual(report["status"], "interrupted")
        self.assertTrue(report["resumable"])
        self.assertEqual(report["reason"], "peer_dropout")
        states = {cell["id"]: cell["state"] for cell in report["cells"]}
        self.assertEqual(states["base_a-outer"], "completed")
        self.assertEqual(states["base_b-outer"], "completed")
        self.assertEqual(states["base_a-inner-0"], "interrupted")
        self.assertEqual(states["base_a-inner-1"], "pending")
        self.assertEqual(states["base_a-inner-2"], "pending")
        for cell_id, state in states.items():
            if cell_id.startswith("base_b-inner"):
                self.assertEqual(state, "pending", cell_id)
        self.assertTrue(report["dropout"]["within_bound"])
        self.assertLessEqual(report["dropout"]["delay_s"], 2.0)
        who = report["dropout"]["who"]
        survivor = "base_a" if who == "base_b" else "base_b"
        injection = float(report["dropout"]["injection_t"])
        detected = float(report["dropout"]["t"])
        self.assertLessEqual(float(report["stop_marks"][who]["stopped_t"]) - injection, 1.0)
        self.assertLessEqual(float(report["stop_marks"][survivor]["stopped_t"]) - detected, 1.0)
        self.assertTrue(report["dropout"]["closure"]["lanes"])
        self.assertGreaterEqual(len(report["stale"]), 2)
        self.assertTrue(all(not item["accepted"] and not item["checkpoint_changed"] for item in report["stale"]))
        fields = _fields(line)
        t_stop = float(fields["t_stop"])
        t_end = float(fields["t_end"])
        self.assertGreaterEqual(t_end - t_stop, 1.0)
        self._assert_span("AG", t_stop, t_end)
        checkpoint = report["checkpoint"]
        with open(checkpoint, encoding="utf-8") as handle:
            document = json.load(handle)
        unfinished = [cell["state"] for cell in document["cells"] if cell["state"] != "completed"]
        self.assertIn("interrupted", unfinished)
        self.assertNotIn("completed", unfinished)

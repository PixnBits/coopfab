# SPDX-License-Identifier: Apache-2.0
"""Launch test for checks W, X, and Y. One Gazebo and Nav2 bringup.

W must finish every station with seam joins inside the sim-derived gate
and zero base motion while extruding. X injects a localization bias and
must refuse before the arm moves. The proof is the joint span on this
node's /joint_states subscription and in the bag, over the refusal
window only. Y commands a base twist during extrusion. The report fails,
the twist is not applied, and the arm is stopped.
"""

import json
import os
import time
import unittest
from collections import deque

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, TwistStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from coopfab_twoarm_check.floor_geom import (
    ARM_JOINTS,
    NO_MOTION_JOINT_SPAN_RAD,
    budget_block,
)

REPO = os.environ.get("COOPFAB_ROOT", "/ws/src/coopfab")
READY_TIMEOUT_S = 180.0
W_TIMEOUT_S = 420.0
X_TIMEOUT_S = 180.0
Y_TIMEOUT_S = 240.0

JOINT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
)
STATUS_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=50,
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


def _span_window(samples, t0, t1):
    base = None
    span = 0.0
    count = 0
    for stamp, positions in samples:
        if stamp < t0 or stamp > t1:
            continue
        if any(name not in positions for name in ARM_JOINTS):
            continue
        count += 1
        if base is None:
            base = positions
            continue
        span = max(span, max(abs(positions[name] - base[name]) for name in ARM_JOINTS))
    if count < 2:
        return None, count
    return span, count


def _bag_span_window(bag_dir, t0, t1):
    import rosbag2_py
    from rclpy.serialization import deserialize_message

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    samples = []
    count = 0
    while reader.has_next():
        topic, data, _stamp = reader.read_next()
        if topic != "/joint_states":
            continue
        count += 1
        if not isinstance(data, (bytes, bytearray)):
            data = bytes(data)
        msg = deserialize_message(data, JointState)
        positions = {}
        for index, name in enumerate(msg.name):
            if name in ARM_JOINTS and index < len(msg.position):
                positions[name] = float(msg.position[index])
        samples.append((_stamp_sec(msg), positions))
    span, complete = _span_window(samples, t0, t1)
    return span, count, complete


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    launch_path = os.path.join(share, "launch", "headless_floor.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_path)),
            ReadyToTest(),
        ]
    )


class TestFloorChecks(unittest.TestCase):
    """W, then X, then Y. One method keeps the mobile bringup up."""

    @classmethod
    def setUpClass(cls):
        try:
            rclpy.init()
        except RuntimeError:
            pass
        cls.node = rclpy.create_node("coopfab_floor_gz_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

    @classmethod
    def tearDownClass(cls):
        try:
            cls.executor.shutdown(timeout_sec=0.0)
        except Exception as exc:
            print(f"floor test executor shutdown failed: {exc}", flush=True)
        cls.node.destroy_node()

    def setUp(self):
        self.node = type(self).node
        self._executor = type(self).executor
        self._status = []
        self._joints = deque(maxlen=20000)
        self._cmd_peak = 0.0
        self._cmd_watch = False
        self.node.create_subscription(String, "/coopfab/floor_status", self._on_status, STATUS_QOS)
        self.node.create_subscription(JointState, "/joint_states", self._on_joints, JOINT_QOS)
        self.node.create_subscription(
            TwistStamped, "/mobile_base_controller/cmd_vel", self._on_cmd, 10
        )
        self._command = self.node.create_publisher(String, "/coopfab/floor_command", STATUS_QOS)
        self._base = self.node.create_publisher(Twist, "/coopfab/base_motion_command", 10)

    def _on_status(self, msg):
        self._status.append(msg.data)
        print(f"floor_status {msg.data}", flush=True)

    def _on_joints(self, msg):
        positions = {}
        for index, name in enumerate(msg.name):
            if name in ARM_JOINTS and index < len(msg.position):
                positions[name] = float(msg.position[index])
        self._joints.append((_stamp_sec(msg), positions))

    def _on_cmd(self, msg):
        if not self._cmd_watch:
            return
        # Navigation before the segment is allowed to move the base.
        # The peak is only the command sent once extrusion has started.
        if not any(line.startswith("Y printing") for line in self._status):
            return
        self._cmd_peak = max(
            self._cmd_peak,
            abs(float(msg.twist.linear.x)),
            abs(float(msg.twist.angular.z)),
        )

    def _spin_until(self, predicate, timeout, detail):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self._executor.spin_once(timeout_sec=0.1)
            if predicate():
                return
        self.fail(detail + "\n" + "\n".join(self._status[-30:]))

    def _send(self, kind):
        message = String()
        message.data = kind
        self._command.publish(message)

    def _done(self, kind):
        for line in self._status:
            if line.startswith(f"{kind} done"):
                return line
        return None

    def test_checks_w_x_y(self):
        self._spin_until(
            lambda: any(line == "floor ready" for line in self._status),
            READY_TIMEOUT_S,
            "floor coordinator was not ready within 180 s",
        )
        self._send("W")
        self._spin_until(lambda: self._done("W"), W_TIMEOUT_S, "check W did not finish")
        self._assert_w(self._load("W"))
        self._send("X")
        self._spin_until(lambda: self._done("X"), X_TIMEOUT_S, "check X did not finish")
        self._assert_x(self._load("X"), _fields(self._done("X")))
        self._cmd_watch = True
        self._cmd_peak = 0.0
        self._send("Y")
        injected = {"done": False}

        def _inject_or_done():
            if self._done("Y"):
                return True
            if injected["done"]:
                return False
            if any(line.startswith("Y printing") for line in self._status):
                twist = Twist()
                twist.linear.x = 0.3
                for _ in range(5):
                    self._base.publish(twist)
                    self._executor.spin_once(timeout_sec=0.05)
                injected["done"] = True
            return False

        self._spin_until(_inject_or_done, Y_TIMEOUT_S, "check Y did not finish")
        self.assertTrue(injected["done"], "Y never announced printing")
        report = self._load("Y")
        self._assert_y(report)

    def _load(self, kind):
        path = os.path.join(REPO, "artifacts", "floor", kind, "report.json")
        with open(path, encoding="utf-8") as handle:
            return json.load(handle)

    def _assert_w(self, report):
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertGreaterEqual(report["station_count"], 3)
        self.assertGreaterEqual(report["path_length_m"], 2.0 * report["static_reach_m"])
        self.assertEqual(report["violations"], 0)
        self.assertGreaterEqual(len(report["stations"]), 3)
        self.assertEqual(report["budgets"]["label"], "sim-derived")
        self.assertTrue(report["placeholder_geometry"])
        gates = budget_block()
        for station in report["stations"]:
            self.assertTrue(station["nav_pass"])
            self.assertTrue(station["localization_pass"])
            self.assertTrue(station["track_pass"])
            self.assertLessEqual(station["track_peak_m"], gates["track_peak_m"])
            self.assertEqual(station["violations"], 0)
        self.assertGreaterEqual(len(report["seams_m"]), 2)
        for offset in report["seams_m"]:
            self.assertIsNotNone(offset)
            self.assertLessEqual(offset, gates["seam_m"])
        self.assertGreaterEqual(report["coverage_fraction"], 0.99)
        print(
            "W metrics "
            f"stations={report['station_count']} "
            f"path_m={report['path_length_m']:.4f} "
            f"reach_m={report['static_reach_m']:.4f} "
            f"seams={report['seams_m']} "
            f"violations={report['violations']}",
            flush=True,
        )

    def _assert_x(self, report, fields):
        self.assertFalse(report["pass"])
        self.assertEqual(report["reason"], "localization")
        self.assertEqual(report["failed_station"], 0)
        self.assertEqual(report.get("stations_run"), 0)
        refusal = report["refusal"]
        self.assertEqual(refusal["arm_goals"], 0)
        t0 = float(fields["t0"])
        t1 = float(fields["t1"])
        self.assertGreaterEqual(t1 - t0, 0.5)
        self.assertAlmostEqual(t0, refusal["t0"], places=3)
        live, live_count = _span_window(self._joints, t0, t1)
        self.assertIsNotNone(live, f"live joint samples in the refusal window: {live_count}")
        self.assertLessEqual(live, NO_MOTION_JOINT_SPAN_RAD)
        bag = os.path.join(REPO, "artifacts", "floor", "X", "bag")
        bag_span, messages, complete = _bag_span_window(bag, t0, t1)
        self.assertGreater(messages, 0, "X bag has no /joint_states")
        self.assertIsNotNone(bag_span, f"bag refusal samples={complete}")
        self.assertLessEqual(bag_span, NO_MOTION_JOINT_SPAN_RAD)
        self.assertGreater(report["localization_xy_m"], budget_block()["localization_xy_m"])
        print(
            "X metrics "
            f"loc_xy_m={report['localization_xy_m']:.4f} "
            f"live_span={live:.6f} bag_span={bag_span:.6f} "
            f"arm_goals={refusal['arm_goals']}",
            flush=True,
        )

    def _assert_y(self, report):
        self.assertFalse(report["pass"])
        self.assertEqual(report["reason"], "base_motion_while_printing")
        self.assertTrue(report["arm_stopped"])
        self.assertFalse(report["later_stations_run"])
        self.assertEqual(report["failed_station"], 0)
        self.assertIsNotNone(report["rejected_linear_x"])
        self.assertAlmostEqual(report["rejected_linear_x"], 0.3, places=2)
        self.assertLess(report["print_cmd_peak"], 0.05)
        self.assertLess(self._cmd_peak, 0.05)
        print(
            "Y metrics "
            f"arm_stopped={report['arm_stopped']} "
            f"violations={report['violations']} "
            f"rejected_linear_x={report['rejected_linear_x']} "
            f"cmd_peak={self._cmd_peak:.4f}",
            flush=True,
        )


if __name__ == "__main__":
    unittest.main()

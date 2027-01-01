# SPDX-License-Identifier: Apache-2.0
"""Launch test for checks Z, AA, and AB. One fleet bring-up.

Z dispatches four station tasks through Open-RMF. AA drives an opposing
pair through the shared corridor, then a blocked corridor that must be
refused. AB drops one base after it has finished a station and is
sitting on an unfinished station's retreat hold. The test injects the
faults. It does not assign stations.
"""

import json
import os
import time
import unittest
from collections import deque

import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from coopfab_twoarm_check.fleet_budget import ARM_CLEARANCE_M, BASE_SEPARATION_M
from coopfab_twoarm_check.fleet_geom import arm_joint_names, build_fleet_layout
from coopfab_twoarm_check.floor_geom import NO_MOTION_JOINT_SPAN_RAD, SEAM_TOLERANCE_M, seam_offset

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


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    launch_path = os.path.join(share, "launch", "headless_fleet.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_path)),
            ReadyToTest(),
        ]
    )


class TestFleetChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            rclpy.init()
        except RuntimeError:
            pass
        cls.node = rclpy.create_node("coopfab_fleet_gz_test")
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)
        cls.layout = build_fleet_layout()

    @classmethod
    def tearDownClass(cls):
        try:
            cls.executor.shutdown(timeout_sec=0.0)
        except Exception as exc:
            print(f"fleet test executor shutdown failed: {exc}", flush=True)
        cls.node.destroy_node()

    def setUp(self):
        self.node = type(self).node
        self._executor = type(self).executor
        self._status = []
        self._joints = {"base_a": deque(maxlen=20000), "base_b": deque(maxlen=20000)}
        self.node.create_subscription(String, "/coopfab/fleet_status", self._on_status, STATUS_QOS)
        for name in ("base_a", "base_b"):
            self.node.create_subscription(
                JointState,
                f"/{name}/joint_states",
                lambda msg, robot=name: self._on_joints(robot, msg),
                JOINT_QOS,
            )
        self._command = self.node.create_publisher(String, "/coopfab/fleet_command", STATUS_QOS)
        self._inject = self.node.create_publisher(String, "/coopfab/fleet_inject", STATUS_QOS)
        self._failsafe = {
            name: self.node.create_publisher(String, f"/{name}/coopfab/failsafe", STATUS_QOS)
            for name in ("base_a", "base_b")
        }

    def _on_status(self, msg):
        self._status.append(msg.data)
        print(f"fleet_status {msg.data}", flush=True)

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
        path = os.path.join(REPO, "artifacts", "fleet", kind, "report.json")
        with open(path, encoding="utf-8") as handle:
            return json.load(handle)

    def test_checks_z_aa_ab(self):
        self._spin_until(
            lambda: any(line == "fleet ready" for line in self._status),
            READY_TIMEOUT_S,
            "fleet was not ready within 180 s",
        )
        self._send("Z")
        self._spin_until(lambda: self._done("Z"), CHECK_TIMEOUT_S, "check Z did not finish")
        self._assert_z(self._load("Z"))

        self._send("AA")
        held = {"done": False}

        def _hold_or_done():
            if self._done("AA"):
                return True
            if held["done"]:
                return False
            if any(line.startswith("AA2 holding") for line in self._status):
                message = String()
                message.data = "stop"
                self._failsafe["base_b"].publish(message)
                self._executor.spin_once(timeout_sec=0.05)
                held["done"] = True
            return False

        self._spin_until(_hold_or_done, CHECK_TIMEOUT_S, "check AA did not finish")
        self.assertTrue(held["done"], "AA2 holding was not announced")
        self._assert_aa(self._load("AA"), _fields(self._done("AA")))

        clear = String()
        clear.data = "clear"
        self._failsafe["base_b"].publish(clear)
        self._executor.spin_once(timeout_sec=0.1)
        self._send("recover")
        self._spin_until(lambda: any(line.startswith("recover done") for line in self._status), 180.0, "recover did not finish")

        self._send("AB")
        dropped = {"robot": None}
        stale = {"sent": False}

        def _ab():
            if self._done("AB"):
                return True
            for line in self._status:
                if line.startswith("AB on_retreat") and dropped["robot"] is None:
                    fields = _fields(line)
                    dropped["robot"] = fields.get("robot")
                    message = String()
                    message.data = "stop"
                    self._failsafe[dropped["robot"]].publish(message)
            if stale["sent"] or dropped["robot"] is None:
                return False
            for line in self._status:
                if not line.startswith("AB reassigned"):
                    continue
                fields = _fields(line)
                for op in ("stale_command", "stale_completion"):
                    payload = String()
                    payload.data = json.dumps(
                        {
                            "op": op,
                            "station": fields["station"],
                            "owner": fields["old_owner"],
                            "generation": int(fields["old_generation"]),
                        }
                    )
                    self._inject.publish(payload)
                stale["sent"] = True
                break
            return False

        self._spin_until(_ab, CHECK_TIMEOUT_S, "check AB did not finish")
        self.assertIsNotNone(dropped["robot"], "AB never occupied a retreat hold")
        self.assertTrue(stale["sent"], "AB reassignment was not announced")
        self._assert_ab(self._load("AB"))

    def _assert_common(self, report, station_ids):
        self.assertEqual(report["budgets_label"], "sim-derived")
        self.assertTrue(report["placeholder_geometry"])
        self.assertFalse(report["camera_inspection"])
        self.assertTrue(report["rmw_patch"])
        self.assertEqual(report["collisions"], 0)
        self.assertEqual(report["zone_violations"], 0)
        self.assertEqual(report["fallback_stops"], 0)
        self.assertGreaterEqual(report["min_base_separation_m"], BASE_SEPARATION_M)
        self.assertGreaterEqual(report["min_arm_clearance_m"], ARM_CLEARANCE_M)
        seen = {station["id"]: station for station in report["stations"]}
        self.assertEqual(set(seen), set(station_ids))
        for sid in station_ids:
            station = seen[sid]
            self.assertEqual(station["status"], "completed")
            self.assertTrue(station["localization_pass"])
            self.assertTrue(station["track_pass"])
            self.assertLessEqual(station["track_peak_m"], 0.002)
            self.assertLessEqual(station["track_rms_m"], 0.001)
            self.assertGreaterEqual(station["coverage"], 0.99)
            self.assertEqual(station["violations"], 0)
        by_id = {item["id"]: item for item in self.layout["stations"]}
        for seam in report["seams"]:
            if seam["path"] == "A":
                left, right = "a0", "a1"
            elif seam["path"] == "B":
                left, right = "b0", "b1"
            else:
                continue
            if left not in station_ids or right not in station_ids:
                continue
            offset = seam_offset(
                seen[left]["deposits"],
                seen[right]["deposits"],
                by_id[right]["world_start"],
                by_id[left]["world_end"],
            )
            self.assertIsNotNone(offset, seam)
            self.assertLessEqual(offset, SEAM_TOLERANCE_M)
            self.assertAlmostEqual(offset, seam["offset_m"], places=6)

    def _assert_z(self, report):
        self.assertTrue(report["pass"], report.get("reason"))
        self._assert_common(report, ["a0", "a1", "b0", "b1"])
        owners = {station["owner"] for station in report["stations"]}
        self.assertEqual(owners, {"base_a", "base_b"})
        self.assertTrue(any(seam.get("cross_base") for seam in report["seams"]))
        self.assertGreater(report["both_active_s"], 0.0)
        self.assertGreater(report["both_printing_s"], 0.0)
        self.assertTrue(report["bag_closed"])
        print(
            "Z metrics "
            f"seams={report['seams']} "
            f"both_active_s={report['both_active_s']:.2f} "
            f"both_printing_s={report['both_printing_s']:.2f} "
            f"min_base_m={report['min_base_separation_m']:.3f}",
            flush=True,
        )

    def _assert_aa(self, report, fields):
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertFalse(report["job_pass"])
        self.assertEqual(report["reason"], "route_blocked")
        self._assert_common(report, ["a0", "a1"])
        aa2 = report["aa2"]
        self.assertFalse(aa2.get("entered"))
        self.assertFalse(aa2.get("arm_started"))
        self.assertFalse(aa2.get("cooccupied"))
        labels = {item["label"] for item in report["direct_tasks"]}
        self.assertIn("aa1_conflict", labels)
        self.assertIn("aa2_setup", labels)
        t0 = float(fields["t0"])
        t1 = float(fields["t1"])
        self.assertLessEqual(t1 - float(aa2["detected_t"]), 60.0)
        for robot, samples in self._joints.items():
            names = arm_joint_names(f"{robot}_left_")
            span, count = _span_window(samples, names, t0, t1)
            self.assertIsNotNone(span, f"{robot} live samples={count}")
            self.assertLessEqual(span, NO_MOTION_JOINT_SPAN_RAD)
        print(
            "AA metrics "
            f"reason={report['reason']} contested_direct={labels} "
            f"window_s={t1 - t0:.2f}",
            flush=True,
        )

    def _assert_ab(self, report):
        self.assertTrue(report["pass"], report.get("reason"))
        self.assertEqual(report["status"], "completed_after_reassignment")
        self._assert_common(report, ["a0", "a1", "b0", "b1"])
        dropout = report["dropout"]
        self.assertLessEqual(dropout["delay_s"], 2.0)
        self.assertLessEqual(dropout["received_t"] - dropout["detected_t"], 30.0)
        rejects = [item for item in report["stale"] if not item["accepted"]]
        self.assertGreaterEqual(len(rejects), 2)
        self.assertTrue(any(event["kind"] == "reassigned" for event in report["ledger_events"]))
        reprinted = [station for station in report["stations"] if station.get("reassignments", 0) > 1]
        self.assertEqual(reprinted, [])
        self.assertTrue(dropout.get("blocked_waypoints"), dropout)
        self.assertTrue(dropout.get("retreat_rewritten"), dropout)
        blocked = set(dropout["blocked_waypoints"])
        for sid, chosen in (dropout.get("retreats") or {}).items():
            self.assertNotIn(chosen, blocked, sid)
        bypass = set(self.layout["bypass_lane_indices"])
        self.assertTrue(bypass.intersection(report["closed_lanes"]), report["closed_lanes"])
        self.assertEqual(report["fallback_stops"], 0)
        print(
            "AB metrics "
            f"robot={dropout.get('robot')} delay_s={dropout.get('delay_s')} "
            f"stale={len(report['stale'])} api={[station.get('api') for station in report['stations']]}",
            flush=True,
        )


if __name__ == "__main__":
    unittest.main()

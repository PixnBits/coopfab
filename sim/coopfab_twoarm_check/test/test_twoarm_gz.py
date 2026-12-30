# SPDX-License-Identifier: Apache-2.0
"""Launch test for the headless Gazebo dual SO-101 bringup.

Checks F-H run against launch/headless_gz.launch.py, not the mock launch.
A-E stay in test_twoarm.py.

Check G's Cartesian tolerance is a budget measured on this sim (Gazebo
Harmonic, Bullet Featherstone, gz_ros2_control position-to-velocity loop
with position_proportional_gain 0.5 at the 50 Hz controller update).
It is not a hardware repeatability spec.
"""

import json
import math
import os
import re
import signal
import subprocess
import time
import unittest
from collections import deque

import pytest
import rclpy
import yaml
from rclpy.executors import SingleThreadedExecutor
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from coopfab_twoarm_check.cm_client import call_bounded, require_patched_rmw, switch_idempotent
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.events.process import ProcessExited
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionFK, GetStateValidity
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from coopfab_twoarm_check.toolpath import (
    ARM_JOINT_SUFFIXES,
    COMMAND_TOPIC,
    DEPOSITED_TOPIC,
    DESIRED_TOPIC,
    MIN_LINE_M,
    g_wait_outcome,
    in_band,
)

REPO = os.environ.get("COOPFAB_ROOT", "/ws/src/coopfab")
ARTIFACTS = os.path.join(REPO, "artifacts")

# Sim-derived tracking budget, metres. Twice the denser print-head error in
# artifacts/logs/run_tests_measure7.log ("G done peak_m=0.000814
# rms_m=0.000528", 6905 samples), rounded up to 0.1 mm. The launch-test
# sampler on that run was lower (left peak 0.000397 m / rms 0.000294 m,
# right peak 0.000404 m / rms 0.000298 m, 29 samples each). Not the 0.4 mm
# nozzle width and not a robot spec.
SIM_TRACKING_PEAK_BUDGET_M = 0.0017
SIM_TRACKING_RMS_BUDGET_M = 0.0011

CONTROLLERS = (
    "left_joint_state_broadcaster",
    "right_joint_state_broadcaster",
    "left_joint_trajectory_controller",
    "right_joint_trajectory_controller",
    "left_gripper_controller",
    "right_gripper_controller",
)
GAZEBO_PLUGIN = "gz_ros2_control/GazeboSimSystem"
BRINGUP_TIMEOUT_S = 180.0
JOINT_FRESH_S = 2.0
VEL_STOP_RAD_S = 0.05
# Wall-clock cap for the peer arm to decay after the injected fault.
# The sim-time stop budget is 8 s inside the print head; this wall cap
# only absorbs a real-time factor below 1.
STOP_TIMEOUT_S = 30.0
# Sim-time gap between retained check-G samples. The old sampler used 0.15 s
# of wall receipt time, which collapses or stretches the window when the
# real-time factor is not 1. Space on the desired pose's sim-time stamp.
SAMPLE_PERIOD_SIM_S = 0.15
# A joint snapshot further than this from the desired stamp is a different
# part of the 40 mm line (50 Hz controller, 0.05 s = 2.5 cycles).
JOINT_STAMP_SKEW_S = 0.05

JOINT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
# Match the print head. Reliable depth 10 let this subscription fill while
# /joint_states (best effort) was the first ready callback, and the print
# head's synchronous publish then stopped taking /clock.
DESIRED_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
COMMAND_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
REQUIRED_BAG_TOPICS = (
    "/joint_states",
    DEPOSITED_TOPIC,
    "/clock",
    "/coopfab/watchdog",
)


def _topic_message_counts(metadata_text):
    loaded = yaml.safe_load(metadata_text)
    if not isinstance(loaded, dict):
        return {}
    info = loaded.get("rosbag2_bagfile_information", loaded)
    if not isinstance(info, dict):
        return {}
    entries = info.get("topics_with_message_count")
    if not isinstance(entries, list):
        return {}
    counts = {}
    for entry in entries:
        if not isinstance(entry, dict):
            continue
        meta = entry.get("topic_metadata")
        if not isinstance(meta, dict):
            continue
        name = meta.get("name")
        if isinstance(name, str):
            counts[name] = int(entry.get("message_count") or 0)
    return counts


def _fields(line):
    parsed = {}
    for token in line.split():
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        parsed[key] = value
    return parsed


def _dist(a, b):
    return math.sqrt(sum((a[index] - b[index]) ** 2 for index in range(3)))


def _stamp_sec(msg):
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


def _write_log(name, text):
    log_dir = os.path.join(ARTIFACTS, "logs")
    os.makedirs(log_dir, exist_ok=True)
    path = os.path.join(log_dir, name)
    with open(path, "a", encoding="utf-8") as handle:
        handle.write(text)
        if not text.endswith("\n"):
            handle.write("\n")
    print(text, flush=True)


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    launch_path = os.path.join(share, "launch", "headless_gz.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_path)),
            ReadyToTest(),
        ]
    )


class _JointStateCache:
    """Record /joint_states on the launch-test node.

    rclpy.spin_once() puts that node on the global executor, runs one ready
    callback, and removes the node. Removing it rebuilds the wait set. While
    the print head's reliable desired pose is queued, the wait returns
    immediately and this best-effort subscription is not taken, so the cache
    stays at the toolpath start while desired walks the 40 mm line (peak
    ~38.7 mm, RMS ~ length/sqrt(3)). A second executor loses the race against
    that global executor and aborted controller_manager during bring-up.
    The test keeps one executor. This object only stores positions.
    """

    def __init__(self):
        self._pos = {}
        self._vel = {}
        self._seen = {}
        self._history = deque(maxlen=500)

    def bind(self, node):
        # First subscription on the node, so a ready-set walk takes joints
        # before a desired pose from the same wait.
        node.create_subscription(JointState, "/joint_states", self._on_joints, JOINT_QOS)

    def _on_joints(self, msg):
        now = time.monotonic()
        velocities = list(msg.velocity)
        stamp = _stamp_sec(msg)
        for index, name in enumerate(msg.name):
            self._pos[name] = float(msg.position[index])
            self._seen[name] = now
            if index < len(velocities):
                self._vel[name] = float(velocities[index])
        self._history.append((stamp, dict(self._pos)))

    def latest(self):
        return dict(self._pos), dict(self._vel), dict(self._seen)

    def match(self, stamp):
        """Joint positions whose sim stamp is closest to `stamp`."""
        if not self._history:
            return None
        best_stamp, best_pos = min(self._history, key=lambda item: abs(item[0] - stamp))
        if abs(best_stamp - stamp) > JOINT_STAMP_SKEW_S:
            return None
        return best_stamp, dict(best_pos)

    def close(self):
        return


class TestTwoArmGazeboChecks(unittest.TestCase):
    """Checks F through H. One method so the bag and the fault stay ordered."""

    @classmethod
    def setUpClass(cls):
        try:
            rclpy.init()
        except RuntimeError:
            pass
        cls.node = rclpy.create_node("coopfab_twoarm_gz_test")
        # Leave the node on this executor. rclpy.spin_once() would add it to
        # the global executor and remove it after every callback.
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.node)

    @classmethod
    def tearDownClass(cls):
        try:
            cls.executor.shutdown(timeout_sec=0.0)
        except Exception as exc:
            print(f"test executor shutdown failed: {exc}", flush=True)
        cls.node.destroy_node()

    def setUp(self):
        self.node = type(self).node
        self._executor = type(self).executor
        self._joints = _JointStateCache()
        # Before the desired subscriptions, so joints are first in the ready set.
        self._joints.bind(self.node)
        self.addCleanup(self._joints.close)
        self._status = []
        self._trace_open = {"left": False, "right": False}
        self._pending = []
        self._skew_skips = {"left": 0, "right": 0}
        self._errors = {"left": [], "right": []}
        self._last_sample = {"left": -1.0, "right": -1.0}
        self._bag = None
        self._bag_log = None
        self._bag_dir = None
        self._robot_description = ""
        description_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.node.create_subscription(String, "/robot_description", self._on_description, description_qos)
        self.node.create_subscription(String, "/coopfab/print_status", self._on_status, 10)
        for side in ("left", "right"):
            self.node.create_subscription(
                PoseStamped,
                DESIRED_TOPIC.format(side=side),
                lambda msg, side=side: self._on_desired(side, msg),
                DESIRED_QOS,
            )
        self._command_pub = self.node.create_publisher(String, COMMAND_TOPIC, COMMAND_QOS)
        self._list_controllers = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        self._list_hardware = self.node.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components"
        )
        self._rsp_params = self.node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
        self._switch = self.node.create_client(SwitchController, "/controller_manager/switch_controller")
        self._fk = self.node.create_client(GetPositionFK, "/compute_fk")
        self._validity = self.node.create_client(GetStateValidity, "/check_state_validity")

    def _on_description(self, msg):
        self._robot_description = msg.data

    def _on_status(self, msg):
        self._status.append((time.monotonic(), msg.data))
        line = msg.data
        if line.startswith("trace_begin ") or line.startswith("trace_end "):
            side = _fields(line).get("side")
            if side in self._trace_open:
                self._trace_open[side] = line.startswith("trace_begin ")

    def _on_desired(self, side, msg):
        # Only the print head's trace window. Approach moves do not publish
        # a desired pose; trace_end closes the window before the next arm.
        if not self._trace_open.get(side):
            return
        desired_stamp = _stamp_sec(msg)
        matched = self._joints.match(desired_stamp)
        if matched is None:
            self._skew_skips[side] += 1
            return
        _joint_stamp, pos = matched
        needed = [f"{side}_{suffix}" for suffix in ARM_JOINT_SUFFIXES]
        if any(name not in pos for name in needed):
            self._skew_skips[side] += 1
            return
        if desired_stamp < self._last_sample[side] + SAMPLE_PERIOD_SIM_S:
            return
        self._last_sample[side] = desired_stamp
        point = (float(msg.pose.position.x), float(msg.pose.position.y), float(msg.pose.position.z))
        self._pending.append((side, point, pos))

    def _spin_once(self):
        # One timeout value so the executor keeps walking the current ready
        # set. A different timeout builds a new wait, and the queued desired
        # pose then wins over /joint_states.
        self._executor.spin_once(timeout_sec=0.05)

    def _spin_until(self, predicate, timeout, detail):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._spin_once()
            if predicate():
                return
        self.fail(detail)

    def _spin_future(self, future, timeout):
        self._executor.spin_until_future_complete(future, timeout_sec=timeout)

    def _call(self, client, request, timeout):
        self.assertTrue(client.wait_for_service(timeout_sec=timeout), f"service not available: {client.srv_name}")
        future = client.call_async(request)
        self._executor.spin_until_future_complete(future, timeout_sec=timeout)
        self.assertTrue(future.done() and future.result() is not None, f"service call failed: {client.srv_name}")
        return future.result()

    def _call_cm(self, client, request, timeout):
        try:
            return call_bounded(self._spin_future, client, request, timeout)
        except TimeoutError as exc:
            self.fail(str(exc))

    def _publish_command(self, text):
        msg = String()
        msg.data = text
        for _ in range(5):
            self._command_pub.publish(msg)
            self._spin_once()

    def _status_lines(self):
        return [line for _stamp, line in self._status]

    def _wait_status(self, prefix, timeout):
        found = {}

        def _seen():
            for _stamp, line in self._status:
                if line.startswith(prefix):
                    found["line"] = line
                    return True
            return False

        self._spin_until(_seen, timeout, f"no status starting with {prefix!r}; last={self._status_lines()[-6:]}")
        return found["line"]

    def _fk_from(self, pos, side):
        link = f"{side}_nozzle_tcp"
        request = GetPositionFK.Request()
        request.header.frame_id = "world"
        request.fk_link_names = [link]
        state = RobotState()
        state.is_diff = False
        names = list(pos.keys())
        state.joint_state.name = names
        state.joint_state.position = [float(pos[name]) for name in names]
        request.robot_state = state
        response = self._call(self._fk, request, 30.0)
        self.assertEqual(response.error_code.val, 1, f"FK failed for {link}")
        pose = response.pose_stamped[0].pose.position
        return (pose.x, pose.y, pose.z)

    def _fk_point(self, side):
        pos, _vel, _seen = self._joints.latest()
        return self._fk_from(pos, side)

    def _peak_vel(self, side):
        _pos, vel, _seen = self._joints.latest()
        values = [abs(vel.get(f"{side}_{suffix}", 0.0)) for suffix in ARM_JOINT_SUFFIXES]
        return max(values) if values else 0.0

    def test_checks_f_through_h(self, proc_info):
        self._start_bag()
        try:
            self._check_f_gazebo_hardware_and_joints()
            self._check_g_toolpath(proc_info)
            self._check_h_arm_fault()
        finally:
            self._stop_bag()
        self._check_bag_and_gitignore()
        self._check_i_loop()
        self._check_j_reject()
        self._check_k_fault()

    def _check_f_gazebo_hardware_and_joints(self):
        self._spin_until(
            self._list_controllers.service_is_ready,
            BRINGUP_TIMEOUT_S,
            "controller_manager list_controllers did not appear within 180 s",
        )
        require_patched_rmw("gz")

        def _controllers_active():
            try:
                listed = call_bounded(
                    self._spin_future,
                    self._list_controllers,
                    ListControllers.Request(),
                    1.0,
                )
            except TimeoutError:
                return False
            states = {controller.name: controller.state for controller in listed.controller}
            return all(states.get(name) == "active" for name in CONTROLLERS)

        self._spin_until(
            _controllers_active,
            BRINGUP_TIMEOUT_S,
            "the six SO-101 controllers did not all become active under Gazebo",
        )
        listed = self._call_cm(self._list_controllers, ListControllers.Request(), 30.0)
        states = {controller.name: controller.state for controller in listed.controller}
        for name in CONTROLLERS:
            self.assertEqual(states.get(name), "active", f"{name} is not active: {states}")

        hardware = self._call_cm(self._list_hardware, ListHardwareComponents.Request(), 30.0)
        by_name = {component.name: component for component in hardware.component}
        plugins = {}
        for name in ("left_SO_ARM101", "right_SO_ARM101"):
            self.assertIn(name, by_name, f"hardware components: {list(by_name)}")
            plugin = by_name[name].plugin_name
            plugins[name] = plugin
            # gz_ros2_control's resource manager does not always copy the
            # URDF plugin string into list_hardware_components. A non-empty
            # name must be GazeboSimSystem. Mock's GenericSystem is never
            # acceptable here.
            self.assertNotIn("mock_components", plugin, f"{name} is still on mock hardware ({plugin})")
            if plugin:
                self.assertIn(GAZEBO_PLUGIN, plugin, f"{name} plugin is {plugin}")
        if "gz_ros2_control/GazeboSimSystem" not in self._robot_description:
            request = GetParameters.Request()
            request.names = ["robot_description"]
            response = self._call(self._rsp_params, request, 30.0)
            self.assertTrue(response.values, "robot_state_publisher has no robot_description parameter")
            self._robot_description = response.values[0].string_value
        self.assertIn("gz_ros2_control/GazeboSimSystem", self._robot_description)
        self.assertNotIn("mock_components/GenericSystem", self._robot_description)
        self.assertEqual(self._robot_description.count("gz_ros2_control/GazeboSimSystem"), 2)

        def _joints_ready():
            now = time.monotonic()
            _pos, _vel, seen = self._joints.latest()
            fresh = {name for name, stamp in seen.items() if now - stamp <= JOINT_FRESH_S}
            needed = [f"{side}_{suffix}" for side in ("left", "right") for suffix in ARM_JOINT_SUFFIXES]
            needed += ["left_gripper_joint", "right_gripper_joint"]
            return all(name in fresh for name in needed)

        self._spin_until(_joints_ready, 30.0, "prefixed joint states missing")
        _write_log("check_f.log", f"Check F: pass plugins={plugins}")

    def _print_head_exited(self, proc_info):
        try:
            event = proc_info["fake_print_head"]
        except KeyError:
            return False
        return isinstance(event, ProcessExited)

    def _check_g_toolpath(self, proc_info):
        self._publish_command("start_g")
        end = time.monotonic() + 240.0
        saw_done = False
        while time.monotonic() < end:
            self._spin_once()
            outcome = g_wait_outcome(self._status_lines(), self._print_head_exited(proc_info))
            if outcome == "done":
                saw_done = True
                break
            if outcome == "dead":
                event = proc_info["fake_print_head"]
                self.fail(
                    "print head exited before the toolpath finished "
                    f"(returncode={event.returncode}): {self._status_lines()[-8:]}"
                )
        self.assertTrue(saw_done, f"print head did not finish the toolpath: {self._status_lines()[-8:]}")
        # trace_end is published on the same status topic before G done, so
        # the window is already closed. Score the pairs captured inside it.
        # Copy first: FK service calls spin this node.
        for side, point, pos in list(self._pending):
            actual = self._fk_from(pos, side)
            self._errors[side].append(_dist(actual, point))
        begins = [_fields(line) for line in self._status_lines() if line.startswith("trace_begin ")]
        self.assertGreaterEqual(len(begins), 2, f"expected two toolpaths, got {self._status_lines()}")
        for fields in begins[:2]:
            start = (float(fields["x0"]), float(fields["y0"]), float(fields["z0"]))
            goal = (float(fields["x1"]), float(fields["y1"]), float(fields["z1"]))
            self.assertTrue(in_band(start), f"toolpath start {start} is outside the band")
            self.assertTrue(in_band(goal), f"toolpath end {goal} is outside the band")
            self.assertGreaterEqual(_dist(start, goal), MIN_LINE_M, f"toolpath is shorter than {MIN_LINE_M} m")
        lines = ["Check G sim-derived budget peak_m={:.4f} rms_m={:.4f}".format(
            SIM_TRACKING_PEAK_BUDGET_M, SIM_TRACKING_RMS_BUDGET_M
        )]
        measured = {}
        for side in ("left", "right"):
            samples = self._errors[side]
            if len(samples) < 5:
                lines.append(
                    f"side={side} samples={len(samples)} peak_m=n/a rms_m=n/a "
                    f"skew_skips={self._skew_skips[side]}"
                )
                continue
            peak = max(samples)
            rms = math.sqrt(sum(value * value for value in samples) / len(samples))
            measured[side] = (peak, rms, len(samples))
            lines.append(
                f"side={side} samples={len(samples)} peak_m={peak:.6f} rms_m={rms:.6f} "
                f"skew_skips={self._skew_skips[side]}"
            )
        _write_log("check_g_tracking.log", "\n".join(lines))
        for side in ("left", "right"):
            samples = self._errors[side]
            self.assertGreaterEqual(len(samples), 5, f"{side} tracking samples: {len(samples)}")
            peak, rms, _count = measured[side]
            self.assertLessEqual(
                peak,
                SIM_TRACKING_PEAK_BUDGET_M,
                f"{side} peak Cartesian error {peak:.4f} m exceeds the sim budget "
                f"{SIM_TRACKING_PEAK_BUDGET_M:.4f} m",
            )
            self.assertLessEqual(
                rms,
                SIM_TRACKING_RMS_BUDGET_M,
                f"{side} RMS Cartesian error {rms:.4f} m exceeds the sim budget "
                f"{SIM_TRACKING_RMS_BUDGET_M:.4f} m",
            )
        arrival = {}
        for fields in begins[:2]:
            side = fields.get("side")
            if side in ("left", "right") and side not in arrival:
                arrival[side] = fields.get("z0", "na")
        _write_log(
            "check_g_arrival.log",
            "Check G: pass left_z0={left} right_z0={right}".format(
                left=arrival.get("left", "na"),
                right=arrival.get("right", "na"),
            ),
        )

    def _check_h_arm_fault(self):
        self._publish_command("start_h")
        line = self._wait_status("H motion started", 180.0)
        fields = _fields(line)
        moving = fields["moving"]
        watch = fields["fault_watch"]
        end_point = (float(fields["x1"]), float(fields["y1"]), float(fields["z1"]))
        self.assertIn(moving, ("left", "right"))
        self.assertTrue(watch.endswith("_joint_trajectory_controller"))
        at_inject = self._fk_point(moving)
        switched = self._switch_controllers(deactivate=[watch], activate=[])
        self.assertTrue(switched.ok, f"failed to deactivate {watch}: {switched.message}")

        def _stopped():
            return self._peak_vel(moving) <= VEL_STOP_RAD_S

        quiet_since = None
        deadline = time.monotonic() + STOP_TIMEOUT_S
        while time.monotonic() < deadline:
            self._spin_once()
            if _stopped():
                if quiet_since is None:
                    quiet_since = time.monotonic()
                elif time.monotonic() - quiet_since >= 0.2:
                    break
            else:
                quiet_since = None
        self.assertIsNotNone(
            quiet_since,
            f"{moving} arm velocity did not decay after deactivating {watch}: peak={self._peak_vel(moving):.4f}",
        )
        self.assertGreaterEqual(time.monotonic() - quiet_since, 0.2)
        settled = self._fk_point(moving)
        travel = _dist(at_inject, settled)
        remaining = _dist(settled, end_point)
        pos, _vel, _seen = self._joints.latest()
        held = {f"{moving}_{suffix}": pos.get(f"{moving}_{suffix}", 0.0) for suffix in ARM_JOINT_SUFFIXES}
        drift = {name: 0.0 for name in held}
        quiet_end = time.monotonic() + 0.4
        while time.monotonic() < quiet_end:
            self._spin_once()
            pos, _vel, _seen = self._joints.latest()
            for name, value in held.items():
                drift[name] = max(drift[name], abs(pos.get(name, value) - value))
        for name, value in drift.items():
            self.assertLess(value, 0.03, f"{name} kept moving after the stop (drift {value:.4f} rad)")
        validity_request = GetStateValidity.Request()
        state = RobotState()
        state.is_diff = False
        pos, _vel, _seen = self._joints.latest()
        names = list(pos.keys())
        state.joint_state.name = names
        state.joint_state.position = [float(pos[name]) for name in names]
        validity_request.robot_state = state
        validity = self._call(self._validity, validity_request, 30.0)
        self.assertTrue(
            validity.valid,
            "state after the arm fault is in collision: "
            f"{[(c.contact_body_1, c.contact_body_2) for c in validity.contacts]}",
        )
        self.assertGreater(remaining, 0.008, f"{moving} arm reached the toolpath end after the fault")
        self.assertLess(travel, 0.025, f"{moving} arm travelled {travel:.4f} m after the fault was injected")
        # dt_sim_s is the print head's sim-clock interval from the first
        # sample where the watched controller is not active (t_fault_sim_s)
        # to the first sample where peak |velocity| <= 0.05 rad/s
        # (t_stop_sim_s). The 0.2 s quiet hold above is a separate pass
        # check and is not part of this number.
        done = self._wait_status("H stopped", 20.0)
        self.assertIn(moving, done)
        stopped = _fields(done)
        t_fault = float(stopped["t_fault_sim_s"])
        t_stop = float(stopped["t_stop_sim_s"])
        dt_sim = round(t_stop - t_fault, 6)
        self.assertAlmostEqual(dt_sim, float(stopped["dt_sim_s"]), delta=1e-6)
        text = (
            f"Check H injection: deactivate {watch}; "
            f"dt_sim_s={dt_sim:.6f}; t_fault_sim_s={t_fault:.6f}; t_stop_sim_s={t_stop:.6f}; "
            f"travel_m={travel:.4f}; remaining_m={remaining:.4f}"
        )
        _write_log("check_h_stop.log", text)
        _write_log("check_h_result.log", "Check H: pass")

    def _switch_controllers(self, deactivate, activate):
        try:
            return switch_idempotent(
                self._spin_future,
                self._list_controllers,
                self._switch,
                deactivate,
                activate,
                30.0,
            )
        except TimeoutError as exc:
            self.fail(str(exc))

    def _start_bag(self):
        os.makedirs(os.path.join(ARTIFACTS, "logs"), exist_ok=True)
        stamp = time.strftime("%Y%m%dT%H%M%S") + f"_{os.getpid()}"
        self._bag_dir = os.path.join(ARTIFACTS, f"bag_gz_{stamp}")
        qos_path = "/tmp/coopfab_gz_bag_qos.yaml"

        def _qos_block(reliability, durability, depth):
            return [
                "  history: keep_last",
                f"  depth: {depth}",
                f"  reliability: {reliability}",
                f"  durability: {durability}",
                "  deadline:",
                "    sec: 0",
                "    nsec: 0",
                "  lifespan:",
                "    sec: 0",
                "    nsec: 0",
                "  liveliness: system_default",
                "  liveliness_lease_duration:",
                "    sec: 0",
                "    nsec: 0",
                "  avoid_ros_namespace_conventions: false",
            ]

        qos_lines = ["/joint_states:"]
        qos_lines += _qos_block("best_effort", "volatile", 100)
        qos_lines.append("/clock:")
        qos_lines += _qos_block("best_effort", "volatile", 100)
        qos_lines.append("/coopfab/watchdog:")
        qos_lines += _qos_block("reliable", "volatile", 50)
        qos_lines.append(f"{DEPOSITED_TOPIC}:")
        qos_lines += _qos_block("reliable", "volatile", 50)
        qos_lines.append("")
        with open(qos_path, "w", encoding="utf-8") as qos_file:
            qos_file.write("\n".join(qos_lines))
        log_path = os.path.join(ARTIFACTS, "logs", "bag_gz_record.log")
        self._bag_log = open(log_path, "w", encoding="utf-8")
        self._bag = subprocess.Popen(
            [
                "ros2",
                "bag",
                "record",
                "-s",
                "mcap",
                "-o",
                self._bag_dir,
                "--qos-profile-overrides-path",
                qos_path,
                "/joint_states",
                "/clock",
                "/coopfab/watchdog",
                DEPOSITED_TOPIC,
            ],
            stdout=self._bag_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        time.sleep(1.0)
        if self._bag.poll() is not None:
            self._bag_log.flush()
            self.fail(f"ros2 bag record exited early, see {log_path}")

    def _stop_bag(self):
        if self._bag is None:
            return
        if self._bag.poll() is None:
            try:
                os.killpg(self._bag.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self._bag.wait(timeout=20)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self._bag.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    self._bag.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    pass
        if self._bag_log is not None:
            self._bag_log.close()
            self._bag_log = None

    def _check_bag_and_gitignore(self):
        self.assertIsNotNone(self._bag_dir, "bag directory was not set")
        self.assertTrue(self._bag_dir.startswith(ARTIFACTS + os.sep), f"bag is outside artifacts: {self._bag_dir}")
        metadata = os.path.join(self._bag_dir, "metadata.yaml")
        self.assertTrue(os.path.isfile(metadata), f"rosbag2 metadata missing under {self._bag_dir}")
        info = subprocess.run(
            ["ros2", "bag", "info", self._bag_dir],
            capture_output=True,
            text=True,
            check=False,
        )
        info_path = os.path.join(ARTIFACTS, "logs", "bag_gz_info.log")
        with open(info_path, "w", encoding="utf-8") as handle:
            handle.write(info.stdout)
            handle.write(info.stderr)
        self.assertEqual(info.returncode, 0, f"ros2 bag info failed: {info.stderr}")
        mcaps = [name for name in os.listdir(self._bag_dir) if name.endswith(".mcap")]
        self.assertTrue(mcaps, f"no mcap file in {self._bag_dir}")
        mcap_path = os.path.join(self._bag_dir, mcaps[0])
        self.assertGreater(os.path.getsize(mcap_path), 0, f"mcap is empty: {mcap_path}")
        with open(metadata, encoding="utf-8") as metadata_file:
            metadata_text = metadata_file.read()
        counts = _topic_message_counts(metadata_text)
        for topic in REQUIRED_BAG_TOPICS:
            self.assertIn(topic, info.stdout, f"{topic} missing from ros2 bag info")
            self.assertGreater(counts.get(topic, 0), 0, f"{topic} message_count is {counts.get(topic)}")
        _write_log("bag_gz_counts.log", f"{self._bag_dir}\n" + "\n".join(f"{k} {v}" for k, v in sorted(counts.items())))

        env = os.environ.copy()
        probe = subprocess.run(
            ["git", "-C", REPO, "rev-parse", "--is-inside-work-tree"],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        if probe.returncode != 0 or probe.stdout.strip() != "true":
            git_dir = "/tmp/coopfab-git"
            if not os.path.isfile(os.path.join(git_dir, "HEAD")):
                init = subprocess.run(["git", "init", "--bare", git_dir], capture_output=True, text=True, check=False)
                self.assertEqual(init.returncode, 0, f"git init --bare failed: {init.stderr}")
            env["GIT_DIR"] = git_dir
            env["GIT_WORK_TREE"] = REPO
        # `git status --short` hides ignored paths. Matching check E.
        status = subprocess.run(
            ["git", "-C", REPO, "status", "--short"],
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )
        self.assertEqual(status.returncode, 0, f"git status failed: {status.stderr}")
        bag_name = os.path.basename(self._bag_dir)
        for line in status.stdout.splitlines():
            self.assertNotIn("artifacts", line, f"git status shows artifacts: {line}")
            self.assertNotIn(bag_name, line, f"bag shows up in git status: {line}")

    def _assert_geometric_report(self, path, passed, fault):
        self.assertTrue(os.path.isfile(path), path)
        with open(path, encoding="utf-8") as handle:
            document = json.load(handle)
        self.assertEqual(document.get("check_kind"), "simulated_geometric_check")
        self.assertIs(document.get("camera_inspection"), False)
        self.assertEqual(document.get("tolerance", {}).get("label"), "sim-derived")
        self.assertIs(document.get("pass"), passed)
        self.assertEqual(document.get("fault"), fault)
        return document

    def _assert_loop_manifest(self, report_path, result):
        manifest_path = os.path.join(os.path.dirname(report_path), "manifest.json")
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        self.assertEqual(manifest.get("slicer"), "slic3r")
        self.assertEqual(manifest.get("slicer_version"), "1.3.0+dfsg1-5build6")
        self.assertRegex(manifest.get("input_sha256", ""), r"^[0-9a-f]{64}$")
        self.assertRegex(manifest.get("slicer_settings_sha256", ""), r"^[0-9a-f]{64}$")
        self.assertRegex(manifest.get("commit", ""), r"^[0-9a-f]{40}$")
        commit_file = os.path.join(ARTIFACTS, "COMMIT")
        if os.path.isfile(commit_file):
            with open(commit_file, encoding="utf-8") as handle:
                expected = handle.read().strip()
            self.assertEqual(manifest["commit"], expected)
        env_commit = os.environ.get("COOPFAB_COMMIT", "").strip()
        if re.fullmatch(r"[0-9a-f]{40}", env_commit):
            self.assertEqual(manifest["commit"], env_commit)
        self.assertEqual(manifest.get("result"), result)
        bag = manifest.get("bag")
        self.assertIsInstance(bag, str)
        self.assertTrue(bag)

    def _assert_loop_bag(self, report_dir):
        bag_dir = os.path.join(report_dir, "bag")
        metadata = os.path.join(bag_dir, "metadata.yaml")
        self.assertTrue(os.path.isfile(metadata), f"loop bag metadata missing under {bag_dir}")
        info = subprocess.run(
            ["ros2", "bag", "info", bag_dir],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(info.returncode, 0, f"loop bag info failed: {info.stderr}")
        with open(metadata, encoding="utf-8") as handle:
            counts = _topic_message_counts(handle.read())
        for topic in (
            "/joint_states",
            "/coopfab/deposited_path",
            "/coopfab/commanded_extrusion_rate",
            "/coopfab/commanded_tcp_speed",
            "/monitored_planning_scene",
        ):
            self.assertGreater(counts.get(topic, 0), 0, f"{topic} message_count is {counts.get(topic)}")

    def _check_i_loop(self):
        self._publish_command("start_i")
        line = self._wait_status("I done", 300.0)
        fields = _fields(line)
        self.assertEqual(fields.get("pass"), "true", line)
        self.assertGreaterEqual(int(fields.get("layers", "0")), 2, line)
        self.assertGreater(int(fields.get("goals", "0")), 0, line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertGreaterEqual(document.get("layers", 0), 2)
        self._assert_loop_manifest(report_path, "pass")
        self._assert_loop_bag(os.path.dirname(report_path))
        status = self._status_lines()
        self.assertIn("scene_object id=placeholder_build_surface_i", status)
        self.assertIn("scene_object id=deposited_layer_i_0", status)
        self.assertIn("scene_object id=deposited_layer_i_1", status)
        _write_log("check_i.log", f"Check I: pass {line}")

    def _check_j_reject(self):
        self._publish_command("start_j")
        line = self._wait_status("J rejected", 180.0)
        fields = _fields(line)
        self.assertEqual(fields.get("reason"), "unreachable", line)
        self.assertEqual(fields.get("detail"), "out_of_bounds", line)
        self.assertEqual(fields.get("goals"), "0", line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=False, fault=None)
        self.assertEqual(document.get("reason"), "unreachable")
        self.assertEqual(document.get("detail"), "out_of_bounds")
        self.assertEqual(document.get("layers"), 0)
        self._assert_loop_manifest(report_path, "rejected")
        _write_log("check_j.log", f"Check J: pass {line}")

    def _check_k_fault(self):
        before = len(self._status)
        self._publish_command("start_k")
        line = self._wait_status("K done", 300.0)
        fields = _fields(line)
        self.assertEqual(fields.get("pass"), "false", line)
        self.assertEqual(fields.get("fault"), "dropped_extrusion_rate", line)
        self.assertGreater(int(fields.get("goals", "0")), 0, line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=False, fault="dropped_extrusion_rate")
        self.assertEqual(document.get("reason"), "no_deposited_path")
        self.assertEqual(document.get("commanded_extrusion_rate_m_s"), 0.0)
        self._assert_loop_manifest(report_path, "fail")
        k_lines = [text for _stamp, text in list(self._status)[before:]]
        self.assertIn("scene_object id=placeholder_build_surface_k", k_lines)
        self.assertFalse(
            any(text.startswith("scene_object id=deposited_layer_k") for text in k_lines),
            k_lines,
        )
        _write_log("check_k.log", f"Check K: pass {line}")

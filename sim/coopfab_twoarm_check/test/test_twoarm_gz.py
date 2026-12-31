# SPDX-License-Identifier: Apache-2.0
"""Launch test for the headless Gazebo dual SO-101 bringup.

Checks F-Q run against launch/headless_gz.launch.py, not the mock launch.
A-E stay in test_twoarm.py.

Check G's Cartesian tolerance is a budget measured on this sim (Gazebo
Harmonic, Bullet Featherstone, gz_ros2_control position-to-velocity loop
with position_proportional_gain 0.5 at the 50 Hz controller update).
It is not a hardware repeatability spec.

Check J proves the arms did not move by the joint-position span on this
node's own /joint_states subscription and in the loop bag. goals=0 is
recorded and is not that proof.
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
from rclpy.executors import SingleThreadedExecutor
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from coopfab_twoarm_check.bag_wait import (
    BagWaitError,
    EchoWatch,
    count_closed_topics,
    recorder_command,
    require_recorded_messages,
    run_retrying,
    wait_for_messages,
    wait_for_subscriptions,
)
from coopfab_twoarm_check.cm_client import call_bounded, require_patched_rmw, switch_idempotent
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.events.process import ProcessExited
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from moveit_msgs.msg import PlanningSceneComponents, RobotState
from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetStateValidity
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from coopfab_twoarm_check.coop import CLEARANCE_THRESHOLD_M, GATE_LABEL, NO_MOTION_JOINT_SPAN_RAD
from coopfab_twoarm_check.overhang import (
    OVERHANG_CLEARANCE_GATE_M,
    OVERHANG_TRACK_PEAK_BUDGET_M,
    OVERHANG_TRACK_RMS_BUDGET_M,
    SUPPORT_HOLD_TOLERANCE_M,
    VERTICAL_SEPARATION_MIN_M,
)
from coopfab_twoarm_check.toolpath import (
    ARM_JOINT_SUFFIXES,
    COMMAND_TOPIC,
    DEPOSITED_TOPIC,
    DESIRED_TOPIC,
    MIN_LINE_M,
    g_wait_outcome,
    in_band,
)
from coopfab_twoarm_check.pipeline import (
    COMPONENT_ID,
    FUNCTIONAL_RESULT_TOPIC,
    FUNCTIONAL_TRIGGER_TOPIC,
    JIG_ID,
    PIPELINE_PLACEMENT_BUDGET_M,
    PIPELINE_PRINT_PEAK_BUDGET_M,
    PIPELINE_PRINT_RMS_BUDGET_M,
    PIPELINE_SOLDER_BUDGET_M,
    STAGE_NAMES,
    STAGE_TOOLS,
    SUPPORT_ID,
    TEMP_TOPIC,
    TEMP_WINDOW_C,
)
from coopfab_twoarm_check.tools import (
    RACK_ID,
    SEAT_TOPIC,
    TOOL_APPROACH_BUDGET_M,
    TOOL_SEAT_BUDGET_M,
    TOOL_TRACK_PEAK_BUDGET_M,
    TOOL_TRACK_RMS_BUDGET_M,
    object_id,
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
ARM_JOINT_NAMES = tuple(
    f"{side}_{suffix}" for side in ("left", "right") for suffix in ARM_JOINT_SUFFIXES
)


def _bag_joint_span(bag_dir, names):
    """Max |joint change| from the first complete sample in a loop bag.

    Returns (span_rad or None, /joint_states message count, complete samples).
    A missing topic or a single sample is None: that is not a no-motion proof.
    """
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
    wanted = set(names)
    have = {}
    base = None
    span = 0.0
    count = 0
    complete = 0
    while reader.has_next():
        topic, data, _stamp = reader.read_next()
        if topic != "/joint_states":
            continue
        count += 1
        if not isinstance(data, (bytes, bytearray)):
            data = bytes(data)
        msg = deserialize_message(data, JointState)
        for index, name in enumerate(msg.name):
            if name in wanted and index < len(msg.position):
                have[name] = float(msg.position[index])
        if any(name not in have for name in names):
            continue
        complete += 1
        if base is None:
            base = {name: have[name] for name in names}
            continue
        delta = max(abs(have[name] - base[name]) for name in names)
        if delta > span:
            span = delta
    if base is None or complete < 2:
        return None, count, complete
    return span, count, complete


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
        self._spanning = False
        self._span_names = ()
        self._span_base = None
        self._span_max = 0.0
        self._span_complete = 0
        self.bag_note = None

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
        self._note_span()
        note = self.bag_note
        if note is not None:
            note("/joint_states")

    def start_span(self, names):
        """Begin an independent no-motion window over these joint names."""
        self._span_names = tuple(names)
        self._span_base = None
        self._span_max = 0.0
        self._span_complete = 0
        self._spanning = True

    def stop_span(self):
        self._spanning = False

    def span_rad(self):
        """Max |Δ| from the first complete sample. None until two exist."""
        if self._span_complete < 2 or self._span_base is None:
            return None
        return self._span_max

    def _note_span(self):
        if not self._spanning or not self._span_names:
            return
        if any(name not in self._pos for name in self._span_names):
            return
        self._span_complete += 1
        if self._span_base is None:
            self._span_base = {name: self._pos[name] for name in self._span_names}
            return
        delta = max(abs(self._pos[name] - self._span_base[name]) for name in self._span_names)
        if delta > self._span_max:
            self._span_max = delta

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
    """Checks F through N. One method so the bag and the faults stay ordered."""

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
        self._scene = self.node.create_client(GetPlanningScene, "/get_planning_scene")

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
        # N before L. Q before M: M leaves the right trajectory controller
        # inactive. O reactivates it. P deactivates it again and is last.
        self._check_n_intrusion()
        self._check_l_cooperative()
        self._check_q_refuse()
        self._check_m_reassign()
        self._check_o_overhang()
        self._check_p_support_loss()
        # S before R: R mounts print_head. T swaps back and faults.
        self._check_s_wrong_tool()
        self._check_r_swap()
        self._check_t_fault()
        # U is a full pass. V is a second job that halts at the solder gate.
        self._check_u_pipeline()
        self._check_v_fault()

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
        self._bag_log_path = log_path
        self._bag_log = open(log_path, "w", encoding="utf-8", buffering=1)
        self._bag_counts = None
        self._bag_witnesses = []
        self._bag = subprocess.Popen(
            recorder_command(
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
                    *REQUIRED_BAG_TOPICS,
                ]
            ),
            stdout=self._bag_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            wait_for_subscriptions(
                REQUIRED_BAG_TOPICS,
                self._read_bag_log,
                now=time.monotonic,
                sleep=self._bag_sleep,
                poll_exited=lambda: self._bag is None or self._bag.poll() is not None,
                timeout_s=BRINGUP_TIMEOUT_S,
            )
            self._open_gz_bag_witnesses()
        except Exception:
            self._stop_bag()
            raise

    def _note_bag(self, topic):
        counts = getattr(self, "_bag_counts", None)
        if not counts or topic not in counts:
            return
        counts[topic] += 1

    def _bag_sleep(self, seconds):
        end = time.monotonic() + max(0.0, float(seconds))
        while time.monotonic() < end:
            self._spin_once()
            if time.monotonic() >= end:
                break

    def _read_bag_log(self):
        path = getattr(self, "_bag_log_path", None)
        if not path:
            return ""
        try:
            with open(path, encoding="utf-8", errors="replace") as handle:
                return handle.read()
        except OSError:
            return ""

    def _open_gz_bag_witnesses(self):
        """Count topics the F–H bag assertion reads.

        Joints reuse the existing subscription. Clock, the deposited path,
        and the watchdog are witnessed by ``ros2 topic echo --once`` so
        this executor does not take those callbacks during check G.
        An echo that exits because the type is not known yet is started
        again. One failed exit is not a missing message.
        """
        self._bag_counts = {topic: 0 for topic in REQUIRED_BAG_TOPICS}
        self._joints.bag_note = self._note_bag
        self._bag_echoes = {}
        self._echo_specs = {}
        self._echo_watches = {}
        self._echo_handles = {}
        self._bag_echo_logs = []
        self._start_topic_echo("/clock", "best_effort", "volatile")
        self._start_topic_echo(DEPOSITED_TOPIC, "reliable", "volatile")
        self._start_topic_echo("/coopfab/watchdog", "reliable", "volatile")

    def _start_topic_echo(self, topic, reliability, durability):
        self._echo_specs[topic] = (reliability, durability)
        handle = self._echo_handles.get(topic)
        if handle is None:
            safe = topic.strip("/").replace("/", "_")
            handle = open(
                os.path.join(ARTIFACTS, "logs", f"bag_echo_{safe}.log"),
                "a",
                encoding="utf-8",
            )
            self._echo_handles[topic] = handle
            self._bag_echo_logs.append(handle)
        proc = subprocess.Popen(
            [
                "ros2",
                "topic",
                "echo",
                "--once",
                "--qos-reliability",
                reliability,
                "--qos-durability",
                durability,
                topic,
            ],
            stdout=handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        self._bag_echoes[topic] = proc
        if topic not in self._echo_watches:
            self._echo_watches[topic] = EchoWatch()

    def _read_echo_log(self, topic):
        handle = self._echo_handles.get(topic)
        if handle is None:
            return ""
        try:
            handle.flush()
            with open(handle.name, encoding="utf-8", errors="replace") as log:
                return log.read()
        except OSError:
            return ""

    def _bag_message_counts(self):
        counts = getattr(self, "_bag_counts", None) or {}
        now = time.monotonic()
        for topic, proc in list(getattr(self, "_bag_echoes", {}).items()):
            watch = self._echo_watches.get(topic)
            if watch is None:
                continue
            returncode = None if proc.poll() is None else proc.returncode
            action = watch.observe(returncode, self._read_echo_log(topic), now)
            if action == "seen":
                counts[topic] = 1
            elif action == "restart":
                reliability, durability = self._echo_specs[topic]
                self._start_topic_echo(topic, reliability, durability)
        return counts

    def _close_bag_witnesses(self):
        if getattr(self, "_joints", None) is not None:
            self._joints.bag_note = None
        for proc in getattr(self, "_bag_echoes", {}).values():
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        pass
        self._bag_echoes = {}
        for handle in getattr(self, "_bag_echo_logs", ()):
            handle.close()
        self._bag_echo_logs = []
        self._echo_handles = {}

    def _stop_bag(self):
        proc = getattr(self, "_bag", None)
        if proc is None:
            self._close_bag_witnesses()
            self._bag_counts = None
            return
        error = None
        try:
            if proc.poll() is None and getattr(self, "_bag_counts", None) is not None:
                try:
                    # Retry an unknown-type echo inside this wait. The closed
                    # bag, read after the recorder stops, is the pass/fail count.
                    wait_for_messages(
                        REQUIRED_BAG_TOPICS,
                        self._bag_message_counts,
                        now=time.monotonic,
                        sleep=self._bag_sleep,
                        poll_exited=lambda: self._bag is None or self._bag.poll() is not None,
                    )
                except BagWaitError:
                    pass
        except Exception as exc:
            error = exc
        finally:
            self._close_bag_witnesses()
            self._bag_counts = None
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    try:
                        proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        pass
            if self._bag_log is not None:
                self._bag_log.close()
                self._bag_log = None
            self._bag = None
        if error is not None:
            raise error

    def _ros_bag_info(self, bag_dir):
        """Run ``ros2 bag info``. A non-zero exit is retried a bounded number of times."""

        def run():
            proc = subprocess.run(
                ["ros2", "bag", "info", bag_dir],
                capture_output=True,
                text=True,
                check=False,
            )
            return proc.returncode, proc.stdout or "", proc.stderr or ""

        return run_retrying(run, self._bag_sleep)

    def _recorded_counts(self, bag_dir, required):
        """Pass/fail counts from footered mcap pieces. Names a topic that is absent."""
        counts = count_closed_topics(bag_dir)
        try:
            require_recorded_messages(counts, required)
        except BagWaitError as exc:
            self.fail(str(exc))
        return counts

    def _check_bag_and_gitignore(self):
        self.assertIsNotNone(self._bag_dir, "bag directory was not set")
        self.assertTrue(self._bag_dir.startswith(ARTIFACTS + os.sep), f"bag is outside artifacts: {self._bag_dir}")
        metadata = os.path.join(self._bag_dir, "metadata.yaml")
        self.assertTrue(os.path.isfile(metadata), f"rosbag2 metadata missing under {self._bag_dir}")
        returncode, stdout, stderr = self._ros_bag_info(self._bag_dir)
        info_path = os.path.join(ARTIFACTS, "logs", "bag_gz_info.log")
        with open(info_path, "w", encoding="utf-8") as handle:
            handle.write(stdout)
            handle.write(stderr)
        self.assertEqual(returncode, 0, f"ros2 bag info failed: {stderr}")
        mcaps = [name for name in os.listdir(self._bag_dir) if name.endswith(".mcap")]
        self.assertTrue(mcaps, f"no mcap file in {self._bag_dir}")
        mcap_path = os.path.join(self._bag_dir, mcaps[0])
        self.assertGreater(os.path.getsize(mcap_path), 0, f"mcap is empty: {mcap_path}")
        counts = self._recorded_counts(self._bag_dir, REQUIRED_BAG_TOPICS)
        for topic in REQUIRED_BAG_TOPICS:
            self.assertIn(topic, stdout, f"{topic} missing from ros2 bag info")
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
        returncode, _stdout, stderr = self._ros_bag_info(bag_dir)
        self.assertEqual(returncode, 0, f"loop bag info failed: {stderr}")
        self._recorded_counts(
            bag_dir,
            (
                "/joint_states",
                "/coopfab/deposited_path",
                "/coopfab/commanded_extrusion_rate",
                "/coopfab/commanded_tcp_speed",
                "/monitored_planning_scene",
            ),
        )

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
        # goals stays 0 because the unreachable plate never sends a trajectory.
        # The proof is the joint span below, on this subscription and in the bag.
        self._joints.start_span(ARM_JOINT_NAMES)
        self._publish_command("start_j")
        line = self._wait_status("J rejected", 180.0)
        live_span = self._joints.span_rad()
        live_complete = self._joints._span_complete
        self._joints.stop_span()
        fields = _fields(line)
        self.assertEqual(fields.get("reason"), "unreachable", line)
        self.assertEqual(fields.get("detail"), "out_of_bounds", line)
        self.assertEqual(fields.get("goals"), "0", line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=False, fault=None)
        self.assertEqual(document.get("reason"), "unreachable")
        self.assertEqual(document.get("detail"), "out_of_bounds")
        self.assertEqual(document.get("layers"), 0)
        self.assertEqual(document.get("no_motion_label"), GATE_LABEL)
        report_span = document.get("joint_span_rad")
        self.assertIsNotNone(report_span, document)
        self.assertLessEqual(float(report_span), NO_MOTION_JOINT_SPAN_RAD, document)
        self.assertIsNotNone(
            live_span,
            f"live /joint_states span is missing ({live_complete} complete samples)",
        )
        self.assertLessEqual(live_span, NO_MOTION_JOINT_SPAN_RAD, "live joint span during J")
        self._assert_loop_manifest(report_path, "rejected")
        bag_dir = os.path.join(os.path.dirname(report_path), "bag")
        bag_span, bag_count, bag_complete = self._assert_bag_joint_span(bag_dir)
        _write_log(
            "check_j.log",
            "Check J: pass "
            f"live_span_rad={live_span:.6f} live_samples={live_complete} "
            f"bag_span_rad={bag_span:.6f} bag_joint_states={bag_count} "
            f"bag_complete={bag_complete} report_span_rad={float(report_span):.6f} "
            f"goals={fields.get('goals')} {line}",
        )

    def _assert_bag_joint_span(self, bag_dir):
        metadata = os.path.join(bag_dir, "metadata.yaml")
        self.assertTrue(os.path.isfile(metadata), f"loop bag metadata missing under {bag_dir}")
        self._recorded_counts(bag_dir, ("/joint_states",))
        try:
            span, count, complete = _bag_joint_span(bag_dir, ARM_JOINT_NAMES)
        except Exception as exc:
            self.fail(f"could not read /joint_states from {bag_dir}: {exc}")
        self.assertGreater(count, 1, f"/joint_states count in {bag_dir} is {count}")
        self.assertIsNotNone(
            span,
            f"bag joint span is missing (messages={count}, complete={complete}) in {bag_dir}",
        )
        self.assertLessEqual(span, NO_MOTION_JOINT_SPAN_RAD, f"bag joint span in {bag_dir}")
        return span, count, complete

    def _status_since(self, index):
        return [text for _stamp, text in self._status[index:]]

    def _assert_no_motion(self, bag_dir, live_span, detail):
        self.assertIsNotNone(live_span, f"live joint span missing during {detail}")
        self.assertLessEqual(live_span, NO_MOTION_JOINT_SPAN_RAD, f"live joint span during {detail}")
        return self._assert_bag_joint_span(bag_dir)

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

    def _check_n_intrusion(self):
        before = len(self._status)
        self._joints.start_span(ARM_JOINT_NAMES)
        self._publish_command("start_n")
        line = self._wait_status("N refused", 180.0)
        live_span = self._joints.span_rad()
        live_complete = self._joints._span_complete
        self._joints.stop_span()
        fields = _fields(line)
        self.assertEqual(fields.get("arm"), "right", line)
        self.assertEqual(fields.get("holder"), "left", line)
        self.assertEqual(fields.get("reason"), "locked", line)
        self.assertEqual(fields.get("goals"), "0", line)
        target = (float(fields["x"]), float(fields["y"]), float(fields["z"]))
        self.assertTrue(in_band(target), f"intrusion target {target} is outside the band")
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertEqual(document.get("check"), "N")
        self.assertIs(document.get("refused"), True)
        self.assertEqual(document.get("holder"), "left")
        self.assertEqual(document.get("no_motion_label"), GATE_LABEL)
        self.assertEqual(document.get("zone_lock", {}).get("violation_count"), 0)
        report_span = document.get("joint_span_rad")
        self.assertIsNotNone(report_span, document)
        self.assertLessEqual(float(report_span), NO_MOTION_JOINT_SPAN_RAD, document)
        window = self._status_since(before)
        self.assertTrue(
            any(
                text.startswith("lock refuse ") and "arm=right" in text and "reason=locked" in text
                for text in window
            ),
            window,
        )
        self.assertTrue(any(text.startswith("lock grant ") and "arm=left" in text for text in window), window)
        self.assertFalse(
            any(
                text.startswith("coop approach ")
                or text.startswith("trace_begin ")
                or text.startswith("loop_approach ")
                for text in window
            ),
            window,
        )
        bag_dir = os.path.join(os.path.dirname(report_path), "bag")
        bag_span, bag_count, bag_complete = self._assert_no_motion(bag_dir, live_span, "N")
        manifest_path = os.path.join(os.path.dirname(report_path), "manifest.json")
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        self.assertEqual(manifest.get("result"), "pass")
        self.assertEqual(manifest.get("executed_path"), "none")
        self.assertNotIn("slicer", manifest)
        seam = manifest.get("seam") or {}
        self.assertEqual(seam.get("parity"), "not_claimed")
        self.assertIn("NoodlePrint", seam.get("citation", ""))
        _write_log(
            "check_n.log",
            "Check N: pass "
            f"live_span_rad={live_span:.6f} live_samples={live_complete} "
            f"bag_span_rad={bag_span:.6f} bag_joint_states={bag_count} "
            f"bag_complete={bag_complete} report_span_rad={float(report_span):.6f} "
            f"goals={fields.get('goals')} {line}",
        )

    def _assert_coop_clearance(self, document):
        clearance = document.get("clearance") or {}
        self.assertEqual(clearance.get("label"), GATE_LABEL)
        self.assertGreater(clearance.get("samples") or 0, 0, document)
        minimum = clearance.get("minimum_m")
        self.assertIsNotNone(minimum, document)
        self.assertTrue(math.isfinite(float(minimum)), document)
        self.assertGreater(
            float(minimum),
            CLEARANCE_THRESHOLD_M,
            f"clearance {minimum} m is not above {CLEARANCE_THRESHOLD_M} m",
        )
        return float(minimum)

    def _assert_seam_manifest(self, report_path, result):
        self._assert_loop_manifest(report_path, result)
        manifest_path = os.path.join(os.path.dirname(report_path), "manifest.json")
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        self.assertEqual(manifest.get("executed_path"), "seam_generator")
        seam = manifest.get("seam") or {}
        self.assertEqual(seam.get("style"), "rectangular_tabs")
        self.assertEqual(seam.get("parity"), "not_claimed")
        self.assertIn("NoodlePrint", seam.get("citation", ""))
        for key in ("tooth_pitch_m", "tooth_depth_m", "layer_count", "origin_x_m", "seam_y_m"):
            self.assertIn(key, seam, seam)
        return manifest

    def _check_l_cooperative(self):
        before = len(self._status)
        self._publish_command("start_l")
        line = self._wait_status("L done", 600.0)
        fields = _fields(line)
        self.assertEqual(fields.get("pass"), "true", line)
        self.assertGreater(int(fields.get("goals", "0")), 0, line)
        self.assertEqual(fields.get("violations"), "0", line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertEqual(document.get("check"), "L")
        for arm in ("left", "right"):
            block = document.get("arms", {}).get(arm) or {}
            self.assertIs(block.get("pass"), True, document.get("arms"))
            self.assertGreaterEqual(block.get("deposited_points") or 0, 2, block)
        seam = document.get("seam") or {}
        self.assertIs(seam.get("interlocking"), True, seam)
        self.assertIs(seam.get("covered"), True, seam)
        self.assertGreater(seam.get("measured_overlap_m") or 0.0, 0.0, seam)
        self.assertEqual(document.get("zone_lock", {}).get("violation_count"), 0)
        grants = document.get("zone_lock", {}).get("grants") or []
        releases = document.get("zone_lock", {}).get("releases") or []
        self.assertGreater(len(grants), 0, document.get("zone_lock"))
        self.assertEqual(len(grants), len(releases), document.get("zone_lock"))
        scheduler = document.get("scheduler") or {}
        self.assertEqual(scheduler.get("reassigned"), [])
        self.assertEqual(scheduler.get("unreachable"), [])
        minimum = self._assert_coop_clearance(document)
        self._assert_seam_manifest(report_path, "pass")
        self._assert_loop_bag(os.path.dirname(report_path))
        window = self._status_since(before)
        lock_lines = [text for text in window if text.startswith("lock ")]
        self.assertTrue(any(text.startswith("lock grant ") for text in window), lock_lines or window[-12:])
        self.assertTrue(any(text.startswith("lock release ") for text in window), lock_lines or window[-12:])
        _write_log(
            "check_l.log",
            "Check L: pass "
            f"clearance_m={minimum:.6f} threshold_m={CLEARANCE_THRESHOLD_M:.6f} "
            f"violations=0 seam_overlap_m={seam.get('measured_overlap_m')} "
            f"coverage={seam.get('coverage_fraction')} grants={len(grants)} "
            f"releases={len(releases)} {line}",
        )

    def _check_m_reassign(self):
        before = len(self._status)
        self._publish_command("start_m")
        started = self._wait_status("M motion started", 600.0)
        fields = _fields(started)
        moving = fields["moving"]
        watch = fields["fault_watch"]
        self.assertEqual(moving, "left", started)
        self.assertEqual(watch, "right_joint_trajectory_controller", started)
        at_inject = self._fk_point(moving)
        self.assertTrue(in_band(at_inject), f"left nozzle {at_inject} was outside the band at the fault")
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
        settled = self._fk_point(moving)
        travel = _dist(at_inject, settled)
        # The watched extrude is a few millimetres stretched so the fault can
        # land. Do not require a long remainder the way check H does.
        self.assertLess(travel, 0.025, f"{moving} arm travelled {travel:.4f} m after the fault")
        done_stop = self._wait_status("M stopped", 30.0)
        self.assertIn(moving, done_stop)
        line = self._wait_status("M done", 600.0)
        done = _fields(line)
        self.assertEqual(done.get("pass"), "true", line)
        self.assertEqual(done.get("violations"), "0", line)
        report_path = done["report"]
        document = self._assert_geometric_report(
            report_path,
            passed=True,
            fault="right_arm_controller_deactivated",
        )
        self.assertEqual(document.get("check"), "M")
        safe = document.get("safe_stop") or {}
        self.assertEqual(safe.get("arm"), "left", safe)
        self.assertIs(safe.get("in_band"), True, safe)
        for arm in ("left", "right"):
            block = document.get("arms", {}).get(arm) or {}
            self.assertGreaterEqual(block.get("deposited_points") or 0, 2, block)
        self.assertEqual(document.get("zone_lock", {}).get("violation_count"), 0)
        scheduler = document.get("scheduler") or {}
        reassigned = scheduler.get("reassigned") or []
        failed = scheduler.get("unreachable") or []
        self.assertGreater(len(reassigned), 0, scheduler)
        for cell in reassigned:
            self.assertEqual(cell.get("state"), "done", cell)
            self.assertEqual(cell.get("executed_by"), "left", cell)
        self.assertGreater(len(failed), 0, scheduler)
        for cell in failed:
            self.assertEqual(cell.get("reason"), "unreachable", cell)
        minimum = self._assert_coop_clearance(document)
        self._assert_seam_manifest(report_path, "pass")
        self._assert_loop_bag(os.path.dirname(report_path))
        window = self._status_since(before)
        lock_lines = [text for text in window if text.startswith("lock ") or text.startswith("M reassigned ")]
        self.assertTrue(any(text.startswith("lock grant ") for text in window), lock_lines or window[-12:])
        self.assertTrue(any(text.startswith("lock release ") for text in window), lock_lines or window[-12:])
        self.assertTrue(any(text.startswith("M reassigned ") for text in window), lock_lines or window[-12:])
        _write_log(
            "check_m.log",
            "Check M: pass "
            f"travel_m={travel:.4f} clearance_m={minimum:.6f} "
            f"threshold_m={CLEARANCE_THRESHOLD_M:.6f} "
            f"reassigned={len(reassigned)} failed={len(failed)} "
            f"safe_stop_in_band=true {line}",
        )

    def _check_q_refuse(self):
        # goals stays 0 because the refusal sends no trajectory. The proof is
        # the joint span on this subscription and in the bag.
        before = len(self._status)
        self._joints.start_span(ARM_JOINT_NAMES)
        self._publish_command("start_q")
        line = self._wait_status("Q refused", 180.0)
        live_span = self._joints.span_rad()
        live_complete = self._joints._span_complete
        self._joints.stop_span()
        fields = _fields(line)
        self.assertEqual(fields.get("arm"), "left", line)
        self.assertEqual(fields.get("reason"), "overhang_without_support", line)
        self.assertEqual(fields.get("support_in_position"), "false", line)
        self.assertEqual(fields.get("goals"), "0", line)
        self.assertGreater(float(fields["dist_m"]), SUPPORT_HOLD_TOLERANCE_M, line)
        support = (float(fields["x"]), float(fields["y"]), float(fields["z"]))
        self.assertTrue(in_band(support), f"support pose {support} is outside the band")
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertEqual(document.get("check"), "Q")
        self.assertEqual(document.get("status"), "refused")
        self.assertIs(document.get("refused"), True)
        self.assertIs(document.get("support_in_position"), False)
        self.assertEqual(document.get("goals_sent"), 0)
        self.assertEqual(document.get("no_motion_label"), GATE_LABEL)
        report_span = document.get("joint_span_rad")
        self.assertIsNotNone(report_span, document)
        self.assertLessEqual(float(report_span), NO_MOTION_JOINT_SPAN_RAD, document)
        window = self._status_since(before)
        self.assertTrue(
            any(text.startswith("paired refuse ") and "reason=overhang_without_support" in text for text in window),
            window,
        )
        self.assertFalse(
            any(
                text.startswith("coop approach ")
                or text.startswith("overhang base_printed ")
                or text.startswith("overhang support_pose ")
                or text.startswith("paired grant ")
                or text.startswith("trace_begin ")
                or text.startswith("jacobian execute ")
                for text in window
            ),
            window,
        )
        bag_dir = os.path.join(os.path.dirname(report_path), "bag")
        bag_span, bag_count, bag_complete = self._assert_no_motion(bag_dir, live_span, "Q")
        manifest_path = os.path.join(os.path.dirname(report_path), "manifest.json")
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        self.assertEqual(manifest.get("result"), "pass")
        self.assertEqual(manifest.get("executed_path"), "none")
        self.assertNotIn("slicer", manifest)
        overhang = manifest.get("overhang") or {}
        self.assertEqual(overhang.get("style"), "base_plus_cantilever")
        self.assertEqual((overhang.get("support_tip") or {}).get("frame"), "right_nozzle_tcp")
        _write_log(
            "check_q.log",
            "Check Q: pass "
            f"live_span_rad={live_span:.6f} live_samples={live_complete} "
            f"bag_span_rad={bag_span:.6f} bag_joint_states={bag_count} "
            f"bag_complete={bag_complete} report_span_rad={float(report_span):.6f} "
            f"dist_m={fields.get('dist_m')} goals={fields.get('goals')} {line}",
        )

    def _assert_overhang_clearance(self, document):
        clearance = document.get("clearance") or {}
        self.assertEqual(clearance.get("label"), GATE_LABEL)
        self.assertEqual(clearance.get("scope"), "tip_to_tip")
        self.assertEqual(clearance.get("pair"), "left_nozzle_tcp_to_right_nozzle_tcp")
        self.assertEqual(clearance.get("planning_collision"), "moveit_full_arm")
        self.assertGreater(clearance.get("samples") or 0, 0, document)
        minimum = clearance.get("minimum_m")
        self.assertIsNotNone(minimum, document)
        self.assertGreater(
            float(minimum),
            OVERHANG_CLEARANCE_GATE_M,
            f"tip clearance {minimum} m is not above {OVERHANG_CLEARANCE_GATE_M} m",
        )
        return float(minimum)

    def _assert_overhang_manifest(self, report_path, result):
        self._assert_loop_manifest(report_path, result)
        manifest_path = os.path.join(os.path.dirname(report_path), "manifest.json")
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        self.assertEqual(manifest.get("executed_path"), "overhang_generator")
        overhang = manifest.get("overhang") or {}
        self.assertEqual(overhang.get("style"), "base_plus_cantilever")
        self.assertEqual(overhang.get("clearance_scope"), "tip_to_tip")
        self.assertEqual(overhang.get("planning_collision"), "moveit_full_arm")
        tip = overhang.get("support_tip") or {}
        self.assertEqual(tip.get("frame"), "right_nozzle_tcp")
        self.assertEqual(tip.get("offset_m"), [0.0, 0.0, 0.01])
        return manifest

    def _check_o_overhang(self):
        before = len(self._status)
        self._publish_command("start_o")
        line = self._wait_status("O done", 600.0)
        fields = _fields(line)
        self.assertEqual(fields.get("pass"), "true", line)
        self.assertEqual(fields.get("status"), "completed", line)
        self.assertEqual(fields.get("unapproved"), "0", line)
        self.assertGreater(int(fields.get("goals", "0")), 0, line)
        self.assertGreaterEqual(int(fields.get("grants", "0")), 1, line)
        self.assertGreaterEqual(int(fields.get("ready", "0")), 1, line)
        self.assertGreaterEqual(int(fields.get("releases", "0")), 1, line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertEqual(document.get("check"), "O")
        self.assertEqual(document.get("status"), "completed")
        self.assertIs(document.get("base_printed"), True, document)
        self.assertIs(document.get("support_settled"), True, document)
        self.assertGreaterEqual(document.get("base_points") or 0, 2, document)
        separation = document.get("vertical_separation_m")
        self.assertIsNotNone(separation, document)
        self.assertGreaterEqual(float(separation), VERTICAL_SEPARATION_MIN_M, document)
        tracking = document.get("overhang_tracking") or {}
        self.assertIs(tracking.get("pass"), True, tracking)
        self.assertLessEqual(float(tracking["peak_m"]), OVERHANG_TRACK_PEAK_BUDGET_M, tracking)
        self.assertLessEqual(float(tracking["rms_m"]), OVERHANG_TRACK_RMS_BUDGET_M, tracking)
        hold = document.get("support_hold") or {}
        self.assertIs(hold.get("pass"), True, hold)
        self.assertLessEqual(float(hold["peak_m"]), SUPPORT_HOLD_TOLERANCE_M, hold)
        self.assertLessEqual(float(hold["rms_m"]), SUPPORT_HOLD_TOLERANCE_M, hold)
        self.assertEqual(document.get("unapproved_simultaneous_band_entries"), 0)
        self.assertEqual(document.get("zone_lock", {}).get("violation_count"), 0)
        paired = document.get("paired_mode") or {}
        self.assertGreaterEqual(paired.get("grants") or 0, 1, paired)
        self.assertGreaterEqual(paired.get("support_ready_checks") or 0, 1, paired)
        self.assertGreaterEqual(paired.get("releases") or 0, 1, paired)
        minimum = self._assert_overhang_clearance(document)
        self._assert_overhang_manifest(report_path, "pass")
        self._assert_loop_bag(os.path.dirname(report_path))
        window = self._status_since(before)
        self.assertTrue(any(text.startswith("overhang base_printed ") for text in window), window[-20:])
        self.assertTrue(any(text.startswith("paired support_ready ") for text in window), window[-20:])
        self.assertTrue(any(text.startswith("paired grant ") for text in window), window[-20:])
        self.assertTrue(any(text.startswith("paired release ") for text in window), window[-20:])
        _write_log(
            "check_o.log",
            "Check O: pass "
            f"peak_m={tracking.get('peak_m')} rms_m={tracking.get('rms_m')} "
            f"budget_peak_m={OVERHANG_TRACK_PEAK_BUDGET_M} budget_rms_m={OVERHANG_TRACK_RMS_BUDGET_M} "
            f"hold_peak_m={hold.get('peak_m')} hold_rms_m={hold.get('rms_m')} "
            f"hold_budget_m={SUPPORT_HOLD_TOLERANCE_M} "
            f"clearance_m={minimum:.6f} gate_m={OVERHANG_CLEARANCE_GATE_M} scope=tip_to_tip "
            f"separation_m={separation} "
            f"grants={paired.get('grants')} ready={paired.get('support_ready_checks')} "
            f"releases={paired.get('releases')} unapproved=0 {line}",
        )

    def _check_p_support_loss(self):
        before = len(self._status)
        self._publish_command("start_p")
        started = self._wait_status("P motion started", 600.0)
        fields = _fields(started)
        moving = fields["moving"]
        watch = fields["fault_watch"]
        self.assertEqual(moving, "left", started)
        self.assertEqual(watch, "right_joint_trajectory_controller", started)
        at_inject = self._fk_point(moving)
        self.assertTrue(in_band(at_inject), f"left nozzle {at_inject} was outside the band at the fault")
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
        peak_after = self._peak_vel(moving)
        self.assertIsNotNone(
            quiet_since,
            f"{moving} arm velocity did not decay after deactivating {watch}: peak={peak_after:.4f}",
        )
        settled = self._fk_point(moving)
        travel = _dist(at_inject, settled)
        self.assertLess(travel, 0.025, f"{moving} arm travelled {travel:.4f} m after the fault")
        self.assertLessEqual(peak_after, VEL_STOP_RAD_S)
        done_stop = self._wait_status("P stopped", 30.0)
        self.assertIn(moving, done_stop)
        line = self._wait_status("P done", 600.0)
        done = _fields(line)
        self.assertEqual(done.get("pass"), "false", line)
        self.assertEqual(done.get("status"), "interrupted", line)
        self.assertEqual(done.get("fault"), "right_arm_controller_deactivated", line)
        self.assertEqual(done.get("unapproved"), "0", line)
        report_path = done["report"]
        document = self._assert_geometric_report(
            report_path,
            passed=False,
            fault="right_arm_controller_deactivated",
        )
        self.assertEqual(document.get("check"), "P")
        self.assertEqual(document.get("status"), "interrupted")
        self.assertIn("support_lost", document.get("reason") or "", document)
        self.assertEqual(document.get("unapproved_simultaneous_band_entries"), 0)
        paired = document.get("paired_mode") or {}
        self.assertGreaterEqual(paired.get("grants") or 0, 1, paired)
        safe = document.get("safe_stop") or {}
        self.assertEqual(safe.get("arm"), "left", safe)
        self.assertIs(safe.get("in_band"), True, safe)
        self._assert_overhang_manifest(report_path, "fail")
        self._assert_loop_bag(os.path.dirname(report_path))
        window = self._status_since(before)
        self.assertTrue(any(text.startswith("paired grant ") for text in window), window[-20:])
        self.assertTrue(any(text.startswith("paired release ") for text in window), window[-20:])
        _write_log(
            "check_p.log",
            "Check P: pass "
            f"travel_m={travel:.4f} post_stop_vel_rad_s={peak_after:.4f} "
            f"fault=right_arm_controller_deactivated status=interrupted "
            f"safe_stop_arm=left safe_stop_in_band=true "
            f"grants={paired.get('grants')} unapproved=0 {line}",
        )

    def _scene_ids(self):
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            | PlanningSceneComponents.WORLD_OBJECT_NAMES
        )
        response = self._call(self._scene, request, 30.0)
        attached = [
            item.object.id for item in response.scene.robot_state.attached_collision_objects
        ]
        world = [item.id for item in response.scene.world.collision_objects]
        return attached, world

    def _assert_tool_bag(self, report_dir, bag_name="bag", seat=False):
        bag_dir = os.path.join(report_dir, bag_name)
        metadata = os.path.join(bag_dir, "metadata.yaml")
        self.assertTrue(os.path.isfile(metadata), f"tool bag metadata missing under {bag_dir}")
        mcaps = [name for name in os.listdir(bag_dir) if name.endswith(".mcap")]
        self.assertTrue(mcaps, f"no mcap in {bag_dir}")
        required = ["/joint_states", "/coopfab/print_status"]
        if seat:
            required.append(SEAT_TOPIC)
        counts = self._recorded_counts(bag_dir, required)
        if seat:
            texts = _bag_strings(bag_dir, SEAT_TOPIC)
            self.assertTrue(texts, f"no {SEAT_TOPIC} payload in {bag_dir}")
            return counts, texts
        return counts, []

    def _assert_tool_manifest(self, report_path, result):
        manifest_path = os.path.join(os.path.dirname(report_path), "manifest.json")
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        self.assertRegex(manifest.get("commit", ""), r"^[0-9a-f]{40}$")
        env_commit = os.environ.get("COOPFAB_COMMIT", "").strip()
        if re.fullmatch(r"[0-9a-f]{40}", env_commit):
            self.assertEqual(manifest["commit"], env_commit)
        self.assertEqual(manifest.get("result"), result)
        self.assertEqual(manifest.get("report"), "report.json")
        swap = manifest.get("tool_swap") or {}
        self.assertEqual(swap.get("label"), "placeholder")
        geometry = swap.get("geometry") or {}
        self.assertEqual(geometry.get("gripper", {}).get("label"), "placeholder")
        self.assertEqual(geometry.get("print_head", {}).get("label"), "placeholder")
        self.assertNotEqual(
            geometry.get("gripper", {}).get("tcp_offset_m"),
            geometry.get("print_head", {}).get("tcp_offset_m"),
        )
        return manifest

    def _check_s_wrong_tool(self):
        self._publish_command("start_tool_setup")
        found = {}

        def _setup_line():
            for _stamp, text in self._status:
                if text.startswith("tool setup failed"):
                    found["fail"] = text
                    return True
                if text.startswith("tool setup ready"):
                    found["line"] = text
                    return True
            return False

        self._spin_until(_setup_line, 420.0, "tool dock was not ready")
        if "fail" in found:
            self.fail(found["fail"])
        setup = found["line"]
        self.assertIn("mounted=gripper", setup)
        before = len(self._status)
        self._joints.start_span(ARM_JOINT_NAMES)
        self._publish_command("start_s")
        line = self._wait_status("S refused", 180.0)
        live_span = self._joints.span_rad()
        live_complete = self._joints._span_complete
        self._joints.stop_span()
        fields = _fields(line)
        self.assertEqual(fields.get("arm"), "left", line)
        self.assertEqual(fields.get("required"), "print_head", line)
        self.assertEqual(fields.get("mounted"), "gripper", line)
        self.assertEqual(fields.get("reason"), "wrong_tool", line)
        self.assertEqual(fields.get("goals"), "0", line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertEqual(document.get("check"), "S")
        self.assertEqual(document.get("status"), "refused")
        self.assertIs(document.get("refused"), True)
        self.assertEqual(document.get("reason"), "wrong_tool")
        self.assertEqual(document.get("goals_sent"), 0)
        self.assertEqual(document.get("mounted_tool", {}).get("left"), "gripper")
        self.assertEqual(document.get("no_motion_label"), GATE_LABEL)
        self.assertEqual(document.get("no_motion_budget_rad"), NO_MOTION_JOINT_SPAN_RAD)
        self.assertEqual(document.get("tolerance", {}).get("label"), "sim-derived")
        report_span = document.get("joint_span_rad")
        self.assertIsNotNone(report_span, document)
        self.assertLessEqual(float(report_span), NO_MOTION_JOINT_SPAN_RAD, document)
        window = self._status_since(before)
        self.assertTrue(any(text.startswith("tool refuse ") for text in window), window)
        self.assertFalse(any(text.startswith("tool move ") for text in window), window)
        self.assertFalse(any(text.startswith("tool segment ") for text in window), window)
        bag_dir = os.path.join(os.path.dirname(report_path), "bag")
        bag_span, bag_count, bag_complete = self._assert_no_motion(bag_dir, live_span, "S")
        self._assert_tool_bag(os.path.dirname(report_path), seat=False)
        manifest = self._assert_tool_manifest(report_path, "pass")
        refusals = (manifest.get("tool_swap") or {}).get("refusals") or []
        self.assertTrue(any(item.get("reason") == "wrong_tool" for item in refusals), manifest)
        _write_log(
            "check_s.log",
            "Check S: pass "
            f"live_span_rad={live_span:.6f} live_samples={live_complete} "
            f"bag_span_rad={bag_span:.6f} bag_joint_states={bag_count} "
            f"bag_complete={bag_complete} report_span_rad={float(report_span):.6f} "
            f"goals=0 reason=wrong_tool {line}",
        )

    def _check_r_swap(self):
        before = len(self._status)
        self._publish_command("start_r")
        line = self._wait_status("R done", 600.0)
        fields = _fields(line)
        self.assertEqual(fields.get("pass"), "true", line)
        self.assertEqual(fields.get("status"), "completed", line)
        self.assertEqual(fields.get("mounted"), "print_head", line)
        self.assertEqual(fields.get("attached"), object_id("print_head"), line)
        self.assertGreater(int(fields.get("goals", "0")), 0, line)
        self.assertGreaterEqual(int(fields.get("approaches", "0")), 2, line)
        self.assertGreaterEqual(int(fields.get("seats", "0")), 2, line)
        self.assertGreaterEqual(int(fields.get("docks", "0")), 1, line)
        self.assertGreaterEqual(int(fields.get("undocks", "0")), 1, line)
        self.assertGreaterEqual(int(fields.get("verifies", "0")), 1, line)
        self.assertGreaterEqual(int(fields.get("departs", "0")), 1, line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertEqual(document.get("check"), "R")
        self.assertEqual(document.get("status"), "completed")
        self.assertEqual(document.get("mounted_tool", {}).get("left"), "print_head")
        self.assertEqual(document.get("attached_collision_id"), object_id("print_head"))
        self.assertEqual(document.get("tcp_offset_m", {}).get("left"), [0.0, 0.0, 0.03])
        self.assertIs(document.get("placeholder"), True)
        self.assertEqual(document.get("geometry_label"), "placeholder")
        sequence = document.get("sequence") or {}
        self.assertGreaterEqual(sequence.get("approaches") or 0, 2, sequence)
        self.assertGreaterEqual(sequence.get("seats") or 0, 2, sequence)
        self.assertGreaterEqual(sequence.get("docks") or 0, 1, sequence)
        self.assertGreaterEqual(sequence.get("undocks") or 0, 1, sequence)
        self.assertGreaterEqual(sequence.get("verifications") or 0, 1, sequence)
        self.assertGreaterEqual(sequence.get("departs") or 0, 1, sequence)
        tolerance = document.get("tolerance") or {}
        self.assertEqual(tolerance.get("label"), "sim-derived")
        self.assertEqual(tolerance.get("approach_m"), TOOL_APPROACH_BUDGET_M)
        self.assertEqual(tolerance.get("seat_m"), TOOL_SEAT_BUDGET_M)
        self.assertEqual(tolerance.get("track_peak_m"), TOOL_TRACK_PEAK_BUDGET_M)
        self.assertEqual(tolerance.get("track_rms_m"), TOOL_TRACK_RMS_BUDGET_M)
        self.assertIsNotNone(document.get("approach_error_m"), document)
        self.assertIsNotNone(document.get("seat_error_m"), document)
        self.assertLessEqual(float(document["approach_error_m"]), TOOL_APPROACH_BUDGET_M, document)
        self.assertLessEqual(float(document["seat_error_m"]), TOOL_SEAT_BUDGET_M, document)
        tracking = document.get("tracking") or {}
        self.assertEqual(tracking.get("label"), "sim-derived")
        self.assertGreaterEqual(tracking.get("samples") or 0, 5, tracking)
        self.assertLessEqual(float(tracking["peak_m"]), TOOL_TRACK_PEAK_BUDGET_M, tracking)
        self.assertLessEqual(float(tracking["rms_m"]), TOOL_TRACK_RMS_BUDGET_M, tracking)
        self.assertEqual(tracking.get("tcp_offset_m"), [0.0, 0.0, 0.03])
        self.assertEqual(tracking.get("tcp_frame"), "left_gripper_frame_link")
        self.assertIs(tracking.get("in_band"), True, tracking)
        self.assertGreaterEqual(float(tracking["length_m"]), MIN_LINE_M, tracking)
        separation = _dist(tracking["start_tip_m"], tracking["start_nozzle_m"])
        self.assertAlmostEqual(separation, 0.02, delta=0.004, msg=tracking)
        events = document.get("events") or []
        kinds = [event.get("kind") for event in events]
        self.assertIn("transition", kinds)
        self.assertIn("dock", kinds)
        self.assertIn("undock", kinds)
        verify = [event for event in events if event.get("kind") == "verify"]
        self.assertEqual(len(verify), 1, events)
        self.assertTrue(verify[0].get("ok"), verify)
        self.assertEqual(verify[0].get("tool_id"), "print_head", verify)
        dock = document.get("dock") or {}
        self.assertEqual(dock.get("label"), "placeholder")
        self.assertEqual(dock.get("rack_id"), RACK_ID)
        attached, world = self._scene_ids()
        self.assertIn(object_id("print_head"), attached, attached)
        self.assertNotIn(object_id("gripper"), attached, attached)
        self.assertIn(object_id("gripper"), world, world)
        self.assertIn(RACK_ID, world, world)
        _counts, seat_text = self._assert_tool_bag(os.path.dirname(report_path), seat=True)
        self.assertTrue(any("tool_id=print_head" in text and "ok=true" in text for text in seat_text), seat_text)
        manifest = self._assert_tool_manifest(report_path, "pass")
        swap = manifest.get("tool_swap") or {}
        self.assertGreaterEqual(len(swap.get("transitions") or []), 1, swap)
        self.assertTrue(swap.get("dock_events"), swap)
        self.assertTrue(any(item.get("ok") for item in (swap.get("verifications") or [])), swap)
        window = self._status_since(before)
        self.assertTrue(any(text.startswith("tool state ") for text in window), window[-30:])
        self.assertTrue(any(text.startswith("tool dock ") for text in window), window[-30:])
        self.assertTrue(any(text.startswith("tool undock ") for text in window), window[-40:])
        self.assertTrue(any(text.startswith("tool verify ") for text in window), window[-40:])
        _write_log(
            "check_r.log",
            "Check R: pass "
            f"approach_m={document['approach_error_m']} budget_m={TOOL_APPROACH_BUDGET_M} "
            f"seat_m={document['seat_error_m']} seat_budget_m={TOOL_SEAT_BUDGET_M} "
            f"peak_m={tracking.get('peak_m')} rms_m={tracking.get('rms_m')} "
            f"samples={tracking.get('samples')} length_m={tracking.get('length_m')} "
            f"approaches={sequence.get('approaches')} seats={sequence.get('seats')} "
            f"docks={sequence.get('docks')} undocks={sequence.get('undocks')} "
            f"verifies={sequence.get('verifications')} departs={sequence.get('departs')} "
            f"goals={fields.get('goals')} {line}",
        )

    def _check_t_fault(self):
        before = len(self._status)
        self._publish_command("start_t")
        halted = self._wait_status("T halted", 600.0)
        halted_fields = _fields(halted)
        self.assertEqual(halted_fields.get("mounted"), "unknown", halted)
        self.assertEqual(halted_fields.get("reason"), "tool_seat_mismatch", halted)
        self.assertEqual(halted_fields.get("departed"), "false", halted)
        self.assertGreater(int(halted_fields.get("goals", "0")), 0, halted)
        attached, _world = self._scene_ids()
        self.assertNotIn(object_id("print_head"), attached, attached)
        self.assertNotIn(object_id("gripper"), attached, attached)
        window = self._status_since(before)
        self.assertFalse(any(text.startswith("tool move step=depart") for text in window), window)
        self._joints.start_span(ARM_JOINT_NAMES)
        self._publish_command("start_t_follow")
        line = self._wait_status("T refused", 180.0)
        live_span = self._joints.span_rad()
        live_complete = self._joints._span_complete
        self._joints.stop_span()
        fields = _fields(line)
        self.assertEqual(fields.get("mounted"), "unknown", line)
        self.assertEqual(fields.get("reason"), "fault", line)
        self.assertEqual(fields.get("refused"), "true", line)
        self.assertEqual(fields.get("goals"), "0", line)
        report_path = fields["report"]
        document = self._assert_geometric_report(
            report_path,
            passed=False,
            fault="tool_seat_mismatch",
        )
        self.assertEqual(document.get("check"), "T")
        self.assertEqual(document.get("status"), "fault")
        self.assertIs(document.get("pass"), False)
        self.assertEqual(document.get("mounted_tool", {}).get("left"), "unknown")
        self.assertIs(document.get("departed"), False)
        self.assertEqual(document.get("safe_state"), "held")
        follow = document.get("follow_up") or {}
        self.assertIs(follow.get("refused"), True, follow)
        self.assertEqual(follow.get("reason"), "fault", follow)
        self.assertEqual(follow.get("goals_sent"), 0, follow)
        self.assertEqual(follow.get("no_motion_label"), GATE_LABEL)
        report_span = follow.get("joint_span_rad")
        self.assertIsNotNone(report_span, document)
        self.assertLessEqual(float(report_span), NO_MOTION_JOINT_SPAN_RAD, document)
        self.assertIsNotNone(live_span, f"live span missing ({live_complete} samples)")
        self.assertLessEqual(live_span, NO_MOTION_JOINT_SPAN_RAD, "live joint span during T follow-up")
        follow_dir = os.path.join(os.path.dirname(report_path), "follow_up_bag")
        bag_span, bag_count, bag_complete = self._assert_no_motion(follow_dir, live_span, "T")
        _counts, seat_text = self._assert_tool_bag(os.path.dirname(report_path), seat=True)
        self.assertTrue(any("ok=false" in text for text in seat_text), seat_text)
        manifest = self._assert_tool_manifest(report_path, "fail")
        self.assertTrue(manifest.get("follow_up_bag"))
        verifications = (manifest.get("tool_swap") or {}).get("verifications") or []
        self.assertTrue(any(item.get("ok") is False for item in verifications), verifications)
        follow_window = self._status_since(before)
        self.assertTrue(any(text.startswith("tool refuse ") for text in follow_window), follow_window[-15:])
        _write_log(
            "check_t.log",
            "Check T: pass "
            f"mounted=unknown reason=tool_seat_mismatch status=fault "
            f"follow_refused=true follow_reason=fault "
            f"live_span_rad={live_span:.6f} live_samples={live_complete} "
            f"bag_span_rad={bag_span:.6f} bag_joint_states={bag_count} "
            f"bag_complete={bag_complete} report_span_rad={float(report_span):.6f} "
            f"departed=false {line}",
        )

    def _stage_map(self, document):
        return {item["name"]: item for item in document.get("stages") or []}

    def _assert_pipeline_manifest(self, report_path, result, check):
        manifest_path = os.path.join(os.path.dirname(report_path), "manifest.json")
        with open(manifest_path, encoding="utf-8") as handle:
            manifest = json.load(handle)
        self.assertRegex(manifest.get("commit", ""), r"^[0-9a-f]{40}$")
        env_commit = os.environ.get("COOPFAB_COMMIT", "").strip()
        if re.fullmatch(r"[0-9a-f]{40}", env_commit):
            self.assertEqual(manifest["commit"], env_commit)
        self.assertEqual(manifest.get("result"), result)
        self.assertEqual(manifest.get("report"), "report.json")
        self.assertEqual(manifest.get("executed_path"), "phase5_pipeline")
        pipeline = manifest.get("pipeline") or {}
        self.assertEqual(pipeline.get("check"), check)
        self.assertEqual(pipeline.get("label"), "placeholder")
        self.assertEqual((pipeline.get("tolerance") or {}).get("label"), "sim-derived")
        geometry = pipeline.get("geometry") or {}
        self.assertEqual(geometry.get("soldering_iron", {}).get("label"), "placeholder")
        self.assertEqual(
            geometry.get("soldering_iron", {}).get("tcp_offset_m"),
            [0.0, 0.0, 0.02],
        )
        return manifest

    def _check_u_pipeline(self):
        before = len(self._status)
        self._publish_command("start_u")
        line = self._wait_status("U done", 600.0)
        fields = _fields(line)
        self.assertEqual(fields.get("pass"), "true", line)
        self.assertEqual(fields.get("status"), "completed", line)
        self.assertEqual(fields.get("failing_stage"), "none", line)
        self.assertEqual(fields.get("not_run"), "none", line)
        self.assertEqual(fields.get("stages"), "5", line)
        report_path = fields["report"]
        document = self._assert_geometric_report(report_path, passed=True, fault=None)
        self.assertEqual(document.get("check"), "U")
        self.assertEqual(document.get("status"), "completed")
        self.assertIs(document.get("placeholder"), True)
        self.assertIsNone(document.get("failing_stage"))
        self.assertEqual(document.get("not_run"), [])
        tolerance = document.get("tolerance") or {}
        self.assertEqual(tolerance.get("label"), "sim-derived")
        self.assertEqual(tolerance.get("print_peak_m"), PIPELINE_PRINT_PEAK_BUDGET_M)
        self.assertEqual(tolerance.get("print_rms_m"), PIPELINE_PRINT_RMS_BUDGET_M)
        self.assertEqual(tolerance.get("placement_m"), PIPELINE_PLACEMENT_BUDGET_M)
        self.assertEqual(tolerance.get("solder_pad_m"), PIPELINE_SOLDER_BUDGET_M)
        self.assertEqual(PIPELINE_PRINT_PEAK_BUDGET_M, TOOL_TRACK_PEAK_BUDGET_M)
        self.assertEqual(PIPELINE_PLACEMENT_BUDGET_M, TOOL_SEAT_BUDGET_M)
        self.assertEqual(PIPELINE_SOLDER_BUDGET_M, TOOL_SEAT_BUDGET_M)
        stages = self._stage_map(document)
        self.assertEqual(list(stages), list(STAGE_NAMES))
        for name in STAGE_NAMES:
            stage = stages[name]
            self.assertIs(stage.get("pass"), True, stage)
            self.assertEqual(stage.get("status"), "passed", stage)
            self.assertIs(stage.get("tool_verified"), True, stage)
            self.assertEqual(stage.get("required_tool"), STAGE_TOOLS[name], stage)
            self.assertEqual(stage.get("exit_mounted"), STAGE_TOOLS[name], stage)
        printed = stages["print"]["metrics"]
        self.assertEqual(printed.get("label"), "sim-derived")
        self.assertGreaterEqual(printed.get("samples") or 0, 5, printed)
        self.assertLessEqual(float(printed["peak_m"]), PIPELINE_PRINT_PEAK_BUDGET_M, printed)
        self.assertLessEqual(float(printed["rms_m"]), PIPELINE_PRINT_RMS_BUDGET_M, printed)
        self.assertIs(printed.get("in_band"), True, printed)
        placed = stages["assemble"]["metrics"]
        self.assertEqual(placed.get("label"), "sim-derived")
        self.assertLessEqual(
            float(placed["placement_error_m"]), PIPELINE_PLACEMENT_BUDGET_M, placed
        )
        self.assertIs(placed.get("component_in_world"), True, placed)
        self.assertIs(stages["post_process"]["metrics"].get("support_removed"), True)
        solder = stages["solder"]["metrics"]
        self.assertEqual(solder.get("label"), "sim-derived")
        self.assertLessEqual(float(solder["pad_error_m"]), PIPELINE_SOLDER_BUDGET_M, solder)
        self.assertIs(solder.get("in_band"), True, solder)
        self.assertIs(solder.get("heater_physics"), False, solder)
        low, high = TEMP_WINDOW_C
        self.assertGreaterEqual(float(solder["temperature_c"]), low, solder)
        self.assertLessEqual(float(solder["temperature_c"]), high, solder)
        functional = document.get("functional_test") or {}
        self.assertEqual(functional.get("label"), "simulated")
        self.assertIs(functional.get("pass"), True, functional)
        self.assertEqual((functional.get("fields") or {}).get("continuity"), "true")
        temperature = document.get("temperature") or {}
        self.assertEqual(temperature.get("label"), "simulated")
        self.assertIs(temperature.get("heater_physics"), False)
        self.assertIs(temperature.get("in_band"), True, temperature)
        tools = document.get("tools") or {}
        self.assertNotEqual(
            tools.get("soldering_iron", {}).get("tcp_offset_m"),
            tools.get("print_head", {}).get("tcp_offset_m"),
        )
        self.assertNotEqual(
            tools.get("soldering_iron", {}).get("box_m"),
            tools.get("gripper", {}).get("box_m"),
        )
        attached, world = self._scene_ids()
        self.assertIn(object_id("soldering_iron"), attached, attached)
        self.assertNotIn(SUPPORT_ID, world, world)
        self.assertIn(COMPONENT_ID, world, world)
        self.assertIn(JIG_ID, world, world)
        self.assertNotIn(COMPONENT_ID, attached, attached)
        counts, _texts = self._assert_tool_bag(os.path.dirname(report_path), seat=True)
        for topic in (TEMP_TOPIC, FUNCTIONAL_TRIGGER_TOPIC, FUNCTIONAL_RESULT_TOPIC):
            self.assertGreater(counts.get(topic, 0), 0, f"{topic} missing in the U bag")
        temps = _bag_float64(os.path.join(os.path.dirname(report_path), "bag"), TEMP_TOPIC)
        self.assertTrue(temps, "no solder temperature samples in the U bag")
        self.assertTrue(all(low <= value <= high for value in temps), temps)
        manifest = self._assert_pipeline_manifest(report_path, "pass", "U")
        manifest_stages = (manifest.get("pipeline") or {}).get("stages") or []
        self.assertEqual([item.get("name") for item in manifest_stages], list(STAGE_NAMES))
        self.assertTrue(all(item.get("pass") for item in manifest_stages), manifest_stages)
        window = self._status_since(before)
        for name in STAGE_NAMES:
            self.assertTrue(
                any(text.startswith(f"pipeline stage entry name={name}") for text in window),
                window[-12:],
            )
            self.assertTrue(
                any(text.startswith(f"pipeline stage exit name={name}") for text in window),
                window[-12:],
            )
        _write_log(
            "check_u.log",
            "Check U: pass "
            f"peak_m={printed.get('peak_m')} rms_m={printed.get('rms_m')} "
            f"placement_m={placed.get('placement_error_m')} "
            f"pad_m={solder.get('pad_error_m')} temp_c={solder.get('temperature_c')} "
            f"goals={fields.get('goals')} {line}",
        )

    def _check_v_fault(self):
        before = len(self._status)
        self._publish_command("start_v")
        gate = self._wait_status_prefix(("V gate", "V halted"), 600.0)
        self.assertTrue(gate.startswith("V gate"), f"solder gate did not run: {gate}")
        gate_at = len(self._status)
        self._joints.start_span(ARM_JOINT_NAMES)
        halted = self._wait_status("V halted", 90.0)
        live_span = self._joints.span_rad()
        live_complete = self._joints._span_complete
        self._joints.stop_span()
        fields = _fields(halted)
        self.assertEqual(fields.get("pass"), "false", halted)
        self.assertEqual(fields.get("status"), "halted", halted)
        self.assertEqual(fields.get("failing_stage"), "solder", halted)
        self.assertEqual(fields.get("reason"), "solder_temperature_out_of_band", halted)
        self.assertEqual(fields.get("refusal_goals"), "0", halted)
        self.assertEqual(fields.get("pad_moved"), "false", halted)
        self.assertIn("functional_test", fields.get("not_run", ""), halted)
        report_path = fields["report"]
        document = self._assert_geometric_report(
            report_path,
            passed=False,
            fault="solder_temperature_out_of_band",
        )
        self.assertEqual(document.get("check"), "V")
        self.assertEqual(document.get("status"), "halted")
        self.assertEqual(document.get("failing_stage"), "solder")
        self.assertEqual(document.get("reason"), "solder_temperature_out_of_band")
        self.assertEqual(document.get("not_run"), ["functional_test"])
        self.assertEqual(document.get("refusal_goals"), 0)
        self.assertIs(document.get("pad_moved"), False)
        self.assertIs(document.get("refused"), True)
        report_span = document.get("joint_span_rad")
        self.assertIsNotNone(report_span, document)
        self.assertLessEqual(float(report_span), NO_MOTION_JOINT_SPAN_RAD, document)
        self.assertIsNotNone(live_span, f"live span missing ({live_complete} samples)")
        self.assertLessEqual(live_span, NO_MOTION_JOINT_SPAN_RAD, "live joint span during V refusal")
        distance = document.get("pad_distance_m")
        self.assertIsNotNone(distance, document)
        self.assertGreater(float(distance), 0.02, document)
        names = [item.get("name") for item in document.get("stages") or []]
        self.assertEqual(names, ["print", "post_process", "assemble", "solder"])
        for name in ("print", "post_process", "assemble"):
            self.assertIs(self._stage_map(document)[name].get("pass"), True, name)
        solder = self._stage_map(document)["solder"]
        self.assertIs(solder.get("pass"), False, solder)
        self.assertEqual(solder.get("exit_mounted"), "soldering_iron", solder)
        self.assertIs(solder.get("tool_verified"), True, solder)
        self.assertIs(solder["metrics"].get("pad_moved"), False, solder)
        self.assertLess(float(solder["metrics"]["temperature_c"]), TEMP_WINDOW_C[0], solder)
        functional = document.get("functional_test")
        self.assertTrue(functional is None or functional.get("pass") is not True, functional)
        counts, _texts = self._assert_tool_bag(os.path.dirname(report_path), seat=True)
        self.assertGreater(counts.get(TEMP_TOPIC, 0), 0, counts)
        self.assertEqual(counts.get(FUNCTIONAL_RESULT_TOPIC, 0), 0, counts)
        temps = _bag_float64(os.path.join(os.path.dirname(report_path), "bag"), TEMP_TOPIC)
        self.assertTrue(temps, "no solder temperature samples in the V bag")
        self.assertTrue(any(value < TEMP_WINDOW_C[0] or value > TEMP_WINDOW_C[1] for value in temps), temps)
        manifest = self._assert_pipeline_manifest(report_path, "fail", "V")
        self.assertEqual((manifest.get("pipeline") or {}).get("failing_stage"), "solder")
        self.assertEqual((manifest.get("pipeline") or {}).get("not_run"), ["functional_test"])
        window = self._status_since(gate_at)
        self.assertFalse(any(text.startswith("pipeline move") for text in window), window)
        self.assertFalse(any(text.startswith("tool move ") for text in window), window)
        self.assertFalse(
            any(text.startswith("pipeline stage entry name=functional_test") for text in window),
            window,
        )
        earlier = self._status_since(before)
        self.assertTrue(
            any(text.startswith("pipeline stage entry name=print") for text in earlier),
            earlier[-8:],
        )
        _write_log(
            "check_v.log",
            "Check V: pass "
            f"failing_stage=solder reason=solder_temperature_out_of_band "
            f"refusal_goals=0 pad_moved=false pad_distance_m={distance} "
            f"live_span_rad={live_span:.6f} live_samples={live_complete} "
            f"report_span_rad={float(report_span):.6f} "
            f"temp_c={solder['metrics'].get('temperature_c')} {halted}",
        )

    def _wait_status_prefix(self, prefixes, timeout):
        found = {}

        def _seen():
            for _stamp, line in self._status:
                for prefix in prefixes:
                    if line.startswith(prefix):
                        found["line"] = line
                        return True
            return False

        self._spin_until(
            _seen,
            timeout,
            f"no status starting with {prefixes!r}; last={self._status_lines()[-6:]}",
        )
        return found["line"]


def _bag_strings(bag_dir, topic):
    """Payloads of std_msgs/String messages on one topic."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String as StringMsg

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id="mcap"),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    texts = []
    while reader.has_next():
        name, data, _stamp = reader.read_next()
        if name != topic:
            continue
        if not isinstance(data, (bytes, bytearray)):
            data = bytes(data)
        msg = deserialize_message(data, StringMsg)
        texts.append(msg.data)
    return texts


def _bag_float64(bag_dir, topic):
    """Payloads of std_msgs/Float64 messages on one topic."""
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
    values = []
    while reader.has_next():
        name, data, _stamp = reader.read_next()
        if name != topic:
            continue
        if not isinstance(data, (bytes, bytearray)):
            data = bytes(data)
        msg = deserialize_message(data, Float64)
        values.append(float(msg.data))
    return values

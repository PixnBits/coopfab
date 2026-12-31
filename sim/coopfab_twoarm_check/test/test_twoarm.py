# SPDX-License-Identifier: Apache-2.0
"""Launch test for the headless dual SO-101 shared-band check.

Base poses (see urdf/so101_dual_close.urdf.xacro), world frame, metres:
  left_base_link   xyz="0 -0.15 0"
  right_base_link  xyz="0  0.15 0"
  separation       0.30 m along Y

Shared band, world frame, metres. Both gripper tips can reach it (about
0.33 m from each base; an SO-101 reaches about 0.39 m outstretched):
  x in [0.16, 0.26], y in [-0.04, 0.04], z in [0.16, 0.26]

The part box stands in for a printed part and sits in that band at
(0.245, 0.03, 0.245) m, size 0.02 x 0.02 x 0.02 m.

Joint values are not assumed. The test samples joint space, checks forward
kinematics, and keeps a state only when /check_state_validity agrees.
The tip link is gripper_frame_link. Arm-arm contact is whatever left and
right collision links the checker reports. The SRDF ready state (zeros)
is only a seed.

Each arm has its own joint_state_broadcaster. A single /joint_states
message carries one arm, so check A unions names seen on the topic.

Bringup waits up to 180 s. MoveIt and ros2_control can take tens of seconds.
"""

import itertools
import math
import os
import signal
import subprocess
import time
import unittest

import pytest
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from coopfab_twoarm_check.bag_wait import recorder_command, wait_for_messages, wait_for_subscriptions
from coopfab_twoarm_check.cm_client import call_bounded, require_patched_rmw, switch_idempotent
from geometry_msgs.msg import Pose, PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    PlanningScene,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetMotionPlan,
    GetPositionFK,
    GetPositionIK,
    GetStateValidity,
)
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String

REPO = os.environ.get("COOPFAB_ROOT", "/ws/src/coopfab")
ARTIFACTS = os.path.join(REPO, "artifacts")

# Shared band. Kept in sync with the xacro comment and the package README.
BAND_X = (0.16, 0.26)
BAND_Y = (-0.04, 0.04)
BAND_Z = (0.16, 0.26)
PART_POSITION = (0.245, 0.03, 0.245)
PART_SIZE = (0.02, 0.02, 0.02)

# SRDF group state "ready" (all zeros). Used as a seed, then checked at runtime.
ARM_JOINT_SUFFIXES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_flex_joint",
    "wrist_flex_joint",
    "wrist_roll_joint",
)
READY = (0.0, 0.0, 0.0, 0.0, 0.0)
ARM_JOINTS = [f"{side}_{suffix}" for side in ("left", "right") for suffix in ARM_JOINT_SUFFIXES]
JOINT_STATE_BROADCASTERS = ("left_joint_state_broadcaster", "right_joint_state_broadcaster")
CONTROLLERS = JOINT_STATE_BROADCASTERS + (
    "left_joint_trajectory_controller",
    "right_joint_trajectory_controller",
    "left_gripper_controller",
    "right_gripper_controller",
)
BRINGUP_TIMEOUT_S = 180.0
NEAR_BAND_M = 0.08
# Names from both broadcasters must have arrived this recently to count.
JOINT_FRESH_S = 2.0

JOINT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)

REQUIRED_BAG_TOPICS = ("/joint_states", "/monitored_planning_scene", "/coopfab/watchdog")


def _topic_message_counts(metadata_text):
    """Parse per-topic counts from rosbag2 metadata.

    Only entries under ``topics_with_message_count`` are used. The first
    top-level ``message_count`` is the bag total: it can be > 0 while a
    required topic recorded nothing.
    """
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
        if not isinstance(name, str):
            continue
        counts[name] = int(entry.get("message_count") or 0)
    return counts


def _emit_check_c_path(kind, error_code, waypoints):
    """Log the accepted Check C path into the colcon/pytest output.

    ``pytest -s`` (setup.cfg) leaves stdout uncaptured, so a passing test
    still shows this line under ``colcon test --event-handlers console_direct+``.
    The same line is written to artifacts/logs/check_c_path.log.
    """
    line = f"Check C path: {kind} (error_code={int(error_code)}, waypoints={int(waypoints)})"
    print(line, flush=True)
    log_dir = os.path.join(ARTIFACTS, "logs")
    os.makedirs(log_dir, exist_ok=True)
    with open(os.path.join(log_dir, "check_c_path.log"), "w", encoding="utf-8") as handle:
        handle.write(line + "\n")


def _side_of(name):
    if name.startswith("left_"):
        return "left"
    if name.startswith("right_"):
        return "right"
    return ""


def _quat_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def _in_band(point):
    return (
        BAND_X[0] <= point[0] <= BAND_X[1]
        and BAND_Y[0] <= point[1] <= BAND_Y[1]
        and BAND_Z[0] <= point[2] <= BAND_Z[1]
    )


def _dist_to_band(point):
    dx = max(BAND_X[0] - point[0], 0.0, point[0] - BAND_X[1])
    dy = max(BAND_Y[0] - point[1], 0.0, point[1] - BAND_Y[1])
    dz = max(BAND_Z[0] - point[2], 0.0, point[2] - BAND_Z[1])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _tip(side):
    return f"{side}_gripper_frame_link"


def _arm_joint_map(side, values):
    return {f"{side}_{suffix}": float(values[index]) for index, suffix in enumerate(ARM_JOINT_SUFFIXES)}


def _ready_arm(side):
    return _arm_joint_map(side, READY)


def _samples_for(side):
    """Joint-space candidates. Acceptance is by FK and collision checks, not by these numbers.

    Pan toward the midline reaches the shared band. The opposite pan, and the
    zero seed, leave the tip more than 0.15 m outside it. Values were checked
    with forward kinematics of the pinned so_arm101 macro.
    """
    if side == "left":
        pans = (-0.8, 0.0, 1.4)
    else:
        pans = (0.8, 0.0, -1.4)
    lifts = (-1.4, -1.0, -0.6, 1.2)
    elbows = (-1.2, 0.14, 0.91, 1.3)
    wrists = (0.0, 0.87, 1.3)
    samples = []
    for pan, lift, elbow, wrist in itertools.product(pans, lifts, elbows, wrists):
        samples.append(_arm_joint_map(side, (pan, lift, elbow, wrist, 0.0)))
    samples.append(_ready_arm(side))
    return samples


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("coopfab_twoarm_check")
    launch_path = os.path.join(share, "launch", "headless.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_path)),
            ReadyToTest(),
        ]
    )


class TestTwoArmChecks(unittest.TestCase):
    """Checks A through E. One method so the bag, the scene, and the controllers stay ordered."""

    @classmethod
    def setUpClass(cls):
        try:
            rclpy.init()
        except RuntimeError:
            pass
        cls.node = rclpy.create_node("coopfab_twoarm_test")

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()

    def setUp(self):
        self.node = type(self).node
        self._joint_msg = None
        self._seen_joints = {}
        self._watchdog = []
        self._bag = None
        self._bag_log = None
        self._bag_dir = None
        self.node.create_subscription(JointState, "/joint_states", self._on_joints, JOINT_QOS)
        self.node.create_subscription(String, "/coopfab/watchdog", self._on_watchdog, 10)
        self._list_controllers = self.node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self._list_hardware = self.node.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components"
        )
        self._switch = self.node.create_client(SwitchController, "/controller_manager/switch_controller")
        self._validity_client = self.node.create_client(GetStateValidity, "/check_state_validity")
        self._fk = self.node.create_client(GetPositionFK, "/compute_fk")
        self._ik = self.node.create_client(GetPositionIK, "/compute_ik")
        self._apply_scene = self.node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self._plan = self.node.create_client(GetMotionPlan, "/plan_kinematic_path")

    def _on_joints(self, msg):
        self._joint_msg = msg
        now = time.monotonic()
        for name in msg.name:
            self._seen_joints[name] = now
        self._note_bag("/joint_states")

    def _on_watchdog(self, msg):
        self._watchdog.append((time.monotonic(), msg.data))
        self._note_bag("/coopfab/watchdog")

    def _note_bag(self, topic):
        counts = getattr(self, "_bag_counts", None)
        if not counts or topic not in counts:
            return
        counts[topic] += 1

    def _on_bag_scene(self, _msg):
        self._note_bag("/monitored_planning_scene")

    def _bag_sleep(self, seconds):
        end = time.monotonic() + max(0.0, float(seconds))
        while time.monotonic() < end:
            remaining = end - time.monotonic()
            if remaining <= 0.0:
                break
            rclpy.spin_once(self.node, timeout_sec=min(0.1, remaining))

    def _read_bag_log(self):
        path = getattr(self, "_bag_log_path", None)
        if not path:
            return ""
        try:
            with open(path, encoding="utf-8", errors="replace") as handle:
                return handle.read()
        except OSError:
            return ""

    def _close_bag_witnesses(self):
        for sub in getattr(self, "_bag_witnesses", ()) or ():
            try:
                self.node.destroy_subscription(sub)
            except Exception:
                pass
        self._bag_witnesses = []

    def _spin_until(self, predicate, timeout, detail):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if predicate():
                return
        self.fail(detail)

    def _spin_future(self, future, timeout):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)

    def _call(self, client, request, timeout):
        self.assertTrue(
            client.wait_for_service(timeout_sec=timeout),
            f"service not available: {client.srv_name}",
        )
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done() and future.result() is not None, f"service call failed: {client.srv_name}")
        return future.result()

    def _call_cm(self, client, request, timeout):
        try:
            return call_bounded(self._spin_future, client, request, timeout)
        except TimeoutError as exc:
            self.fail(str(exc))

    def _state_msg(self, joints):
        state = RobotState()
        state.is_diff = True
        state.joint_state.name = list(joints.keys())
        state.joint_state.position = [float(joints[name]) for name in state.joint_state.name]
        return state

    def _fk_points(self, joints):
        request = GetPositionFK.Request()
        request.header.frame_id = "world"
        request.fk_link_names = [_tip("left"), _tip("right")]
        request.robot_state = self._state_msg(joints)
        response = self._call(self._fk, request, 30.0)
        self.assertEqual(
            response.error_code.val,
            1,
            f"FK failed ({response.error_code.val}) for joints {joints}",
        )
        points = {}
        orientations = {}
        for name, pose in zip(response.fk_link_names, response.pose_stamped):
            points[name] = (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
            quat = pose.pose.orientation
            orientations[name] = (quat.x, quat.y, quat.z, quat.w)
        return points, orientations

    def _validity(self, joints):
        request = GetStateValidity.Request()
        request.robot_state = self._state_msg(joints)
        request.group_name = ""
        return self._call(self._validity_client, request, 30.0)

    def _cross_contacts(self, response):
        found = []
        for contact in response.contacts:
            if {_side_of(contact.contact_body_1), _side_of(contact.contact_body_2)} == {"left", "right"}:
                found.append(f"{contact.contact_body_1}~{contact.contact_body_2}")
        return found

    def _touches_part(self, response):
        for contact in response.contacts:
            if contact.contact_body_1 == "part" or contact.contact_body_2 == "part":
                return True
        return False

    def _merge(self, left_joints, right_joints):
        merged = {}
        merged.update(left_joints)
        merged.update(right_joints)
        return merged

    def test_checks_a_through_e(self):
        self._start_bag()
        try:
            self._check_a_mock_hardware_and_joints()
            _separated, _colliding, parked, goal_left = self._check_b_scene_and_states()
            self._check_c_plan(parked, goal_left)
            self._check_d_watchdog()
        finally:
            self._stop_bag()
        self._check_e_bag_and_gitignore()

    def _start_bag(self):
        os.makedirs(os.path.join(ARTIFACTS, "logs"), exist_ok=True)
        stamp = time.strftime("%Y%m%dT%H%M%S") + f"_{os.getpid()}"
        self._bag_dir = os.path.join(ARTIFACTS, f"bag_{stamp}")
        qos_path = "/tmp/coopfab_bag_qos.yaml"
        def _qos_block(reliability, durability, depth):
            return [
                f"  history: keep_last",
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

        # joint_states is best_effort so a best-effort publisher still matches.
        # A best-effort subscription also connects to a reliable publisher.
        # monitored_planning_scene matches MoveIt's publisher: reliable + volatile.
        # transient_local makes rosbag2 drop that publisher and record 0 messages.
        qos_lines = ["/joint_states:"]
        qos_lines += _qos_block("best_effort", "volatile", 100)
        qos_lines.append("/monitored_planning_scene:")
        qos_lines += _qos_block("reliable", "volatile", 10)
        qos_lines.append("/coopfab/watchdog:")
        qos_lines += _qos_block("reliable", "volatile", 50)
        qos_lines.append("")
        with open(qos_path, "w", encoding="utf-8") as qos_file:
            qos_file.write("\n".join(qos_lines))
        log_path = os.path.join(ARTIFACTS, "logs", "bag_record.log")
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
            self._bag_counts = {topic: 0 for topic in REQUIRED_BAG_TOPICS}
            scene_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
            )
            self._bag_witnesses.append(
                self.node.create_subscription(
                    PlanningScene,
                    "/monitored_planning_scene",
                    self._on_bag_scene,
                    scene_qos,
                )
            )
        except Exception:
            self._stop_bag()
            raise

    def _stop_bag(self):
        proc = getattr(self, "_bag", None)
        if proc is None:
            self._close_bag_witnesses()
            self._bag_counts = None
            return
        error = None
        try:
            if proc.poll() is None and getattr(self, "_bag_counts", None) is not None:
                wait_for_messages(
                    REQUIRED_BAG_TOPICS,
                    lambda: self._bag_counts,
                    now=time.monotonic,
                    sleep=self._bag_sleep,
                    poll_exited=lambda: self._bag is None or self._bag.poll() is not None,
                )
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

    def _check_a_mock_hardware_and_joints(self):
        self._spin_until(
            lambda: self._list_controllers.service_is_ready(),
            BRINGUP_TIMEOUT_S,
            "controller_manager list_controllers did not appear within 180 s",
        )
        require_patched_rmw("mock")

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
            "the six SO-101 controllers did not all become active",
        )
        listed = self._call_cm(self._list_controllers, ListControllers.Request(), 30.0)
        states = {controller.name: controller.state for controller in listed.controller}
        for name in CONTROLLERS:
            self.assertEqual(states.get(name), "active", f"{name} is not active: {states}")

        hardware = self._call_cm(self._list_hardware, ListHardwareComponents.Request(), 30.0)
        plugins = {}
        for component in hardware.component:
            interface_names = [item.name for item in component.command_interfaces]
            interface_names += [item.name for item in component.state_interfaces]
            for joint in ("left_shoulder_pan_joint", "right_shoulder_pan_joint"):
                if any(joint in interface_name for interface_name in interface_names):
                    plugins[joint] = component.plugin_name
        self.assertIn(
            "left_shoulder_pan_joint",
            plugins,
            f"no hardware component owns left_shoulder_pan_joint: {hardware.component}",
        )
        self.assertIn(
            "right_shoulder_pan_joint",
            plugins,
            f"no hardware component owns right_shoulder_pan_joint: {hardware.component}",
        )
        for joint, plugin in plugins.items():
            self.assertIn(
                "mock_components/GenericSystem",
                plugin,
                f"{joint} is not on mock hardware (plugin {plugin})",
            )

        def _joints_ready():
            # Two broadcasters share /joint_states. Each message names one arm.
            now = time.monotonic()
            fresh = {name for name, stamp in self._seen_joints.items() if now - stamp <= JOINT_FRESH_S}
            return all(name in fresh for name in ARM_JOINTS)

        self._spin_until(
            _joints_ready,
            30.0,
            "/joint_states missing SO-101 joints, "
            f"seen={sorted(self._seen_joints)} "
            f"last={None if self._joint_msg is None else list(self._joint_msg.name)}",
        )

    def _classify(self, samples, other_ready):
        classified = []
        for sample in samples:
            side = "left" if any(name.startswith("left_") for name in sample) else "right"
            other = _ready_arm("right" if side == "left" else "left")
            if side == "left":
                joints = self._merge(sample, other_ready or other)
            else:
                joints = self._merge(other_ready or other, sample)
            points, orientations = self._fk_points(joints)
            link = _tip(side)
            classified.append(
                {
                    "joints": sample,
                    "point": points[link],
                    "orientation": orientations[link],
                    "in_band": _in_band(points[link]),
                    "dist": _dist_to_band(points[link]),
                }
            )
        return classified

    def _ik_arm(self, side, position, orientation, seed):
        request = GetPositionIK.Request()
        request.ik_request.group_name = f"{side}_arm"
        request.ik_request.ik_link_name = _tip(side)
        request.ik_request.avoid_collisions = False
        request.ik_request.timeout.sec = 1
        request.ik_request.pose_stamped = PoseStamped()
        request.ik_request.pose_stamped.header.frame_id = "world"
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = position
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = orientation
        request.ik_request.pose_stamped.pose = pose
        request.ik_request.robot_state = self._state_msg(seed)
        response = self._call(self._ik, request, 15.0)
        if response.error_code.val != 1:
            return None
        solved = {}
        wanted = {f"{side}_{suffix}" for suffix in ARM_JOINT_SUFFIXES}
        for name, position_value in zip(response.solution.joint_state.name, response.solution.joint_state.position):
            if name in wanted:
                solved[name] = float(position_value)
        if len(solved) != len(wanted):
            return None
        return solved

    def _check_b_scene_and_states(self):
        for client, label in (
            (self._fk, "/compute_fk"),
            (self._validity_client, "/check_state_validity"),
            (self._apply_scene, "/apply_planning_scene"),
            (self._ik, "/compute_ik"),
            (self._plan, "/plan_kinematic_path"),
        ):
            self.assertTrue(
                client.wait_for_service(timeout_sec=BRINGUP_TIMEOUT_S),
                f"{label} did not appear within {BRINGUP_TIMEOUT_S:.0f} s",
            )

        xacro_path = os.path.join(
            get_package_share_directory("coopfab_twoarm_check"),
            "urdf",
            "so101_dual_close.urdf.xacro",
        )
        with open(xacro_path, encoding="utf-8") as xacro_file:
            xacro_text = xacro_file.read()
        self.assertIn('prefix="left_"', xacro_text, "left arm prefix is missing")
        self.assertIn('prefix="right_"', xacro_text, "right arm prefix is missing")
        self.assertIn('y="-0.15"', xacro_text, "left base is not at the documented close pose")
        self.assertIn('y="0.15"', xacro_text, "right base is not at the documented close pose")

        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = list(PART_SIZE)
        part_pose = Pose()
        part_pose.position.x, part_pose.position.y, part_pose.position.z = PART_POSITION
        part_pose.orientation.w = 1.0
        part = CollisionObject()
        part.header.frame_id = "world"
        part.id = "part"
        part.primitives = [primitive]
        part.primitive_poses = [part_pose]
        part.operation = CollisionObject.ADD
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [part]
        apply_request = ApplyPlanningScene.Request()
        apply_request.scene = scene
        applied = self._call(self._apply_scene, apply_request, 30.0)
        self.assertTrue(applied.success, "ApplyPlanningScene rejected the part box")

        left_samples = self._classify(_samples_for("left"), _ready_arm("right"))
        right_samples = self._classify(_samples_for("right"), _ready_arm("left"))
        left_in = [item for item in left_samples if item["in_band"]]
        right_in = [item for item in right_samples if item["in_band"]]
        left_out = [item for item in left_samples if item["dist"] > 0.15]
        right_out = [item for item in right_samples if item["dist"] > 0.15]

        colliding = self._find_colliding(left_in, right_in)
        if colliding is None:
            colliding = self._ik_overlap(left_in, right_in, left_samples, right_samples)
        self.assertIsNotNone(
            colliding,
            "Could not obtain a state with both gripper tips in the shared band and a left/right "
            f"contact. In-band samples: left={len(left_in)} right={len(right_in)}. "
            "FK did not put both end-effectors on top of each other, or "
            "/check_state_validity did not report an arm-arm contact.",
        )
        colliding_response = colliding["response"]
        self.assertFalse(colliding_response.valid, "shared-band state was reported valid")
        contacts = self._cross_contacts(colliding_response)
        self.assertTrue(
            contacts,
            "shared-band state is invalid but contacts do not show a left arm link against a "
            f"right arm link: {[(c.contact_body_1, c.contact_body_2) for c in colliding_response.contacts]}",
        )
        for link in ("left_gripper_frame_link", "right_gripper_frame_link"):
            self.assertTrue(
                _in_band(colliding["points"][link]),
                f"{link} at {colliding['points'][link]} is outside the shared band",
            )

        separated = self._find_separated(left_out, right_out)
        self.assertIsNotNone(
            separated,
            "Could not obtain a separated state that is valid, outside the band, and clear of "
            f"the part. Out-of-band samples: left={len(left_out)} right={len(right_out)}.",
        )
        self.assertTrue(separated["response"].valid, "separated state was reported invalid")
        self.assertFalse(
            self._cross_contacts(separated["response"]),
            f"separated state still has arm-arm contacts: {separated['response'].contacts}",
        )
        self.assertFalse(self._touches_part(separated["response"]), "separated state intersects the part")
        for link in ("left_gripper_frame_link", "right_gripper_frame_link"):
            self.assertGreater(
                _dist_to_band(separated["points"][link]),
                0.0,
                f"{link} at {separated['points'][link]} is still inside the shared band",
            )

        parked = self._find_parked(right_in, left_out)
        self.assertIsNotNone(
            parked,
            "Could not park the right gripper tip in the shared band while the left arm stays "
            "outside it in a valid state.",
        )
        goal_left = self._find_goal_left(left_samples, parked)
        self.assertIsNotNone(
            goal_left,
            "Could not find a left-arm goal near the shared band.",
        )
        return separated, colliding, parked, goal_left

    def _find_colliding(self, left_in, right_in):
        pairs = []
        for left in left_in:
            for right in right_in:
                distance = math.dist(left["point"], right["point"])
                pairs.append((distance, left, right))
        pairs.sort(key=lambda item: item[0])
        for _distance, left, right in pairs[:40]:
            joints = self._merge(left["joints"], right["joints"])
            response = self._validity(joints)
            if self._cross_contacts(response):
                points, _orientations = self._fk_points(joints)
                return {"joints": joints, "response": response, "points": points, "left": left, "right": right}
        return None

    def _ik_overlap(self, left_in, right_in, left_samples, right_samples):
        seeds = []
        if left_in and right_in:
            closest_left, closest_right = min(
                ((math.dist(left["point"], right["point"]), left, right) for left in left_in for right in right_in),
                key=lambda item: item[0],
            )[1:]
            midpoint = tuple((a + b) / 2.0 for a, b in zip(closest_left["point"], closest_right["point"]))
            seeds.append((midpoint, closest_left, closest_right))
        centre = (0.21, 0.0, 0.21)
        left_seed = left_in[0] if left_in else left_samples[0]
        right_seed = right_in[0] if right_in else right_samples[0]
        seeds.append((centre, left_seed, right_seed))
        orientations = [
            left_seed["orientation"],
            right_seed["orientation"],
            _quat_rpy(math.pi, 0.0, 0.0),
            _quat_rpy(math.pi, 0.0, math.pi / 2.0),
        ]
        for position, left_item, right_item in seeds:
            for orientation in orientations:
                full_seed = self._merge(left_item["joints"], right_item["joints"])
                left_solved = self._ik_arm("left", position, orientation, full_seed)
                if left_solved is None:
                    continue
                full_seed = self._merge(left_solved, right_item["joints"])
                right_solved = self._ik_arm("right", position, orientation, full_seed)
                if right_solved is None:
                    continue
                joints = self._merge(left_solved, right_solved)
                points, _orientations = self._fk_points(joints)
                if not (_in_band(points["left_gripper_frame_link"]) and _in_band(points["right_gripper_frame_link"])):
                    continue
                response = self._validity(joints)
                if self._cross_contacts(response):
                    return {"joints": joints, "response": response, "points": points}
        return None

    def _find_separated(self, left_out, right_out):
        # Prefer the named ready state, then other widely separated samples.
        ordered = sorted(
            ((math.dist(left["point"], right["point"]), left, right) for left in left_out for right in right_out),
            key=lambda item: item[0],
            reverse=True,
        )
        ready_left = _ready_arm("left")
        ready_right = _ready_arm("right")
        preferred = []
        rest = []
        for distance, left, right in ordered:
            if left["joints"] == ready_left and right["joints"] == ready_right:
                preferred.append((distance, left, right))
            else:
                rest.append((distance, left, right))
        for _distance, left, right in (preferred + rest)[:25]:
            joints = self._merge(left["joints"], right["joints"])
            response = self._validity(joints)
            if response.valid and not self._cross_contacts(response) and not self._touches_part(response):
                points, _orientations = self._fk_points(joints)
                if _dist_to_band(points["left_gripper_frame_link"]) > 0.0 and _dist_to_band(points["right_gripper_frame_link"]) > 0.0:
                    return {"joints": joints, "response": response, "points": points, "left": left, "right": right}
        return None

    def _find_parked(self, right_in, left_out):
        # The SRDF ready pose keeps the left flange on its own side of the band.
        # Try that seed first, then other out-of-band samples.
        ready_left = _ready_arm("left")
        preferred = []
        rest = []
        for right in right_in:
            for left in left_out:
                item = (math.dist(left["point"], right["point"]), left, right)
                if left["joints"] == ready_left:
                    preferred.append(item)
                else:
                    rest.append(item)
        preferred.sort(key=lambda item: item[0], reverse=True)
        rest.sort(key=lambda item: item[0], reverse=True)
        for _distance, left, right in (preferred + rest)[:40]:
            joints = self._merge(left["joints"], right["joints"])
            response = self._validity(joints)
            if not response.valid or self._touches_part(response) or self._cross_contacts(response):
                continue
            points, _orientations = self._fk_points(joints)
            if _in_band(points["right_gripper_frame_link"]) and not _in_band(points["left_gripper_frame_link"]):
                return {"joints": joints, "response": response, "points": points, "left": left, "right": right}
        return None

    def _find_goal_left(self, left_samples, parked):
        """A left-arm configuration near the band, different from the parked start."""
        near = [item for item in left_samples if item["dist"] <= NEAR_BAND_M and item["joints"] != parked["left"]["joints"]]
        near.sort(key=lambda item: item["dist"])
        fallback = None
        for item in near:
            joints = self._merge(item["joints"], parked["right"]["joints"])
            points, _orientations = self._fk_points(joints)
            if _dist_to_band(points["left_gripper_frame_link"]) > NEAR_BAND_M:
                continue
            if not _in_band(points["right_gripper_frame_link"]):
                continue
            candidate = {"joints": item["joints"], "point": points["left_gripper_frame_link"]}
            if fallback is None:
                fallback = candidate
            response = self._validity(joints)
            if response.valid:
                return candidate
        return fallback

    def _check_c_plan(self, parked, goal_left):
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.pipeline_id = "ompl"
        motion.group_name = "left_arm"
        motion.num_planning_attempts = 2
        motion.allowed_planning_time = 5.0
        motion.max_velocity_scaling_factor = 0.5
        motion.max_acceleration_scaling_factor = 0.5
        motion.workspace_parameters.header.frame_id = "world"
        motion.workspace_parameters.min_corner.x = -2.0
        motion.workspace_parameters.min_corner.y = -2.0
        motion.workspace_parameters.min_corner.z = -2.0
        motion.workspace_parameters.max_corner.x = 2.0
        motion.workspace_parameters.max_corner.y = 2.0
        motion.workspace_parameters.max_corner.z = 2.0
        start = dict(parked["joints"])
        start_check = self._validity(start)
        self.assertTrue(
            start_check.valid,
            "plan start (left separated, right parked in the band) is in collision: "
            f"{[(c.contact_body_1, c.contact_body_2) for c in start_check.contacts]}",
        )
        start_points, _orientations = self._fk_points(start)
        self.assertTrue(
            _in_band(start_points["right_gripper_frame_link"]),
            f"right gripper tip {start_points['right_gripper_frame_link']} is not parked in the shared band",
        )
        self.assertGreater(_dist_to_band(start_points["left_gripper_frame_link"]), 0.0)
        self.assertLessEqual(
            _dist_to_band(goal_left["point"]),
            NEAR_BAND_M,
            f"left goal {goal_left['point']} is not near the shared band",
        )
        motion.start_state = self._state_msg(start)
        goal = Constraints()
        for name, value in goal_left["joints"].items():
            constraint = JointConstraint()
            constraint.joint_name = name
            constraint.position = float(value)
            constraint.tolerance_above = 0.01
            constraint.tolerance_below = 0.01
            constraint.weight = 1.0
            goal.joint_constraints.append(constraint)
        motion.goal_constraints = [goal]

        response = self._call(self._plan, request, 60.0)
        code = response.motion_plan_response.error_code.val
        trajectory = response.motion_plan_response.trajectory.joint_trajectory
        points = list(trajectory.points)
        if code == 1:
            self.assertTrue(points, f"GetMotionPlan returned SUCCESS with an empty trajectory (code {code})")
        for index, point in enumerate(points):
            joints = dict(start)
            for name, value in zip(trajectory.joint_names, point.positions):
                joints[name] = float(value)
            validity = self._validity(joints)
            self.assertTrue(
                validity.valid,
                "returned left_arm plan collides at "
                f"waypoint {index}: {[(c.contact_body_1, c.contact_body_2) for c in validity.contacts]}",
            )
        if code == 1 and points:
            last = points[-1]
            for name, value in zip(trajectory.joint_names, last.positions):
                if name in goal_left["joints"]:
                    self.assertAlmostEqual(
                        float(value),
                        float(goal_left["joints"][name]),
                        delta=0.05,
                        msg=f"plan did not reach the near-band goal on {name}",
                    )
            # Waypoints above were re-checked collision-free. A colliding plan
            # already failed those asserts and is not an accepted path.
            _emit_check_c_path("collision-free plan", code, len(points))
        else:
            _emit_check_c_path("planning failure", code, len(points))

    def _check_d_watchdog(self):
        self._spin_until(
            lambda: any(data == "OK" for _stamp, data in self._watchdog),
            10.0,
            f"watchdog did not report OK before the fault: {self._watchdog[-5:]}",
        )
        switched = self._switch_controllers(
            deactivate=list(JOINT_STATE_BROADCASTERS),
            activate=[],
        )
        self.assertTrue(switched.ok, f"failed to deactivate joint state broadcasters: {switched.message}")
        self._watchdog.clear()
        started = time.monotonic()
        deadline = started + 1.0

        def _saw_stale():
            return any(stamp >= started and data == "STALE" for stamp, data in self._watchdog)

        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if _saw_stale():
                break
        self.assertTrue(
            _saw_stale(),
            f"watchdog did not report STALE within 1 s of deactivating the joint state broadcasters: {self._watchdog}",
        )

        self._watchdog.clear()
        restored = self._switch_controllers(
            deactivate=[],
            activate=list(JOINT_STATE_BROADCASTERS),
        )
        self.assertTrue(restored.ok, f"failed to reactivate the joint state broadcasters: {restored.message}")
        self._spin_until(
            lambda: any(data == "OK" for _stamp, data in self._watchdog),
            3.0,
            f"watchdog did not report OK after reactivation: {self._watchdog}",
        )
        listed = self._call_cm(self._list_controllers, ListControllers.Request(), 30.0)
        states = {controller.name: controller.state for controller in listed.controller}
        for name in JOINT_STATE_BROADCASTERS:
            self.assertEqual(states.get(name), "active", f"broadcaster state: {states}")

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

    def _check_e_bag_and_gitignore(self):
        self.assertIsNotNone(self._bag_dir, "bag directory was not set")
        self.assertTrue(self._bag_dir.startswith(ARTIFACTS + os.sep), f"bag is outside artifacts: {self._bag_dir}")
        metadata = os.path.join(self._bag_dir, "metadata.yaml")
        self.assertTrue(os.path.isfile(metadata), f"rosbag2 metadata missing under {self._bag_dir}")
        mcaps = [name for name in os.listdir(self._bag_dir) if name.endswith(".mcap")]
        self.assertTrue(mcaps, f"no mcap file in {self._bag_dir}")
        mcap_path = os.path.join(self._bag_dir, mcaps[0])
        self.assertGreater(os.path.getsize(mcap_path), 0, f"mcap is empty: {mcap_path}")
        with open(metadata, encoding="utf-8") as metadata_file:
            metadata_text = metadata_file.read()
        self.assertIn(
            "topics_with_message_count:",
            metadata_text,
            "metadata has no topics_with_message_count",
        )
        # Do not use the first message_count. That is the bag total, so a
        # required topic with count 0 would still pass.
        counts = _topic_message_counts(metadata_text)
        for topic in REQUIRED_BAG_TOPICS:
            self.assertIn(topic, metadata_text, f"{topic} was not recorded")
            self.assertIn(topic, counts, f"{topic} missing from topics_with_message_count")
            self.assertGreater(counts[topic], 0, f"{topic} message_count is {counts[topic]}")

        status = self._git_status()
        self.assertEqual(
            status.returncode,
            0,
            f"git status failed in {REPO}: {status.stderr}",
        )
        bag_name = os.path.basename(self._bag_dir)
        for line in status.stdout.splitlines():
            self.assertNotIn("artifacts", line, f"git status shows ignored artifacts as untracked: {line}")
            self.assertNotIn(bag_name, line, f"bag shows up in git status: {line}")

    def _git_status(self):
        """Run git status in REPO.

        A worktree .git file can point outside the container mount. Fall back
        to a bare repo in /tmp so .gitignore is still applied. Do not rewrite
        REPO/.git.
        """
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
                init = subprocess.run(
                    ["git", "init", "--bare", git_dir],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(init.returncode, 0, f"git init --bare failed: {init.stderr}")
            env["GIT_DIR"] = git_dir
            env["GIT_WORK_TREE"] = REPO
        return subprocess.run(
            ["git", "status", "--porcelain"],
            cwd=REPO,
            capture_output=True,
            text=True,
            env=env,
            check=False,
        )

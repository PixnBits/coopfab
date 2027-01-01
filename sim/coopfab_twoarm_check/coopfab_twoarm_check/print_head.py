# SPDX-License-Identifier: Apache-2.0
"""Fake print head: nozzle TCPs trace a short line in the shared band.

No filament, melt, or extrusion physics. While a nozzle is on its
toolpath the node appends the measured TCP to a LINE_STRIP marker on
/coopfab/deposited_path. Normal prints keep one arm in the band. Paired
overhang mode is the exception: the right nozzle holds under a
cantilever while the left nozzle traces above it.

The line is a damped Jacobian walk on /compute_fk, 2 mm at a time.
MoveIt's ComputeCartesianPath stops after one 5 mm step on this 5-DOF
chain because setFromIK is called with a zero timeout.

Check H: while the right arm is on that line, deactivating the parked
arm's joint_trajectory_controller makes this node cancel the moving
arm's FollowJointTrajectory goal. Commanded motion then stops.
"""

import json
import math
import os
import shutil
import signal
import subprocess
import tempfile
import time
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import Point, Pose, PoseStamped
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    PlanningScene,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import (
    ApplyPlanningScene,
    GetMotionPlan,
    GetPlanningScene,
    GetPositionFK,
    GetStateValidity,
)
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64, String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker

from coopfab_twoarm_check.cm_client import switch_idempotent
from coopfab_twoarm_check.coop import (
    GATE_LABEL,
    INTRUSION_TARGET_M,
    NO_MOTION_JOINT_SPAN_RAD,
    SEAM,
    ZoneLock,
    bed_box,
    build_cells,
    build_coop_report,
    build_intrusion_report,
    joint_span_rad,
    mark_done,
    open_cells,
    pending_cells,
    plate_size_mm,
    reassign_unfinished,
    seam_manifest,
)
from coopfab_twoarm_check.pipeline import (
    COMPONENT_ID,
    FAULT_FUNCTIONAL,
    FAULT_SOLDER_TEMP,
    FEEDER_ID,
    FUNCTIONAL_RESULT_TOPIC,
    FUNCTIONAL_TRIGGER_TOPIC,
    JIG_ID,
    PIPELINE_PLACEMENT_BUDGET_M,
    PIPELINE_SOLDER_BUDGET_M,
    SOLDER_DWELL_S,
    STAGE_TOOLS,
    SUPPORT_ID,
    TEMP_FAULT_C,
    TEMP_NOMINAL_C,
    TEMP_TOPIC,
    build_pipeline_manifest,
    build_pipeline_report,
    functional_verdict,
    make_stage,
    pipeline_error_record,
    placement_ok,
    run_pipeline,
    solder_pad_ok,
    solder_refusal,
    tracking_ok,
)
from coopfab_twoarm_check.overhang import (
    CANDIDATES,
    STAMP_BOX_MM,
    SUPPORT_HOLD_TOLERANCE_M,
    PairedSupport,
    bed_for,
    build_overhang_report,
    build_refusal_report as build_overhang_refusal,
    nominal_part,
    part_manifest,
    support_loss_reason,
)
from coopfab_twoarm_check.loop import (
    build_manifest,
    build_report,
    build_unreachable_report,
    compare_paths,
    extrusion_layers,
    filament_rate_m_s,
    layer_box,
    parse_gcode,
    read_commit,
    rejection_detail_motions,
    slice_stl,
    surface_box,
    world_layers,
    world_motions,
    write_box_stl,
)
from coopfab_twoarm_check.tools import (
    DOCK_LIFTS_M,
    PLACEHOLDER_NOTE,
    RACK_ID,
    SEAT_TOPIC,
    TOOLS,
    ToolChanger,
    add_follow_up,
    build_fault_report,
    build_refusal_report as build_tool_refusal,
    build_swap_report,
    build_tool_manifest,
    dock_search_values,
    dock_tip_ok,
    execute_swap,
    execute_task,
    format_tool_event,
    in_left_workspace,
    iron_clearance_routes,
    object_id,
    rack_geometry,
    rank_bay_pairs,
    rank_extra_seats,
    rotate_vector,
    tool_offset,
    tool_tip,
    touch_links,
)
from coopfab_twoarm_check.r_diag import (
    empty_r_diag,
    format_r_diag_summary,
    format_r_sample_line,
    note_r_sample,
    public_r_diag,
    read_host_snapshot,
)
from coopfab_twoarm_check.toolpath import (
    ARM_JOINT_SUFFIXES,
    ARRIVE_JOINT_TOL_RAD,
    AXES,
    BAND_X,
    BAND_Y,
    BAND_Z,
    COMMAND_TOPIC,
    DEPOSITED_TOPIC,
    DESIRED_TOPIC,
    LINE_LENGTH_M,
    MIN_LINE_M,
    NOZZLE_PLACEHOLDER_OFFSET_Z_M,
    PRINT_SPEED_M_S,
    STATUS_TOPIC,
    _room,
    arm_joint_map,
    arm_joint_names,
    clip_joint,
    dist_to_segment,
    in_band,
    min_norm_dq,
    ready_joints,
    sample_joint_values,
    segment_from,
    with_exact_joint_goal,
)
from coopfab_twoarm_check.bag_wait import (
    closed_mcap_segments,
    recorder_command,
    wait_for_joint_arms,
    wait_for_messages,
    wait_for_subscriptions,
)

# Topics a check reads back out of its bag. Other recorded topics are
# expected-silent for that check: they are subscribed, and a message is
# not required. Check V passes the functional-test topics as silent
# because that stage does not run and the result count must stay 0.
SPAN_BAG_MESSAGES = ("/joint_states",)
# Enough for SequentialReader to open one finished segment. The hash and
# QoS are not checked against the mcap; the topic type is.
_JOINT_SEGMENT_METADATA = """\
rosbag2_bagfile_information:
  version: 9
  storage_identifier: mcap
  duration:
    nanoseconds: 1
  starting_time:
    nanoseconds_since_epoch: 0
  message_count: 1
  topics_with_message_count:
    - topic_metadata:
        name: /joint_states
        type: sensor_msgs/msg/JointState
        serialization_format: cdr
        offered_qos_profiles: []
        type_description_hash: ""
      message_count: 1
  compression_format: ""
  compression_mode: ""
  relative_file_paths:
    - bag_0.mcap
  files:
    - path: bag_0.mcap
      starting_time:
        nanoseconds_since_epoch: 0
      duration:
        nanoseconds: 1
      message_count: 1
  custom_data: ~
  ros_distro: jazzy
"""
PRINT_BAG_MESSAGES = (
    "/joint_states",
    DEPOSITED_TOPIC,
    "/coopfab/commanded_extrusion_rate",
    "/coopfab/commanded_tcp_speed",
    "/monitored_planning_scene",
)
TOOL_BAG_MESSAGES = ("/joint_states", STATUS_TOPIC)
SEAT_BAG_MESSAGES = TOOL_BAG_MESSAGES + (SEAT_TOPIC,)
PIPELINE_BAG_MESSAGES = SEAT_BAG_MESSAGES + (
    TEMP_TOPIC,
    FUNCTIONAL_TRIGGER_TOPIC,
    FUNCTIONAL_RESULT_TOPIC,
)
V_BAG_MESSAGES = SEAT_BAG_MESSAGES + (TEMP_TOPIC,)
SCENE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)

REPO = os.environ.get("COOPFAB_ROOT", "/ws/src/coopfab")
JOINT_QOS = QoSProfile(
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
# Best-effort, same as /joint_states. A reliable depth-10 desired stream
# published on every trace tick fills the writer while the launch test is
# taking joint callbacks. Synchronous Fast DDS then blocks this thread in
# publish(), so this node stops applying /clock and TF.
DESIRED_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
VEL_STOP_RAD_S = 0.05
# Parked-arm fault watch used by check H. The moving arm is the other one.
H_MOVING = "right"
H_FAULT_WATCH = "left"
# H healthy-arm start. RIGHT_REACH FK z=0.1585 m is 1.5 mm below BAND_Z[0].
# G/H then took grid seed (0.8, -1.4, 0.91, 0.87, 0.0), FK
# (0.1745, 0.0099, 0.1612), 1.2 mm above the floor (every right-arm log
# has "+y asked=0.0281"). Measured H settle from that seed: z=0.1553
# (run_tests_pin_1) and z=0.1603 (run_tests_1). This is the first existing
# grid sample whose pinned-macro FK is >=10 mm inside every band face:
# (0.1969, -0.0131, 0.1909), min face 26.9 mm (y-); +x room 63.1 mm.
H_RIGHT_START = (0.8, -1.4, 1.3, 0.0, 0.0)
# Always plan to H_RIGHT_START (do not skip via _near). The approach
# ends on those joints and waits inside ARRIVE_JOINT_TOL_RAD. Then hold
# 1 s so /joint_states match the controller hold before the trace.
H_SETTLE_TIME_S = 1.0


def _dist(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def _lerp(start, end, fraction):
    return tuple(start[i] + fraction * (end[i] - start[i]) for i in range(3))


def _seconds(duration):
    return float(duration.sec) + float(duration.nanosec) * 1e-9


def _duration_msg(seconds):
    if seconds < 0.0:
        seconds = 0.0
    sec = int(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    msg = Duration()
    msg.sec = sec
    msg.nanosec = nanosec
    return msg


class FakePrintHead(Node):
    """Traces each nozzle through the band, then stops the peer on an arm fault."""

    def __init__(self):
        super().__init__("fake_print_head")
        self._pos = {}
        self._vel = {}
        self._command = ""
        self._count_loop_goals = False
        self._loop_goals = 0
        self._loop_object_ids = []
        self._lock = None
        self._lock_cursor = 0
        self._observe_lock = False
        self._track_clearance = False
        self._min_clearance = float("inf")
        self._clearance_samples = 0
        self._split_deposits = False
        self._arm_deposits = {"left": [], "right": []}
        self._last_fault_stop = None
        self._coop_bed = None
        self._coop_seeds = {}
        self._paired = None
        self._paired_cursor = 0
        self._support_errors = []
        self._support_loss = None
        self._support_settle_error = None
        self._support_settle_point = None
        self._fk_cache = {}
        self._fk_pose_cache = {}
        self._capture = None
        self._overhang_points = []
        self._base_points = []
        self._base_printed = False
        self._overhang_part = None
        self._ctrl_states = {}
        self._ctrl_future = None
        self._ctrl_next_send = 0.0
        self._ctrl_logged = None
        self._deposit_points = []
        self._trace_errors = []

        self.create_subscription(JointState, "/joint_states", self._on_joints, JOINT_QOS)
        self.create_subscription(String, COMMAND_TOPIC, self._on_command, COMMAND_QOS)
        self._status_pub = self.create_publisher(String, STATUS_TOPIC, 10)
        self._deposit_pub = self.create_publisher(Marker, DEPOSITED_TOPIC, 10)
        self._desired_pubs = {
            side: self.create_publisher(PoseStamped, DESIRED_TOPIC.format(side=side), DESIRED_QOS)
            for side in ("left", "right")
        }
        self._rate_pub = self.create_publisher(Float64, "/coopfab/commanded_extrusion_rate", 10)
        self._speed_pub = self.create_publisher(Float64, "/coopfab/commanded_tcp_speed", 10)
        # Service and action calls from this use_sim_time node never complete.
        # The test node (system time) can call the same servers. Query them
        # from a node that does not follow /clock. Trajectory stamps still
        # come from this node's sim clock.
        self._ctrl_node = Node(
            "fake_print_head_ctrl",
            use_global_arguments=False,
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, False)],
        )
        self._fk_client = self._ctrl_node.create_client(GetPositionFK, "/compute_fk")
        self._plan_client = self._ctrl_node.create_client(GetMotionPlan, "/plan_kinematic_path")
        self._validity_client = self._ctrl_node.create_client(GetStateValidity, "/check_state_validity")
        self._list_controllers = self._ctrl_node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self._switch_controllers = self._ctrl_node.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )
        self._scene_client = self._ctrl_node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self._scene_get = self._ctrl_node.create_client(GetPlanningScene, "/get_planning_scene")
        self._seat_pub = self.create_publisher(String, SEAT_TOPIC, 10)
        self._solder_temp_c = TEMP_NOMINAL_C
        self._solder_temp_seen = None
        self._solder_temp_pub = self.create_publisher(Float64, TEMP_TOPIC, 10)
        self.create_subscription(Float64, TEMP_TOPIC, self._on_solder_temp, 10)
        self._functional_fault = False
        self._functional_seen = None
        self._probe_pub = self.create_publisher(String, FUNCTIONAL_TRIGGER_TOPIC, 10)
        self.create_subscription(String, FUNCTIONAL_TRIGGER_TOPIC, self._on_probe_trigger, 10)
        self._functional_pub = self.create_publisher(String, FUNCTIONAL_RESULT_TOPIC, 10)
        self.create_subscription(String, FUNCTIONAL_RESULT_TOPIC, self._on_functional_result, 10)
        self._changer = ToolChanger(on_event=self._on_tool_event)
        self._bays = None
        self._rack = None
        self._sampled_poses = []
        self._fixtures = None
        self._print_track = None
        self._pipeline_refusal = None
        self._tool_scene_ready = False
        self._tool_event_cursor = 0
        self._tool_object_ids = []
        self._tool_report_dir = None
        self._tool_report_path = None
        self._tool_swap_bag = None
        self._actions = {
            side: ActionClient(
                self._ctrl_node,
                FollowJointTrajectory,
                f"/{side}_joint_trajectory_controller/follow_joint_trajectory",
            )
            for side in ("left", "right")
        }
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._marker = Marker()
        self._marker.header.frame_id = "world"
        self._marker.ns = "deposited"
        self._marker.id = 0
        self._marker.type = Marker.LINE_STRIP
        self._marker.action = Marker.ADD
        self._marker.scale.x = 0.003
        self._marker.color.r = 0.95
        self._marker.color.g = 0.45
        self._marker.color.b = 0.1
        self._marker.color.a = 1.0
        self._marker.pose.orientation.w = 1.0
        # Keep this node on one executor. rclpy.spin_once() adds the node,
        # runs a single ready callback, then removes it, which restarts the
        # ready set. Under use_sim_time, /clock is always that first callback,
        # so list_controllers never completes.
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self)
        self._executor.add_node(self._ctrl_node)

    def _on_joints(self, msg):
        velocities = list(msg.velocity)
        for index, name in enumerate(msg.name):
            self._pos[name] = float(msg.position[index])
            if index < len(velocities):
                self._vel[name] = float(velocities[index])
        self._note_bag_message("/joint_states")

    def _on_command(self, msg):
        self._command = msg.data.strip()

    def _publish(self, text):
        print(f"print_head: {text}", flush=True)
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        self._note_bag_message(STATUS_TOPIC)
        log_dir = os.path.join(REPO, "artifacts", "logs")
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, "print_head.log"), "a", encoding="utf-8") as handle:
            handle.write(text + "\n")

    def _spin_once(self):
        # Constant timeout so the executor keeps walking the current ready
        # set down to service clients instead of rebuilding it.
        self._executor.spin_once(timeout_sec=0.05)
        self._sample_clearance()

    def _spin_trace(self):
        # The trace used to take one callback, then spin_until_future_complete
        # with a 1 s timeout. That builds a new wait. Waitables are yielded
        # before subscriptions, and the FollowJointTrajectory client is ready
        # for the whole line, so the new wait's first callback is that client.
        # /clock (best effort, depth 1) and the nozzle TF are never taken.
        # Desired stamps and the measured TCP stay at the toolpath start while
        # the joint trajectory runs. One clock message later makes the lerp
        # jump down the line (official run 1: 2.429 s of a 4 s line, 24.3 mm)
        # and the 0.15 s sampler keeps only the jumps (left 4, right 2).
        # Timeout 0 walks whatever is already ready. Stop once sim time moves
        # and a few later entities (joint states, TF) have been taken.
        before = self.get_clock().now().nanoseconds
        for _ in range(32):
            self._executor.spin_once(timeout_sec=0.0)
            if self.get_clock().now().nanoseconds != before:
                for _extra in range(8):
                    self._executor.spin_once(timeout_sec=0.0)
                self._sample_clearance()
                return
        self._sample_clearance()

    def _sample_clearance(self):
        """Nozzle gap and band occupancy. Off during checks G and H."""
        if not self._track_clearance and not self._observe_lock:
            return
        left = self._lookup_tcp("left")
        right = self._lookup_tcp("right")
        if left is None or right is None:
            return
        if self._track_clearance:
            gap = _dist(left, right)
            if gap < self._min_clearance:
                self._min_clearance = gap
            self._clearance_samples += 1
        if self._observe_lock and self._lock is not None:
            self._lock.observe(in_band(left), in_band(right))

    def _spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self._spin_once()

    def _wait_pred(self, predicate, timeout, detail):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._spin_once()
            if predicate():
                return
        if callable(detail):
            detail = detail()
        raise RuntimeError(detail)

    def _wait_future(self, future, timeout, detail):
        self._executor.spin_until_future_complete(future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(detail)
        return future.result()

    def _call(self, client, request, timeout):
        self._wait_pred(
            client.service_is_ready,
            timeout,
            f"service not available: {client.srv_name}",
        )
        future = client.call_async(request)
        result = self._wait_future(future, timeout, f"service call failed: {client.srv_name}")
        if result is None:
            raise RuntimeError(f"service call returned nothing: {client.srv_name}")
        return result

    def _state_msg(self, joints):
        state = RobotState()
        state.is_diff = False
        names = list(joints.keys())
        state.joint_state.name = names
        state.joint_state.position = [float(joints[name]) for name in names]
        return state

    def _merged(self, extra):
        merged = dict(self._pos)
        merged.update(extra)
        return merged

    def _fk(self, link_names, joints):
        request = GetPositionFK.Request()
        request.header.frame_id = "world"
        request.fk_link_names = list(link_names)
        request.robot_state = self._state_msg(joints)
        response = self._call(self._fk_client, request, 30.0)
        if response.error_code.val != 1:
            raise RuntimeError(f"FK failed ({response.error_code.val}) for {link_names}")
        points = {}
        orientations = {}
        for name, pose in zip(response.fk_link_names, response.pose_stamped):
            pos = pose.pose.position
            quat = pose.pose.orientation
            points[name] = (pos.x, pos.y, pos.z)
            orientations[name] = (quat.x, quat.y, quat.z, quat.w)
        return points, orientations

    def _validity(self, joints):
        request = GetStateValidity.Request()
        request.robot_state = self._state_msg(joints)
        request.group_name = ""
        return self._call(self._validity_client, request, 30.0)

    def _valid(self, joints):
        return bool(self._validity(joints).valid)

    def _invalid_names(self, joints):
        """None when the state is valid. Otherwise a short contact list."""
        response = self._validity(joints)
        if response.valid:
            return None
        names = []
        for contact in list(response.contacts)[:3]:
            names.append(f"{contact.contact_body_1}:{contact.contact_body_2}")
        return ",".join(names) if names else "no_contact"

    def _lookup_tcp(self, side):
        """Nozzle origin in the world frame. None when TF is not ready yet."""
        try:
            transform = self._tf.lookup_transform("world", f"{side}_nozzle_tcp", rclpy.time.Time())
        except Exception:
            return None
        trans = transform.transform.translation
        return (trans.x, trans.y, trans.z)

    def _measured_tcp(self, side):
        point = self._lookup_tcp(side)
        if point is not None:
            return point
        try:
            return self._fk_nozzle(side, self._pos)
        except RuntimeError:
            return None

    def _publish_desired(self, side, point):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose.position.x = float(point[0])
        msg.pose.position.y = float(point[1])
        msg.pose.position.z = float(point[2])
        msg.pose.orientation.w = 1.0
        self._desired_pubs[side].publish(msg)

    def _append_deposit(self, point, side=None):
        item = Point()
        item.x, item.y, item.z = (float(point[0]), float(point[1]), float(point[2]))
        self._deposit_points.append(item)
        if self._split_deposits and side in ("left", "right"):
            self._arm_deposits[side].append((item.x, item.y, item.z))
        if self._capture == "overhang":
            self._overhang_points.append((item.x, item.y, item.z))
        elif self._capture == "base":
            self._base_points.append((item.x, item.y, item.z))
        self._marker.header.stamp = self.get_clock().now().to_msg()
        self._marker.points = list(self._deposit_points)
        self._deposit_pub.publish(self._marker)
        self._note_bag_message(DEPOSITED_TOPIC)

    def _wait_ready(self):
        self._publish("waiting for controllers and MoveIt")
        self._wait_pred(
            self._list_controllers.service_is_ready,
            180.0,
            "controller_manager did not appear within 180 s",
        )

        def _controllers_up():
            self._refresh_controllers()
            needed = (
                "left_joint_state_broadcaster",
                "right_joint_state_broadcaster",
                "left_joint_trajectory_controller",
                "right_joint_trajectory_controller",
                "left_gripper_controller",
                "right_gripper_controller",
            )
            return all(self._ctrl_states.get(name) == "active" for name in needed)

        self._wait_pred(
            _controllers_up,
            180.0,
            lambda: f"controllers did not become active: {self._ctrl_states}",
        )
        for client in (self._fk_client, self._plan_client, self._validity_client):
            self._wait_pred(client.service_is_ready, 180.0, f"missing service {client.srv_name}")
        for side, client in self._actions.items():
            self._wait_pred(client.server_is_ready, 60.0, f"missing trajectory action for {side}")
        self._wait_pred(
            lambda: len(self._pos) >= 10,
            30.0,
            f"joint states incomplete: {sorted(self._pos)}",
        )

    def _take_controllers(self):
        try:
            result = self._ctrl_future.result()
        except Exception as exc:
            result = None
            self._publish(f"controllers call failed: {exc}")
        self._ctrl_future = None
        if result is None:
            return
        states = {item.name: item.state for item in result.controller}
        if states != self._ctrl_logged:
            summary = " ".join(f"{name}={state}" for name, state in sorted(states.items()))
            self._publish(f"controllers {summary}".rstrip())
            self._ctrl_logged = states
        self._ctrl_states = states

    def _refresh_controllers(self, *, wait=True):
        # list_controllers is read-only. One request is outstanding. A dropped
        # reply is removed and sent again about once a second. Do not cancel:
        # issue #4 aborts controller_manager when the reply write fails, which
        # is independent of the client cancelling. wait=False must not spin.
        # The trace path uses that so this call does not rebuild the wait set.
        now = time.monotonic()
        if self._ctrl_future is not None and self._ctrl_future.done():
            self._take_controllers()
        elif wait and self._ctrl_future is not None:
            self._executor.spin_until_future_complete(self._ctrl_future, timeout_sec=1.0)
            if self._ctrl_future.done():
                self._take_controllers()
            else:
                self._list_controllers.remove_pending_request(self._ctrl_future)
                self._ctrl_future = None
        if (
            self._ctrl_future is None
            and self._list_controllers.service_is_ready()
            and now >= self._ctrl_next_send
        ):
            self._ctrl_future = self._list_controllers.call_async(ListControllers.Request())
            self._ctrl_next_send = now + 1.0

    def _wait_command(self, expected, timeout):
        self._publish(f"waiting for {expected}")
        self._wait_pred(
            lambda: self._command == expected,
            timeout,
            f"did not receive {expected} (last command {self._command!r})",
        )

    def _near(self, goal, tolerance):
        return all(abs(self._pos.get(name, 99.0) - value) <= tolerance for name, value in goal.items())

    def _peak_vel(self, side):
        peaks = [abs(self._vel.get(name, 0.0)) for name in arm_joint_names(side)]
        return max(peaks) if peaks else 0.0

    def _max_joint_err(self, goal):
        return max(abs(self._pos.get(name, 99.0) - value) for name, value in goal.items())

    def _append_exact_goal(self, trajectory, goal):
        # ±0.02 rad below is only the planner's acceptance region. The first
        # in-band seed is 1.2 mm above the floor, and that box reaches about
        # z=0.149. The controller follows the last point, so that point is
        # the seed, not a sample inside the box.
        names = list(trajectory.joint_names)
        points = [
            (tuple(float(value) for value in point.positions), _seconds(point.time_from_start))
            for point in trajectory.points
        ]
        goal_positions = [float(goal[name]) for name in names]
        updated = with_exact_joint_goal(points, goal_positions)
        if len(updated) == len(points):
            return
        positions, when = updated[-1]
        last = trajectory.points[-1]
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        if len(last.velocities) == len(names):
            point.velocities = [0.0] * len(names)
        if len(last.accelerations) == len(names):
            point.accelerations = [0.0] * len(names)
        point.time_from_start = _duration_msg(when)
        trajectory.points.append(point)

    def _plan_to_joints(self, side, goal):
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.pipeline_id = "ompl"
        motion.group_name = f"{side}_arm"
        motion.num_planning_attempts = 3
        motion.allowed_planning_time = 5.0
        motion.max_velocity_scaling_factor = 0.4
        motion.max_acceleration_scaling_factor = 0.4
        motion.start_state = self._state_msg(self._pos)
        constraints = Constraints()
        for name, value in goal.items():
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(value)
            joint.tolerance_above = 0.02
            joint.tolerance_below = 0.02
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        motion.goal_constraints = [constraints]
        # ValidateSolution can reject one RRTConnect sample (error 99999)
        # without using the remaining attempts. Try again. A clear path for
        # this dock move is a few tens of milliseconds.
        trajectory = None
        code = None
        for attempt in range(3):
            response = self._call(self._plan_client, request, 60.0)
            code = response.motion_plan_response.error_code.val
            trajectory = response.motion_plan_response.trajectory.joint_trajectory
            if code == 1 and trajectory.points:
                break
            self._publish(f"plan retry side={side} attempt={attempt + 1} error_code={code}")
            trajectory = None
        if trajectory is None or not trajectory.points:
            raise RuntimeError(f"plan to park/start {side} failed (error_code={code})")
        self._append_exact_goal(trajectory, goal)
        self._stamp_and_send(side, trajectory, deposit=False, segment=None, fault_watch=None)
        self._wait_pred(
            lambda: (
                self._near(goal, ARRIVE_JOINT_TOL_RAD)
                and self._peak_vel(side) <= VEL_STOP_RAD_S
            ),
            40.0,
            lambda: (
                f"{side} did not reach the planned joints "
                f"(max abs err {self._max_joint_err(goal):.4f} rad, "
                f"peak vel {self._peak_vel(side):.4f})"
            ),
        )

    def _ensure_outside(self, side):
        goal = ready_joints(side)
        if self._near(goal, 0.08):
            point = self._fk_nozzle(side, self._pos)
            if not in_band(point):
                return
        self._publish(f"parking {side} outside the band")
        self._plan_to_joints(side, goal)
        point = self._fk_nozzle(side, self._pos)
        if in_band(point):
            raise RuntimeError(f"parked {side} nozzle is still in the band at {point}")

    def _fk_nozzle(self, side, joints):
        link = f"{side}_nozzle_tcp"
        points, _ori = self._fk([link], joints)
        return points[link]

    def _seed_state(self, side, values):
        other = "right" if side == "left" else "left"
        merged = dict(self._pos)
        merged.update(ready_joints(other))
        merged.update(arm_joint_map(side, values))
        return merged

    def _jacobian_dq(self, side, joints, delta):
        """Joint increment from a numerical 3x5 Jacobian. Wrist roll is near 0."""
        names = arm_joint_names(side)
        current = self._fk_nozzle(side, joints)
        columns = []
        for name in names:
            bumped = dict(joints)
            bumped[name] = clip_joint(name, joints[name] + 1e-3)
            actual_eps = bumped[name] - joints[name]
            if abs(actual_eps) < 1e-8:
                bumped[name] = clip_joint(name, joints[name] - 1e-3)
                actual_eps = bumped[name] - joints[name]
            if abs(actual_eps) < 1e-8:
                columns.append((0.0, 0.0, 0.0))
                continue
            point = self._fk_nozzle(side, bumped)
            columns.append(tuple((point[index] - current[index]) / actual_eps for index in range(3)))
        return min_norm_dq(columns, delta)

    def _jacobian_line(self, side, start, end, seed, hold_m=0.0015, progress_m=0.0005):
        """Walk the nozzle along the segment. Stop when a step leaves the line.

        Knots are 2 mm apart. A step is kept when the TCP stays within 4 mm
        of the segment, inside the band, and closer to the end.
        ``hold_m`` and ``progress_m`` keep the check G defaults. The CAD
        loop passes a tighter pair so a 0.2 mm layer step is not skipped.
        """
        length = _dist(start, end)
        steps = max(1, int(math.ceil(length / 0.002)))
        joints = dict(seed)
        samples = [dict(joints)]
        achieved = start
        names = arm_joint_names(side)
        for index in range(1, steps + 1):
            target = _lerp(start, end, index / float(steps))
            current = self._fk_nozzle(side, joints)
            delta = tuple(target[index_xyz] - current[index_xyz] for index_xyz in range(3))
            if (
                _dist(current, target) <= hold_m
                and dist_to_segment(current, start, end) <= 0.004
                and in_band(current)
            ):
                samples.append(dict(joints))
                achieved = current
                continue
            step = self._jacobian_dq(side, joints, delta)
            peak = max(abs(value) for value in step)
            if peak > 0.2:
                step = tuple(value * (0.2 / peak) for value in step)
            trial = dict(joints)
            for name, inc in zip(names, step):
                trial[name] = clip_joint(name, joints[name] + inc)
            actual = self._fk_nozzle(side, trial)
            if not in_band(actual) or dist_to_segment(actual, start, end) > 0.004:
                break
            if _dist(actual, end) > _dist(achieved, end) - progress_m:
                break
            joints = trial
            samples.append(dict(joints))
            achieved = actual
        return samples, achieved

    def _line_from_seed(self, side, seed):
        """Longest in-band Jacobian line from this seed, or None."""
        start = self._fk_nozzle(side, seed)
        if segment_from(start) is None or not self._valid(seed):
            return None
        best = None
        directions = sorted(AXES, key=lambda name: _room(start, name), reverse=True)
        for axis_name in directions:
            chosen = segment_from(start, prefer_length=LINE_LENGTH_M, axis=axis_name)
            if chosen is None:
                continue
            end, length, axis = chosen
            samples, achieved_end = self._jacobian_line(side, start, end, seed)
            achieved = _dist(start, achieved_end)
            self._publish(
                f"jacobian line side={side} axis={axis} asked={length:.4f} "
                f"got={achieved:.4f} samples={len(samples)}"
            )
            if achieved + 1e-6 < MIN_LINE_M or len(samples) < 2:
                continue
            if best is None or achieved > best["length"]:
                best = {
                    "seed": {name: seed[name] for name in arm_joint_names(side)},
                    "start": start,
                    "end": achieved_end,
                    "length": achieved,
                    "axis": axis,
                    "samples": samples,
                }
        return best

    def _joints_trajectory(self, side, samples):
        trajectory = JointTrajectory()
        trajectory.joint_names = arm_joint_names(side)
        for joints in samples:
            point = JointTrajectoryPoint()
            point.positions = [float(joints[name]) for name in trajectory.joint_names]
            trajectory.points.append(point)
        return trajectory

    def _retime(self, trajectory, duration):
        count = len(trajectory.points)
        if count == 0:
            return trajectory
        retimed = trajectory
        for index, point in enumerate(retimed.points):
            fraction = 0.0 if count == 1 else index / float(count - 1)
            point.time_from_start = _duration_msg(duration * fraction)
            # Leave velocities empty so the trajectory controller interpolates
            # positions over time. Zeros at every knot make it stop at each
            # sample instead of tracking the line.
            point.velocities = []
            point.accelerations = []
        return retimed

    def _stamp_and_send(
        self,
        side,
        trajectory,
        deposit,
        segment,
        fault_watch,
        fault_prefix="H",
        support_hold=None,
        measure=None,
        *,
        sample_clock=None,
    ):
        # loss_here is local so a later park plan, which does not pass
        # support_hold, does not reuse a support-loss from this send.
        loss_here = False
        if support_hold is not None:
            self._support_loss = None
            self._support_errors = []
        if self._count_loop_goals:
            self._loop_goals += 1
        client = self._actions[side]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        start_at = self.get_clock().now() + rclpy.duration.Duration(seconds=0.3)
        goal.trajectory.header.stamp = start_at.to_msg()
        send_future = client.send_goal_async(goal)
        handle = self._wait_future(send_future, 30.0, f"{side} trajectory goal was not acknowledged")
        if handle is None or not handle.accepted:
            raise RuntimeError(f"{side} trajectory was rejected")
        result_future = handle.get_result_async()
        total = _seconds(trajectory.points[-1].time_from_start)
        if total <= 0.0:
            total = 0.5
        errors = []
        fault_time = None
        quiet_since = None
        announced = fault_watch is None
        # Wall cap, not a sim-time budget. A low real-time factor still has
        # to finish a short line before the launch test gives up.
        deadline = time.monotonic() + max(180.0, total * 30.0)
        stop_dt = None
        while not result_future.done() or fault_time is not None:
            # Approach and park goals do not publish desired poses. Keep their
            # original spin. The 0 s drain is only for the measured line, where
            # a rebuilt wait was skipping /clock and TF.
            if segment is None:
                self._spin_once()
                self._refresh_controllers()
            else:
                self._spin_trace()
                self._refresh_controllers(wait=False)
                # The 0 s drain returns immediately. Yield so gz can publish /clock.
                time.sleep(0.001)
            if time.monotonic() > deadline:
                handle.cancel_goal_async()
                raise RuntimeError(f"{side} trajectory timed out")
            elapsed = (self.get_clock().now() - start_at).nanoseconds / 1e9
            fraction = 0.0 if elapsed <= 0.0 else min(1.0, elapsed / total)
            if segment is not None:
                desired = _lerp(segment[0], segment[1], fraction)
                self._publish_desired(side, desired)
                if deposit and elapsed >= 0.0:
                    if measure is None:
                        actual = self._measured_tcp(side)
                    else:
                        actual = measure(side)
                    if actual is not None:
                        self._append_deposit(actual, side=side)
                        error = _dist(actual, desired)
                        errors.append(error)
                        # Check R passes sample_clock. One clock read per
                        # sample, after the error is stored. The 0.001 s
                        # yield above is unchanged, and this adds no sleep.
                        if sample_clock is not None:
                            try:
                                sample_clock(len(errors) - 1, error, elapsed, total)
                            except Exception:
                                pass
            if fault_watch is not None and not announced and elapsed >= 0.0:
                start, end = segment
                self._publish(
                    f"{fault_prefix} motion started "
                    f"moving={side} fault_watch={fault_watch}_joint_trajectory_controller "
                    f"x0={start[0]:.4f} y0={start[1]:.4f} z0={start[2]:.4f} "
                    f"x1={end[0]:.4f} y1={end[1]:.4f} z1={end[2]:.4f}"
                )
                announced = True
            if fault_watch is not None and announced and fault_time is None:
                watch_name = f"{fault_watch}_joint_trajectory_controller"
                watched = self._ctrl_states.get(watch_name)
                if watched is not None and watched != "active":
                    fault_time = self.get_clock().now()
                    # t_fault_sim_s is this node's sim clock at the first
                    # sample where the watched controller is not active.
                    t_fault = fault_time.nanoseconds / 1e9
                    self._publish(
                        f"{fault_prefix} fault seen watch={watch_name} state={watched} "
                        f"t_fault_sim_s={t_fault:.6f}"
                    )
                    handle.cancel_goal_async()
                    if support_hold is not None and self._support_loss is None:
                        self._support_loss = "controller_inactive"
                        loss_here = True
            if (
                support_hold is not None
                and segment is not None
                and elapsed >= 0.0
                and fault_time is None
            ):
                held = self._measured_tcp("right")
                error = None if held is None else _dist(held, support_hold["target"])
                if error is not None:
                    self._support_errors.append(error)
                reason = support_loss_reason(
                    self._ctrl_states.get("right_joint_trajectory_controller"),
                    error,
                    support_hold["trip_m"],
                )
                if reason is not None:
                    self._support_loss = reason
                    loss_here = True
                    fault_time = self.get_clock().now()
                    t_fault = fault_time.nanoseconds / 1e9
                    watched = self._ctrl_states.get("right_joint_trajectory_controller") or "unknown"
                    self._publish(
                        f"{fault_prefix} fault seen watch=right_joint_trajectory_controller "
                        f"state={watched} reason={reason} t_fault_sim_s={t_fault:.6f}"
                    )
                    handle.cancel_goal_async()
            if fault_time is not None:
                if self._peak_vel(side) <= VEL_STOP_RAD_S:
                    if quiet_since is None:
                        quiet_since = self.get_clock().now()
                    quiet = (self.get_clock().now() - quiet_since).nanoseconds / 1e9
                    if quiet >= 0.2:
                        # dt_sim_s ends at the first under-speed sample.
                        # The 0.2 s confirmation above is not part of it.
                        stop_dt = (quiet_since - fault_time).nanoseconds / 1e9
                        break
                else:
                    quiet_since = None
                if (self.get_clock().now() - fault_time).nanoseconds / 1e9 > 8.0:
                    raise RuntimeError(
                        f"{side} did not stop within 8 s of the arm fault "
                        f"(peak vel {self._peak_vel(side):.4f} rad/s)"
                    )
            if result_future.done() and fault_time is None:
                break
        if fault_watch is not None or loss_here:
            if stop_dt is None or fault_time is None or quiet_since is None:
                if fault_watch is not None:
                    raise RuntimeError(
                        f"{fault_prefix} motion finished before the arm fault was injected"
                    )
                raise RuntimeError(f"{fault_prefix} support loss did not stop {side}")
            # Same definition the launch test logs as dt_sim_s: sim clock at
            # the first inactive controller sample, to sim clock at the first
            # sample with peak |velocity| <= VEL_STOP_RAD_S.
            t_fault = round(fault_time.nanoseconds / 1e9, 6)
            t_stop = round(quiet_since.nanoseconds / 1e9, 6)
            stop_dt = round(t_stop - t_fault, 6)
            tcp = self._measured_tcp(side)
            self._last_fault_stop = {
                "arm": side,
                "in_band": bool(tcp is not None and in_band(tcp)),
                "watch": fault_watch,
                "dt_sim_s": stop_dt,
                "tcp_m": None if tcp is None else [round(float(value), 6) for value in tcp],
            }
            self._publish(
                f"{fault_prefix} stopped moving={side} dt_sim_s={stop_dt:.6f} "
                f"t_fault_sim_s={t_fault:.6f} t_stop_sim_s={t_stop:.6f}"
            )
            return errors
        result = result_future.result()
        status = result.status if result is not None else None
        if status != GoalStatus.STATUS_SUCCEEDED:
            error_code = getattr(getattr(result, "result", None), "error_code", None)
            raise RuntimeError(f"{side} trajectory status {status} error_code {error_code}")
        return errors

    def _accepted_prefix(self, side, samples):
        kept = []
        for joints in samples:
            if not self._valid(joints):
                break
            kept.append(joints)
        return kept

    def _h_start_values(self, side):
        if side != H_MOVING:
            raise RuntimeError(f"check H moving arm must be {H_MOVING}, got {side}")
        return H_RIGHT_START

    def _trace(self, side, fault_watch):
        other = "right" if side == "left" else "left"
        self._ensure_outside(other)
        if fault_watch is not None:
            values = self._h_start_values(side)
            seed = self._seed_state(side, values)
            best = self._line_from_seed(side, seed)
            if best is None:
                start = self._fk_nozzle(side, seed)
                raise RuntimeError(
                    f"H start seed for {side} has no in-band line at {start}"
                )
            goal = best["seed"]
            axis = best["axis"]
            self._publish(f"moving {side} to H start")
            self._plan_to_joints(side, goal)
            self._spin(H_SETTLE_TIME_S)
        else:
            best = None
            in_band_seeds = 0
            for values in sample_joint_values(side):
                seed = self._seed_state(side, values)
                try:
                    start = self._fk_nozzle(side, seed)
                except RuntimeError as exc:
                    self._publish(f"seed skipped: {exc}")
                    continue
                if segment_from(start) is None:
                    continue
                in_band_seeds += 1
                best = self._line_from_seed(side, seed)
                if best is not None:
                    break
                if in_band_seeds >= 8:
                    break
            if best is None:
                raise RuntimeError(
                    f"toolpath for {side} did not cover {MIN_LINE_M:.3f} m "
                    f"on any in-band axis ({in_band_seeds} in-band seeds)"
                )
            goal = best["seed"]
            axis = best["axis"]
            self._publish(f"moving {side} to toolpath start")
            if not self._near(goal, ARRIVE_JOINT_TOL_RAD):
                self._plan_to_joints(side, goal)
        arrived = dict(self._pos)
        start = self._fk_nozzle(side, arrived)
        if fault_watch is not None:
            margins = (
                start[0] - BAND_X[0],
                BAND_X[1] - start[0],
                start[1] - BAND_Y[0],
                BAND_Y[1] - start[1],
                start[2] - BAND_Z[0],
                BAND_Z[1] - start[2],
            )
            self._publish(
                "H settle "
                f"side={side} x={start[0]:.4f} y={start[1]:.4f} z={start[2]:.4f} "
                f"margin_xmin={margins[0]:.4f} margin_xmax={margins[1]:.4f} "
                f"margin_ymin={margins[2]:.4f} margin_ymax={margins[3]:.4f} "
                f"margin_zmin={margins[4]:.4f} margin_zmax={margins[5]:.4f}"
            )
        chosen = segment_from(start, prefer_length=LINE_LENGTH_M, axis=axis)
        if chosen is None:
            raise RuntimeError(f"{side} arrived outside a usable {axis} segment at {start}")
        _end, length, axis = chosen
        samples, achieved_end = self._jacobian_line(side, start, _end, arrived)
        samples = self._accepted_prefix(side, samples)
        if len(samples) >= 2:
            achieved_end = self._fk_nozzle(side, samples[-1])
        achieved = _dist(start, achieved_end)
        self._publish(
            f"jacobian execute side={side} axis={axis} asked={length:.4f} "
            f"got={achieved:.4f} samples={len(samples)}"
        )
        if achieved + 1e-6 < MIN_LINE_M or len(samples) < 2 or not in_band(start) or not in_band(achieved_end):
            raise RuntimeError(
                f"toolpath for {side} did not cover the line "
                f"(axis {axis} achieved {achieved:.4f} m from {start} to {achieved_end})"
            )
        end = achieved_end
        fraction = 0.0 if length <= 0.0 else achieved / length
        trajectory = self._joints_trajectory(side, samples)
        self._publish(
            "trace_begin "
            f"side={side} length={achieved:.4f} axis={axis} "
            f"x0={start[0]:.4f} y0={start[1]:.4f} z0={start[2]:.4f} "
            f"x1={end[0]:.4f} y1={end[1]:.4f} z1={end[2]:.4f}"
        )
        duration = max(achieved / PRINT_SPEED_M_S, 2.0)
        self._retime(trajectory, duration)
        self._publish(f"trace_plan side={side} fraction={fraction:.3f} duration_s={duration:.2f}")
        errors = self._stamp_and_send(
            side,
            trajectory,
            deposit=fault_watch is None,
            segment=(start, end),
            fault_watch=fault_watch,
        )
        if fault_watch is None:
            peak = max(errors) if errors else float("inf")
            rms = math.sqrt(sum(value * value for value in errors) / len(errors)) if errors else float("inf")
            self._trace_errors.extend(errors)
            self._publish(
                f"trace_end side={side} samples={len(errors)} peak_m={peak:.6f} rms_m={rms:.6f}"
            )

    def _share(self, *parts):
        from ament_index_python.packages import get_package_share_directory

        return os.path.join(get_package_share_directory("coopfab_twoarm_check"), *parts)

    def _loop_stl(self, mode):
        if mode == "j":
            return self._share("parts", "unreachable_plate.stl")
        override = os.environ.get("COOPFAB_LOOP_STL", "").strip()
        if override:
            return override
        return self._share("parts", "test_plate.stl")

    def _loop_dir(self, mode):
        override = os.environ.get("COOPFAB_LOOP_REPORT_DIR", "").strip()
        if override and os.environ.get("COOPFAB_LOOP_ONLY") == "1":
            return override
        # A fresh container reuses the same pid, and the bag dir lives on the
        # mounted artifacts tree. ros2 bag record refuses an existing folder.
        token = f"{time.strftime('%Y%m%dT%H%M%S')}_{os.getpid()}_{time.monotonic_ns()}"
        return os.path.join(REPO, "artifacts", f"loop_{mode}_{token}")

    def _write_json(self, path, document):
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(document, handle, indent=2, sort_keys=True)
            handle.write("\n")

    def _write_loop_files(
        self,
        report_dir,
        document,
        stl,
        version,
        settings_sha,
        commit,
        result,
        seam=None,
        executed_path=None,
        overhang=None,
    ):
        report_path = os.path.join(report_dir, "report.json")
        self._write_json(report_path, document)
        manifest = build_manifest(
            stl,
            version,
            settings_sha,
            commit,
            result,
            "report.json",
            getattr(self, "_loop_bag_dir", None),
            seam=seam,
            executed_path=executed_path,
            overhang=overhang,
        )
        self._write_json(os.path.join(report_dir, "manifest.json"), manifest)
        return report_path

    def _qos_block(self, reliability, durability, depth):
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

    def _note_bag_message(self, topic):
        counts = getattr(self, "_bag_counts", None)
        if not counts or topic not in counts:
            return
        counts[topic] += 1

    def _bag_sleep(self, seconds):
        if seconds > 0.0:
            self._spin(seconds)

    def _read_loop_bag_log(self):
        path = getattr(self, "_loop_bag_log_path", None)
        if not path:
            return ""
        try:
            with open(path, encoding="utf-8", errors="replace") as handle:
                return handle.read()
        except OSError:
            return ""

    def _loop_bag_exited(self):
        proc = getattr(self, "_loop_bag", None)
        return proc is None or proc.poll() is not None

    def _on_bag_scene(self, _msg):
        self._note_bag_message("/monitored_planning_scene")

    def _open_bag_witnesses(self):
        """Count messages only after the recorder has subscribed.

        A pre-subscribe publish must not satisfy the stop gate. The scene
        topic has no publisher in this node, so a short-lived subscription
        witnesses it. Other required topics are counted at their existing
        publish sites and at the joint-state callback.
        """
        self._bag_counts = {topic: 0 for topic in self._bag_message_topics}
        self._bag_witnesses = []
        if "/monitored_planning_scene" not in self._bag_counts:
            return
        self._bag_witnesses.append(
            self.create_subscription(
                PlanningScene,
                "/monitored_planning_scene",
                self._on_bag_scene,
                SCENE_QOS,
            )
        )

    def _close_bag_witnesses(self):
        for sub in getattr(self, "_bag_witnesses", ()) or ():
            try:
                self.destroy_subscription(sub)
            except Exception:
                pass
        self._bag_witnesses = []
        self._bag_counts = None

    def _start_loop_bag(
        self,
        report_dir,
        extra_topics=None,
        bag_name="bag",
        message_topics=(),
        expected_silent=(),
        require_joint_arms=False,
    ):
        bag_dir = os.path.join(report_dir, bag_name)
        qos_path = os.path.join(report_dir, f"{bag_name}_qos.yaml")
        lines = ["/joint_states:"]
        lines += self._qos_block("best_effort", "volatile", 100)
        lines.append("/clock:")
        lines += self._qos_block("best_effort", "volatile", 100)
        for topic in (
            "/coopfab/deposited_path",
            "/coopfab/commanded_extrusion_rate",
            "/coopfab/commanded_tcp_speed",
            "/coopfab/print_status",
        ):
            lines.append(f"{topic}:")
            lines += self._qos_block("reliable", "volatile", 50)
        # MoveIt offers this topic as volatile. Transient-local records nothing.
        lines.append("/monitored_planning_scene:")
        lines += self._qos_block("reliable", "volatile", 10)
        for topic in extra_topics or ():
            lines.append(f"{topic}:")
            lines += self._qos_block("reliable", "volatile", 50)
        lines.append("")
        with open(qos_path, "w", encoding="utf-8") as handle:
            handle.write("\n".join(lines))
        log_path = os.path.join(report_dir, f"{bag_name}_record.log")
        self._loop_bag_log_path = log_path
        self._loop_bag_log = open(log_path, "w", encoding="utf-8", buffering=1)
        self._loop_bag_dir = bag_dir
        topics = [
            "/joint_states",
            "/clock",
            "/coopfab/deposited_path",
            "/coopfab/commanded_extrusion_rate",
            "/coopfab/commanded_tcp_speed",
            "/coopfab/print_status",
            "/monitored_planning_scene",
            *(extra_topics or ()),
        ]
        self._bag_message_topics = tuple(message_topics)
        self._bag_silent = tuple(expected_silent)
        self._bag_counts = None
        self._bag_witnesses = []
        self._bag_arm_cache = {}
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        record_argv = [
            "ros2",
            "bag",
            "record",
            "-s",
            "mcap",
            "-o",
            bag_dir,
            "--qos-profile-overrides-path",
            qos_path,
        ]
        if require_joint_arms:
            # A finished segment can be read while the recorder keeps going.
            # Cache 0 puts each sample in that segment instead of holding it
            # until the process exits. The split is wall time, not a budget.
            record_argv += ["--max-bag-duration", "1", "--max-cache-size", "0"]
        record_argv += topics
        self._loop_bag = subprocess.Popen(
            recorder_command(record_argv),
            stdout=self._loop_bag_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=env,
        )
        # Subscribe to every recorded topic before the check moves or refuses.
        wait_for_subscriptions(
            topics,
            self._read_loop_bag_log,
            now=time.monotonic,
            sleep=self._bag_sleep,
            poll_exited=self._loop_bag_exited,
        )
        if require_joint_arms:
            # Both arms must already be in this bag before the refusal or
            # rejection. The second joint_state_broadcaster can match the
            # recorder after the first sample, and a short check used to
            # stop before that sample existed. Witnesses stay closed until
            # this returns, so a timeout does not also wait for print_status.
            wait_for_joint_arms(
                self._closed_bag_joint_names,
                now=time.monotonic,
                sleep=self._bag_sleep,
                poll_exited=self._loop_bag_exited,
            )
        if message_topics:
            self._open_bag_witnesses()

    def _closed_mcap_paths(self):
        """Segments rosbag2 has finished. The highest index is still open."""
        bag_dir = getattr(self, "_loop_bag_dir", None)
        if not bag_dir or not os.path.isdir(bag_dir):
            return []
        try:
            names = os.listdir(bag_dir)
        except OSError:
            return []
        return [
            os.path.join(bag_dir, name)
            for name in closed_mcap_segments(bag_dir, names)
        ]

    def _closed_bag_joint_names(self):
        found = []
        cache = getattr(self, "_bag_arm_cache", None)
        if cache is None:
            cache = {}
            self._bag_arm_cache = cache
        for path in self._closed_mcap_paths():
            try:
                size = os.path.getsize(path)
            except OSError:
                continue
            key = (path, size)
            if key not in cache:
                names = self._joint_names_in_mcap(path)
                if names is None:
                    continue
                cache[key] = names
            found.extend(cache[key])
        return found

    def _mcap_has_footer(self, path):
        try:
            with open(path, "rb") as handle:
                handle.seek(0, os.SEEK_END)
                if handle.tell() < 8:
                    return False
                handle.seek(-8, os.SEEK_END)
                return handle.read(8) == b"\x89MCAP0\r\n"
        except OSError:
            return False

    def _joint_names_in_mcap(self, path):
        """Joint names on ``/joint_states`` in one finished segment.

        Returns None while the segment has no footer. An empty list means
        the segment closed with no joint sample. Planning-scene payloads
        also contain joint names, so the topic is filtered.
        """
        if not self._mcap_has_footer(path):
            return None
        import rosbag2_py
        from rclpy.serialization import deserialize_message

        temp_dir = tempfile.mkdtemp(prefix="coopfab-bag-arm-")
        try:
            shutil.copyfile(path, os.path.join(temp_dir, "bag_0.mcap"))
            with open(os.path.join(temp_dir, "metadata.yaml"), "w", encoding="utf-8") as handle:
                handle.write(_JOINT_SEGMENT_METADATA)
            reader = rosbag2_py.SequentialReader()
            reader.open(
                rosbag2_py.StorageOptions(uri=temp_dir, storage_id="mcap"),
                rosbag2_py.ConverterOptions(
                    input_serialization_format="cdr",
                    output_serialization_format="cdr",
                ),
            )
            names = []
            while reader.has_next():
                topic, data, _stamp = reader.read_next()
                if topic != "/joint_states":
                    continue
                if not isinstance(data, (bytes, bytearray)):
                    data = bytes(data)
                msg = deserialize_message(data, JointState)
                names.extend(msg.name)
            return names
        finally:
            shutil.rmtree(temp_dir, ignore_errors=True)

    def _stop_loop_bag(self):
        proc = getattr(self, "_loop_bag", None)
        if proc is None:
            return
        error = None
        try:
            if proc.poll() is None and getattr(self, "_bag_counts", None) is not None:
                wait_for_messages(
                    getattr(self, "_bag_message_topics", ()),
                    lambda: getattr(self, "_bag_counts", None),
                    now=time.monotonic,
                    sleep=self._bag_sleep,
                    poll_exited=self._loop_bag_exited,
                    expected_silent=getattr(self, "_bag_silent", ()),
                )
        except Exception as exc:
            error = exc
        finally:
            self._close_bag_witnesses()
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
            log = getattr(self, "_loop_bag_log", None)
            if log is not None:
                log.close()
                self._loop_bag_log = None
            self._loop_bag = None
        if error is not None:
            raise error

    def _arm_joint_positions(self):
        names = arm_joint_names("left") + arm_joint_names("right")
        if any(name not in self._pos for name in names):
            return None
        return {name: float(self._pos[name]) for name in names}

    def _annotate_joint_span(self, path, span):
        with open(path, encoding="utf-8") as handle:
            document = json.load(handle)
        document["joint_span_rad"] = None if span is None else round(float(span), 6)
        document["no_motion_budget_rad"] = NO_MOTION_JOINT_SPAN_RAD
        document["no_motion_label"] = GATE_LABEL
        self._write_json(path, document)

    def _loop_seed(self):
        """First left seed that can trace an in-band line. No motion."""
        for values in sample_joint_values("left"):
            seed = self._seed_state("left", values)
            try:
                best = self._line_from_seed("left", seed)
            except RuntimeError as exc:
                self._publish(f"loop seed skipped: {exc}")
                continue
            if best is not None:
                return seed
        return None

    def _preview_leg(self, joints, cursor, target):
        if _dist(cursor, target) <= 0.0003:
            return joints, cursor, True
        samples, achieved = self._jacobian_line(
            "left",
            cursor,
            target,
            joints,
            hold_m=0.0002,
            progress_m=0.00005,
        )
        if not samples or _dist(achieved, target) > 0.0015:
            return joints, achieved, False
        return dict(samples[-1]), achieved, True

    def _preflight_motions(self, motions):
        joints = self._loop_seed()
        if joints is None:
            return "no_seed"
        self._cad_seed = joints
        cursor = self._fk_nozzle("left", joints)
        for motion in motions:
            for target in (motion["start"], motion["end"]):
                joints, cursor, ok = self._preview_leg(joints, cursor, target)
                if not ok:
                    return "jacobian"
        return None

    def _activate_left(self):
        self._activate_arm("left")

    def _activate_arm(self, side):
        name = f"{side}_joint_trajectory_controller"

        def _spin(future, timeout):
            self._executor.spin_until_future_complete(future, timeout_sec=timeout)

        response = switch_idempotent(
            _spin,
            self._list_controllers,
            self._switch_controllers,
            [],
            [name],
            30.0,
        )
        if not response.ok:
            raise RuntimeError(f"{name} did not activate: {response.message}")
        self._publish(f"loop_controller {name}=active")

    def _add_box(self, object_id, size, center):
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(value) for value in size]
        pose = Pose()
        pose.position.x = float(center[0])
        pose.position.y = float(center[1])
        pose.position.z = float(center[2])
        pose.orientation.w = 1.0
        item = CollisionObject()
        item.header.frame_id = "world"
        item.id = object_id
        item.primitives = [primitive]
        item.primitive_poses = [pose]
        item.operation = CollisionObject.ADD
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [item]
        request = ApplyPlanningScene.Request()
        request.scene = scene
        response = self._call(self._scene_client, request, 30.0)
        if not response.success:
            raise RuntimeError(f"planning scene rejected {object_id}")
        self._loop_object_ids.append(object_id)
        self._publish(f"scene_object id={object_id}")

    def _remove_loop_objects(self):
        """Drop collision objects from the previous loop before planning again."""
        ids = list(self._loop_object_ids)
        self._loop_object_ids = []
        if not ids:
            return
        objects = []
        for object_id in ids:
            item = CollisionObject()
            item.header.frame_id = "world"
            item.id = object_id
            item.operation = CollisionObject.REMOVE
            objects.append(item)
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = objects
        request = ApplyPlanningScene.Request()
        request.scene = scene
        response = self._call(self._scene_client, request, 30.0)
        if not response.success:
            raise RuntimeError("planning scene did not remove the previous loop objects")

    def _remove_one_object(self, object_id):
        self._loop_object_ids = [item for item in self._loop_object_ids if item != object_id]
        item = CollisionObject()
        item.header.frame_id = "world"
        item.id = object_id
        item.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects = [item]
        request = ApplyPlanningScene.Request()
        request.scene = scene
        response = self._call(self._scene_client, request, 30.0)
        if not response.success:
            raise RuntimeError(f"planning scene did not remove {object_id}")

    def _plan_away_from_bed(self, side, goal):
        """Park without the placeholder bed in the start state.

        At nozzle height the gripper mesh intersects that box, so MoveIt
        aborts a departure that starts on the plate. The bed goes back
        before the next approach.
        """
        bed = self._coop_bed
        if bed is None:
            self._plan_to_joints(side, goal)
            return
        object_id, size, center = bed
        self._remove_one_object(object_id)
        self._publish(f"scene_object id={object_id} removed_for=park")
        try:
            self._plan_to_joints(side, goal)
        finally:
            self._add_box(object_id, size, center)

    def _clear_deposit(self):
        self._deposit_points = []
        self._marker.action = Marker.DELETEALL
        self._marker.points = []
        self._marker.header.stamp = self.get_clock().now().to_msg()
        self._deposit_pub.publish(self._marker)
        self._note_bag_message(DEPOSITED_TOPIC)
        self._marker.action = Marker.ADD

    def _publish_loop_rates(self, extrude):
        speed = Float64()
        speed.data = float(PRINT_SPEED_M_S)
        rate = Float64()
        rate.data = float(filament_rate_m_s()) if extrude else 0.0
        self._speed_pub.publish(speed)
        self._rate_pub.publish(rate)
        self._note_bag_message("/coopfab/commanded_tcp_speed")
        self._note_bag_message("/coopfab/commanded_extrusion_rate")

    def _execute_leg(
        self,
        target,
        deposit,
        side="left",
        fault_watch=None,
        fault_prefix="H",
        support_hold=None,
    ):
        cursor = self._fk_nozzle(side, self._pos)
        if _dist(cursor, target) <= 0.0003:
            if fault_watch is not None:
                raise RuntimeError("fault leg has no motion")
            return "there"
        samples, achieved = self._jacobian_line(
            side,
            cursor,
            target,
            dict(self._pos),
            hold_m=0.0002,
            progress_m=0.00005,
        )
        if len(samples) < 2 or _dist(achieved, target) > 0.0015:
            short = _dist(achieved, target)
            raise RuntimeError(f"loop leg stopped {short:.4f} m short of {target}")
        trajectory = self._joints_trajectory(side, samples)
        duration = max(_dist(cursor, achieved) / PRINT_SPEED_M_S, 0.4)
        # The launch test needs a few seconds to deactivate the peer
        # controller after the motion-started line. Check H times its own line.
        if fault_watch is not None and fault_prefix != "H":
            duration = max(duration, 5.0)
        self._retime(trajectory, duration)
        self._stamp_and_send(
            side,
            trajectory,
            deposit=deposit,
            segment=(cursor, achieved),
            fault_watch=fault_watch,
            fault_prefix=fault_prefix,
            support_hold=support_hold,
        )
        if fault_watch is not None or (support_hold is not None and self._support_loss is not None):
            return "fault"
        return "ok"

    def _execute_motions(self, motions, layers, fault, mode):
        self._remove_loop_objects()
        self._activate_left()
        self._ensure_outside("right")
        seed = getattr(self, "_cad_seed", None)
        if seed is None:
            raise RuntimeError("print seed disappeared after the preflight")
        goal = {name: seed[name] for name in arm_joint_names("left")}
        self._publish("loop_approach side=left")
        self._plan_to_joints("left", goal)
        self._clear_deposit()
        size, center = surface_box(layers)
        self._add_box(f"placeholder_build_surface_{mode}", size, center)
        layer_id = 0
        extruded = []
        last_z = None
        for motion in motions:
            z_m = round(motion["end"][2], 5)
            if extruded and last_z is not None and abs(z_m - last_z) > 5e-5:
                size, center = layer_box(extruded)
                self._add_box(f"deposited_layer_{mode}_{layer_id}", size, center)
                layer_id += 1
                extruded = []
            if _dist(self._fk_nozzle("left", self._pos), motion["start"]) > 0.0003:
                self._publish_loop_rates(False)
                self._execute_leg(motion["start"], deposit=False)
            depositing = bool(motion["extrude"]) and fault is None
            self._publish_loop_rates(depositing)
            self._execute_leg(motion["end"], deposit=depositing)
            if motion["extrude"]:
                last_z = z_m
                if depositing:
                    extruded.append(motion["start"])
                    extruded.append(motion["end"])
        if extruded:
            size, center = layer_box(extruded)
            self._add_box(f"deposited_layer_{mode}_{layer_id}", size, center)
        return [(point.x, point.y, point.z) for point in self._deposit_points]

    def _cad_prepare_and_run(self, mode, fault, report_dir):
        stl = self._loop_stl(mode)
        gcode_path = os.path.join(report_dir, "part.gcode")
        version, settings_sha, _gcode, _command = slice_stl(
            stl,
            self._share("config", "slic3r.ini"),
            self._share("config", "empty.gcode"),
            self._share("config", "empty.gcode"),
            gcode_path,
        )
        with open(gcode_path, encoding="utf-8", errors="replace") as handle:
            gcode = handle.read()
        segments = parse_gcode(gcode)
        motions = world_motions(segments)
        layers = world_layers(extrusion_layers(segments))
        commit = read_commit(REPO)
        detail = rejection_detail_motions(motions)
        if detail is None:
            detail = self._preflight_motions(motions)
        if detail is not None:
            document = build_unreachable_report(detail)
            report_path = self._write_loop_files(
                report_dir, document, stl, version, settings_sha, commit, "rejected"
            )
            return {
                "rejected": True,
                "detail": detail,
                "report": report_path,
                "passed": False,
                "layers": 0,
                "fault": "none",
                "peak": None,
            }
        self._count_loop_goals = True
        measured = self._execute_motions(motions, layers, fault, mode)
        comparison = compare_paths(layers, measured)
        document = build_report(comparison, layers, fault)
        result = "pass" if document["pass"] else "fail"
        report_path = self._write_loop_files(
            report_dir, document, stl, version, settings_sha, commit, result
        )
        return {
            "rejected": False,
            "detail": document["reason"] or "none",
            "report": report_path,
            "passed": document["pass"],
            "layers": len(layers),
            "fault": fault or "none",
            "peak": comparison["peak_m"],
        }

    def _finish_cad_status(self, label, outcome):
        goals = self._loop_goals
        report = outcome["report"]
        if outcome["rejected"]:
            span = outcome.get("joint_span_rad")
            span_text = "" if span is None else f" joint_span_rad={span:.6f}"
            self._publish(
                f"{label} rejected reason=unreachable detail={outcome['detail']} "
                f"goals={goals}{span_text} report={report}"
            )
            return
        passed = "true" if outcome["passed"] else "false"
        peak = outcome["peak"]
        peak_text = "na" if peak is None else f"{peak:.6f}"
        self._publish(
            f"{label} done pass={passed} fault={outcome['fault']} goals={goals} "
            f"layers={outcome['layers']} peak_m={peak_text} report={report}"
        )

    def _run_cad_loop(self, mode):
        """Slice, reject or print, then write the geometric-check report.

        ``mode`` is ``i`` (pass), ``j`` (unreachable, no motion), or ``k``
        (dropped extrusion rate, report fails). Check G and H do not call this.
        """
        labels = {"i": "I", "j": "J", "k": "K"}
        if mode not in labels:
            raise RuntimeError(f"unknown loop mode {mode}")
        label = labels[mode]
        fault = "dropped_extrusion_rate" if mode == "k" else None
        report_dir = self._loop_dir(mode)
        os.makedirs(report_dir, exist_ok=True)
        self._loop_goals = 0
        self._count_loop_goals = False
        self._loop_bag = None
        self._cad_seed = None
        start_joints = None
        try:
            messages = PRINT_BAG_MESSAGES if mode == "i" else SPAN_BAG_MESSAGES
            self._start_loop_bag(
                report_dir,
                message_topics=messages,
                require_joint_arms=(mode == "j"),
            )
            self._spin(0.3)
            if mode == "j":
                start_joints = self._arm_joint_positions()
            outcome = self._cad_prepare_and_run(mode, fault, report_dir)
            if mode == "j":
                span = joint_span_rad(start_joints, self._arm_joint_positions())
                outcome["joint_span_rad"] = span
                if span is not None and os.path.isfile(outcome["report"]):
                    self._annotate_joint_span(outcome["report"], span)
            # Close the bag before the status line. The launch test reads
            # the bag as soon as that line arrives.
            self._stop_loop_bag()
            self._finish_cad_status(label, outcome)
        except Exception as exc:
            traceback.print_exc()
            report_path = os.path.join(report_dir, "report.json")
            if not os.path.isfile(report_path):
                self._write_json(report_path, build_unreachable_report("error"))
            span = None
            if mode == "j":
                span = joint_span_rad(start_joints, self._arm_joint_positions())
                if span is not None and os.path.isfile(report_path):
                    self._annotate_joint_span(report_path, span)
            self._stop_loop_bag()
            detail = "error"
            span_text = "" if span is None else f" joint_span_rad={span:.6f}"
            if self._loop_goals == 0:
                self._publish(
                    f"{label} rejected reason=unreachable detail={detail} "
                    f"goals=0{span_text} report={report_path}"
                )
            else:
                self._publish(
                    f"{label} done pass=false fault={fault or 'none'} "
                    f"goals={self._loop_goals} layers=0 peak_m=na report={report_path}"
                )
            self._publish(f"loop error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._stop_loop_bag()

    def _flush_lock_events(self):
        while self._lock is not None and self._lock_cursor < len(self._lock.events):
            event = self._lock.events[self._lock_cursor]
            self._lock_cursor += 1
            holder = event.get("holder") or "none"
            reason = event.get("reason") or "none"
            self._publish(
                f"lock {event['event']} arm={event['arm']} holder={holder} reason={reason}"
            )

    def _grant(self, side, peer_in_band):
        if not self._lock.grant(side, peer_in_band):
            self._flush_lock_events()
            raise RuntimeError(f"lock grant refused for {side}")
        self._flush_lock_events()
        self._observe_lock = True
        self._track_clearance = True

    def _release(self, side):
        if not self._lock.release(side):
            self._flush_lock_events()
            raise RuntimeError(f"lock release refused for {side}")
        self._flush_lock_events()

    def _opposite(self, side):
        return "right" if side == "left" else "left"

    def _nozzle(self, side):
        point = self._lookup_tcp(side)
        if point is not None:
            return point
        return self._fk_nozzle(side, self._pos)

    def _coop_park(self, side):
        """Move ``side`` to the ready pose and drop the lock once it is outside."""
        ready = ready_joints(side)
        point = self._nozzle(side)
        parked = self._near(ready, 0.08) and not in_band(point)
        if parked and self._lock.holder != side:
            return
        other = self._opposite(side)
        if in_band(self._nozzle(other)):
            raise RuntimeError(f"cannot park {side} while {other} is in the band")
        if self._lock.holder is None:
            self._grant(side, False)
        elif self._lock.holder != side:
            raise RuntimeError(f"lock held by {self._lock.holder} during park of {side}")
        if not parked:
            self._publish(f"parking {side} outside the band")
            self._plan_away_from_bed(side, ready)
            point = self._nozzle(side)
            if in_band(point):
                raise RuntimeError(f"parked {side} nozzle is still in the band at {point}")
        if self._lock.holder == side:
            self._release(side)

    def _coop_acquire(self, side):
        if self._lock.holder == side:
            self._observe_lock = True
            return
        other = self._opposite(side)
        if self._lock.holder == other or in_band(self._nozzle(other)):
            if in_band(self._nozzle(side)) and in_band(self._nozzle(other)):
                raise RuntimeError("both arms are in the band")
            self._coop_park(other)
        self._grant(side, in_band(self._nozzle(other)))

    def _coop_clear_band(self):
        left_in = in_band(self._nozzle("left"))
        right_in = in_band(self._nozzle("right"))
        if left_in and right_in:
            raise RuntimeError("both arms started in the band")
        order = ("left", "right") if left_in or not right_in else ("right", "left")
        for side in order:
            self._coop_park(side)

    def _coop_release_if_held(self, side):
        if self._lock is not None and self._lock.holder == side:
            self._coop_park(side)

    def _closest_inband_seed(self, side, target):
        best = None
        best_dist = float("inf")
        seen = 0
        for values in sample_joint_values(side):
            seed = self._seed_state(side, values)
            try:
                start = self._fk_nozzle(side, seed)
            except RuntimeError as exc:
                self._publish(f"coop seed skipped: {exc}")
                continue
            if not in_band(start):
                continue
            seen += 1
            dist = _dist(start, target)
            if dist < best_dist and self._valid(seed):
                best_dist = dist
                best = seed
            if best is not None and best_dist <= 0.015:
                break
            if seen >= 16 and best is not None:
                break
        if best is None:
            raise RuntimeError(f"no in-band seed for {side} near {target}")
        self._publish(f"coop seed side={side} dist_m={best_dist:.4f}")
        return best

    def _coop_seed(self, side, target):
        cached = self._coop_seeds.get(side)
        if cached is not None:
            return cached
        seed = self._closest_inband_seed(side, target)
        self._coop_seeds[side] = seed
        return seed

    def _approach_seed(self, side, seed):
        goal = {name: seed[name] for name in arm_joint_names(side)}
        if self._near(goal, ARRIVE_JOINT_TOL_RAD):
            return
        # A fault stops on the plate. That pose intersects the placeholder
        # bed, so MoveIt will not plan from it. The Jacobian walker stays
        # in the band and reaches the next cell from here.
        if in_band(self._nozzle(side)):
            self._publish(f"coop approach side={side} already_in_band=true")
            return
        self._publish(f"coop approach side={side}")
        self._plan_to_joints(side, goal)

    def _print_cells(self, side, rows, seed, fault_watch=None, fault_prefix="H"):
        self._coop_acquire(side)
        self._approach_seed(side, seed)
        armed = fault_watch is not None
        for cell in rows:
            self._publish_loop_rates(False)
            self._execute_leg(cell["start"], False, side=side)
            watch = fault_watch if armed else None
            self._publish_loop_rates(True)
            status = self._execute_leg(
                cell["end"],
                True,
                side=side,
                fault_watch=watch,
                fault_prefix=fault_prefix,
            )
            if status == "fault":
                return "fault"
            armed = False
            mark_done(cell, side)
        return "ok"

    def _print_side_layer(self, side, layer, cells, seed, fault_watch=None, fault_prefix="H"):
        rows = pending_cells(cells, side, layer)
        if not rows:
            return "empty"
        status = self._print_cells(
            side, rows, seed, fault_watch=fault_watch, fault_prefix=fault_prefix
        )
        if status == "fault":
            return "fault"
        self._coop_release_if_held(side)
        return "ok"

    def _slice_coop_plate(self, report_dir):
        stl = os.path.join(report_dir, "plate.stl")
        write_box_stl(stl, plate_size_mm(), "coopfab_coop_plate")
        version, settings_sha, _gcode, _command = slice_stl(
            stl,
            self._share("config", "slic3r.ini"),
            self._share("config", "empty.gcode"),
            self._share("config", "empty.gcode"),
            os.path.join(report_dir, "part.gcode"),
        )
        return stl, version, settings_sha

    def _reset_coop_run(self, mode):
        self._loop_goals = 0
        # Count N as well, so a trajectory sent during the refusal increments
        # goals. The joint span is still the proof that nothing moved.
        self._count_loop_goals = mode in ("l", "m", "n")
        self._loop_bag = None
        self._last_fault_stop = None
        self._lock = ZoneLock()
        self._lock_cursor = 0
        self._observe_lock = False
        self._track_clearance = False
        self._min_clearance = float("inf")
        self._clearance_samples = 0
        self._split_deposits = False
        self._arm_deposits = {"left": [], "right": []}

    def _run_coop(self, mode):
        """Checks L and M. The seam path is ours; slic3r only stamps the manifest."""
        label = {"l": "L", "m": "M"}[mode]
        fault_name = "right_arm_controller_deactivated" if mode == "m" else None
        report_dir = self._loop_dir(mode)
        os.makedirs(report_dir, exist_ok=True)
        self._reset_coop_run(mode)
        try:
            self._start_loop_bag(report_dir, message_topics=PRINT_BAG_MESSAGES)
            stl, version, settings_sha = self._slice_coop_plate(report_dir)
            cells = build_cells(include_unreachable=(mode == "m"))
            commit = read_commit(REPO)
            self._activate_arm("left")
            self._activate_arm("right")
            self._remove_loop_objects()
            self._clear_deposit()
            self._split_deposits = True
            self._track_clearance = True
            size, center = bed_box()
            bed_id = f"placeholder_build_surface_{mode}"
            self._coop_bed = (bed_id, size, center)
            self._add_box(bed_id, size, center)
            self._coop_clear_band()
            target = (
                SEAM["origin_x_m"] + 0.5 * SEAM["size_x_m"],
                SEAM["seam_y_m"],
                SEAM["first_layer_z_m"],
            )
            seeds = {side: self._coop_seed(side, target) for side in ("left", "right")}
            if mode == "l":
                for layer in range(SEAM["layer_count"]):
                    for side in ("left", "right"):
                        self._print_side_layer(side, layer, cells, seeds[side])
            else:
                for side in ("left", "right"):
                    self._print_side_layer(side, 0, cells, seeds[side])
                outcome = self._print_side_layer(
                    "left",
                    1,
                    cells,
                    seeds["left"],
                    fault_watch="right",
                    fault_prefix="M",
                )
                if outcome != "fault":
                    raise RuntimeError("M finished the watched leg before the arm fault")
                reassigned, failed = reassign_unfinished(cells, "right", "left")
                self._publish(
                    "M reassigned "
                    f"ids={','.join(cell['id'] for cell in reassigned) or 'none'} "
                    f"failed={','.join(cell['id'] for cell in failed) or 'none'}"
                )
                rows = open_cells(cells, "left")
                if rows:
                    self._print_cells("left", rows, seeds["left"])
                self._coop_release_if_held("left")
            document = build_coop_report(
                mode,
                cells,
                self._arm_deposits,
                self._lock,
                self._min_clearance,
                self._clearance_samples,
                self._last_fault_stop,
                fault_name,
            )
            result = "pass" if document["pass"] else "fail"
            report_path = self._write_loop_files(
                report_dir,
                document,
                stl,
                version,
                settings_sha,
                commit,
                result,
                seam=seam_manifest(),
                executed_path="seam_generator",
            )
            self._stop_loop_bag()
            clearance = document["clearance"]["minimum_m"]
            overlap = document["seam"]["measured_overlap_m"]
            clearance_text = "na" if clearance is None else f"{clearance:.4f}"
            overlap_text = "na" if overlap is None else f"{overlap:.4f}"
            passed = "true" if document["pass"] else "false"
            self._publish(
                f"{label} done pass={passed} fault={document['fault'] or 'none'} "
                f"goals={self._loop_goals} layers={document['layers']} "
                f"clearance_m={clearance_text} "
                f"violations={document['zone_lock']['violation_count']} "
                f"seam_overlap_m={overlap_text} reason={document['reason'] or 'none'} "
                f"report={report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            report_path = os.path.join(report_dir, "report.json")
            if not os.path.isfile(report_path):
                self._write_json(report_path, build_unreachable_report("error"))
            self._stop_loop_bag()
            self._publish(
                f"{label} done pass=false fault={fault_name or 'none'} "
                f"goals={self._loop_goals} layers=0 clearance_m=na violations=na "
                f"seam_overlap_m=na reason=error report={report_path}"
            )
            self._publish(f"coop error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._split_deposits = False
            self._track_clearance = False
            self._observe_lock = False
            self._coop_bed = None
            self._stop_loop_bag()

    def _run_intrusion(self):
        """Check N. Refuse a band entry while the other arm holds the lock."""
        report_dir = self._loop_dir("n")
        os.makedirs(report_dir, exist_ok=True)
        self._reset_coop_run("n")
        try:
            self._start_loop_bag(
                report_dir,
                message_topics=SPAN_BAG_MESSAGES,
                require_joint_arms=True,
            )
            start = self._arm_joint_positions()
            right = self._nozzle("right")
            if in_band(right):
                raise RuntimeError(f"right nozzle is in the band at {right}")
            left = self._nozzle("left")
            left_in = in_band(left)
            self._grant("left", False)
            target = INTRUSION_TARGET_M
            admitted = self._lock.admit("right", target)
            self._flush_lock_events()
            if admitted:
                raise RuntimeError("intrusion was admitted")
            self._spin(0.4)
            span = joint_span_rad(start, self._arm_joint_positions())
            document = build_intrusion_report(self._lock, span, target, left_in)
            report_path = os.path.join(report_dir, "report.json")
            self._write_json(report_path, document)
            manifest = {
                "commit": read_commit(REPO),
                "result": "pass" if document["pass"] else "fail",
                "report": "report.json",
                "bag": self._loop_bag_dir,
                "seam": seam_manifest(),
                "executed_path": "none",
                "intrusion_target_m": [float(value) for value in target],
            }
            self._write_json(os.path.join(report_dir, "manifest.json"), manifest)
            self._stop_loop_bag()
            span_text = "na" if span is None else f"{span:.6f}"
            self._publish(
                "N refused "
                f"arm=right holder=left reason=locked "
                f"x={target[0]:.4f} y={target[1]:.4f} z={target[2]:.4f} "
                f"left_in_band={'true' if left_in else 'false'} "
                f"joint_span_rad={span_text} goals={self._loop_goals} report={report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            report_path = os.path.join(report_dir, "report.json")
            if not os.path.isfile(report_path):
                self._write_json(report_path, build_unreachable_report("error"))
            self._stop_loop_bag()
            self._publish(
                "N refused arm=right holder=none reason=error "
                f"x={INTRUSION_TARGET_M[0]:.4f} y={INTRUSION_TARGET_M[1]:.4f} "
                f"z={INTRUSION_TARGET_M[2]:.4f} left_in_band=na "
                f"joint_span_rad=na goals={self._loop_goals} report={report_path}"
            )
            self._publish(f"intrusion error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._observe_lock = False
            self._track_clearance = False
            self._stop_loop_bag()

    def _flush_paired(self):
        while self._paired is not None and self._paired_cursor < len(self._paired.events):
            event = self._paired.events[self._paired_cursor]
            self._paired_cursor += 1
            kind = event.get("event")
            if kind == "support_ready":
                error = event.get("error_m")
                error_text = "na" if error is None else f"{float(error):.6f}"
                settled = "true" if event.get("settled") else "false"
                self._publish(
                    "paired support_ready "
                    f"settled={settled} error_m={error_text} "
                    f"tolerance_m={float(event['tolerance_m']):.6f}"
                )
            elif kind == "grant":
                self._publish(f"paired grant reason={event.get('reason') or 'none'}")
            elif kind == "release":
                self._publish(f"paired release reason={event.get('reason') or 'none'}")
            elif kind == "refuse":
                self._publish(f"paired refuse reason={event.get('reason') or 'none'}")

    def _close_paired(self, reason):
        if self._paired is not None and self._paired.active:
            self._paired.release(reason)
        self._flush_paired()

    def _support_was_settled(self):
        events = self._paired.events if self._paired is not None else []
        return any(event.get("event") == "support_ready" and event.get("settled") for event in events)

    def _begin_attempt(self):
        """Fresh lock and paired gate. The FK grid stays cached across candidates."""
        self._lock = ZoneLock()
        self._paired = PairedSupport()
        self._lock_cursor = 0
        self._paired_cursor = 0
        self._observe_lock = False
        self._track_clearance = False
        self._min_clearance = float("inf")
        self._clearance_samples = 0
        self._support_errors = []
        self._support_loss = None
        self._support_settle_error = None
        self._support_settle_point = None
        self._capture = None
        self._overhang_points = []
        self._base_points = []
        self._base_printed = False
        self._overhang_part = None
        self._last_fault_stop = None
        self._split_deposits = False

    def _reset_overhang_run(self, mode):
        self._loop_goals = 0
        # Count Q as well, so a trajectory sent during the refusal increments
        # goals. The joint span is still the proof that nothing moved.
        self._count_loop_goals = mode in ("o", "p", "q")
        self._loop_bag = None
        self._begin_attempt()

    def _slice_stamp(self, report_dir):
        """Small box for the slicer stamp. The executed path is the generator."""
        stl = os.path.join(report_dir, "overhang.stl")
        write_box_stl(stl, STAMP_BOX_MM, "coopfab_overhang_stamp")
        version, settings_sha, _gcode, _command = slice_stl(
            stl,
            self._share("config", "slic3r.ini"),
            self._share("config", "empty.gcode"),
            self._share("config", "empty.gcode"),
            os.path.join(report_dir, "part.gcode"),
        )
        return stl, version, settings_sha

    def _use_bed(self, part, mode):
        size, center = bed_for(part)
        bed_id = f"placeholder_build_surface_{mode}"
        self._coop_bed = (bed_id, size, center)
        self._add_box(bed_id, size, center)

    def _drop_bed(self):
        bed = self._coop_bed
        self._coop_bed = None
        if bed is None:
            return
        self._remove_one_object(bed[0])

    def _fk_grid(self, side):
        cached = self._fk_cache.get(side)
        if cached is not None:
            return cached
        rows = []
        for values in sample_joint_values(side):
            seed = self._seed_state(side, values)
            try:
                point = self._fk_nozzle(side, seed)
            except RuntimeError as exc:
                self._publish(f"overhang seed skipped side={side} error={exc}")
                continue
            rows.append((seed, point))
            if len(rows) % 40 == 0:
                self._publish(f"overhang fk_grid side={side} cached={len(rows)}")
        self._fk_cache[side] = rows
        self._publish(f"overhang fk_grid side={side} cached={len(rows)}")
        return rows

    def _closest_seeds(self, side, target, limit=4):
        """In-band grid poses within 0.05 m of ``target``, closest first."""
        ranked = []
        best = None
        for seed, point in self._fk_grid(side):
            if not in_band(point):
                continue
            dist = _dist(point, target)
            if best is None or dist < best:
                best = dist
            if dist <= 0.05:
                ranked.append((dist, seed, point))
        ranked.sort(key=lambda item: item[0])
        if not ranked:
            best_text = "na" if best is None else f"{best:.4f}"
            self._publish(
                f"overhang seeds side={side} none_within_0.05 best_m={best_text} "
                f"target_x={target[0]:.4f} target_y={target[1]:.4f} target_z={target[2]:.4f}"
            )
        return ranked[:limit]

    def _arm_joints(self, joints, side):
        return {name: float(joints[name]) for name in arm_joint_names(side)}

    def _state_for(self, joints, peer_joints):
        state = dict(joints)
        if peer_joints:
            state.update(peer_joints)
        return state

    def _reach(self, side, start, target, seed, peer_joints):
        """Jacobian walk. ``(None, reason)`` when the pose is short or in collision."""
        state = self._state_for(seed, peer_joints)
        blocked = self._invalid_names(state)
        if blocked is not None:
            return None, f"seed:{blocked}"
        if _dist(start, target) <= 0.0015:
            return ([dict(seed), dict(seed)], start), "ok"
        samples, achieved = self._jacobian_line(
            side,
            start,
            target,
            seed,
            hold_m=0.0002,
            progress_m=0.00005,
        )
        short = _dist(achieved, target)
        if len(samples) < 2 or short > 0.0015:
            return None, f"short:{short:.4f}"
        for joints in samples:
            blocked = self._invalid_names(self._state_for(joints, peer_joints))
            if blocked is not None:
                return None, f"path:{blocked}"
        return (samples, achieved), "ok"

    def _seed_reaches(self, side, target, peer_joints, segment_end=None):
        ranked = self._closest_seeds(side, target)
        if ranked:
            self._publish(
                f"overhang seeds side={side} within_0.05={len(ranked)} "
                f"best_m={ranked[0][0]:.4f}"
            )
        failures = []
        for dist, seed, point in ranked:
            reached, why = self._reach(side, point, target, seed, peer_joints)
            if reached is None:
                failures.append(f"{dist:.4f}:{why}")
                continue
            samples, achieved = reached
            if segment_end is not None and _dist(achieved, segment_end) > 0.0015:
                continued, why = self._reach(side, achieved, segment_end, samples[-1], peer_joints)
                if continued is None:
                    failures.append(f"{dist:.4f}:segment:{why}")
                    continue
                samples, _achieved = continued
            self._publish(f"overhang seed side={side} dist_m={dist:.4f}")
            return {"approach": self._arm_joints(seed, side), "arrived": samples[-1]}
        self._publish(
            f"overhang reach failed side={side} "
            f"tries={';'.join(failures) if failures else 'no_seed'}"
        )
        return None

    def _wait_settled(self, side, target, tolerance):
        """Hold ``target`` for 0.4 s of sim time. Wall cap 10 s."""
        quiet_since = None
        last_error = None
        point = None
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            self._spin_once()
            point = self._measured_tcp(side)
            if point is None:
                quiet_since = None
                continue
            last_error = _dist(point, target)
            held = last_error <= tolerance and self._peak_vel(side) <= VEL_STOP_RAD_S
            if not held:
                quiet_since = None
                continue
            if quiet_since is None:
                quiet_since = self.get_clock().now()
                continue
            quiet = (self.get_clock().now() - quiet_since).nanoseconds / 1e9
            if quiet >= 0.4:
                return last_error, point
        raise RuntimeError(
            f"{side} did not settle within {tolerance:.4f} m of {target} "
            f"(last_error_m={last_error})"
        )

    def _print_segment(
        self,
        side,
        start,
        end,
        deposit,
        capture=None,
        fault_watch=None,
        fault_prefix="H",
        support_hold=None,
    ):
        cursor = self._fk_nozzle(side, self._pos)
        if _dist(cursor, start) > 0.0015:
            self._capture = None
            self._publish_loop_rates(False)
            status = self._execute_leg(start, False, side=side, support_hold=support_hold)
            if status == "fault":
                return "fault"
        self._capture = capture
        self._publish_loop_rates(bool(deposit))
        try:
            return self._execute_leg(
                end,
                deposit,
                side=side,
                fault_watch=fault_watch,
                fault_prefix=fault_prefix,
                support_hold=support_hold,
            )
        finally:
            self._capture = None
            self._publish_loop_rates(False)

    def _print_base(self, part, seed):
        self._coop_acquire("left")
        self._approach_seed("left", seed["approach"])
        status = self._print_segment(
            "left",
            part["base_start_m"],
            part["base_end_m"],
            True,
            capture="base",
        )
        if status == "fault":
            raise RuntimeError("base print stopped on a fault")
        if len(self._base_points) < 2:
            raise RuntimeError("base deposited fewer than 2 points")
        self._base_printed = True
        start = part["base_start_m"]
        self._publish(
            "overhang base_printed "
            f"x0={start[0]:.4f} y0={start[1]:.4f} z0={start[2]:.4f}"
        )
        self._coop_release_if_held("left")

    def _move_support(self, part, seed):
        self._coop_acquire("right")
        self._approach_seed("right", seed["approach"])
        status = self._execute_leg(part["support_m"], False, side="right")
        if status == "fault":
            raise RuntimeError("support move stopped on a fault")
        error, point = self._wait_settled("right", part["support_m"], SUPPORT_HOLD_TOLERANCE_M)
        self._support_settle_error = error
        self._support_settle_point = point
        if not self._paired.check_ready(error, SUPPORT_HOLD_TOLERANCE_M):
            self._flush_paired()
            raise RuntimeError(f"support pose is not settled (error_m={error:.6f})")
        if not self._paired.grant():
            self._flush_paired()
            raise RuntimeError("paired grant refused")
        self._lock.paired = True
        self._flush_paired()
        self._publish(
            "overhang support_pose "
            f"x={point[0]:.4f} y={point[1]:.4f} z={point[2]:.4f} "
            f"separation_m={part['vertical_separation_m']:.4f}"
        )

    def _trace_paired_overhang(self, part, seed, mode):
        if not self._paired.admit_overhang():
            self._flush_paired()
            raise RuntimeError("overhang refused without support")
        self._flush_paired()
        self._approach_seed("left", seed["approach"])
        hold = {"target": part["support_m"], "trip_m": SUPPORT_HOLD_TOLERANCE_M}
        watch = "right" if mode == "p" else None
        prefix = "P" if mode == "p" else "O"
        return self._print_segment(
            "left",
            part["overhang_start_m"],
            part["overhang_end_m"],
            True,
            capture="overhang",
            fault_watch=watch,
            fault_prefix=prefix,
            support_hold=hold,
        )

    def _paired_depart(self, side):
        """Leave the band while the other arm may still be holding the support pose."""
        ready = ready_joints(side)
        point = self._nozzle(side)
        if self._near(ready, 0.08) and not in_band(point):
            return
        self._plan_away_from_bed(side, ready)
        point = self._nozzle(side)
        if in_band(point):
            raise RuntimeError(f"{side} nozzle is still in the band at {point}")

    def _separate_after_success(self):
        """Depart the printing arm before paired mode clears, then park the support arm."""
        if self._lock is None or not self._lock.paired:
            raise RuntimeError("paired mode cleared before the left arm left the band")
        self._paired_depart("left")
        left = self._nozzle("left")
        if in_band(left):
            raise RuntimeError(f"left nozzle still in the band at {left}")
        self._lock.paired = False
        self._close_paired("completed")
        self._coop_park("right")

    def _finish_overhang(self, mode):
        if mode == "o" and self._support_loss is None:
            self._separate_after_success()
        elif self._paired is not None and self._paired.active:
            reason = "support_lost" if self._support_loss else "completed"
            self._close_paired(reason)
        return self._overhang_document(mode)

    def _overhang_document(self, mode):
        part = self._overhang_part or nominal_part()
        return build_overhang_report(
            mode,
            part,
            self._base_printed,
            self._base_points,
            self._overhang_points,
            self._support_was_settled(),
            self._support_settle_error,
            self._support_settle_point,
            list(self._support_errors),
            self._lock if self._lock is not None else ZoneLock(),
            self._paired if self._paired is not None else PairedSupport(),
            self._min_clearance,
            self._clearance_samples,
            self._support_loss,
            self._last_fault_stop,
        )

    def _attempt_is_committed(self):
        """True once the overhang started or the support arm was lost.

        A base that did not reach a granted support pose can try the next
        candidate. A started overhang must not.
        """
        if self._support_loss is not None or self._overhang_points:
            return True
        return self._paired is not None and self._paired.active

    def _recover_attempt(self):
        self._observe_lock = False
        self._track_clearance = False
        if self._lock is not None:
            self._lock.paired = True
        for side in ("left", "right"):
            try:
                self._activate_arm(side)
            except Exception as exc:
                self._publish(f"overhang recover activate {side} failed {type(exc).__name__}: {exc}")
        for side in ("left", "right"):
            try:
                self._paired_depart(side)
            except Exception as exc:
                self._publish(f"overhang recover depart {side} failed {type(exc).__name__}: {exc}")
        self._drop_bed()
        self._begin_attempt()
        try:
            self._coop_clear_band()
        except Exception as exc:
            self._publish(f"overhang recover clear failed {type(exc).__name__}: {exc}")

    def _execute_overhang_attempt(self, part, mode):
        self._overhang_part = part
        self._drop_bed()
        self._use_bed(part, mode)
        right = self._seed_reaches("right", part["support_m"], None)
        if right is None:
            raise RuntimeError("support pose is not reachable")
        peer = self._arm_joints(right["arrived"], "right")
        left = self._seed_reaches(
            "left",
            part["overhang_start_m"],
            peer,
            segment_end=part["overhang_end_m"],
        )
        if left is None:
            raise RuntimeError("overhang is not reachable above the support pose")
        base = self._seed_reaches(
            "left",
            part["base_start_m"],
            None,
            segment_end=part["base_end_m"],
        )
        if base is None:
            raise RuntimeError("base is not reachable")
        self._track_clearance = True
        self._observe_lock = True
        self._print_base(part, base)
        self._move_support(part, right)
        self._trace_paired_overhang(part, left, mode)
        return self._finish_overhang(mode)

    def _publish_overhang_done(self, label, document, report_path):
        tracking = document.get("overhang_tracking") or {}
        hold = document.get("support_hold") or {}
        clearance = document.get("clearance") or {}
        paired = document.get("paired_mode") or {}

        def fmt(value):
            if value is None:
                return "na"
            return f"{float(value):.6f}"

        self._publish(
            f"{label} done pass={'true' if document.get('pass') else 'false'} "
            f"status={document.get('status') or 'none'} "
            f"fault={document.get('fault') or 'none'} "
            f"goals={self._loop_goals} "
            f"peak_m={fmt(tracking.get('peak_m'))} "
            f"rms_m={fmt(tracking.get('rms_m'))} "
            f"hold_peak_m={fmt(hold.get('peak_m'))} "
            f"hold_rms_m={fmt(hold.get('rms_m'))} "
            f"clearance_m={fmt(clearance.get('minimum_m'))} "
            f"unapproved={document.get('unapproved_simultaneous_band_entries')} "
            f"grants={paired.get('grants', 0)} "
            f"ready={paired.get('support_ready_checks', 0)} "
            f"releases={paired.get('releases', 0)} "
            f"reason={document.get('reason') or 'none'} "
            f"report={report_path}"
        )

    def _run_overhang(self, mode):
        """Checks O and P. The overhang path is ours; slic3r only stamps the manifest."""
        label = mode.upper()
        report_dir = self._loop_dir(mode)
        os.makedirs(report_dir, exist_ok=True)
        self._reset_overhang_run(mode)
        document = None
        try:
            self._start_loop_bag(report_dir, message_topics=PRINT_BAG_MESSAGES)
            stl, version, settings_sha = self._slice_stamp(report_dir)
            commit = read_commit(REPO)
            self._activate_arm("left")
            self._activate_arm("right")
            self._remove_loop_objects()
            self._clear_deposit()
            self._coop_clear_band()
            for index, part in enumerate(CANDIDATES):
                try:
                    document = self._execute_overhang_attempt(part, mode)
                    self._publish(f"overhang candidate index={index} status={document['status']}")
                    break
                except Exception as exc:
                    self._publish(
                        f"overhang candidate failed index={index} "
                        f"error={type(exc).__name__}: {exc}"
                    )
                    traceback.print_exc()
                    if self._attempt_is_committed():
                        if self._paired is not None and self._paired.active:
                            self._close_paired("support_lost" if self._support_loss else "completed")
                        document = self._overhang_document(mode)
                        break
                    self._recover_attempt()
            if document is None:
                raise RuntimeError("no overhang candidate could be printed")
            result = "pass" if document["pass"] else "fail"
            report_path = self._write_loop_files(
                report_dir,
                document,
                stl,
                version,
                settings_sha,
                commit,
                result,
                executed_path="overhang_generator",
                overhang=document["part"],
            )
            self._stop_loop_bag()
            self._publish_overhang_done(label, document, report_path)
        except Exception as exc:
            traceback.print_exc()
            report_path = os.path.join(report_dir, "report.json")
            if not os.path.isfile(report_path):
                self._write_json(report_path, build_unreachable_report("error"))
            self._stop_loop_bag()
            self._publish(
                f"{label} done pass=false status=error fault=none goals={self._loop_goals} "
                f"peak_m=na rms_m=na hold_peak_m=na hold_rms_m=na clearance_m=na "
                f"unapproved=na grants=0 ready=0 releases=0 reason=error report={report_path}"
            )
            self._publish(f"overhang error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._capture = None
            self._track_clearance = False
            self._observe_lock = False
            self._coop_bed = None
            self._stop_loop_bag()

    def _run_overhang_refuse(self):
        """Check Q. Refuse an overhang while the support arm is not at the pose."""
        report_dir = self._loop_dir("q")
        os.makedirs(report_dir, exist_ok=True)
        self._reset_overhang_run("q")
        part = nominal_part()
        support = part["support_m"]
        try:
            self._start_loop_bag(
                report_dir,
                message_topics=SPAN_BAG_MESSAGES,
                require_joint_arms=True,
            )
            start = self._arm_joint_positions()
            point = self._measured_tcp("right")
            if point is None:
                raise RuntimeError("right nozzle TCP is unknown")
            distance = _dist(point, support)
            in_position = distance <= SUPPORT_HOLD_TOLERANCE_M
            admitted = self._paired.admit_overhang()
            self._flush_paired()
            if admitted:
                raise RuntimeError("overhang was admitted without support")
            self._spin(0.4)
            span = joint_span_rad(start, self._arm_joint_positions())
            document = build_overhang_refusal(
                self._paired,
                span,
                support,
                distance,
                in_position,
                goals_sent=self._loop_goals,
            )
            report_path = os.path.join(report_dir, "report.json")
            self._write_json(report_path, document)
            manifest = {
                "commit": read_commit(REPO),
                "result": "pass" if document["pass"] else "fail",
                "report": "report.json",
                "bag": self._loop_bag_dir,
                "executed_path": "none",
                "overhang": part_manifest(part),
            }
            self._write_json(os.path.join(report_dir, "manifest.json"), manifest)
            self._stop_loop_bag()
            span_text = "na" if span is None else f"{span:.6f}"
            self._publish(
                "Q refused "
                f"arm=left reason=overhang_without_support "
                f"support_in_position={'true' if in_position else 'false'} "
                f"dist_m={distance:.6f} tolerance_m={SUPPORT_HOLD_TOLERANCE_M:.6f} "
                f"x={support[0]:.4f} y={support[1]:.4f} z={support[2]:.4f} "
                f"joint_span_rad={span_text} goals={self._loop_goals} report={report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            report_path = os.path.join(report_dir, "report.json")
            if not os.path.isfile(report_path):
                self._write_json(report_path, build_unreachable_report("error"))
            self._stop_loop_bag()
            self._publish(
                "Q refused arm=left reason=error "
                f"support_in_position=na dist_m=na tolerance_m={SUPPORT_HOLD_TOLERANCE_M:.6f} "
                f"x={support[0]:.4f} y={support[1]:.4f} z={support[2]:.4f} "
                f"joint_span_rad=na goals={self._loop_goals} report={report_path}"
            )
            self._publish(f"overhang error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._observe_lock = False
            self._track_clearance = False
            self._stop_loop_bag()

    def _on_tool_event(self, event):
        self._publish(format_tool_event(event))
        if event.get("kind") != "verify":
            return
        seated = "true" if event.get("seated") else "false"
        ok = "true" if event.get("ok") else "false"
        injected = event.get("injected") or "none"
        msg = String()
        msg.data = (
            f"arm={event.get('arm')} expected={event.get('expected')} "
            f"tool_id={event.get('tool_id')} seated={seated} ok={ok} injected={injected}"
        )
        self._seat_pub.publish(msg)
        self._note_bag_message(SEAT_TOPIC)

    def _with_left(self, left_joints):
        merged = dict(self._pos)
        merged.update(left_joints)
        return merged

    def _left_only(self, joints):
        return {name: float(joints[name]) for name in arm_joint_names("left")}

    def _fk_link_pose(self, link, joints):
        # Left-arm FK does not depend on the peer joints. Keying on the
        # whole state misses the cache whenever the other arm jitters.
        key = (
            link,
            tuple(
                (name, round(float(joints[name]), 5))
                for name in arm_joint_names("left")
                if name in joints
            ),
        )
        cached = self._fk_pose_cache.get(key)
        if cached is not None:
            return cached
        points, orientations = self._fk([link], joints)
        pose = (points[link], orientations[link])
        self._fk_pose_cache[key] = pose
        return pose

    def _tip_of(self, joints, offset):
        origin, quat = self._fk_link_pose("left_gripper_frame_link", joints)
        return tool_tip(origin, quat, offset), origin, quat

    def _measured_gripper_pose(self, side):
        """Gripper-frame origin and quaternion from the nozzle TF, else FK."""
        try:
            transform = self._tf.lookup_transform(
                "world", f"{side}_nozzle_tcp", rclpy.time.Time()
            )
        except Exception:
            transform = None
        if transform is None:
            return self._fk_link_pose(f"{side}_gripper_frame_link", self._pos)
        trans = transform.transform.translation
        rot = transform.transform.rotation
        quat = (rot.x, rot.y, rot.z, rot.w)
        nozzle = (trans.x, trans.y, trans.z)
        back = rotate_vector(quat, (0.0, 0.0, -NOZZLE_PLACEHOLDER_OFFSET_Z_M))
        origin = tuple(nozzle[index] + back[index] for index in range(3))
        return origin, quat

    def _measured_tool_tip(self, side, tool_name):
        origin, quat = self._measured_gripper_pose(side)
        return tool_tip(origin, quat, tool_offset(tool_name))

    def _tool_dq(self, joints, offset, delta):
        names = arm_joint_names("left")
        current, _origin, _quat = self._tip_of(joints, offset)
        columns = []
        for name in names:
            bumped = dict(joints)
            bumped[name] = clip_joint(name, joints[name] + 1e-3)
            actual_eps = bumped[name] - joints[name]
            if abs(actual_eps) < 1e-8:
                bumped[name] = clip_joint(name, joints[name] - 1e-3)
                actual_eps = bumped[name] - joints[name]
            if abs(actual_eps) < 1e-8:
                columns.append((0.0, 0.0, 0.0))
                continue
            point, _origin, _quat = self._tip_of(bumped, offset)
            columns.append(
                tuple((point[index] - current[index]) / actual_eps for index in range(3))
            )
        return min_norm_dq(columns, delta)

    def _lift_to(self, seat_joints, offset, lift):
        """Joint pose whose tool tip is ``lift`` metres above the seat. No motion."""
        joints = self._with_left(seat_joints)
        start, _origin, _quat = self._tip_of(joints, offset)
        target = (start[0], start[1], start[2] + float(lift))
        names = arm_joint_names("left")
        achieved = start
        for _step in range(16):
            current, _origin, _quat = self._tip_of(joints, offset)
            if _dist(current, target) <= 0.002:
                achieved = current
                break
            delta = tuple(target[index] - current[index] for index in range(3))
            norm = _dist(delta, (0.0, 0.0, 0.0))
            if norm > 0.005:
                delta = tuple(value * (0.005 / norm) for value in delta)
            step = self._tool_dq(joints, offset, delta)
            peak = max(abs(value) for value in step) if step else 0.0
            if peak > 0.25:
                step = tuple(value * (0.25 / peak) for value in step)
            trial = dict(joints)
            for name, inc in zip(names, step):
                trial[name] = clip_joint(name, joints[name] + inc)
            actual, _origin, _quat = self._tip_of(trial, offset)
            if _dist(actual, target) > _dist(achieved, target) - 0.0004:
                break
            if in_band(actual):
                break
            joints = trial
            achieved = actual
        return self._left_only(joints), achieved, _dist(achieved, target)

    def _tool_walk(self, start, end, seed, offset):
        """In-band walk of a tool tip. Samples are left-arm joint maps."""
        length = _dist(start, end)
        steps = max(1, int(math.ceil(length / 0.002)))
        joints = self._with_left(seed)
        names = arm_joint_names("left")
        samples = [self._left_only(joints)]
        achieved = start
        for index in range(1, steps + 1):
            target = _lerp(start, end, index / float(steps))
            current, _origin, _quat = self._tip_of(joints, offset)
            delta = tuple(target[axis] - current[axis] for axis in range(3))
            if (
                _dist(current, target) <= 0.0015
                and dist_to_segment(current, start, end) <= 0.0006
                and in_band(current)
            ):
                samples.append(self._left_only(joints))
                achieved = current
                continue
            step = self._tool_dq(joints, offset, delta)
            peak = max(abs(value) for value in step) if step else 0.0
            if peak > 0.2:
                step = tuple(value * (0.2 / peak) for value in step)
            trial = dict(joints)
            for name, inc in zip(names, step):
                trial[name] = clip_joint(name, joints[name] + inc)
            actual, _origin, _quat = self._tip_of(trial, offset)
            # 0.6 mm keeps the planned tip inside the frozen 1.7 mm segment
            # gate after ordinary controller lag. It is not a new budget.
            if not in_band(actual) or dist_to_segment(actual, start, end) > 0.0006:
                break
            if _dist(actual, end) > _dist(achieved, end) - 0.0005:
                break
            joints = trial
            samples.append(self._left_only(joints))
            achieved = actual
        return samples, achieved

    def _apply_scene(self, scene):
        scene.is_diff = True
        request = ApplyPlanningScene.Request()
        request.scene = scene
        response = self._call(self._scene_client, request, 30.0)
        if not response.success:
            raise RuntimeError("planning scene diff was rejected")

    def _scene_ids(self):
        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
            | PlanningSceneComponents.WORLD_OBJECT_NAMES
        )
        response = self._call(self._scene_get, request, 30.0)
        attached = [
            item.object.id for item in response.scene.robot_state.attached_collision_objects
        ]
        world = [item.id for item in response.scene.world.collision_objects]
        return attached, world

    def _remove_world_ids(self, object_ids):
        _attached, world = self._scene_ids()
        pending = [
            object_id for object_id in object_ids if object_id and object_id in world
        ]
        if not pending:
            return
        objects = []
        for object_id in pending:
            item = CollisionObject()
            item.header.frame_id = "world"
            item.id = object_id
            item.operation = CollisionObject.REMOVE
            objects.append(item)
            self._loop_object_ids = [kept for kept in self._loop_object_ids if kept != object_id]
        scene = PlanningScene()
        scene.world.collision_objects = objects
        self._apply_scene(scene)

    def _add_oriented_box(self, object_id, size, center, quaternion):
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(value) for value in size]
        pose = Pose()
        pose.position.x = float(center[0])
        pose.position.y = float(center[1])
        pose.position.z = float(center[2])
        pose.orientation.x = float(quaternion[0])
        pose.orientation.y = float(quaternion[1])
        pose.orientation.z = float(quaternion[2])
        pose.orientation.w = float(quaternion[3])
        item = CollisionObject()
        item.header.frame_id = "world"
        item.id = object_id
        item.primitives = [primitive]
        item.primitive_poses = [pose]
        item.operation = CollisionObject.ADD
        scene = PlanningScene()
        scene.world.collision_objects = [item]
        self._apply_scene(scene)
        self._publish(f"scene_object id={object_id}")

    def _attach_tool(self, arm, tool):
        offset = tool_offset(tool)
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(value) for value in TOOLS[tool]["box_m"]]
        pose = Pose()
        pose.position.x = float(offset[0])
        pose.position.y = float(offset[1])
        pose.position.z = float(offset[2])
        pose.orientation.w = 1.0
        link = f"{arm}_gripper_frame_link"
        item = CollisionObject()
        item.header.frame_id = link
        item.id = object_id(tool)
        item.primitives = [primitive]
        item.primitive_poses = [pose]
        item.operation = CollisionObject.ADD
        attached = AttachedCollisionObject()
        attached.link_name = link
        attached.object = item
        attached.touch_links = touch_links(arm)
        # Placeholder box. Weight 0 is not a measured tool mass.
        attached.weight = 0.0
        scene = PlanningScene()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        # Do not also REMOVE the world id in this diff. MoveIt applies the
        # attached object first and already drops the same-id world object.
        # A following REMOVE of that id makes the whole diff fail.
        self._apply_scene(scene)
        self._publish(f"tool attach arm={arm} id={object_id(tool)}")

    def _detach_tool(self, arm, tool):
        link = f"{arm}_gripper_frame_link"
        item = CollisionObject()
        item.id = object_id(tool)
        item.operation = CollisionObject.REMOVE
        attached = AttachedCollisionObject()
        attached.link_name = link
        attached.object = item
        scene = PlanningScene()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        self._apply_scene(scene)
        # Detach puts the body back in the world. A second diff deletes it.
        # Place, when wanted, adds the bay copy after this returns.
        self._remove_world_ids([object_id(tool)])
        self._publish(f"tool detach arm={arm} id={object_id(tool)}")

    def _place_tool(self, tool):
        spec = self._bays[tool]
        self._add_oriented_box(
            object_id(tool),
            TOOLS[tool]["box_m"],
            spec["seat_tip"],
            spec["seat_quat"],
        )

    def _tool_scene(self, op, tool):
        self._publish(f"tool scene op={op} tool={tool}")
        if op == "detach":
            self._detach_tool("left", tool)
        elif op == "place":
            self._place_tool(tool)
        elif op == "unplace":
            self._remove_world_ids([object_id(tool)])
        elif op == "attach":
            self._attach_tool("left", tool)
        elif op == "detach_untrusted":
            self._detach_tool("left", tool)
        else:
            raise RuntimeError(f"unknown tool scene op {op}")

    def _clear_tool_objects(self):
        attached, world = self._scene_ids()
        for name in TOOLS:
            if object_id(name) in attached:
                self._detach_tool("left", name)
        remove = [
            item
            for item in world
            if item == RACK_ID or item.startswith("tool_")
        ]
        self._remove_world_ids(remove)

    def _install_initial_scene(self):
        """Rack, print_head in its bay, gripper attached. No joint goal."""
        self._clear_tool_objects()
        self._remove_loop_objects()
        size, center = self._rack
        self._add_box(RACK_ID, size, center)
        self._loop_object_ids = [item for item in self._loop_object_ids if item != RACK_ID]
        self._place_tool("print_head")
        self._attach_tool("left", "gripper")
        # The iron's collision body is the tool box. A shelf under the seat
        # met left_jaw, and a direct climb from the gripper bay meets the
        # jaw on the iron itself. The approach uses a clearance leg instead.
        # The two-tool rack is not resized.
        if self._bays and "soldering_iron" in self._bays:
            self._place_tool("soldering_iron")

    def _state_is_valid(self, left_joints):
        return self._valid(self._with_left(left_joints))

    def _bays_valid(self, bays):
        """Goal states for release, pick, and depart. Restores the initial scene."""
        self._bays = bays
        self._install_initial_scene()
        if not self._state_is_valid(bays["gripper"]["approach_joints"]):
            return False
        if not self._state_is_valid(bays["gripper"]["seat_joints"]):
            return False
        self._detach_tool("left", "gripper")
        self._place_tool("gripper")
        if not self._state_is_valid(bays["gripper"]["approach_joints"]):
            self._install_initial_scene()
            return False
        if not self._state_is_valid(bays["print_head"]["approach_joints"]):
            self._install_initial_scene()
            return False
        self._remove_world_ids([object_id("print_head")])
        if not self._state_is_valid(bays["print_head"]["seat_joints"]):
            self._install_initial_scene()
            return False
        self._attach_tool("left", "print_head")
        depart_ok = self._state_is_valid(bays["print_head"]["approach_joints"])
        self._install_initial_scene()
        return depart_ok

    def _dock_rows(self):
        rows = {name: [] for name in TOOLS}
        self._sampled_poses = []
        values = dock_search_values()
        self._publish(f"tool search samples={len(values)}")
        for index, sample in enumerate(values):
            joints = arm_joint_map("left", sample)
            full = self._with_left(joints)
            try:
                origin, quat = self._fk_link_pose("left_gripper_frame_link", full)
            except RuntimeError as exc:
                self._publish(f"tool search fk_skip {exc}")
                continue
            tips = {name: tool_tip(origin, quat, tool_offset(name)) for name in TOOLS}
            self._sampled_poses.append({"joints": joints, "quat": quat, "tips": tips})
            for name, tip in tips.items():
                if not dock_tip_ok(tip, lift=DOCK_LIFTS_M[0], strict=True):
                    continue
                rows[name].append(
                    {
                        "tip": tip,
                        "quat": quat,
                        "joints": joints,
                    }
                )
            if index % 40 == 0:
                self._publish(
                    f"tool search index={index} gripper_rows={len(rows['gripper'])} "
                    f"print_rows={len(rows['print_head'])} "
                    f"iron_rows={len(rows['soldering_iron'])}"
                )
        return rows

    def _pair_bays(self, gripper_row, print_row):
        bays = {}
        for name, row in (("gripper", gripper_row), ("print_head", print_row)):
            offset = tool_offset(name)
            chosen = None
            for lift in DOCK_LIFTS_M:
                try:
                    joints, tip, residual = self._lift_to(row["joints"], offset, lift)
                except RuntimeError as exc:
                    self._publish(f"tool lift skip bay={name} {exc}")
                    continue
                if residual > 0.008 or in_band(tip) or not dock_tip_ok(tip, lift=0.0, strict=False):
                    continue
                chosen = (joints, tip, lift)
                break
            if chosen is None:
                return None
            joints, tip, lift = chosen
            bays[name] = {
                "seat_joints": row["joints"],
                "seat_tip": row["tip"],
                "seat_quat": row["quat"],
                "approach_joints": joints,
                "approach_tip": tip,
                "lift_m": lift,
            }
        return bays

    def _select_dock(self):
        rows = self._dock_rows()
        left_tip = self._measured_tcp("left")
        right_tip = self._measured_tcp("right")
        pairs = rank_bay_pairs(
            rows["gripper"],
            rows["print_head"],
            left_tip=left_tip,
            right_tip=right_tip,
            limit=6,
        )
        self._publish(
            f"tool search gripper_rows={len(rows['gripper'])} "
            f"print_rows={len(rows['print_head'])} pairs={len(pairs)}"
        )
        for index, (gripper_row, print_row) in enumerate(pairs):
            bays = self._pair_bays(gripper_row, print_row)
            if bays is None:
                self._publish(f"tool pair index={index} lift=none")
                continue
            size, center = rack_geometry(bays["gripper"]["seat_tip"], bays["print_head"]["seat_tip"])
            self._rack = (size, center)
            if not self._bays_valid(bays):
                self._publish(f"tool pair index={index} valid=false")
                continue
            self._publish(
                f"tool pair index={index} valid=true "
                f"gripper_lift_m={bays['gripper']['lift_m']:.3f} "
                f"print_lift_m={bays['print_head']['lift_m']:.3f}"
            )
            return self._try_add_iron(bays)
        return None

    def _bay_from_row(self, name, row):
        """Seat plus a lifted approach. None when the lift is not a dock pose."""
        offset = tool_offset(name)
        for lift in DOCK_LIFTS_M:
            try:
                joints, tip, residual = self._lift_to(row["joints"], offset, lift)
            except RuntimeError as exc:
                self._publish(f"tool lift skip bay={name} {exc}")
                continue
            if residual > 0.008 or in_band(tip) or not dock_tip_ok(tip, lift=0.0, strict=False):
                continue
            return {
                "seat_joints": row["joints"],
                "seat_tip": row["tip"],
                "seat_quat": row["quat"],
                "approach_joints": joints,
                "approach_tip": tip,
                "lift_m": lift,
            }
        return None

    def _try_add_iron(self, bays):
        """Add a soldering-iron bay when it keeps the gripper and print seats valid.

        A rejected candidate restores the two-tool scene. Check R then sees
        the same rack it did before this bay existed.
        """
        occupied = [bays["gripper"]["seat_tip"], bays["print_head"]["seat_tip"]]
        iron_rows = []
        for pose in self._sampled_poses:
            tip = pose["tips"]["soldering_iron"]
            if not dock_tip_ok(tip, lift=DOCK_LIFTS_M[0], strict=True):
                continue
            iron_rows.append({"tip": tip, "quat": pose["quat"], "joints": pose["joints"]})
        left_tip = self._measured_tcp("left")
        right_tip = self._measured_tcp("right")
        ranked = rank_extra_seats(
            iron_rows,
            occupied,
            left_tip=left_tip,
            right_tip=right_tip,
            limit=3,
        )
        self._publish(f"tool iron candidates={len(ranked)} rows={len(iron_rows)}")
        for index, row in enumerate(ranked):
            spec = self._bay_from_row("soldering_iron", row)
            if spec is None:
                self._publish(f"tool iron index={index} lift=none")
                continue
            trial = dict(bays)
            trial["soldering_iron"] = spec
            self._bays = trial
            try:
                valid = self._bays_valid(trial)
            except Exception as exc:
                self._publish(f"tool iron index={index} error={exc}")
                valid = False
            if not valid:
                self._publish(f"tool iron index={index} valid=false")
                continue
            seat = spec["seat_tip"]
            self._publish(
                "tool iron accepted "
                f"x={seat[0]:.4f} y={seat[1]:.4f} z={seat[2]:.4f} "
                f"lift_m={spec['lift_m']:.3f}"
            )
            return trial
        self._bays = bays
        self._install_initial_scene()
        self._publish("tool iron rejected")
        return bays

    def _dock_document(self):
        if not self._bays or not self._rack:
            return None
        size, center = self._rack

        def _bay(name):
            spec = self._bays[name]
            return {
                "seat_m": [round(float(value), 6) for value in spec["seat_tip"]],
                "approach_m": [round(float(value), 6) for value in spec["approach_tip"]],
                "lift_m": round(float(spec["lift_m"]), 6),
                "object_id": object_id(name),
            }

        return {
            "label": "placeholder",
            "note": PLACEHOLDER_NOTE,
            "rack_id": RACK_ID,
            "rack_size_m": [round(float(value), 6) for value in size],
            "rack_center_m": [round(float(value), 6) for value in center],
            "bays": {name: _bay(name) for name in self._bays},
        }

    def _move_left(self, goal):
        if self._near(goal, ARRIVE_JOINT_TOL_RAD) and self._peak_vel("left") <= VEL_STOP_RAD_S:
            return
        self._plan_to_joints("left", goal)

    def _joint_peak(self, left, right):
        names = arm_joint_names("left")
        return max(abs(float(left[name]) - float(right[name])) for name in names)

    def _dedupe_joint_samples(self, samples):
        names = arm_joint_names("left")
        kept = []
        for joints in samples:
            item = {name: float(joints[name]) for name in names}
            if kept and self._joint_peak(kept[-1], item) < 1e-5:
                continue
            kept.append(item)
        return kept

    def _checked_tip_walk(self, offset, targets, seed, step_m=0.005, done_m=0.003):
        """Jacobian walk. Every sample is a valid whole-robot state.

        Returns left-arm joint maps, or None when a step would collide,
        enter the print band, or stop short of a target. Collision
        checking stays on: a rejected sample is not executed.
        """
        joints = self._with_left(seed)
        if not self._valid(joints):
            return None
        names = arm_joint_names("left")
        samples = [self._left_only(joints)]
        for target in targets:
            target = tuple(float(value) for value in target)
            reached = False
            for _guard in range(120):
                current, _origin, _quat = self._tip_of(joints, offset)
                if _dist(current, target) <= done_m:
                    reached = True
                    break
                delta = tuple(target[index] - current[index] for index in range(3))
                norm = _dist(delta, (0.0, 0.0, 0.0))
                if norm > step_m:
                    delta = tuple(value * (step_m / norm) for value in delta)
                step = self._tool_dq(joints, offset, delta)
                if not step:
                    return None
                peak = max(abs(value) for value in step)
                if peak > 0.2:
                    step = tuple(value * (0.2 / peak) for value in step)
                trial = dict(joints)
                moved = False
                for name, inc in zip(names, step):
                    updated = clip_joint(name, joints[name] + inc)
                    if abs(updated - joints[name]) > 1e-8:
                        moved = True
                    trial[name] = updated
                if not moved:
                    return None
                actual, _origin, _quat = self._tip_of(trial, offset)
                if _dist(actual, target) > _dist(current, target) - 0.0004:
                    return None
                if in_band(actual) or not self._valid(trial):
                    return None
                joints = trial
                samples.append(self._left_only(joints))
            if not reached:
                return None
        return samples

    def _checked_joint_bridge(self, start, goal, step_rad=0.01, max_rad=0.75):
        """Joint interpolation whose every sample passes state validity.

        None when the gap is large or any sample collides. The gap limit
        only skips a different IK branch. It is not a looser collision rule.
        """
        names = arm_joint_names("left")
        peak = self._joint_peak(start, goal)
        if peak <= 1e-5:
            return []
        if peak > max_rad:
            return None
        count = max(1, int(math.ceil(peak / step_rad)))
        samples = []
        for index in range(1, count + 1):
            fraction = index / float(count)
            joints = {
                name: float(start[name]) + fraction * (float(goal[name]) - float(start[name]))
                for name in names
            }
            if not self._valid(self._with_left(joints)):
                return None
            samples.append(joints)
        return samples

    def _execute_joint_samples(self, samples):
        samples = self._dedupe_joint_samples(samples)
        if len(samples) < 2:
            return samples[-1]
        names = arm_joint_names("left")
        travel = 0.0
        for left, right in zip(samples, samples[1:]):
            travel += max(abs(float(left[name]) - float(right[name])) for name in names)
        duration = max(travel / 0.25, 1.5)
        trajectory = self._joints_trajectory("left", samples)
        self._retime(trajectory, duration)
        self._stamp_and_send(
            "left",
            trajectory,
            deposit=False,
            segment=None,
            fault_watch=None,
        )
        goal = samples[-1]
        self._wait_pred(
            lambda: (
                self._near(goal, ARRIVE_JOINT_TOL_RAD)
                and self._peak_vel("left") <= VEL_STOP_RAD_S
            ),
            40.0,
            lambda: (
                "iron clearance did not settle "
                f"(joint_err_rad={self._max_joint_err(goal):.4f} "
                f"peak_vel_rad_s={self._peak_vel('left'):.4f})"
            ),
        )
        return goal

    def _iron_approach_path(self, spec):
        """Collision-checked samples from the current pose to the iron approach.

        The direct plan climbs through the iron and ValidateSolution rejects
        it. This walks a clearance polyline with state validity on every
        sample, then bridges to the stored approach joints when that bridge
        is also valid.
        """
        offset = tool_offset("soldering_iron")
        goal = spec["approach_joints"]
        current = self._left_only(self._pos)
        if self._joint_peak(current, goal) <= ARRIVE_JOINT_TOL_RAD:
            return [current]
        start_tip, _origin, _quat = self._tip_of(self._with_left(current), offset)
        routes = iron_clearance_routes(start_tip, spec["approach_tip"], spec["seat_tip"])
        if not routes:
            raise RuntimeError("soldering_iron approach has no clearance route")
        fallback = None
        for index, route in enumerate(routes[:6]):
            forward = self._checked_tip_walk(offset, route[1:], current)
            if forward is not None:
                bridge = self._checked_joint_bridge(forward[-1], goal)
                if bridge is not None:
                    path = self._dedupe_joint_samples(forward + bridge)
                    self._publish(
                        "tool clearance bay=soldering_iron "
                        f"route={index} samples={len(path)} bridge=goal"
                    )
                    return path
                if fallback is None:
                    fallback = forward
            backward = self._checked_tip_walk(offset, list(reversed(route[:-1])), goal)
            if backward is None:
                continue
            bridge = self._checked_joint_bridge(current, backward[-1])
            if bridge is None:
                continue
            path = self._dedupe_joint_samples(bridge + list(reversed(backward)))
            self._publish(
                "tool clearance bay=soldering_iron "
                f"route={index} samples={len(path)} bridge=start"
            )
            return path
        if fallback is None:
            raise RuntimeError("soldering_iron approach clearance collided on every route")
        path = self._dedupe_joint_samples(fallback)
        self._publish(
            f"tool clearance bay=soldering_iron route=fallback samples={len(path)} bridge=none"
        )
        return path

    def _move_iron_approach(self, spec):
        path = self._iron_approach_path(spec)
        return self._execute_joint_samples(path)

    def _tool_move(self, step, bay):
        spec = self._bays[bay]
        if step in ("approach", "clear", "depart"):
            goal = spec["approach_joints"]
            target = spec["approach_tip"]
        elif step == "seat":
            goal = spec["seat_joints"]
            target = spec["seat_tip"]
        else:
            raise RuntimeError(f"unknown tool move {step}")
        self._publish(f"tool move step={step} bay={bay}")
        # The iron approach is the clearance leg above. _plan_to_joints stays
        # the checker for every other dock move, with the same 3 retries.
        if bay == "soldering_iron" and step == "approach":
            goal = self._move_iron_approach(spec)
        else:
            self._move_left(goal)
        if step not in ("approach", "seat"):
            return
        # The park stop is 0.05 rad/s. Sample the tip only after the joints
        # are still inside the 0.001 rad box and much quieter, so the error
        # is the settled pose rather than a snapshot on the way through.
        self._wait_pred(
            lambda: (
                self._near(goal, ARRIVE_JOINT_TOL_RAD)
                and self._peak_vel("left") <= 0.005
            ),
            15.0,
            lambda: (
                f"tool {step} bay={bay} did not settle "
                f"(joint_err_rad={self._max_joint_err(goal):.4f} "
                f"peak_vel_rad_s={self._peak_vel('left'):.4f})"
            ),
        )
        tip = self._measured_tool_tip("left", bay)
        error = _dist(tip, target)
        self._publish(
            f"tool error step={step} bay={bay} error_m={error:.6f} "
            f"joint_err_rad={self._max_joint_err(goal):.4f} "
            f"peak_vel_rad_s={self._peak_vel('left'):.4f}"
        )
        if step == "approach":
            self._approach_errors.append(error)
        else:
            self._seat_errors.append(error)

    def _tool_dir(self, mode):
        report_dir = self._loop_dir(mode)
        os.makedirs(report_dir, exist_ok=True)
        self._tool_report_dir = report_dir
        self._tool_report_path = os.path.join(report_dir, "report.json")
        return report_dir

    def _write_tool_files(self, document, result, executed_path, follow_up_bag=None):
        report_dir = self._tool_report_dir
        self._write_json(self._tool_report_path, document)
        manifest = build_tool_manifest(
            read_commit(REPO),
            result,
            getattr(self, "_loop_bag_dir", None),
            self._changer,
            executed_path,
            follow_up_bag=follow_up_bag,
            dock=self._dock_document(),
        )
        self._write_json(os.path.join(report_dir, "manifest.json"), manifest)
        return self._tool_report_path

    def _run_tool_setup(self):
        """Place the placeholder dock and mount the gripper. No trajectory."""
        try:
            self._activate_arm("left")
            self._approach_errors = []
            self._seat_errors = []
            self._changer = ToolChanger(on_event=self._on_tool_event)
            self._changer.set_mounted("left", "none")
            self._changer.set_mounted("right", "none")
            bays = self._select_dock()
            if bays is None:
                raise RuntimeError("no reachable placeholder dock pair outside the band")
            self._bays = bays
            self._install_initial_scene()
            self._changer.set_mounted("left", "gripper")
            self._changer.set_mounted("right", "none")
            attached, world = self._scene_ids()
            if object_id("gripper") not in attached:
                raise RuntimeError(f"gripper did not attach: {attached}")
            if object_id("print_head") not in world or RACK_ID not in world:
                raise RuntimeError(f"dock scene missing objects: {world}")
            seat = bays["gripper"]["seat_tip"]
            other = bays["print_head"]["seat_tip"]
            self._publish(
                "tool setup ready "
                f"mounted=gripper rack={RACK_ID} "
                f"gripper_x={seat[0]:.4f} gripper_y={seat[1]:.4f} gripper_z={seat[2]:.4f} "
                f"print_x={other[0]:.4f} print_y={other[1]:.4f} print_z={other[2]:.4f}"
            )
        except Exception as exc:
            traceback.print_exc()
            self._publish(f"tool setup failed reason={type(exc).__name__}: {exc}")

    def _run_tool_refuse(self):
        """Check S. Refuse a print_head task while the gripper is mounted."""
        report_dir = self._tool_dir("s")
        try:
            self._loop_goals = 0
            self._count_loop_goals = False
            self._start_loop_bag(
                report_dir,
                extra_topics=(SEAT_TOPIC,),
                message_topics=TOOL_BAG_MESSAGES,
                expected_silent=(SEAT_TOPIC,),
                require_joint_arms=True,
            )
            start = self._arm_joint_positions()
            result = execute_task(
                self._changer,
                "left",
                "print_head",
                lambda step, tool: (_ for _ in ()).throw(
                    RuntimeError(f"refused task moved step={step} tool={tool}")
                ),
            )
            if not result["refused"] or result["moved"]:
                raise RuntimeError(f"wrong-tool task was not refused: {result}")
            self._spin(0.4)
            span = joint_span_rad(start, self._arm_joint_positions())
            document = build_tool_refusal(
                self._changer,
                "print_head",
                result["reason"],
                span,
                self._loop_goals,
            )
            self._write_tool_files(document, "pass" if document["pass"] else "fail", "none")
            self._stop_loop_bag()
            span_text = "na" if span is None else f"{span:.6f}"
            self._publish(
                "S refused "
                f"arm=left required=print_head mounted={self._changer.mounted['left']} "
                f"reason={result['reason']} goals={self._loop_goals} "
                f"joint_span_rad={span_text} report={self._tool_report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            report_path = self._tool_report_path
            if not os.path.isfile(report_path):
                self._write_json(report_path, {"pass": False, "status": "error", "check": "S"})
            self._stop_loop_bag()
            self._publish(
                "S refused arm=left required=print_head mounted=na reason=error "
                f"goals={self._loop_goals} joint_span_rad=na report={report_path}"
            )
            self._publish(f"tool error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._stop_loop_bag()

    def _finish_tool_segment(self, diagnose=False):
        """Short in-band line on the mounted print_head TCP.

        diagnose is check R only. Other callers keep the original sample loop.
        """
        offset = tool_offset("print_head")
        found = None
        for values in sample_joint_values("left"):
            seed = arm_joint_map("left", values)
            full = self._with_left(seed)
            try:
                tip, _origin, _quat = self._tip_of(full, offset)
            except RuntimeError:
                continue
            found_axis = None
            for axis_name in AXES:
                chosen = segment_from(tip, prefer_length=LINE_LENGTH_M, axis=axis_name)
                if chosen is None:
                    continue
                end, _length, axis = chosen
                samples, achieved = self._tool_walk(tip, end, seed, offset)
                if _dist(tip, achieved) + 1e-6 < MIN_LINE_M or len(samples) < 2:
                    continue
                if not in_band(tip) or not in_band(achieved):
                    continue
                found_axis = axis
                break
            if found_axis is None:
                continue
            found = {"seed": seed, "axis": found_axis}
            break
        if found is None:
            raise RuntimeError("print_head TCP has no in-band segment")
        self._publish("tool segment moving to seed")
        self._move_left(found["seed"])
        arrived = self._left_only(self._pos)
        start = self._measured_tool_tip("left", "print_head")
        ranked = [found["axis"]] + [name for name in AXES if name != found["axis"]]
        picked = None
        for axis_name in ranked:
            chosen = segment_from(start, prefer_length=LINE_LENGTH_M, axis=axis_name)
            if chosen is None:
                continue
            end, _length, axis = chosen
            samples, achieved = self._tool_walk(start, end, arrived, offset)
            samples = self._accepted_prefix("left", [self._with_left(item) for item in samples])
            samples = [self._left_only(item) for item in samples]
            if len(samples) >= 2:
                achieved = self._tip_of(self._with_left(samples[-1]), offset)[0]
            achieved_length = _dist(start, achieved)
            if (
                achieved_length + 1e-6 < MIN_LINE_M
                or len(samples) < 2
                or not in_band(start)
                or not in_band(achieved)
            ):
                continue
            picked = (samples, achieved, axis, achieved_length)
            break
        if picked is None:
            raise RuntimeError(f"print_head tip has no chord-limited segment at {start}")
        samples, achieved, axis, achieved_length = picked
        nozzle = self._lookup_tcp("left")
        if nozzle is None:
            nozzle = self._fk_nozzle("left", self._pos)
        trajectory = self._joints_trajectory("left", samples)
        duration = max(achieved_length / PRINT_SPEED_M_S, 2.0)
        self._retime(trajectory, duration)
        self._publish(
            "tool segment "
            f"length_m={achieved_length:.4f} axis={axis} "
            f"x0={start[0]:.4f} y0={start[1]:.4f} z0={start[2]:.4f} "
            f"x1={achieved[0]:.4f} y1={achieved[1]:.4f} z1={achieved[2]:.4f}"
        )
        diag = None
        clock = None
        if diagnose:
            diag = empty_r_diag()
            diag["segment_before"] = read_host_snapshot()

            def _clock(index, error, elapsed, total):
                note_r_sample(
                    diag,
                    index,
                    error,
                    elapsed,
                    total,
                    time.time(),
                    read_host_snapshot,
                )

            clock = _clock
        errors = self._stamp_and_send(
            "left",
            trajectory,
            deposit=True,
            segment=(start, achieved),
            fault_watch=None,
            measure=lambda side: self._measured_tool_tip(side, "print_head"),
            sample_clock=clock,
        )
        if diagnose:
            diag["segment_after"] = read_host_snapshot()
        peak = max(errors) if errors else float("inf")
        rms = (
            math.sqrt(sum(value * value for value in errors) / len(errors))
            if errors
            else float("inf")
        )
        self._publish(
            f"tool segment done samples={len(errors)} peak_m={peak:.6f} rms_m={rms:.6f}"
        )
        result = {
            "peak_m": peak,
            "rms_m": rms,
            "samples": len(errors),
            "length_m": achieved_length,
            "in_band": True,
            "start_tip_m": start,
            "end_tip_m": achieved,
            "start_nozzle_m": nozzle,
            "seed_joints": arrived,
        }
        if diagnose:
            result["diag"] = diag
            result["errors"] = errors
        return result

    def _emit_r_diag(self, report_dir, diag, errors):
        """Log check R timestamps after the segment measurement."""
        times = diag.get("times") or []
        sims = diag.get("sim") or []
        lines = []
        for index, error in enumerate(errors):
            t_wall = times[index] if index < len(times) else float("nan")
            t_sim = sims[index] if index < len(sims) else float("nan")
            lines.append(format_r_sample_line(index, t_wall, t_sim, error))
        path = os.path.join(report_dir, "r_samples.log")
        try:
            with open(path, "w", encoding="utf-8") as handle:
                if lines:
                    handle.write("\n".join(lines) + "\n")
        except OSError as exc:
            if diag.get("error") is None:
                diag["error"] = type(exc).__name__
        for line in lines:
            print(f"print_head: {line}", flush=True)
        self._publish(format_r_diag_summary(diag, errors))

    def _run_tool_swap(self):
        """Check R. Swap gripper for print_head, then trace a short segment."""
        report_dir = self._tool_dir("r")
        before_snap = None
        try:
            if self._bays is None:
                raise RuntimeError("tool dock is not set up")
            self._loop_goals = 0
            self._count_loop_goals = True
            self._approach_errors = []
            self._seat_errors = []
            self._activate_arm("left")
            self._start_loop_bag(
                report_dir,
                extra_topics=(SEAT_TOPIC,),
                message_topics=SEAT_BAG_MESSAGES,
            )
            before_snap = read_host_snapshot()
            result = execute_swap(
                self._changer,
                "left",
                "print_head",
                self._tool_move,
                self._tool_scene,
            )
            if not result["ok"]:
                raise RuntimeError(f"swap failed: {result}")
            tracking = self._finish_tool_segment(diagnose=True)
            errors = tracking.pop("errors")
            diag = tracking.pop("diag")
            diag["before"] = before_snap
            try:
                self._emit_r_diag(report_dir, diag, errors)
            except Exception:
                print("print_head: R diag emit failed", flush=True)
            attached, _world = self._scene_ids()
            attached_id = object_id("print_head") if object_id("print_head") in attached else None
            document = build_swap_report(
                self._changer,
                result["steps"],
                self._approach_errors,
                self._seat_errors,
                tracking,
                attached_id,
                self._dock_document(),
                self._loop_goals,
            )
            try:
                document["diagnostics"] = public_r_diag(diag, errors)
            except Exception:
                print("print_head: R diag report failed", flush=True)
            document["scene_attached_ids"] = attached
            self._write_tool_files(
                document,
                "pass" if document["pass"] else "fail",
                "tool_swap",
            )
            self._stop_loop_bag()
            sequence = document["sequence"]
            self._publish(
                "R done "
                f"pass={'true' if document['pass'] else 'false'} "
                f"status={document['status']} mounted={self._changer.mounted['left']} "
                f"attached={attached_id or 'none'} "
                f"approach_m={document['approach_error_m']} seat_m={document['seat_error_m']} "
                f"peak_m={document['tracking']['peak_m']} rms_m={document['tracking']['rms_m']} "
                f"samples={document['tracking']['samples']} goals={self._loop_goals} "
                f"approaches={sequence['approaches']} seats={sequence['seats']} "
                f"docks={sequence['docks']} undocks={sequence['undocks']} "
                f"verifies={sequence['verifications']} departs={sequence['departs']} "
                f"report={self._tool_report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            if before_snap is not None:
                try:
                    self._emit_r_diag(report_dir, {"before": before_snap}, [])
                except Exception:
                    print("print_head: R diag emit failed", flush=True)
            report_path = self._tool_report_path
            if not os.path.isfile(report_path):
                self._write_json(
                    report_path,
                    {"pass": False, "status": "error", "check": "R", "fault": None},
                )
            self._stop_loop_bag()
            self._publish(
                "R done pass=false status=error mounted=na attached=none "
                "approach_m=na seat_m=na peak_m=na rms_m=na samples=0 goals="
                f"{self._loop_goals} approaches=0 seats=0 docks=0 undocks=0 "
                f"verifies=0 departs=0 report={report_path}"
            )
            self._publish(f"tool error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._stop_loop_bag()

    def _run_tool_fault(self):
        """Check T, first half. A seat mismatch halts with mounted_tool unknown."""
        report_dir = self._tool_dir("t")
        try:
            if self._bays is None:
                raise RuntimeError("tool dock is not set up")
            if self._changer.mounted.get("left") != "print_head":
                raise RuntimeError(
                    f"fault swap expected print_head mounted, saw {self._changer.mounted.get('left')}"
                )
            self._loop_goals = 0
            self._count_loop_goals = True
            self._approach_errors = []
            self._seat_errors = []
            self._activate_arm("left")
            self._start_loop_bag(
                report_dir,
                extra_topics=(SEAT_TOPIC,),
                message_topics=SEAT_BAG_MESSAGES,
            )
            result = execute_swap(
                self._changer,
                "left",
                "gripper",
                self._tool_move,
                self._tool_scene,
                inject="mismatch",
            )
            if result.get("status") != "fault":
                raise RuntimeError(f"seat fault was not raised: {result}")
            if self._changer.mounted.get("left") != "unknown":
                raise RuntimeError(f"mounted tool is {self._changer.mounted.get('left')}")
            attached, world = self._scene_ids()
            document = build_fault_report(
                self._changer,
                result["steps"],
                self._loop_goals,
                self._dock_document(),
            )
            document["scene_attached_ids"] = attached
            document["scene_world_ids"] = world
            self._tool_follow_bag = None
            self._write_tool_files(document, "fail", "tool_swap")
            self._stop_loop_bag()
            self._publish(
                "T halted "
                f"arm=left mounted={self._changer.mounted['left']} "
                f"reason={result['reason']} departed=false "
                f"goals={self._loop_goals} report={self._tool_report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            report_path = self._tool_report_path
            if report_path and not os.path.isfile(report_path):
                self._write_json(
                    report_path,
                    {
                        "pass": False,
                        "status": "error",
                        "check": "T",
                        "fault": None,
                        "mounted_tool": {"left": self._changer.mounted.get("left")},
                    },
                )
            self._stop_loop_bag()
            self._publish(
                "T halted arm=left mounted=na reason=error departed=na "
                f"goals={self._loop_goals} report={report_path}"
            )
            self._publish(f"tool error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._stop_loop_bag()

    def _run_tool_fault_follow(self):
        """Check T, second half. The follow-up task is refused with no motion."""
        report_dir = self._tool_report_dir
        try:
            if report_dir is None or not os.path.isfile(self._tool_report_path):
                raise RuntimeError("fault report is missing")
            self._loop_goals = 0
            self._count_loop_goals = False
            follow_dir_name = "follow_up_bag"
            self._start_loop_bag(
                report_dir,
                extra_topics=(SEAT_TOPIC,),
                bag_name=follow_dir_name,
                message_topics=TOOL_BAG_MESSAGES,
                expected_silent=(SEAT_TOPIC,),
                require_joint_arms=True,
            )
            start = self._arm_joint_positions()
            result = execute_task(
                self._changer,
                "left",
                "print_head",
                lambda step, tool: (_ for _ in ()).throw(
                    RuntimeError(f"fault follow-up moved step={step} tool={tool}")
                ),
            )
            self._spin(0.4)
            span = joint_span_rad(start, self._arm_joint_positions())
            with open(self._tool_report_path, encoding="utf-8") as handle:
                document = json.load(handle)
            add_follow_up(
                document,
                result["reason"],
                result["refused"],
                span,
                self._loop_goals,
            )
            document["events"] = self._changer.events()
            document["mounted_tool"] = {
                "left": self._changer.mounted["left"],
                "right": self._changer.mounted["right"],
            }
            follow_bag = self._loop_bag_dir
            self._write_json(self._tool_report_path, document)
            self._stop_loop_bag()
            manifest = build_tool_manifest(
                read_commit(REPO),
                "fail",
                os.path.join(report_dir, "bag"),
                self._changer,
                "tool_swap",
                follow_up_bag=follow_bag,
                dock=self._dock_document(),
            )
            self._write_json(os.path.join(report_dir, "manifest.json"), manifest)
            span_text = "na" if span is None else f"{span:.6f}"
            self._publish(
                "T refused "
                f"arm=left required=print_head mounted={self._changer.mounted['left']} "
                f"reason={result['reason']} refused={'true' if result['refused'] else 'false'} "
                f"goals={self._loop_goals} joint_span_rad={span_text} "
                f"report={self._tool_report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            self._stop_loop_bag()
            self._publish(
                "T refused arm=left required=print_head mounted=na reason=error "
                f"refused=false goals={self._loop_goals} joint_span_rad=na "
                f"report={self._tool_report_path}"
            )
            self._publish(f"tool error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._stop_loop_bag()

    def _on_solder_temp(self, msg):
        self._solder_temp_seen = float(msg.data)

    def _on_probe_trigger(self, msg):
        """Simulated jig. A probe trigger publishes continuity and a voltage."""
        if msg.data.strip() != "probe":
            return
        out = String()
        if self._functional_fault:
            out.data = (
                "pass=false continuity=false voltage_v=0.000 "
                "reason=continuity_open simulated=true"
            )
        else:
            out.data = (
                "pass=true continuity=true voltage_v=3.300 "
                "reason=none simulated=true"
            )
        self._functional_pub.publish(out)
        self._note_bag_message(FUNCTIONAL_RESULT_TOPIC)

    def _on_functional_result(self, msg):
        self._functional_seen = msg.data

    def _read_solder_temp(self):
        """Publish the simulated tip temperature and wait for it to echo."""
        self._solder_temp_seen = None
        for _attempt in range(5):
            msg = Float64()
            msg.data = float(self._solder_temp_c)
            self._solder_temp_pub.publish(msg)
            self._note_bag_message(TEMP_TOPIC)
            self._spin(0.05)
            if self._solder_temp_seen is not None:
                return float(self._solder_temp_seen)
        raise RuntimeError("solder temperature topic did not echo")

    def _query_functional_test(self):
        self._functional_seen = None
        msg = String()
        msg.data = "probe"
        for _attempt in range(5):
            self._probe_pub.publish(msg)
            self._note_bag_message(FUNCTIONAL_TRIGGER_TOPIC)
            self._spin(0.05)
            if self._functional_seen is not None:
                return self._functional_seen
        raise RuntimeError("functional test did not answer the probe trigger")

    def _solve_tip(self, seed_joints, offset, target, steps=24, done_m=0.002, improve_m=0.0003):
        """Joint pose whose tool tip approaches ``target``. No arm motion."""
        joints = self._with_left(seed_joints)
        names = arm_joint_names("left")
        achieved, _origin, _quat = self._tip_of(joints, offset)
        for _step in range(steps):
            current, _origin, _quat = self._tip_of(joints, offset)
            if _dist(current, target) <= done_m:
                achieved = current
                break
            delta = tuple(target[index] - current[index] for index in range(3))
            norm = _dist(delta, (0.0, 0.0, 0.0))
            if norm > 0.008:
                delta = tuple(value * (0.008 / norm) for value in delta)
            step = self._tool_dq(joints, offset, delta)
            peak = max(abs(value) for value in step) if step else 0.0
            if peak > 0.25:
                step = tuple(value * (0.25 / peak) for value in step)
            trial = dict(joints)
            for name, inc in zip(names, step):
                trial[name] = clip_joint(name, joints[name] + inc)
            actual, _origin, _quat = self._tip_of(trial, offset)
            if _dist(actual, target) > _dist(achieved, target) - improve_m:
                break
            joints = trial
            achieved = actual
        return self._left_only(joints), achieved, _dist(achieved, target)

    def _poses_for(self, tool, in_band_tip):
        rows = []
        for pose in self._sampled_poses:
            tip = pose["tips"][tool]
            if in_band(tip) != in_band_tip:
                continue
            if not in_left_workspace(tip):
                continue
            rows.append({"tip": tip, "joints": pose["joints"], "quat": pose["quat"]})
        return rows

    def _bay_tips(self):
        tips = []
        for spec in (self._bays or {}).values():
            tips.append(spec["seat_tip"])
            tips.append(spec["approach_tip"])
        return tips

    def _clear_of_points(self, tip, points, minimum=0.03):
        for point in points:
            if point is not None and _dist(tip, point) < minimum:
                return False
        track = self._print_track or {}
        start = track.get("start_tip_m")
        end = track.get("end_tip_m")
        if start is not None and end is not None:
            if dist_to_segment(tip, start, end) < minimum:
                return False
        return True

    def _add_world_box(self, object_id, size, center):
        self._add_oriented_box(object_id, size, center, (0.0, 0.0, 0.0, 1.0))

    def _attach_box(self, arm, object_id, size, offset):
        """Placeholder part on the gripper frame. Weight 0 is not a mass."""
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(value) for value in size]
        pose = Pose()
        pose.position.x = float(offset[0])
        pose.position.y = float(offset[1])
        pose.position.z = float(offset[2])
        pose.orientation.w = 1.0
        link = f"{arm}_gripper_frame_link"
        item = CollisionObject()
        item.header.frame_id = link
        item.id = object_id
        item.primitives = [primitive]
        item.primitive_poses = [pose]
        item.operation = CollisionObject.ADD
        attached = AttachedCollisionObject()
        attached.link_name = link
        attached.object = item
        attached.touch_links = touch_links(arm)
        attached.weight = 0.0
        scene = PlanningScene()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        self._apply_scene(scene)

    def _detach_named(self, arm, object_id):
        link = f"{arm}_gripper_frame_link"
        item = CollisionObject()
        item.id = object_id
        item.operation = CollisionObject.REMOVE
        attached = AttachedCollisionObject()
        attached.link_name = link
        attached.object = item
        scene = PlanningScene()
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [attached]
        self._apply_scene(scene)
        self._remove_world_ids([object_id])

    def _clear_workcell(self):
        attached, _world = self._scene_ids()
        if COMPONENT_ID in attached:
            self._detach_named("left", COMPONENT_ID)
        self._remove_world_ids([FEEDER_ID, COMPONENT_ID, SUPPORT_ID, JIG_ID])

    def _fail_stage(self, name, entry, reason, goals_before, verified=False, metrics=None):
        return make_stage(
            name,
            ok=False,
            reason=reason,
            entry_mounted=entry,
            exit_mounted=self._changer.mounted.get("left"),
            verified=verified,
            metrics=metrics,
            goals=self._loop_goals - goals_before,
        )

    def _ensure_tool(self, tool):
        """Mount and verify ``tool``. A swap that does not verify does not finish."""
        mounted = self._changer.mounted.get("left")
        if mounted == tool:
            return bool(self._changer.verify("left", tool))
        if self._changer.faulted or mounted == "unknown":
            return False
        result = execute_swap(
            self._changer,
            "left",
            tool,
            self._tool_move,
            self._tool_scene,
        )
        return bool(result.get("ok"))

    def _move_settled(self, joints, tool):
        self._publish(f"pipeline move tool={tool}")
        self._move_left(joints)
        self._wait_pred(
            lambda: (
                self._near(joints, ARRIVE_JOINT_TOL_RAD)
                and self._peak_vel("left") <= 0.005
            ),
            15.0,
            lambda: (
                f"pipeline settle tool={tool} "
                f"joint_err_rad={self._max_joint_err(joints):.4f} "
                f"peak_vel_rad_s={self._peak_vel('left'):.4f}"
            ),
        )
        return self._measured_tool_tip("left", tool)

    def _pick_checked(self, rows, limit=8):
        for row in rows[:limit]:
            if self._state_is_valid(row["joints"]):
                return row
        return None

    def _pick_outside(self, tool, extra_blocked=()):
        blocked = list(self._bay_tips()) + list(extra_blocked)
        rows = [
            row
            for row in self._poses_for(tool, in_band_tip=False)
            if all(_dist(row["tip"], tip) >= 0.08 for tip in blocked)
        ]
        rows.sort(key=lambda row: float(row["tip"][1]), reverse=True)
        return self._pick_checked(rows)

    def _pick_carrier_pose(self, blocked):
        rows = [
            row
            for row in self._poses_for("gripper", in_band_tip=True)
            if self._clear_of_points(row["tip"], blocked)
        ]
        chosen = self._pick_checked(rows)
        if chosen is not None:
            return chosen
        track = self._print_track or {}
        seed = track.get("seed_joints")
        end = track.get("end_tip_m")
        if seed is None or end is None:
            return None
        offsets = (
            (0.0, 0.03, 0.0),
            (0.0, -0.03, 0.0),
            (0.03, 0.0, 0.0),
            (-0.03, 0.0, 0.0),
            (0.02, 0.02, 0.0),
            (0.0, 0.0, 0.02),
        )
        for offset in offsets:
            target = tuple(float(end[index]) + offset[index] for index in range(3))
            if not in_band(target) or not self._clear_of_points(target, blocked):
                continue
            joints, achieved, residual = self._solve_tip(seed, tool_offset("gripper"), target)
            if residual > 0.003 or not in_band(achieved):
                continue
            if not self._clear_of_points(achieved, blocked):
                continue
            if not self._state_is_valid(joints):
                continue
            return {"tip": achieved, "joints": joints, "quat": (0.0, 0.0, 0.0, 1.0)}
        return None

    def _prepare_pipeline(self):
        """Gripper mounted, print head and iron in their bays. No fixture yet."""
        if not self._bays or "soldering_iron" not in self._bays:
            raise RuntimeError("soldering_iron bay is not on the dock")
        self._clear_workcell()
        self._changer = ToolChanger(on_event=self._on_tool_event)
        self._install_initial_scene()
        self._changer.set_mounted("left", "gripper")
        self._changer.set_mounted("right", "none")
        attached, world = self._scene_ids()
        if object_id("gripper") not in attached:
            raise RuntimeError(f"pipeline gripper did not attach: {attached}")
        if object_id("soldering_iron") not in world or object_id("print_head") not in world:
            raise RuntimeError(f"pipeline dock is missing a tool: {world}")
        self._approach_errors = []
        self._seat_errors = []
        self._print_track = None
        self._support_tip = None
        self._pad_tip = None
        self._pad_joints = None
        self._pipeline_refusal = None
        self._functional_report = None
        self._functional_fault = False
        self._solder_temp_c = TEMP_NOMINAL_C
        self._fixtures = {
            "label": "placeholder",
            "note": (
                "Placeholder feeder, component, support tab, and test jig. "
                "Not measured hardware and not a mass."
            ),
        }

    def _stage_print(self, entry, goals_before):
        if not self._ensure_tool("print_head"):
            return self._fail_stage("print", entry, "tool_not_verified", goals_before)
        tracking = self._finish_tool_segment()
        self._print_track = tracking
        ok = tracking_ok(tracking)
        metrics = {
            "label": "sim-derived",
            "peak_m": tracking.get("peak_m"),
            "rms_m": tracking.get("rms_m"),
            "samples": tracking.get("samples"),
            "length_m": tracking.get("length_m"),
            "in_band": bool(tracking.get("in_band")),
        }
        return make_stage(
            "print",
            ok=ok,
            reason=None if ok else "print_tracking",
            entry_mounted=entry,
            exit_mounted=self._changer.mounted.get("left"),
            verified=True,
            metrics=metrics,
            goals=self._loop_goals - goals_before,
        )

    def _stage_post(self, entry, goals_before):
        if not self._ensure_tool("gripper"):
            return self._fail_stage("post_process", entry, "tool_not_verified", goals_before)
        pose = self._pick_carrier_pose([])
        if pose is None:
            return self._fail_stage("post_process", entry, "no_support_pose", goals_before, verified=True)
        tip = pose["tip"]
        center = (float(tip[0]), float(tip[1]), float(tip[2]) - 0.02)
        self._add_world_box(SUPPORT_ID, (0.012, 0.012, 0.008), center)
        if not self._state_is_valid(pose["joints"]):
            self._remove_world_ids([SUPPORT_ID])
            return self._fail_stage(
                "post_process", entry, "support_collision", goals_before, verified=True
            )
        self._move_settled(pose["joints"], "gripper")
        self._remove_world_ids([SUPPORT_ID])
        _attached, world = self._scene_ids()
        removed = SUPPORT_ID not in world
        self._support_tip = tip
        self._fixtures["support_m"] = [round(float(value), 6) for value in center]
        return make_stage(
            "post_process",
            ok=removed,
            reason=None if removed else "support_still_present",
            entry_mounted=entry,
            exit_mounted=self._changer.mounted.get("left"),
            verified=True,
            metrics={"support_removed": removed, "support_id": SUPPORT_ID},
            goals=self._loop_goals - goals_before,
        )

    def _place_component_near(self, pad_tip):
        """World box at the pad, or the nearest shift that does not hit the arm."""
        shifts = (
            (0.0, 0.0, 0.0),
            (0.0, 0.0, -0.02),
            (0.02, 0.0, 0.0),
            (0.0, 0.02, 0.0),
            (-0.02, 0.0, 0.0),
        )
        size = (0.008, 0.008, 0.008)
        for shift in shifts:
            center = tuple(float(pad_tip[index]) + shift[index] for index in range(3))
            self._add_world_box(COMPONENT_ID, size, center)
            if self._valid(self._pos):
                return center
            self._remove_world_ids([COMPONENT_ID])
        return None

    def _stage_assemble(self, entry, goals_before):
        if self._changer.mounted.get("left") != "gripper" or not self._changer.verify("left", "gripper"):
            return self._fail_stage("assemble", entry, "tool_not_verified", goals_before)
        feeder = self._pick_outside("gripper")
        if feeder is None:
            return self._fail_stage("assemble", entry, "no_feeder_pose", goals_before, verified=True)
        tip = feeder["tip"]
        feeder_center = (float(tip[0]), float(tip[1]), float(tip[2]) - 0.025)
        component_at_feeder = (float(tip[0]), float(tip[1]), float(tip[2]) - 0.014)
        self._add_world_box(FEEDER_ID, (0.04, 0.03, 0.008), feeder_center)
        self._add_world_box(COMPONENT_ID, (0.008, 0.008, 0.008), component_at_feeder)
        if not self._state_is_valid(feeder["joints"]):
            self._remove_world_ids([FEEDER_ID, COMPONENT_ID])
            return self._fail_stage("assemble", entry, "feeder_collision", goals_before, verified=True)
        self._move_settled(feeder["joints"], "gripper")
        self._remove_world_ids([COMPONENT_ID])
        self._attach_box("left", COMPONENT_ID, (0.008, 0.008, 0.008), (0.0, 0.0, 0.010))
        self._remove_world_ids([FEEDER_ID])
        blocked = [tip]
        if self._support_tip is not None:
            blocked.append(self._support_tip)
        pad = self._pick_carrier_pose(blocked)
        if pad is None:
            return self._fail_stage("assemble", entry, "no_pad_pose", goals_before, verified=True)
        if not self._state_is_valid(pad["joints"]):
            return self._fail_stage("assemble", entry, "pad_collision", goals_before, verified=True)
        measured = self._move_settled(pad["joints"], "gripper")
        error = _dist(measured, pad["tip"])
        self._detach_named("left", COMPONENT_ID)
        raised = (float(pad["tip"][0]), float(pad["tip"][1]), float(pad["tip"][2]) + 0.02)
        joints, _achieved, residual = self._solve_tip(
            pad["joints"], tool_offset("gripper"), raised
        )
        if residual <= 0.004 and self._state_is_valid(joints):
            self._move_settled(joints, "gripper")
        center = self._place_component_near(pad["tip"])
        self._pad_tip = pad["tip"]
        self._pad_joints = pad["joints"]
        self._fixtures["feeder_m"] = [round(float(value), 6) for value in feeder_center]
        self._fixtures["pad_m"] = [round(float(value), 6) for value in pad["tip"]]
        if center is not None:
            self._fixtures["component_m"] = [round(float(value), 6) for value in center]
        ok = placement_ok(error) and center is not None
        reason = None
        if center is None:
            reason = "component_collision"
        elif not placement_ok(error):
            reason = "placement_error"
        _attached, world = self._scene_ids()
        placed = COMPONENT_ID in world and COMPONENT_ID not in _attached
        if ok and not placed:
            ok = False
            reason = "component_not_in_world"
        return make_stage(
            "assemble",
            ok=ok,
            reason=reason,
            entry_mounted=entry,
            exit_mounted=self._changer.mounted.get("left"),
            verified=True,
            metrics={
                "label": "sim-derived",
                "placement_error_m": error,
                "budget_m": PIPELINE_PLACEMENT_BUDGET_M,
                "component_in_world": placed,
            },
            goals=self._loop_goals - goals_before,
        )

    def _refuse_solder_pad(self, temp, reason):
        """Hold still. The pad goal is not sent."""
        start = self._arm_joint_positions()
        goals = self._loop_goals
        tip = self._measured_tool_tip("left", "soldering_iron")
        distance = None if self._pad_tip is None else _dist(tip, self._pad_tip)
        distance_text = "na" if distance is None else f"{distance:.4f}"
        if self._pipeline_check == "V":
            self._publish(
                "V gate "
                f"stage=solder reason={reason} temp_c={float(temp):.3f} "
                f"in_band=false pad_distance_m={distance_text}"
            )
        self._spin(1.2)
        span = joint_span_rad(start, self._arm_joint_positions())
        self._pipeline_refusal = {
            "refused": True,
            "goals": self._loop_goals - goals,
            "joint_span_rad": span,
            "pad_moved": False,
            "pad_distance_m": distance,
            "temperature_c": float(temp),
            "in_band": False,
        }

    def _stage_solder(self, entry, goals_before, fault):
        if not self._ensure_tool("soldering_iron"):
            return self._fail_stage("solder", entry, "tool_not_verified", goals_before)
        if self._pad_tip is None or self._pad_joints is None:
            return self._fail_stage("solder", entry, "no_solder_pad", goals_before, verified=True)
        self._solder_temp_c = TEMP_FAULT_C if fault == FAULT_SOLDER_TEMP else TEMP_NOMINAL_C
        temp = self._read_solder_temp()
        reason = solder_refusal(temp, fault)
        if reason:
            self._refuse_solder_pad(temp, reason)
            return self._fail_stage(
                "solder",
                entry,
                reason,
                goals_before,
                verified=True,
                metrics={
                    "label": "simulated",
                    "temperature_c": float(temp),
                    "in_band": False,
                    "pad_moved": False,
                    "heater_physics": False,
                },
            )
        joints, achieved, residual = self._solve_tip(
            self._pad_joints,
            tool_offset("soldering_iron"),
            self._pad_tip,
            steps=40,
            done_m=0.0004,
            improve_m=0.0001,
        )
        if residual > 0.0005:
            return self._fail_stage(
                "solder", entry, "solder_unreachable", goals_before, verified=True
            )
        aside = False
        if not self._state_is_valid(joints):
            self._remove_world_ids([COMPONENT_ID])
            aside = True
            self._component_aside = True
            if not self._state_is_valid(joints):
                return self._fail_stage(
                    "solder", entry, "solder_collision", goals_before, verified=True
                )
        measured = self._move_settled(joints, "soldering_iron")
        error = _dist(measured, self._pad_tip)
        self._spin(SOLDER_DWELL_S)
        self._publish(f"pipeline solder dwell_s={SOLDER_DWELL_S:.1f}")
        self._pipeline_refusal = {
            "refused": False,
            "goals": 0,
            "joint_span_rad": None,
            "pad_moved": True,
            "pad_distance_m": error,
            "temperature_c": float(temp),
            "in_band": True,
        }
        ok = solder_pad_ok(error)
        return make_stage(
            "solder",
            ok=ok,
            reason=None if ok else "solder_pad_error",
            entry_mounted=entry,
            exit_mounted=self._changer.mounted.get("left"),
            verified=True,
            metrics={
                "label": "sim-derived",
                "pad_error_m": error,
                "budget_m": PIPELINE_SOLDER_BUDGET_M,
                "temperature_c": float(temp),
                "in_band": True,
                "dwell_s": SOLDER_DWELL_S,
                "heater_physics": False,
                "achieved_tip_m": [round(float(value), 6) for value in achieved],
                "component_held_aside": aside,
            },
            goals=self._loop_goals - goals_before,
        )

    def _stage_functional(self, entry, goals_before, fault):
        if self._changer.mounted.get("left") != "soldering_iron":
            return self._fail_stage("functional_test", entry, "tool_not_verified", goals_before)
        if not self._changer.verify("left", "soldering_iron"):
            return self._fail_stage("functional_test", entry, "tool_not_verified", goals_before)
        jig = self._pick_outside("soldering_iron", extra_blocked=self._feeder_block())
        if jig is None:
            return self._fail_stage(
                "functional_test", entry, "no_test_jig_pose", goals_before, verified=True
            )
        tip = jig["tip"]
        center = (float(tip[0]), float(tip[1]), float(tip[2]) - 0.02)
        bare_ok = self._state_is_valid(jig["joints"])
        self._add_world_box(JIG_ID, (0.03, 0.03, 0.01), center)
        moved = False
        if self._state_is_valid(jig["joints"]):
            self._move_settled(jig["joints"], "soldering_iron")
            moved = True
        else:
            self._remove_world_ids([JIG_ID])
            if not bare_ok:
                return self._fail_stage(
                    "functional_test", entry, "jig_collision", goals_before, verified=True
                )
            self._move_settled(jig["joints"], "soldering_iron")
            moved = True
            self._add_world_box(JIG_ID, (0.03, 0.03, 0.01), center)
            if not self._valid(self._pos):
                self._remove_world_ids([JIG_ID])
                return self._fail_stage(
                    "functional_test", entry, "jig_collision", goals_before, verified=True
                )
        self._fixtures["test_jig_m"] = [round(float(value), 6) for value in center]
        if self._component_aside:
            center = self._place_component_near(self._pad_tip)
            if center is not None:
                self._fixtures["component_m"] = [round(float(value), 6) for value in center]
        self._functional_fault = fault == FAULT_FUNCTIONAL
        text = self._query_functional_test()
        ok, fields = functional_verdict(text)
        if self._functional_fault:
            ok = False
        self._functional_report = {
            "label": "simulated",
            "heater_physics": False,
            "pass": bool(ok),
            "topic": FUNCTIONAL_RESULT_TOPIC,
            "trigger_topic": FUNCTIONAL_TRIGGER_TOPIC,
            "fields": {key: value for key, value in fields.items() if key != "raw"},
            "probe_moved": moved,
        }
        return make_stage(
            "functional_test",
            ok=ok,
            reason=None if ok else (fields.get("reason") or "functional_test_failed"),
            entry_mounted=entry,
            exit_mounted=self._changer.mounted.get("left"),
            verified=True,
            metrics=self._functional_report,
            goals=self._loop_goals - goals_before,
        )

    def _feeder_block(self):
        feeder = (self._fixtures or {}).get("feeder_m")
        if not feeder:
            return []
        return [tuple(feeder)]

    def _pipeline_stage(self, name, fault):
        entry = self._changer.mounted.get("left")
        goals_before = self._loop_goals
        self._publish(
            f"pipeline stage entry name={name} check={self._pipeline_check} "
            f"mounted={entry} required={STAGE_TOOLS[name]}"
        )
        if name == "print":
            record = self._stage_print(entry, goals_before)
        elif name == "post_process":
            record = self._stage_post(entry, goals_before)
        elif name == "assemble":
            record = self._stage_assemble(entry, goals_before)
        elif name == "solder":
            record = self._stage_solder(entry, goals_before, fault)
        elif name == "functional_test":
            record = self._stage_functional(entry, goals_before, fault)
        else:
            raise RuntimeError(f"unknown pipeline stage {name}")
        self._publish(
            f"pipeline stage exit name={name} pass={'true' if record['ok'] else 'false'} "
            f"mounted={record['exit_mounted']} verified={'true' if record['tool_verified'] else 'false'} "
            f"reason={record.get('reason') or 'none'}"
        )
        return record

    def _run_pipeline(self, check, fault):
        """Checks U and V. One job, one report, one manifest, one MCAP bag."""
        report_dir = self._tool_dir(check.lower())
        self._pipeline_check = check
        self._component_aside = False
        progress = {
            "completed": [],
            "current": None,
            "entry": None,
            "goals_before": 0,
        }
        started = None
        try:
            self._prepare_pipeline()
            self._loop_goals = 0
            self._count_loop_goals = True
            self._activate_arm("left")
            extra = (
                SEAT_TOPIC,
                TEMP_TOPIC,
                FUNCTIONAL_TRIGGER_TOPIC,
                FUNCTIONAL_RESULT_TOPIC,
            )
            if check == "V":
                # The functional-test stage does not run. Those topics stay
                # subscribed and the result count must stay 0.
                self._start_loop_bag(
                    report_dir,
                    extra_topics=extra,
                    message_topics=V_BAG_MESSAGES,
                    expected_silent=(FUNCTIONAL_TRIGGER_TOPIC, FUNCTIONAL_RESULT_TOPIC),
                )
            else:
                self._start_loop_bag(
                    report_dir,
                    extra_topics=extra,
                    message_topics=PIPELINE_BAG_MESSAGES,
                )
            started = time.monotonic()

            def perform(name):
                progress["current"] = name
                progress["entry"] = self._changer.mounted.get("left")
                progress["goals_before"] = self._loop_goals
                stamp = time.monotonic()
                record = self._pipeline_stage(name, fault)
                record["wall_s"] = round(time.monotonic() - stamp, 3)
                progress["completed"].append(record)
                progress["current"] = None
                return record

            result = run_pipeline(perform, fault=fault)
            result["functional_test"] = self._functional_report
            result["events"] = self._changer.events()
            refusal = self._pipeline_refusal or {}
            mounted = {
                "left": self._changer.mounted.get("left"),
                "right": self._changer.mounted.get("right"),
            }
            document = build_pipeline_report(
                check,
                result,
                mounted,
                self._fixtures,
                self._loop_goals,
                refusal,
                self._dock_document(),
            )
            document["wall_s"] = round(time.monotonic() - started, 3)
            self._write_json(self._tool_report_path, document)
            manifest = build_pipeline_manifest(
                read_commit(REPO),
                "pass" if result["pass"] else "fail",
                self._loop_bag_dir,
                check,
                result,
                self._fixtures,
                self._dock_document(),
            )
            self._write_json(os.path.join(report_dir, "manifest.json"), manifest)
            self._stop_loop_bag()
            prefix = "U done" if check == "U" else "V halted"
            walls = " ".join(
                f"{item['name']}_s={item.get('wall_s')}" for item in result["stages"]
            )
            span = refusal.get("joint_span_rad")
            span_text = "na" if span is None else f"{float(span):.6f}"
            not_run = ",".join(result["not_run"]) or "none"
            self._publish(
                f"{prefix} pass={'true' if result['pass'] else 'false'} "
                f"status={result['status']} "
                f"failing_stage={result.get('failing_stage') or 'none'} "
                f"reason={result.get('reason') or 'none'} "
                f"stages={len(result['stages'])} not_run={not_run} "
                f"goals={self._loop_goals} refusal_goals={int(refusal.get('goals') or 0)} "
                f"joint_span_rad={span_text} pad_moved={'true' if refusal.get('pad_moved') else 'false'} "
                f"{walls} report={self._tool_report_path}"
            )
        except Exception as exc:
            traceback.print_exc()
            reason = f"{type(exc).__name__}: {exc}".replace("\n", " ")
            report_path = self._tool_report_path
            summary = None
            try:
                exit_mounted = None
                right = None
                if self._changer is not None:
                    exit_mounted = self._changer.mounted.get("left")
                    right = self._changer.mounted.get("right")
                stage_goals = 0
                if progress["current"] is not None:
                    stage_goals = int(self._loop_goals) - int(progress["goals_before"])
                dock = self._dock_document() if self._bays else None
                _job, document, manifest, summary = pipeline_error_record(
                    check,
                    progress["completed"],
                    progress["current"],
                    reason,
                    {"left": exit_mounted, "right": right},
                    self._fixtures,
                    dock,
                    self._loop_goals,
                    entry_mounted=progress["entry"],
                    exit_mounted=exit_mounted,
                    stage_goals=stage_goals,
                    commit=read_commit(REPO),
                    bag=getattr(self, "_loop_bag_dir", None),
                )
                if started is not None:
                    document["wall_s"] = round(time.monotonic() - started, 3)
                if report_path and not os.path.isfile(report_path):
                    self._write_json(report_path, document)
                manifest_path = os.path.join(report_dir, "manifest.json")
                if not os.path.isfile(manifest_path):
                    self._write_json(manifest_path, manifest)
            except Exception:
                traceback.print_exc()
                failing = progress["current"] or "none"
                summary = (
                    f"{'U done' if check == 'U' else 'V halted'} "
                    f"pass=false status=error failing_stage={failing} "
                    f"reason={type(exc).__name__} stages={len(progress['completed'])} "
                    f"not_run=none goals={self._loop_goals} refusal_goals=0 "
                    f"joint_span_rad=na pad_moved=false"
                )
            self._stop_loop_bag()
            self._publish(f"{summary} report={report_path}")
            self._publish(f"pipeline error {type(exc).__name__}: {exc}")
        finally:
            self._count_loop_goals = False
            self._stop_loop_bag()

    def run(self):
        self._wait_ready()
        self._publish("ready")
        if os.environ.get("COOPFAB_LOOP_ONLY") == "1":
            self._run_cad_loop(os.environ.get("COOPFAB_LOOP_MODE", "i"))
            return
        self._wait_command("start_g", 240.0)
        self._trace("left", fault_watch=None)
        self._ensure_outside("left")
        self._trace("right", fault_watch=None)
        if not self._trace_errors:
            raise RuntimeError("toolpath produced no tracking samples")
        peak = max(self._trace_errors)
        rms = math.sqrt(sum(value * value for value in self._trace_errors) / len(self._trace_errors))
        self._publish(f"G done peak_m={peak:.6f} rms_m={rms:.6f} samples={len(self._trace_errors)}")
        self._wait_command("start_h", 240.0)
        self._ensure_outside(H_FAULT_WATCH)
        self._trace(H_MOVING, fault_watch=H_FAULT_WATCH)
        self._publish("idle")
        handled = None
        while rclpy.ok():
            self._spin_once()
            command = self._command
            if not command or command == handled:
                continue
            handled = command
            if command in ("start_i", "start_j", "start_k"):
                self._run_cad_loop(command[-1])
            elif command == "start_n":
                self._run_intrusion()
            elif command == "start_l":
                self._run_coop("l")
            elif command == "start_m":
                self._run_coop("m")
            elif command == "start_q":
                self._run_overhang_refuse()
            elif command == "start_o":
                self._run_overhang("o")
            elif command == "start_p":
                self._run_overhang("p")
            elif command == "start_tool_setup":
                self._run_tool_setup()
            elif command == "start_s":
                self._run_tool_refuse()
            elif command == "start_r":
                self._run_tool_swap()
            elif command == "start_t":
                self._run_tool_fault()
            elif command == "start_t_follow":
                self._run_tool_fault_follow()
            elif command == "start_u":
                self._run_pipeline("U", fault=None)
            elif command == "start_v":
                self._run_pipeline("V", fault=FAULT_SOLDER_TEMP)


def main(args=None):
    rclpy.init(args=args)
    node = FakePrintHead()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    except Exception:
        traceback.print_exc()
        raise
    finally:
        node._executor.remove_node(node)
        node._executor.remove_node(node._ctrl_node)
        node._ctrl_node.destroy_node()
        node.destroy_node()
        node._executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()

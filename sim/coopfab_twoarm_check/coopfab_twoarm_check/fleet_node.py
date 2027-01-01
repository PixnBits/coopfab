# SPDX-License-Identifier: Apache-2.0
"""Two-base fleet coordinator. Open-RMF allocates and negotiates.

Each base has its own gate. That gate is the only publisher on that
base's wheel command. RMF callbacks are queued and a per-base state
machine runs them. The machine sends each granted leg to Nav2 once.

A simulated separation gate can stop a base that would break the
clearance budgets. If it fires during a check, that check fails.
Heartbeat loss is the dropout signal. The fail-safe latch is not.
"""

import json
import math
import os
import shutil
import signal
import subprocess
import threading
import time
import uuid
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_task_msgs.msg import ApiRequest, ApiResponse
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from coopfab_twoarm_check.bag_wait import (
    count_closed_topics,
    recorder_command,
    require_recorded_messages,
    wait_for_messages,
    wait_for_subscriptions,
)
from coopfab_twoarm_check.cm_client import require_patched_rmw
from coopfab_twoarm_check.fleet_budget import (
    AA2_FAIL_S,
    ARM_CLEARANCE_M,
    BASE_SEPARATION_M,
    CHECK_LIMIT_S,
    HEARTBEAT_PERIOD_S,
    REASSIGN_S,
    budget_block,
)
from coopfab_twoarm_check.fleet_geom import (
    FLEET_NAME,
    MAP_NAME,
    arm_joint_names,
    center_distance,
    chassis_center,
    chassis_overlap,
    point_in_rect,
    DISPATCH_STATION_IDS,
    align_twist,
    pose_in_print_window,
    print_align_pose,
    write_leg_map,
)
from coopfab_twoarm_check.fleet_geom import (
    _point_box_distance,
    aa1_closed_lane_indices,
    build_fleet_layout,
)
from coopfab_twoarm_check.fleet_logic import (
    RMF_PROCESSES,
    Ledger,
    aa2_deadline,
    detection_within_bound,
    heartbeat_lost,
    accept_fleet_command,
    lifecycle_poll_stale,
    localization_decision,
    missing_fleet_readiness,
    navigation_failure_counts,
    dropout_task_ids,
    obstacle_closure,
    print_job_settled,
    reassignment_received,
    retreat_for_block,
    task_ids_to_cancel,
    printing_motion_decision,
)
from coopfab_twoarm_check.fleet_tasks import (
    cancel_task,
    direct_goto,
    dispatch_station,
    station_id_from_action,
)
from coopfab_twoarm_check.floor_geom import (
    MOUNT_XYZ,
    PRINT_SEED,
    PRINT_SPEED_M_S,
    SETTLE_HOLD_S,
    SETTLE_SPEED_M_S,
    SETTLE_YAW_RAD_S,
    STILL_XY_M,
    STILL_YAW_RAD,
    arm_to_world,
    coverage_fraction,
    dist3,
    fk_nozzle,
    marker_reading,
    planar_error,
    quat_of_yaw,
    sample_segment,
    seam_offset,
    tracking_error,
    walk_line,
    world_to_arm,
    wrap_pi,
    yaw_of_quat,
)
from coopfab_twoarm_check.floor_ready import NAV_LIFECYCLE_NODES, tf_stamp_is_current
from coopfab_twoarm_check.loop import read_commit

STATUS_TOPIC = "/coopfab/fleet_status"
COMMAND_TOPIC = "/coopfab/fleet_command"
INJECT_TOPIC = "/coopfab/fleet_inject"
TASK_REQUESTS = "/task_api_requests"
TASK_RESPONSES = "/task_api_responses"

STATUS_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=50,
)
TASK_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
JOINT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
)
CORRIDOR_NAMES = ("corr_west", "corr_mid", "corr_east", "aa2")
NAV_ACK_S = 5.0
NAV_RESULT_S = 120.0


def _repo():
    return os.environ.get("COOPFAB_ROOT", "/ws/src/coopfab")


def _duration_msg(seconds):
    total = max(0.0, float(seconds))
    sec = int(math.floor(total))
    nanosec = int(round((total - sec) * 1e9))
    if nanosec >= 1000000000:
        sec += 1
        nanosec -= 1000000000
    from builtin_interfaces.msg import Duration

    message = Duration()
    message.sec = sec
    message.nanosec = nanosec
    return message


def _xy_of(value):
    flat = np.array(value, dtype=float).reshape(-1)
    return float(flat[0]), float(flat[1])


class _Slot:
    def __init__(self, name):
        self.name = name
        self.namespace = name
        self.joints = arm_joint_names(f"{name}_left_")
        self.phase = "idle"
        self.inbox = []
        self.gz = None
        self.odom = None
        self.odom_speed = None
        self.pos = {}
        self.vel = {}
        self.nav_twist = None
        self.nav_mono = 0.0
        self.failsafe = False
        self.failsafe_t = None
        self.failsafe_pose = None
        self.stopped_pose = None
        self.last_hb = None
        self.seen_hb = False
        self.robot = None
        self.registered = False
        self.execution = None
        self.task_id = None
        self.deposits = []
        self.station = None
        self.generation = 0
        self.arm_goals = 0
        self.arm_stage = None
        self.arm_send = None
        self.arm_result = None
        self.arm_handle = None
        self.arm_deadline = None
        self.nav_send = None
        self.nav_result = None
        self.nav_handle = None
        self.nav_deadline = None
        self.nav_pose = None
        self.nav_name = None
        self.nav_check = None
        self.nav_sends = 0
        self.load_future = None
        self.map_wait = None
        self.quiet_since = None
        self.settle_started = None
        self.align_started = None
        self.pose0 = None
        self.peak_xy = 0.0
        self.peak_yaw = 0.0
        self.violations = 0
        self.deposit_last = None
        self.completed_ids = []
        self.announced_nav = False
        self.hold_gate = False
        self.joint_hist = deque(maxlen=8000)
        self.nav_cancel_reason = None
        self.pending_nav = None
        self.pending_action = None
        self.life_pending = {}
        self.life_sent = {}
        self.life_active = {item: False for item in NAV_LIFECYCLE_NODES}
        self.map_yaml = f"/tmp/coopfab_fleet_{name}_lane.yaml"
        self.map_pgm = f"/tmp/coopfab_fleet_{name}_lane.pgm"
        self.record = None
        self.state_mono = 0.0


class FleetCoordinator(Node):
    def __init__(self):
        super().__init__("fleet_coordinator")
        self._layout = build_fleet_layout()
        self._wp = {item["name"]: item for item in self._layout["waypoints"]}
        self._stations = {item["id"]: item for item in self._layout["stations"]}
        self._stations["aa2"] = self._layout["aa2"]
        self._lock = threading.Lock()
        self._slots = {name: _Slot(name) for name in ("base_a", "base_b")}
        self._ledger = Ledger([item["id"] for item in self._layout["stations"]])
        self._mode = "boot"
        self._ready = False
        self._ready_t0 = None
        self._commands = []
        self._adapter = None
        self._fleet = None
        self._fleet_handle = None
        self._sim_time_set = False
        self._clock_seen = False
        self._rmw = []
        self._rmw_error = None
        self._evidence = []
        self._adapter_events = []
        self._direct = []
        self._traffic = []
        self._nav_log = []
        self._detected = {}
        self._fail_reason = None
        self._check = None
        self._check_t0 = None
        self._both_active = 0.0
        self._both_printing = 0.0
        self._prev_sim = None
        self._min_base = None
        self._min_nozzle = None
        self._min_arm = None
        self._collisions = 0
        self._zone_violations = 0
        self._fallback_stops = 0
        self._collision_latched = False
        self._zone_latched = {}
        self._sep_latched = False
        self._closed_lanes = []
        self._aa = {}
        self._ab = {}
        self._recommission = None
        self._stale = []
        self._responses = {}
        self._pending_api = {}
        self._bag = None
        self._bag_log = None
        self._bag_counts = None

        self._status = self.create_publisher(String, STATUS_TOPIC, STATUS_QOS)
        self._api_pub = self.create_publisher(ApiRequest, TASK_REQUESTS, TASK_QOS)
        self.create_subscription(String, COMMAND_TOPIC, self._on_command, STATUS_QOS)
        self.create_subscription(String, INJECT_TOPIC, self._on_inject, STATUS_QOS)
        self.create_subscription(ApiResponse, TASK_RESPONSES, self._on_api, TASK_QOS)
        from rosgraph_msgs.msg import Clock

        # ros_gz_bridge publishes /clock best-effort. A reliable subscription never matches.
        clock_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
        self._tf = TransformBroadcaster(self)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)
        for slot in self._slots.values():
            self._wire(slot)
        self._subscribe_model_pose()
        self.create_timer(0.05, self._on_gate)
        self.create_timer(HEARTBEAT_PERIOD_S, self._on_heartbeat)
        self.create_timer(0.5, self._on_state)

    def _wire(self, slot):
        ns = slot.namespace
        slot.cmd_pub = self.create_publisher(TwistStamped, f"/{ns}/mobile_base_controller/cmd_vel", 10)
        slot.hb_pub = self.create_publisher(Bool, f"/{ns}/coopfab/heartbeat", 10)
        self.create_subscription(Bool, f"/{ns}/coopfab/heartbeat", lambda msg, s=slot: self._on_hb(s, msg), 10)
        self.create_subscription(String, f"/{ns}/coopfab/failsafe", lambda msg, s=slot: self._on_failsafe(s, msg), 10)
        self.create_subscription(Twist, f"/{ns}/cmd_vel_nav", lambda msg, s=slot: self._on_nav_twist(s, msg), 10)
        self.create_subscription(JointState, f"/{ns}/joint_states", lambda msg, s=slot: self._on_joints(s, msg), JOINT_QOS)
        self.create_subscription(Odometry, f"/{ns}/mobile_base_controller/odom", lambda msg, s=slot: self._on_odom(s, msg), 10)
        slot.nav_client = ActionClient(self, NavigateToPose, f"/{ns}/navigate_to_pose")
        slot.arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            f"/{ns}/left_joint_trajectory_controller/follow_joint_trajectory",
        )
        slot.load_client = self.create_client(LoadMap, f"/{ns}/map_server/load_map")
        slot.life_clients = {
            name: self.create_client(GetState, f"/{ns}/{name}/get_state") for name in NAV_LIFECYCLE_NODES
        }

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                self._ensure_adapter()
                self._tick()
            except Exception as exc:
                self.get_logger().error(f"fleet tick failed: {exc}")
                if self._check and self._fail_reason is None:
                    self._fail_reason = "internal"
                    self._finish(False, "internal")

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _publish(self, text):
        message = String()
        message.data = text
        self._status.publish(message)
        self._note_bag(STATUS_TOPIC)
        self.get_logger().info(text)

    def _on_command(self, msg):
        text = msg.data.strip()
        if accept_fleet_command(self._mode, self._commands, text):
            self._commands.append(text)

    def _on_clock(self, _msg):
        self._clock_seen = True
        self._note_bag("/clock")

    def _on_api(self, msg):
        self._note_bag(TASK_RESPONSES)
        try:
            payload = json.loads(msg.json_msg) if msg.json_msg else {}
        except ValueError:
            payload = {"raw": msg.json_msg}
        self._responses[msg.request_id] = payload
        task_id = _task_id(payload)
        pending = self._pending_api.get(msg.request_id)
        if task_id and pending:
            pending["task_id"] = task_id
            station = self._ledger.stations.get(pending.get("station"))
            if station and station["task_id"] in (None, pending.get("request_id")):
                station["task_id"] = task_id
        if pending and reassignment_received(None, None, (), pending.get("kind")) and not self._ab.get("received_t"):
            self._ab["received_t"] = self._now()
        self._evidence.append({"kind": "task_response", "request_id": msg.request_id, "task_id": task_id})

    def _on_hb(self, slot, _msg):
        slot.last_hb = self._now()
        slot.seen_hb = True

    def _on_failsafe(self, slot, msg):
        command = msg.data.strip().lower()
        if command == "stop":
            slot.failsafe = True
            slot.failsafe_t = self._now()
            slot.failsafe_pose = slot.gz
            self._cancel_motion(slot, "failsafe")
            self._adapter_events.append({"kind": "failsafe_stop", "robot": slot.name, "t": slot.failsafe_t})
        elif command == "clear":
            slot.failsafe = False
            self._adapter_events.append({"kind": "failsafe_clear", "robot": slot.name, "t": self._now()})

    def _on_nav_twist(self, slot, msg):
        slot.nav_twist = msg
        slot.nav_mono = time.monotonic()

    def _on_joints(self, slot, msg):
        self._note_bag(f"/{slot.namespace}/joint_states")
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        for index, name in enumerate(msg.name):
            if index < len(msg.position):
                slot.pos[name] = float(msg.position[index])
            if index < len(msg.velocity):
                slot.vel[name] = float(msg.velocity[index])
        if all(name in slot.pos for name in slot.joints):
            slot.joint_hist.append((stamp, {name: slot.pos[name] for name in slot.joints}))

    def _on_odom(self, slot, msg):
        self._note_bag(f"/{slot.namespace}/mobile_base_controller/odom")
        pose = msg.pose.pose
        quat = pose.orientation
        slot.odom = (
            float(pose.position.x),
            float(pose.position.y),
            yaw_of_quat(quat.x, quat.y, quat.z, quat.w),
        )
        twist = msg.twist.twist
        slot.odom_speed = (abs(float(twist.linear.x)), abs(float(twist.angular.z)))

    def _subscribe_model_pose(self):
        try:
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GzNode
        except ImportError as exc:
            self.get_logger().error(f"gz python bindings missing: {exc}")
            return
        self._gz_node = GzNode()
        for topic in ("/world/floor/pose/info", "/world/floor/dynamic_pose/info"):
            self._gz_node.subscribe(Pose_V, topic, self._on_model_pose)

    def _on_model_pose(self, msg):
        for pose in msg.pose:
            slot = self._slots.get(pose.name)
            if slot is None:
                continue
            quat = pose.orientation
            slot.gz = (
                float(pose.position.x),
                float(pose.position.y),
                yaw_of_quat(quat.x, quat.y, quat.z, quat.w),
                float(pose.position.z),
            )

    def _on_gate(self):
        for slot in self._slots.values():
            message = TwistStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = f"{slot.namespace}/base_link"
            fresh = slot.nav_twist is not None and (time.monotonic() - slot.nav_mono) < 0.4
            moving = slot.phase == "navigating" and fresh and not slot.failsafe and not slot.hold_gate
            aligning = (
                slot.arm_stage == "align"
                and slot.station is not None
                and slot.gz is not None
                and not slot.failsafe
                and not slot.hold_gate
            )
            if aligning:
                forward, yaw_rate = self._align_command(slot)
                message.twist.linear.x = forward
                message.twist.angular.z = yaw_rate
            elif moving:
                message.twist = slot.nav_twist
            slot.cmd_pub.publish(message)
            self._note_bag(f"/{slot.namespace}/mobile_base_controller/cmd_vel")

    def _on_heartbeat(self):
        for slot in self._slots.values():
            if slot.failsafe:
                continue
            message = Bool()
            message.data = True
            slot.hb_pub.publish(message)

    def _on_state(self):
        if self._fleet is None:
            return
        for slot in self._slots.values():
            if slot.robot is None or slot.gz is None:
                continue
            pose = np.array([slot.gz[0], slot.gz[1], slot.gz[2]], dtype=np.float64).reshape((3, 1))
            try:
                import rmf_adapter.easy_full_control as easy

                state = easy.RobotState(MAP_NAME, pose, 1.0)
                activity = None
                if slot.execution is not None:
                    try:
                        activity = slot.execution.identifier
                    except Exception:
                        activity = None
                try:
                    slot.robot.update(state, activity)
                except Exception:
                    slot.robot.update(state, None)
            except Exception as exc:
                self.get_logger().warn(f"state update {slot.name} failed: {exc}")

    def _publish_tf(self):
        for slot in self._slots.values():
            if slot.gz is None or slot.odom is None:
                continue
            yaw = wrap_pi(slot.gz[2] - slot.odom[2])
            cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
            rotated_x = cos_yaw * slot.odom[0] - sin_yaw * slot.odom[1]
            rotated_y = sin_yaw * slot.odom[0] + cos_yaw * slot.odom[1]
            message = TransformStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "map"
            message.child_frame_id = f"{slot.namespace}/odom"
            message.transform.translation.x = slot.gz[0] - rotated_x
            message.transform.translation.y = slot.gz[1] - rotated_y
            quat = quat_of_yaw(yaw)
            message.transform.rotation.x = quat[0]
            message.transform.rotation.y = quat[1]
            message.transform.rotation.z = quat[2]
            message.transform.rotation.w = quat[3]
            self._tf.sendTransform(message)

    def _link_current(self, parent, child):
        try:
            stamped = self._tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
        except Exception:
            return False
        stamp = stamped.header.stamp
        stamp_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        return tf_stamp_is_current(stamp_s, self._now())

    def _refresh_lifecycle(self):
        now = time.monotonic()
        for slot in self._slots.values():
            for name, client in slot.life_clients.items():
                pending = slot.life_pending.get(name)
                if pending is not None and pending.done():
                    slot.life_pending[name] = None
                    slot.life_sent[name] = None
                    if pending.exception() is None:
                        result = pending.result()
                        slot.life_active[name] = (
                            result is not None and int(result.current_state.id) == State.PRIMARY_STATE_ACTIVE
                        )
                elif pending is not None and lifecycle_poll_stale(slot.life_sent.get(name), now):
                    # The service logged that the client will not receive this
                    # reply. Drop it and poll again. This does not resend a Nav2 goal.
                    slot.life_pending[name] = None
                    slot.life_sent[name] = None
                if slot.life_pending.get(name) is None and client.service_is_ready():
                    slot.life_pending[name] = client.call_async(GetState.Request())
                    slot.life_sent[name] = now

    def _rmf_up(self):
        try:
            names = set(self.get_node_names())
        except Exception:
            names = set()
        return {
            "rmf_traffic_schedule": any("schedule" in name for name in names),
            "rmf_task_dispatcher": "rmf_dispatcher_node" in names or any("dispatcher" in name for name in names),
            "mutex_group_supervisor": any("mutex" in name for name in names),
            "fleet_adapter": self._fleet is not None,
        }

    def _readiness(self):
        if self._ready_t0 is None:
            self._ready_t0 = time.monotonic()
        if not self._rmw:
            try:
                self._rmw = require_patched_rmw("fleet")
                self._rmw_error = None
            except Exception as exc:
                self._rmw_error = str(exc)
        bases = []
        for slot in self._slots.values():
            active = {name for name, ready in slot.life_active.items() if ready}
            bases.append(
                {
                    "name": slot.name,
                    "map_odom": self._link_current("map", f"{slot.namespace}/odom"),
                    "odom_base": self._link_current(f"{slot.namespace}/odom", f"{slot.namespace}/base_link"),
                    "active": active,
                    "localization": slot.gz is not None,
                    "heartbeat": slot.seen_hb and not heartbeat_lost(slot.last_hb, self._now()),
                    "registered": slot.registered,
                }
            )
        text, timed_out = missing_fleet_readiness(
            bases,
            self._rmf_up(),
            now_s=time.monotonic(),
            started_s=self._ready_t0,
            timeout_s=180.0,
        )
        if text is None and not self._rmw:
            text = f"fleet not ready: rmw_patch {self._rmw_error}"
            timed_out = (time.monotonic() - self._ready_t0) >= 180.0
        return text, timed_out

    def _ensure_adapter(self):
        if self._fleet is not None:
            if self._clock_seen and not self._sim_time_set and self._adapter is not None:
                self._adapter.node.use_sim_time()
                self._sim_time_set = True
            return
        if not self._clock_seen:
            return
        import datetime

        import rmf_adapter
        import rmf_adapter.easy_full_control as easy

        if not getattr(self, "_rclcpp", False):
            rmf_adapter.init_rclcpp()
            self._rclcpp = True
        if self._adapter is None:
            self._adapter = rmf_adapter.Adapter.make("fleet_adapter", wait_time=datetime.timedelta(seconds=1))
            if self._adapter is None:
                return
            self._adapter.node.use_sim_time()
            self._sim_time_set = True
            self._adapter.start()
        graph = "/tmp/coopfab_fleet_graph.yaml"
        fleet = "/tmp/coopfab_fleet.yaml"
        with open(graph, "w", encoding="utf-8") as handle:
            handle.write(self._layout["graph_yaml"])
        with open(fleet, "w", encoding="utf-8") as handle:
            handle.write(self._layout["fleet_yaml"])
        cfg = easy.FleetConfiguration.from_config_files(fleet, graph)
        cfg.retreat_to_charger_interval = datetime.timedelta(hours=24)
        cfg.server_uri = None
        self._fleet = self._adapter.add_easy_fleet(cfg)
        handle = self._fleet.more()
        self._fleet_handle = handle
        handle.consider_composed_requests(rmf_adapter.consider_all())
        handle.add_performable_action("coopfab_print", rmf_adapter.consider_all())
        handle.set_update_listener(self._on_fleet_update)
        for name, slot in self._slots.items():
            pose = self._layout["spawns"][name]
            position = np.array([pose[0], pose[1], pose[2]], dtype=np.float64).reshape((3, 1))
            state = easy.RobotState(MAP_NAME, position, 1.0)
            slot.robot = self._fleet.add_robot(
                name,
                state,
                cfg.get_known_robot_configuration(name),
                easy.RobotCallbacks(
                    lambda destination, execution, s=slot: self._cb_nav(s, destination, execution),
                    lambda activity, s=slot: self._cb_stop(s, activity),
                    lambda category, description, execution, s=slot: self._cb_action(s, category, description, execution),
                ),
            )
            slot.robot.update(state, None)
        self._register_after = time.monotonic() + 1.0

    def _on_fleet_update(self, payload):
        try:
            text = payload if isinstance(payload, str) else json.dumps(payload, default=str)
        except TypeError:
            text = str(payload)
        self._evidence.append({"kind": "fleet_update", "text": text[:400]})

    def _cb_nav(self, slot, destination, execution):
        name = str(getattr(destination, "name", "") or "")
        yaw = float(getattr(destination, "yaw", 0.0) or 0.0)
        try:
            x, y = _xy_of(destination.xy)
        except Exception:
            waypoint = self._wp.get(name)
            x = float(waypoint["x"]) if waypoint else 0.0
            y = float(waypoint["y"]) if waypoint else 0.0
        with self._lock:
            slot.inbox.append(("nav", {"name": name, "x": x, "y": y, "yaw": yaw}, execution))
        self._adapter_events.append({"kind": "navigate", "robot": slot.name, "waypoint": name, "t": self._now()})

    def _cb_stop(self, slot, _activity):
        with self._lock:
            slot.inbox.append(("stop", None, None))
        self._adapter_events.append({"kind": "stop", "robot": slot.name, "t": self._now()})

    def _cb_action(self, slot, category, description, execution):
        task_id = None
        more = slot.robot.more() if slot.robot is not None else None
        if more is not None:
            try:
                task_id = more.current_task_id()
            except Exception:
                task_id = None
        with self._lock:
            slot.inbox.append(("action", {"category": str(category), "description": description, "task_id": task_id}, execution))
        self._adapter_events.append({"kind": "action", "robot": slot.name, "category": str(category), "t": self._now()})

    def _tick(self):
        self._publish_tf()
        self._refresh_lifecycle()
        now = self._now()
        if self._prev_sim is not None:
            dt = now - self._prev_sim
            if 0.0 < dt < 1.0 and self._check:
                self._accumulate(dt, now)
        self._prev_sim = now
        self._watch_separation(now)
        self._mark_registered()
        self._watch_dropouts(now)
        self._drain()
        for slot in self._slots.values():
            self._advance(slot, now)
        if not self._ready:
            text, timed_out = self._readiness()
            if text is None:
                self._ready = True
                self._publish("fleet ready")
                self._mode = "idle"
            else:
                now_wall = time.monotonic()
                if now_wall - getattr(self, "_ready_log_t", 0.0) >= 5.0:
                    self._ready_log_t = now_wall
                    self.get_logger().warn(text)
                    self._publish(text)
                if timed_out:
                    self._publish(text)
                    self._fail_reason = text
                    self._mode = "failed"
            return
        if self._mode == "idle" and self._commands:
            command = self._commands.pop(0)
            self._begin(command)
        elif self._mode == "z":
            self._tick_print("Z", now)
        elif self._mode == "aa":
            self._tick_aa(now)
        elif self._mode == "recover":
            self._tick_recover(now)
        elif self._mode == "ab":
            self._tick_ab(now)

    def _mark_registered(self):
        if self._fleet is None:
            return
        if time.monotonic() < getattr(self, "_register_after", 0.0):
            return
        for slot in self._slots.values():
            if slot.robot is None or slot.registered:
                continue
            more = slot.robot.more()
            if more is not None:
                slot.registered = True

    def _accumulate(self, dt, now):
        alive = []
        printing = []
        for slot in self._slots.values():
            alive.append(slot.seen_hb and not slot.failsafe and not heartbeat_lost(slot.last_hb, now))
            printing.append(slot.phase == "act_print")
        if all(alive):
            self._both_active += dt
        if all(printing):
            self._both_printing += dt

    def _watch_separation(self, now):
        slots = list(self._slots.values())
        if slots[0].gz is None or slots[1].gz is None:
            return
        pose_a = slots[0].gz[:3]
        pose_b = slots[1].gz[:3]
        dist = center_distance(pose_a, pose_b)
        self._min_base = dist if self._min_base is None else min(self._min_base, dist)
        if chassis_overlap(pose_a, pose_b):
            if not self._collision_latched:
                self._collisions += 1
                self._collision_latched = True
        else:
            self._collision_latched = False
        for zone_name, rect in self._layout["zones"].items():
            inside = [
                slot.name
                for slot, pose in ((slots[0], pose_a), (slots[1], pose_b))
                if point_in_rect(chassis_center(pose), rect)
            ]
            if len(inside) > 1:
                if not self._zone_latched.get(zone_name):
                    self._zone_violations += 1
                    self._zone_latched[zone_name] = True
                    self._evidence.append({"kind": "zone", "zone": zone_name, "robots": inside, "t": now})
            else:
                self._zone_latched[zone_name] = False
        clearance = self._arm_clearance(slots[0], slots[1])
        if clearance is not None:
            self._min_arm = clearance if self._min_arm is None else min(self._min_arm, clearance)
            nozzle = self._nozzle_gap(slots[0], slots[1])
            if nozzle is not None:
                self._min_nozzle = nozzle if self._min_nozzle is None else min(self._min_nozzle, nozzle)
        too_close = dist < BASE_SEPARATION_M or (clearance is not None and clearance < ARM_CLEARANCE_M)
        navigating = any(slot.phase == "navigating" for slot in slots)
        if too_close and navigating:
            if not self._sep_latched:
                self._fallback_stops += 1
                self._sep_latched = True
                self._evidence.append({"kind": "fallback_stop", "distance_m": dist, "t": now})
            for slot in slots:
                if slot.phase == "navigating":
                    slot.hold_gate = True
        elif not too_close:
            self._sep_latched = False

    def _arm_clearance(self, left, right):
        values = []
        for slot, other in ((left, right), (right, left)):
            if slot.gz is None or other.gz is None:
                continue
            mount = arm_to_world(slot.gz[:3], MOUNT_XYZ, base_z=slot.gz[3])
            values.append(_point_box_distance(mount[:2], other.gz[:3]))
            joints = self._arm_tuple(slot)
            if joints is not None:
                tip = arm_to_world(slot.gz[:3], fk_nozzle(joints), base_z=slot.gz[3])
                values.append(_point_box_distance(tip[:2], other.gz[:3]))
        if not values:
            return None
        return min(values)

    def _nozzle_gap(self, left, right):
        points = []
        for slot in (left, right):
            joints = self._arm_tuple(slot)
            if joints is None or slot.gz is None:
                return None
            points.append(arm_to_world(slot.gz[:3], fk_nozzle(joints), base_z=slot.gz[3]))
        return dist3(points[0], points[1])

    def _arm_tuple(self, slot):
        if any(name not in slot.pos for name in slot.joints):
            return None
        return tuple(slot.pos[name] for name in slot.joints)

    def _watch_dropouts(self, now):
        for slot in self._slots.values():
            if slot.name in self._detected or not slot.seen_hb:
                continue
            if not heartbeat_lost(slot.last_hb, now):
                continue
            self._detected[slot.name] = now
            self._on_dropout(slot, now)

    def _on_dropout(self, slot, now):
        delay = None if slot.last_hb is None else now - slot.last_hb
        self._evidence.append(
            {
                "kind": "heartbeat_loss",
                "robot": slot.name,
                "t": now,
                "last_hb": slot.last_hb,
                "delay_s": delay,
                "within_bound": delay is not None and detection_within_bound(slot.last_hb, now),
            }
        )
        self._set_commission(slot, False)
        self._cancel_motion(slot, "dropout")
        closure = {"lanes": [], "waypoints": [], "lane_names": []}
        if slot.gz is not None:
            closure = obstacle_closure(self._layout, slot.gz)
        if self._mode == "ab":
            # Cancel the underway task before lanes close. A lane closure
            # replans whatever task is still active and takes the mutex again.
            self._ab["closure"] = closure
            self._ab["blocked_waypoints"] = list(closure["waypoints"])
            self._ab["blocked_lane_names"] = list(closure["lane_names"])
            self._ab["retreats"] = {}
            self._ab["retreat_rewritten"] = False
            if slot.gz is not None:
                self._ab["pose"] = [float(slot.gz[0]), float(slot.gz[1]), float(slot.gz[2])]
            self._cancel_dropped_tasks(slot)
            self._cancel_blocked_retreats(slot, closure)
        self._close_obstacle_lanes(slot, closure)
        if self._mode == "aa":
            self._aa["blocked_robot"] = slot.name
            self._aa["detected_t"] = now
            return
        if self._mode == "ab":
            self._begin_reassign(slot, now)
            return
        if self._check:
            self._fail_reason = self._fail_reason or f"heartbeat_loss {slot.name}"

    def _set_commission(self, slot, accept):
        if slot.robot is None:
            return False
        more = slot.robot.more()
        if more is None:
            return False
        commission = more.commission()
        commission.accept_dispatched_tasks = bool(accept)
        commission.accept_direct_tasks = bool(accept)
        commission.perform_idle_behavior = bool(accept)
        more.set_commission(commission)
        self._evidence.append(
            {"kind": "set_commission", "robot": slot.name, "accept": bool(accept), "api": "RobotUpdateHandle.set_commission"}
        )
        return True

    def _close_obstacle_lanes(self, slot, closure):
        if self._fleet_handle is None:
            return
        indices = []
        for index in closure.get("lanes") or []:
            index = int(index)
            if index in self._closed_lanes or index in indices:
                continue
            indices.append(index)
        if not indices:
            return
        self._fleet_handle.close_lanes(indices)
        self._closed_lanes.extend(indices)
        self._evidence.append(
            {
                "kind": "close_lanes",
                "robot": slot.name,
                "lanes": indices,
                "waypoints": list(closure.get("waypoints") or []),
                "reason": "stopped_robot",
            }
        )

    def _begin_reassign(self, slot, now):
        survivor = self._other(slot).name
        active = None
        if slot.nav_name in self._ledger.stations and self._ledger.stations[slot.nav_name]["status"] != "completed":
            active = slot.nav_name
        if slot.station is not None and self._ledger.stations.get(slot.station["id"], {}).get("status") != "completed":
            active = slot.station["id"]
        owned = [
            sid
            for sid, station in self._ledger.stations.items()
            if station["owner"] == slot.name and station["status"] != "completed"
        ]
        if active and active not in owned:
            owned.append(active)
        cancelled = list(self._ab.get("cancelled_ids") or [])
        api = "reassign_dispatched_tasks"
        if cancelled and active:
            api = "cancel_task_request+cancel_task+dispatch_task_request"
        closure = self._ab.get("closure") or {"lanes": [], "waypoints": []}
        blocked = set(closure.get("waypoints") or [])
        targets = []
        if active:
            targets.append(active)
        for sid, station in self._ledger.stations.items():
            if sid in targets or station["status"] in ("completed", "printing"):
                continue
            layout_station = self._stations.get(sid)
            if layout_station is None or layout_station["retreat"] not in blocked:
                continue
            targets.append(sid)
        if self._fleet_handle is not None:
            try:
                self._fleet_handle.reassign_dispatched_tasks()
            except Exception as exc:
                self.get_logger().warn(f"reassign_dispatched_tasks failed: {exc}")
        self._ab.setdefault("events", []).append(
            {"robot": slot.name, "t": now, "owned": owned, "api": api, "cancelled": cancelled}
        )
        # The underway station does not move with reassign. One replacement.
        # A queued station whose retreat hold is occupied is replaced too, so
        # the survivor is not sent to that hold. Other queued stations stay
        # with reassign_dispatched_tasks.
        retreats = {}
        for sid in targets:
            station = self._stations[sid]
            chosen = retreat_for_block(self._layout, station, closure)
            body = station if chosen == station["retreat"] else dict(station, retreat=chosen)
            if chosen != station["retreat"]:
                self._ab["retreat_rewritten"] = True
            retreats[sid] = chosen
            request_id = self._send_api(dispatch_station(body, FLEET_NAME), station=sid, kind="reassign")
            old = self._ledger.stations[sid]
            if cancelled and sid == active:
                old["task_id"] = cancelled[0]
            old_generation = old["generation"]
            old_task = old["task_id"]
            self._ledger.reassign(sid, survivor, request_id, api)
            self._publish(
                "AB reassigned "
                f"station={sid} old_owner={slot.name} old_generation={old_generation} "
                f"new_owner={survivor} old_task={old_task or '-'} new_task={request_id} "
                f"retreat={chosen} api={api}"
            )
        self._ab["retreats"] = retreats
        self._ab["detected_t"] = now
        self._ab["robot"] = slot.name
        self._ab["survivor"] = survivor
        self._ab["delay_s"] = None if slot.last_hb is None else now - slot.last_hb

    def _cancel_dropped_tasks(self, slot):
        live = ""
        more = slot.robot.more() if slot.robot is not None else None
        if more is not None:
            try:
                live = more.current_task_id() or ""
            except Exception:
                live = ""
        ids = dropout_task_ids(slot.task_id, live)
        for task_id in ids:
            self._cancel_rmf(slot, task_id)
        self._ab["cancelled_ids"] = ids
        self.get_logger().info(f"AB cancel tasks {ids}")

    def _cancel_blocked_retreats(self, slot, closure):
        """Cancel queued tasks whose retreat hold is the stopped chassis.

        The underway task is already cancelled. A queued compose task still
        names that hold, and reassign would hand the survivor the same goal.
        """
        blocked = set(closure.get("waypoints") or [])
        if not blocked:
            return
        cancelled = list(self._ab.get("cancelled_ids") or [])
        for sid, station in self._ledger.stations.items():
            if station["status"] in ("completed", "printing"):
                continue
            layout_station = self._stations.get(sid)
            if layout_station is None or layout_station["retreat"] not in blocked:
                continue
            task_id = str(station.get("task_id") or "")
            if not task_id or task_id in cancelled:
                continue
            owner = self._slots.get(station.get("owner")) or slot
            self._cancel_rmf(owner, task_id)
            cancelled.append(task_id)
        self._ab["cancelled_ids"] = cancelled

    def _cancel_rmf(self, slot, task_id):
        if not task_id:
            return
        # The dispatcher request is what released tasks at the end of AA.
        # The adapter cancel alone returned before that request was sent.
        self._send_api(cancel_task(str(task_id)), kind="cancel")
        more = slot.robot.more() if slot.robot is not None else None
        if more is None:
            return
        try:
            more.cancel_task(str(task_id), ["coopfab_dropout"], lambda _desc: None)
            self._evidence.append({"kind": "cancel_task", "robot": slot.name, "task_id": str(task_id)})
        except Exception as exc:
            self.get_logger().warn(f"cancel_task failed: {exc}")

    def _send_api(self, body, station=None, kind="dispatch"):
        request_id = f"coopfab-{kind}-{uuid.uuid4().hex[:12]}"
        message = ApiRequest()
        message.json_msg = json.dumps(body)
        message.request_id = request_id
        self._api_pub.publish(message)
        self._note_bag(TASK_REQUESTS)
        self._pending_api[request_id] = {
            "station": station,
            "request_id": request_id,
            "kind": kind,
            "task_id": None,
            "mode": self._mode,
        }
        label = body.get("request", {}).get("description", {}).get("category")
        if body.get("type") == "robot_task_request":
            phase = body["request"]["description"]["phases"][0]["activity"]["description"]
            self._direct.append(
                {
                    "label": label,
                    "robot": body.get("robot"),
                    "waypoint": phase.get("waypoint"),
                    "request_id": request_id,
                }
            )
        return request_id

    def _drain(self):
        for slot in self._slots.values():
            with self._lock:
                items = list(slot.inbox)
                slot.inbox.clear()
            for kind, payload, execution in items:
                if slot.failsafe and kind in ("nav", "action"):
                    self._adapter_events.append({"kind": "ignored", "robot": slot.name, "command": kind})
                    continue
                if kind == "stop":
                    self._traffic.append({"robot": slot.name, "t": self._now(), "reason": "rmf_stop"})
                    self._cancel_motion(slot, "rmf_stop")
                    continue
                if self._mode == "aa" and self._aa.get("step") == "clear" and kind in ("nav", "action"):
                    continue
                if self._fail_reason == "navigation":
                    continue
                if kind == "nav":
                    if slot.phase == "idle" and slot.pending_nav is None:
                        self._begin_nav(slot, payload, execution)
                    else:
                        slot.pending_nav = (payload, execution)
                elif kind == "action":
                    if slot.phase == "idle" and slot.pending_action is None:
                        self._begin_action(slot, payload, execution)
                    else:
                        slot.pending_action = (payload, execution)

    def _begin_nav(self, slot, payload, execution):
        blocked = set((self._ab.get("closure") or {}).get("waypoints") or [])
        waypoint = self._wp.get(payload["name"])
        if (
            self._mode == "ab"
            and payload["name"] in blocked
            and waypoint is not None
            and waypoint.get("holding")
        ):
            # An older compose task can still name the occupied hold. Do not
            # hand that goal to Nav2. Finishing the phase lets the task end
            # from the robot's real pose.
            self.get_logger().info(f"{slot.name} skip blocked hold {payload['name']}")
            self._evidence.append(
                {"kind": "skip_blocked_hold", "robot": slot.name, "waypoint": payload["name"]}
            )
            slot.execution = execution
            slot.nav_name = payload["name"]
            slot.phase = "idle"
            self._finish_execution(slot)
            return
        slot.execution = execution
        slot.nav_name = payload["name"]
        slot.nav_check = self._check
        slot.nav_pose = (payload["x"], payload["y"], payload["yaw"])
        waypoint = self._wp.get(payload["name"])
        if waypoint is not None:
            slot.nav_pose = (waypoint["x"], waypoint["y"], payload["yaw"])
        slot.nav_sends = 0
        slot.nav_cancel_reason = None
        slot.hold_gate = False
        if slot.nav_name in self._ledger.stations:
            station = self._ledger.stations[slot.nav_name]
            if station["status"] in ("pending", "reassigned") and station["owner"] in (None, slot.name):
                self._ledger.assign(slot.nav_name, slot.name, str(slot.task_id or slot.nav_name))
            if (
                self._mode == "ab"
                and len(slot.completed_ids) >= 1
                and station["status"] != "completed"
                and not slot.announced_nav
            ):
                slot.announced_nav = True
                self._publish(
                    f"AB navigating robot={slot.name} station={slot.nav_name} completed={len(slot.completed_ids)}"
                )
        self.get_logger().info(
            f"{slot.name} nav {slot.nav_name} yaw={float(slot.nav_pose[2]):.3f}"
        )
        if slot.gz is not None:
            write_leg_map(slot.map_yaml, slot.map_pgm, slot.gz[:2], slot.nav_pose[:2])
        slot.phase = "map_load"
        slot.map_wait = time.monotonic() + 2.0
        slot.load_future = None
        if slot.load_client.service_is_ready():
            request = LoadMap.Request()
            request.map_url = slot.map_yaml
            slot.load_future = slot.load_client.call_async(request)

    def _begin_action(self, slot, payload, execution):
        station_id = station_id_from_action(payload.get("description"))
        station = self._stations.get(station_id)
        if station is None:
            self.get_logger().error(f"unknown print station {station_id}")
            return
        existing = self._ledger.stations.get(station_id)
        if existing is not None and existing["status"] == "completed":
            self._adapter_events.append({"kind": "reject_reprint", "robot": slot.name, "station": station_id})
            slot.execution = execution
            self._finish_execution(slot)
            return
        if self._mode == "aa" and station_id == "aa2":
            slot.arm_goals += 0
            self._aa["arm_started"] = True
            return
        slot.execution = execution
        slot.station = station
        slot.task_id = payload.get("task_id") or slot.task_id
        slot.deposits = []
        slot.violations = 0
        slot.peak_xy = 0.0
        slot.peak_yaw = 0.0
        slot.pose0 = slot.gz[:3] if slot.gz is not None else None
        slot.quiet_since = None
        slot.settle_started = self._now()
        slot.arm_stage = "settle"
        slot.phase = "act_print_seq"
        slot.record = {
            "id": station_id,
            "owner": slot.name,
            "task_id": slot.task_id,
            "nav_pass": True,
        }
        if station_id in self._ledger.stations:
            current = self._ledger.stations[station_id]
            if current["owner"] in (None, slot.name) and current["status"] in ("pending", "assigned", "reassigned"):
                if current["status"] == "pending":
                    self._ledger.assign(station_id, slot.name, str(slot.task_id or station_id))
            slot.generation = self._ledger.stations[station_id]["generation"]
            self._ledger.mark_printing(station_id, slot.name, slot.generation)

    def _advance(self, slot, now):
        if slot.phase == "idle":
            if slot.pending_nav is not None:
                payload, execution = slot.pending_nav
                slot.pending_nav = None
                self._begin_nav(slot, payload, execution)
                return
            if slot.pending_action is not None:
                payload, execution = slot.pending_action
                slot.pending_action = None
                self._begin_action(slot, payload, execution)
            return
        if slot.phase == "map_load":
            loaded = slot.load_future is None or slot.load_future.done() or time.monotonic() >= (slot.map_wait or 0)
            if loaded:
                self._send_nav(slot)
            return
        if slot.phase == "navigating":
            self._advance_nav(slot)
            return
        if slot.phase in ("act_print_seq", "act_print"):
            self._advance_print(slot, now)

    def _send_nav(self, slot):
        if slot.nav_sends != 0:
            return
        slot.nav_sends = 1
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        # A non-zero stamp is reused on every replan. Once it leaves the TF
        # buffer the planner aborts. Zero means the latest transform.
        goal.pose.header.stamp.sec = 0
        goal.pose.header.stamp.nanosec = 0
        goal.pose.pose.position.x = float(slot.nav_pose[0])
        goal.pose.pose.position.y = float(slot.nav_pose[1])
        quat = quat_of_yaw(float(slot.nav_pose[2]))
        goal.pose.pose.orientation.x = quat[0]
        goal.pose.pose.orientation.y = quat[1]
        goal.pose.pose.orientation.z = quat[2]
        goal.pose.pose.orientation.w = quat[3]
        slot.phase = "navigating"
        slot.nav_deadline = time.monotonic() + NAV_ACK_S
        slot.nav_send = slot.nav_client.send_goal_async(goal)
        self._nav_log.append({"robot": slot.name, "waypoint": slot.nav_name, "sends": 1})

    def _advance_nav(self, slot):
        if slot.nav_send is not None:
            if not slot.nav_send.done():
                if time.monotonic() > slot.nav_deadline:
                    self._nav_fail(slot, "timeout")
                return
            handle = slot.nav_send.result()
            slot.nav_send = None
            if handle is None or not handle.accepted:
                self._nav_fail(slot, "reject")
                return
            slot.nav_handle = handle
            slot.nav_result = handle.get_result_async()
            slot.nav_deadline = time.monotonic() + NAV_RESULT_S
            return
        if slot.nav_result is None:
            return
        if not slot.nav_result.done():
            if time.monotonic() > slot.nav_deadline:
                self._nav_fail(slot, "timeout")
            return
        wrapped = slot.nav_result.result()
        status = None if wrapped is None else int(wrapped.status)
        slot.nav_result = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._finish_execution(slot)
            slot.phase = "idle"
            if slot.nav_name:
                self._nav_log.append({"robot": slot.name, "waypoint": slot.nav_name, "result": "succeeded"})
            return
        if status == GoalStatus.STATUS_CANCELED and slot.nav_cancel_reason in ("rmf_stop", "failsafe", "dropout", "check_end"):
            slot.phase = "idle"
            self._nav_log.append(
                {"robot": slot.name, "waypoint": slot.nav_name, "result": "canceled", "reason": slot.nav_cancel_reason}
            )
            return
        self._nav_fail(slot, "abort" if status == GoalStatus.STATUS_ABORTED else "navigation")

    def _nav_fail(self, slot, reason):
        slot.phase = "idle"
        slot.nav_send = None
        slot.nav_result = None
        self._nav_log.append({"robot": slot.name, "waypoint": slot.nav_name, "result": reason, "sends": slot.nav_sends})
        if slot.nav_cancel_reason in ("rmf_stop", "failsafe", "dropout", "check_end"):
            return
        if navigation_failure_counts(slot.nav_check, self._check):
            self._fail_reason = self._fail_reason or "navigation"
        self.get_logger().error(f"{slot.name} navigation {reason} waypoint={slot.nav_name}")

    def _advance_print(self, slot, now):
        stage = slot.arm_stage
        if stage == "settle":
            if slot.gz is not None and slot.station is not None and not pose_in_print_window(slot.gz[:3], slot.station):
                self.get_logger().info(
                    f"{slot.name} align station={slot.station['id']} pose={tuple(round(v, 4) for v in slot.gz[:3])}"
                )
                slot.arm_stage = "align"
                slot.align_started = now
                return
            speed = slot.odom_speed
            if speed is not None and speed[0] <= SETTLE_SPEED_M_S and speed[1] <= SETTLE_YAW_RAD_S:
                if slot.quiet_since is None:
                    slot.quiet_since = now
                elif now - slot.quiet_since >= SETTLE_HOLD_S:
                    self._after_settle(slot, now)
            else:
                slot.quiet_since = None
            if slot.settle_started is not None and now - slot.settle_started > 30.0:
                self._fail_print(slot, "settle")
            return
        if stage == "align":
            if slot.gz is not None and slot.station is not None and pose_in_print_window(slot.gz[:3], slot.station):
                self.get_logger().info(
                    f"{slot.name} align done station={slot.station['id']} pose={tuple(round(v, 4) for v in slot.gz[:3])}"
                )
                slot.arm_stage = "settle"
                slot.quiet_since = None
                return
            started = slot.align_started if slot.align_started is not None else slot.settle_started
            if started is not None and now - started > 20.0:
                pose = tuple(round(v, 4) for v in slot.gz[:3]) if slot.gz is not None else None
                self.get_logger().error(f"{slot.name} align timeout station={slot.station['id']} pose={pose}")
                self._fail_print(slot, "align")
            return
        if slot.arm_send is not None or slot.arm_result is not None:
            if not self._arm_done(slot):
                self._sample_print(slot)
                return
            if slot.phase == "idle":
                return
        if stage == "seed":
            self._send_approach(slot)
        elif stage == "to_start":
            self._send_print(slot)
        elif stage == "print":
            self._send_lift(slot)
        elif stage == "lift":
            self._complete_print(slot)

    def _after_settle(self, slot, now):
        station = slot.station
        if slot.gz is None:
            self._fail_print(slot, "no_pose")
            return
        true_pose = slot.gz[:3]
        reading = marker_reading(true_pose, station["marker_pose"], 0.0)
        xy_m, yaw_rad = planar_error(reading, true_pose)
        decision = localization_decision(xy_m, yaw_rad)
        slot.record["settle_s"] = now - (slot.settle_started or now)
        slot.record["localization_xy_m"] = xy_m
        slot.record["localization_yaw_rad"] = yaw_rad
        slot.record["localization_pass"] = bool(decision["print"])
        if not decision["print"]:
            self._fail_print(slot, "localization")
            return
        slot.loc_reading = reading
        slot.loc_z = slot.gz[3]
        current = self._arm_tuple(slot) or (0.0, 0.0, 0.0, 0.0, 0.0)
        slot.arm_stage = "seed"
        self._send_arm(slot, [current, PRINT_SEED], _lerp_time(current, PRINT_SEED))

    def _send_approach(self, slot):
        station = slot.station
        measured = self._arm_tuple(slot) or PRINT_SEED
        tip = fk_nozzle(measured)
        arm_start = world_to_arm(slot.loc_reading, station["world_start"], base_z=slot.loc_z)
        if dist3(tip, arm_start) > 0.003:
            samples, achieved = walk_line(measured, tip, arm_start)
            if dist3(achieved, arm_start) > 0.008:
                self._fail_print(slot, "segment_unreachable")
                return
            slot.arm_stage = "to_start"
            self._send_arm(slot, samples, max(0.4, dist3(tip, arm_start) / PRINT_SPEED_M_S))
            return
        self._send_print(slot)

    def _send_print(self, slot):
        station = slot.station
        measured = self._arm_tuple(slot) or PRINT_SEED
        arm_start = world_to_arm(slot.loc_reading, station["world_start"], base_z=slot.loc_z)
        arm_end = world_to_arm(slot.loc_reading, station["world_end"], base_z=slot.loc_z)
        samples, achieved = walk_line(measured, arm_start, arm_end)
        slot.reached = dist3(arm_start, achieved) >= 0.9 * float(station["length_m"])
        slot.pose0 = slot.gz[:3] if slot.gz is not None else slot.pose0
        slot.arm_stage = "print"
        slot.phase = "act_print"
        self._publish(f"{self._check or 'print'} printing robot={slot.name} station={station['id']}")
        self._send_arm(slot, samples, max(1.0, float(station["length_m"]) / PRINT_SPEED_M_S))

    def _send_lift(self, slot):
        current = self._arm_tuple(slot) or PRINT_SEED
        zeros = (0.0, 0.0, 0.0, 0.0, 0.0)
        slot.arm_stage = "lift"
        slot.phase = "act_print_seq"
        self._send_arm(slot, [current, zeros], _lerp_time(current, zeros))

    def _complete_print(self, slot):
        station = slot.station
        record = slot.record or {}
        deposits = list(slot.deposits)
        commanded = sample_segment(station["world_start"], station["world_end"])
        track = tracking_error(commanded, deposits)
        record.update(
            {
                "track_pass": bool(track["pass"]),
                "track_peak_m": track["peak_m"],
                "track_rms_m": track["rms_m"],
                "violations": slot.violations,
                "still_peak_xy_m": slot.peak_xy,
                "still_peak_yaw_rad": slot.peak_yaw,
                "deposits": deposits,
                "reached": bool(getattr(slot, "reached", False)),
            }
        )
        coverage, _count = coverage_fraction([(station["world_start"], station["world_end"])], deposits)
        record["coverage"] = coverage
        ok = (
            record.get("localization_pass")
            and record.get("track_pass")
            and record.get("reached")
            and slot.violations == 0
            and coverage >= 0.99
        )
        if ok and station["id"] in self._ledger.stations:
            self._ledger.mark_completed(station["id"], slot.name, slot.generation)
            slot.completed_ids.append(station["id"])
            self._ledger.stations[station["id"]]["final_owner"] = slot.name
            self._ledger.stations[station["id"]]["deposits"] = deposits
            self._ledger.stations[station["id"]]["record"] = record
        elif station["id"] in self._ledger.stations:
            if not record.get("reached"):
                reason = "reached"
            elif slot.violations:
                reason = "stillness"
            elif coverage < 0.99:
                reason = "coverage"
            else:
                reason = "tracking"
            self._ledger.stations[station["id"]]["record"] = record
            self._fail_reason = self._fail_reason or reason
            self.get_logger().error(
                f"{slot.name} print {reason} station={station['id']} "
                f"peak={record.get('track_peak_m')} cov={coverage:.3f} "
                f"reached={record.get('reached')} violations={slot.violations}"
            )
        self._finish_execution(slot)
        slot.phase = "idle"
        slot.arm_stage = None
        slot.station = None

    def _fail_print(self, slot, reason):
        slot.phase = "idle"
        slot.arm_stage = None
        self._fail_reason = self._fail_reason or reason
        self.get_logger().error(f"{slot.name} print {reason}")

    def _sample_print(self, slot):
        if slot.arm_stage != "print" and slot.phase != "act_print":
            return
        decision = printing_motion_decision("printing", "base_motion" if self._base_moved(slot) else "still")
        if decision["dropout"]:
            slot.violations += 1
            self._cancel_motion(slot, "base_motion")
            self._fail_print(slot, "base_motion_while_printing")
            return
        if slot.phase != "act_print":
            return
        world = None
        joints = self._arm_tuple(slot)
        if joints is not None and slot.gz is not None:
            world = arm_to_world(slot.gz[:3], fk_nozzle(joints), base_z=slot.gz[3])
        now = self._now()
        if world is not None and (slot.deposit_last is None or now - slot.deposit_last >= 0.05):
            slot.deposits.append(world)
            slot.deposit_last = now
        if slot.pose0 is not None and slot.gz is not None:
            drift = planar_error(slot.gz[:3], slot.pose0)
            slot.peak_xy = max(slot.peak_xy, drift[0])
            slot.peak_yaw = max(slot.peak_yaw, drift[1])
            if drift[0] > STILL_XY_M or drift[1] > STILL_YAW_RAD:
                slot.violations += 1

    def _align_command(self, slot):
        """Body twist that creeps onto the print window. Not a Nav2 resend."""
        return align_twist(slot.gz[:3], print_align_pose(slot.station))

    def _base_moved(self, slot):
        if slot.pose0 is None or slot.gz is None:
            return False
        drift = planar_error(slot.gz[:3], slot.pose0)
        return drift[0] > STILL_XY_M or drift[1] > STILL_YAW_RAD

    def _send_arm(self, slot, samples, duration):
        points = [tuple(float(value) for value in sample) for sample in samples]
        if len(points) == 1:
            points = [points[0], points[0]]
        trajectory = JointTrajectory()
        trajectory.joint_names = list(slot.joints)
        total = max(0.2, float(duration))
        count = len(points)
        for index, joints in enumerate(points):
            point = JointTrajectoryPoint()
            point.positions = list(joints)
            fraction = 0.0 if count == 1 else index / float(count - 1)
            point.time_from_start = _duration_msg(total * fraction)
            trajectory.points.append(point)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        goal.trajectory.header.stamp = (self.get_clock().now() + rclpy.duration.Duration(seconds=0.3)).to_msg()
        slot.arm_goals += 1
        slot.arm_deadline = time.monotonic() + max(60.0, total * 8.0)
        slot.arm_send = slot.arm_client.send_goal_async(goal)
        slot.arm_result = None

    def _arm_done(self, slot):
        if slot.arm_send is not None:
            if not slot.arm_send.done():
                if time.monotonic() > (slot.arm_deadline or 0):
                    self._fail_print(slot, "arm_timeout")
                    return True
                return False
            handle = slot.arm_send.result()
            slot.arm_send = None
            if handle is None or not handle.accepted:
                self._fail_print(slot, "arm_rejected")
                return True
            slot.arm_handle = handle
            slot.arm_result = handle.get_result_async()
            return False
        if slot.arm_result is None:
            return True
        if not slot.arm_result.done():
            if time.monotonic() > (slot.arm_deadline or 0):
                try:
                    slot.arm_handle.cancel_goal_async()
                except Exception:
                    pass
                self._fail_print(slot, "arm_timeout")
                return True
            return False
        slot.arm_result = None
        return True

    def _finish_execution(self, slot):
        execution = slot.execution
        slot.execution = None
        if execution is None or slot.failsafe:
            return
        try:
            execution.finished()
        except Exception as exc:
            self.get_logger().warn(f"execution.finished failed: {exc}")

    def _cancel_motion(self, slot, reason):
        slot.nav_cancel_reason = reason
        slot.hold_gate = True
        if slot.nav_handle is not None:
            try:
                slot.nav_handle.cancel_goal_async()
            except Exception:
                pass
        if slot.arm_handle is not None:
            try:
                slot.arm_handle.cancel_goal_async()
            except Exception:
                pass
        if reason in ("failsafe", "dropout", "base_motion"):
            slot.phase = "idle"
            slot.arm_stage = None

    def _begin(self, command):
        # Mode is set before the bag wait. The wait spins the node, and a
        # repeated command that arrives then must see the check as running.
        if command == "Z":
            self._mode = "z"
            self._start_check("Z", [item["id"] for item in self._layout["stations"]])
            self._z_step = "bag"
        elif command == "AA":
            self._mode = "aa"
            self._start_check("AA", ["a0", "a1"])
            self._aa = {"step": "bag", "arm_goals_at_dispatch": {name: slot.arm_goals for name, slot in self._slots.items()}}
        elif command == "recover":
            self._mode = "recover"
            self._recover_step = "wait"
        elif command == "AB":
            self._mode = "ab"
            self._start_check("AB", [item["id"] for item in self._layout["stations"]])
            self._ab_step = "bag"
            for slot in self._slots.values():
                slot.announced_nav = False
                slot.completed_ids = []
        else:
            self._publish(f"ignored command={command}")

    def _start_check(self, kind, station_ids):
        self._check = kind
        self._check_t0 = self._now()
        self._fail_reason = None
        self._ledger = Ledger(station_ids)
        self._both_active = 0.0
        self._both_printing = 0.0
        self._min_base = None
        self._min_nozzle = None
        self._min_arm = None
        self._collisions = 0
        self._zone_violations = 0
        self._fallback_stops = 0
        self._collision_latched = False
        self._zone_latched = {}
        self._sep_latched = False
        self._detected = {}
        for slot in self._slots.values():
            slot.completed_ids = []
            slot.announced_nav = False
            slot.hold_gate = False
        self._start_bag(kind)

    def _tick_print(self, kind, now):
        step = self._z_step if kind == "Z" else self._ab_step
        if step == "bag":
            by_id = {item["id"]: item for item in self._layout["stations"]}
            for sid in DISPATCH_STATION_IDS:
                station = by_id[sid]
                self._send_api(dispatch_station(station, FLEET_NAME), station=station["id"])
            if kind == "Z":
                self._z_step = "run"
            else:
                self._ab_step = "run"
            return
        self._maybe_finish_print(kind, now)

    def _maybe_finish_print(self, kind, now):
        if self._check_t0 is not None and now - self._check_t0 > CHECK_LIMIT_S:
            self._fail_reason = self._fail_reason or "check_limit"
        done = all(station["status"] == "completed" for station in self._ledger.stations.values())
        if self._fail_reason and kind == "Z":
            self._finish(False, self._fail_reason)
            return
        if kind == "AB" and self._fail_reason and self._fail_reason not in ("route_blocked",):
            if "reassigned" not in self._fail_reason:
                self._finish(False, self._fail_reason)
                return
        if done and kind == "Z":
            if not self._print_job_settled():
                detail = []
                for slot in self._slots.values():
                    task_id = ""
                    more = slot.robot.more() if slot.robot is not None else None
                    if more is not None:
                        try:
                            task_id = more.current_task_id() or ""
                        except Exception:
                            task_id = "?"
                    detail.append(f"{slot.name}:{slot.phase}:{task_id or '-'}")
                self._note_waiting("Z waiting for retreats " + " ".join(detail))
                return
            self._finish(self._score_z(), self._fail_reason)
        elif done and kind == "AB":
            if not self._ab.get("detected_t"):
                self._finish(False, "injection_missing")
            else:
                self._finish(self._score_ab(), self._fail_reason)

    def _note_waiting(self, text):
        now_wall = time.monotonic()
        if now_wall - getattr(self, "_wait_log_t", 0.0) < 5.0:
            return
        self._wait_log_t = now_wall
        self.get_logger().info(text)

    def _print_job_settled(self):
        states = []
        for slot in self._slots.values():
            more = slot.robot.more() if slot.robot is not None else None
            if more is None:
                return False
            try:
                task_id = more.current_task_id() or ""
            except Exception:
                return False
            pending = slot.pending_nav is not None or slot.pending_action is not None
            states.append((slot.phase, self._stopped(slot.name), task_id, pending))
        return print_job_settled(states)

    def _stop_nav(self, slot):
        slot.nav_cancel_reason = "check_end"
        slot.pending_nav = None
        slot.pending_action = None
        if slot.nav_handle is not None:
            try:
                slot.nav_handle.cancel_goal_async()
            except Exception:
                pass
        if slot.phase != "navigating":
            slot.phase = "idle"

    def _release_fleet_tasks(self):
        if self._aa.get("released"):
            return
        self._aa["released"] = True
        currents = []
        for slot in self._slots.values():
            current = ""
            more = slot.robot.more() if slot.robot is not None else None
            if more is not None:
                try:
                    current = more.current_task_id() or ""
                except Exception:
                    current = ""
            currents.append(current)
            self._stop_nav(slot)
        ids = task_ids_to_cancel(self._pending_api.values(), currents, self._mode)
        for task_id in ids:
            self._send_api(cancel_task(task_id), kind="cancel")
        self.get_logger().info(f"AA cancel tasks {ids}")

    def _set_aa1_lanes(self, closed):
        indices = aa1_closed_lane_indices(self._layout)
        handle = self._fleet_handle
        if handle is None or not indices:
            return
        if closed:
            handle.close_lanes(indices)
        else:
            handle.open_lanes(indices)
        self._evidence.append(
            {"kind": "close_lanes" if closed else "open_lanes", "reason": "aa1_oppose", "lanes": indices}
        )

    def _tick_aa(self, now):
        if self._fail_reason == "navigation":
            self._finish(False, "navigation")
            return
        step = self._aa.get("step")
        if step == "bag":
            self._direct_both(("base_a", "a_west", "placement"), ("base_b", "b_east", "placement"))
            self._aa["step"] = "place"
            return
        if step == "place":
            if self._near("base_a", "a_west") and self._near("base_b", "b_east") and self._stopped("base_a") and self._stopped("base_b"):
                # Park outside the corridor. corr_east is the other
                # robot's entry, so a goal there blocks the follow-through.
                self._set_aa1_lanes(True)
                self._direct_both(("base_a", "a_east", "aa1_conflict"), ("base_b", "b_west", "aa1_conflict"))
                self._aa["conflict_t"] = now
                self._aa["step"] = "conflict"
            return
        if step == "conflict":
            if self._both_in_corridor():
                self._aa["cooccupied"] = True
            arrived = (
                self._near("base_a", "a_east")
                and self._near("base_b", "b_west")
                and self._stopped("base_a")
                and self._stopped("base_b")
            )
            if arrived:
                self._set_aa1_lanes(False)
                self._aa["conflict_done"] = now
                self._aa["reopen_t"] = now
                self._aa["step"] = "reopen"
            elif self._check_t0 and now - self._check_t0 > CHECK_LIMIT_S:
                self._finish(False, self._fail_reason or "aa1_timeout")
            return
        if step == "reopen":
            # open_lanes has to reach the schedule before the print bids.
            if now - self._aa.get("reopen_t", now) < 1.0:
                return
            for station in self._layout["stations"]:
                if station["path"] == "A":
                    self._send_api(dispatch_station(station, FLEET_NAME), station=station["id"])
            self._aa["step"] = "print"
            return
        if step == "print":
            done = all(self._ledger.stations[sid]["status"] == "completed" for sid in ("a0", "a1"))
            if done or self._fail_reason:
                if self._fail_reason:
                    self._finish(False, self._fail_reason)
                    return
                self._send_direct("base_b", "corr_mid", "aa2_setup")
                self._aa["step"] = "setup"
            return
        if step == "setup":
            if self._near("base_b", "corr_mid") and self._stopped("base_b"):
                self._publish("AA2 holding robot=base_b")
                self._aa["step"] = "loss"
            return
        if step == "loss":
            if self._aa.get("detected_t") is not None:
                if self._fleet_handle is not None:
                    self._fleet_handle.close_lanes([int(index) for index in self._layout["bypass_lane_indices"]])
                    self._evidence.append({"kind": "close_lanes", "reason": "aa2_bypass", "lanes": self._layout["bypass_lane_indices"]})
                self._send_api(dispatch_station(self._layout["aa2"], FLEET_NAME), station="aa2")
                self._aa["dispatch_t"] = now
                self._aa["window_t0"] = now
                for slot in self._slots.values():
                    self._aa["arm_goals_at_dispatch"][slot.name] = slot.arm_goals
                self._aa["step"] = "watch"
            return
        if step == "watch":
            self._watch_aa2(now)
            return
        if step == "clear":
            if self._print_job_settled():
                self._finish(self._score_aa(), None)
            else:
                self._note_waiting("AA waiting for task cancel")

    def _watch_aa2(self, now):
        detected = self._aa.get("detected_t")
        if detected is not None and aa2_deadline(detected, now):
            self._aa["window_t1"] = now
            self._finish(False, "aa2_timeout")
            return
        survivor_name = "base_a" if self._aa.get("blocked_robot") == "base_b" else "base_b"
        survivor = self._slots[survivor_name]
        entered = False
        if survivor.gz is not None and point_in_rect(chassis_center(survivor.gz[:3]), self._layout["zones"]["corridor"]):
            entered = True
        granted = survivor.phase == "navigating" and survivor.nav_name in CORRIDOR_NAMES
        if entered:
            self._aa["entered"] = True
            self._aa["window_t1"] = now
            self._finish(False, "entered_corridor")
            return
        if self._aa.get("arm_started") or survivor.arm_goals > self._aa["arm_goals_at_dispatch"].get(survivor.name, 0):
            self._aa["window_t1"] = now
            self._finish(False, "arm_motion")
            return
        dispatch_t = self._aa.get("dispatch_t")
        if dispatch_t is not None and now - dispatch_t >= 5.0 and not granted and not entered:
            self._aa["window_t1"] = now
            self._aa["job_pass"] = False
            self._aa["job_reason"] = "route_blocked"
            self._aa["step"] = "clear"
            self._release_fleet_tasks()
            return

    def _announce_retreat_block(self):
        """Say when a base is sitting on an unfinished station's retreat hold.

        The Gazebo fault waits for this line, so the dropped pose is that
        hold and not whichever point the next leg happened to start from.
        """
        if self._ab.get("retreat_announced") or self._ab.get("detected_t"):
            return
        for slot in self._slots.values():
            if len(slot.completed_ids) < 1 or slot.gz is None:
                continue
            closure = obstacle_closure(self._layout, slot.gz)
            blocked = set(closure["waypoints"])
            hits = []
            for sid, station in self._stations.items():
                if sid not in self._ledger.stations:
                    continue
                if self._ledger.stations[sid]["status"] == "completed":
                    continue
                if station["retreat"] in blocked:
                    hits.append(sid)
            if not hits:
                continue
            held = next(name for name in closure["waypoints"] if name in {self._stations[sid]["retreat"] for sid in hits})
            self._ab["retreat_announced"] = True
            self._publish(f"AB on_retreat robot={slot.name} waypoint={held} stations={','.join(hits)}")
            return

    def _tick_ab(self, now):
        if self._ab_step == "bag":
            self._tick_print("AB", now)
            return
        self._announce_retreat_block()
        if self._ab.get("detected_t") and not self._ab.get("received_t"):
            survivor = self._slots.get(self._ab.get("survivor"))
            phase = None
            station_id = None
            if survivor is not None:
                phase = survivor.phase
                station_id = survivor.nav_name
                if survivor.station is not None:
                    station_id = survivor.station.get("id") or station_id
            reassigned = {
                sid
                for sid, station in self._ledger.stations.items()
                if station.get("reassignments")
            }
            if reassignment_received(phase, station_id, reassigned, None):
                self._ab["received_t"] = now
        self._maybe_finish_print("AB", now)

    def _tick_recover(self, now):
        if self._recover_step == "wait":
            stopped = all(self._stopped(name) or self._slots[name].gz is None for name in self._slots)
            heartbeats = all(slot.seen_hb and not slot.failsafe and not heartbeat_lost(slot.last_hb, now) for slot in self._slots.values())
            if stopped and heartbeats:
                for slot in self._slots.values():
                    self._set_commission(slot, True)
                    self._recommission = {
                    "robots": [item.name for item in self._slots.values()],
                    "while_stopped": True,
                    "api": "RobotUpdateHandle.set_commission",
                    "note": "Both bases are stopped and heartbeats have resumed.",
                }
                if self._fleet_handle is not None and self._closed_lanes:
                    self._fleet_handle.open_lanes([int(index) for index in self._closed_lanes])
                bypass = [int(index) for index in self._layout["bypass_lane_indices"]]
                if self._fleet_handle is not None:
                    self._fleet_handle.open_lanes(bypass)
                self._closed_lanes = []
                self._detected = {}
                self._send_direct("base_a", "a_west", "recover_placement")
                self._send_direct("base_b", "b_east", "recover_placement")
                self._recover_step = "return"
            return
        if self._near("base_a", "a_west") and self._near("base_b", "b_east"):
            self._write_recover()
            self._publish("recover done")
            self._mode = "idle"

    def _direct_both(self, first, second):
        self._send_direct(*first)
        self._send_direct(*second)

    def _send_direct(self, robot, waypoint, label):
        yaw = 0.0
        self._send_api(direct_goto(robot, FLEET_NAME, waypoint, yaw, label), kind=label)

    def _near(self, robot, waypoint, tolerance=0.20):
        slot = self._slots[robot]
        wp = self._wp[waypoint]
        if slot.gz is None:
            return False
        return math.hypot(slot.gz[0] - wp["x"], slot.gz[1] - wp["y"]) <= tolerance

    def _stopped(self, robot):
        speed = self._slots[robot].odom_speed
        if speed is None:
            return False
        return speed[0] <= SETTLE_SPEED_M_S and speed[1] <= SETTLE_YAW_RAD_S

    def _both_in_corridor(self):
        rect = self._layout["zones"]["corridor"]
        inside = 0
        for slot in self._slots.values():
            if slot.gz is not None and point_in_rect(chassis_center(slot.gz[:3]), rect):
                inside += 1
        return inside > 1

    def _other(self, slot):
        name = "base_b" if slot.name == "base_a" else "base_a"
        return self._slots[name]

    def _on_inject(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            self._publish("reject stale malformed")
            return
        op = payload.get("op")
        sid = payload.get("station")
        owner = payload.get("owner")
        generation = payload.get("generation")
        if sid not in self._ledger.stations or generation is None:
            self._publish(f"reject stale missing station={sid}")
            return
        pose = None
        slot = self._slots.get(owner)
        if slot is not None and slot.gz is not None:
            pose = slot.gz[:3]
        before = json.dumps(self._ledger.stations[sid], default=str)
        if op == "stale_command":
            accepted = self._ledger.stale_command(sid, owner, int(generation))
        elif op == "stale_completion":
            accepted = self._ledger.stale_completion(sid, owner, int(generation))
        else:
            self._publish(f"reject stale op={op}")
            return
        after = json.dumps(self._ledger.stations[sid], default=str)
        moved = False
        if pose is not None and slot.gz is not None:
            moved = math.hypot(slot.gz[0] - pose[0], slot.gz[1] - pose[1]) > 0.02
        self._stale.append(
            {
                "op": op,
                "station": sid,
                "owner": owner,
                "generation": int(generation),
                "accepted": bool(accepted),
                "ledger_changed": before != after,
                "base_moved": moved,
            }
        )
        word = "accept" if accepted else "reject"
        self._publish(f"{word} stale_{op.split('_')[-1]} station={sid} owner={owner} generation={generation}")

    def _score_z(self):
        owners = {station.get("final_owner") for station in self._ledger.stations.values()}
        seams = self._seams()
        cross = any(item.get("cross_base") for item in seams)
        common = self._common_ok()
        ok = (
            common
            and owners >= {"base_a", "base_b"}
            and cross
            and self._both_active > 0.0
            and self._both_printing > 0.0
            and self._fallback_stops == 0
        )
        if not cross:
            self._fail_reason = self._fail_reason or "no_cross_base_seam"
        if not (owners >= {"base_a", "base_b"}):
            self._fail_reason = self._fail_reason or "allocation"
        if self._both_printing <= 0.0:
            self._fail_reason = self._fail_reason or "no_concurrent_print"
        return ok

    def _score_aa(self):
        waits = [item for item in self._traffic if item.get("reason") == "rmf_stop"]
        alternate = any(item.get("waypoint") in ("by_west", "by_east") for item in self._nav_log)
        conflict_ok = (
            self._aa.get("conflict_t") is not None
            and self._aa.get("conflict_done") is not None
            and not self._aa.get("cooccupied")
            and (bool(waits) or alternate or (self._aa["conflict_done"] - self._aa["conflict_t"]) > 1.0)
        )
        aa2_ok = (
            self._aa.get("job_reason") == "route_blocked"
            and not self._aa.get("entered")
            and not self._aa.get("arm_started")
            and self._aa.get("window_t0") is not None
            and self._aa.get("window_t1") is not None
            and (self._aa["window_t1"] - self._aa.get("detected_t", self._aa["window_t1"])) <= AA2_FAIL_S
        )
        return bool(conflict_ok and aa2_ok and self._common_ok() and self._fallback_stops == 0)

    def _score_ab(self):
        delay = self._ab.get("delay_s")
        received = self._ab.get("received_t")
        detected = self._ab.get("detected_t")
        rejects = [item for item in self._stale if not item["accepted"] and not item["ledger_changed"] and not item["base_moved"]]
        within = received is not None and detected is not None and (received - detected) <= REASSIGN_S
        return bool(
            self._common_ok()
            and delay is not None
            and delay <= 2.0
            and within
            and len(rejects) >= 2
            and self._fallback_stops == 0
            and any(event["kind"] == "reassigned" for event in self._ledger.events)
        )

    def _common_ok(self):
        if self._collisions or self._zone_violations or self._fallback_stops:
            return False
        if self._min_base is not None and self._min_base < BASE_SEPARATION_M:
            return False
        if self._min_arm is not None and self._min_arm < ARM_CLEARANCE_M:
            return False
        seams = self._seams()
        paths = {station["path"] for station in self._stations.values() if station["id"] in self._ledger.stations}
        if any(self._ledger.stations[sid]["status"] != "completed" for sid in self._ledger.stations):
            return False
        needed = []
        if "A" in paths and "a0" in self._ledger.stations and "a1" in self._ledger.stations:
            needed.append("A")
        if "B" in paths and "b0" in self._ledger.stations and "b1" in self._ledger.stations:
            needed.append("B")
        found = {item["path"] for item in seams if item.get("offset_m") is not None}
        if not set(needed) <= found:
            return False
        for item in seams:
            if item.get("offset_m") is None or item["offset_m"] > 0.001:
                return False
        for station in self._ledger.stations.values():
            record = station.get("record") or {}
            if not record.get("localization_pass") or not record.get("track_pass"):
                return False
            if record.get("violations"):
                return False
            if record.get("coverage") is None or record["coverage"] < 0.99:
                return False
        return True

    def _seams(self):
        seams = []
        pairs = (("A", "a0", "a1"), ("B", "b0", "b1"))
        for path, left_id, right_id in pairs:
            if left_id not in self._ledger.stations or right_id not in self._ledger.stations:
                continue
            left = self._ledger.stations[left_id]
            right = self._ledger.stations[right_id]
            deposits_left = left.get("deposits") or []
            deposits_right = right.get("deposits") or []
            offset = None
            if len(deposits_left) >= 2 and len(deposits_right) >= 2:
                offset = seam_offset(
                    deposits_left,
                    deposits_right,
                    self._stations[right_id]["world_start"],
                    self._stations[left_id]["world_end"],
                )
            owners = [left.get("final_owner"), right.get("final_owner")]
            seams.append(
                {
                    "path": path,
                    "offset_m": offset,
                    "owners": owners,
                    "cross_base": owners[0] is not None and owners[1] is not None and owners[0] != owners[1],
                }
            )
        return seams

    def _finish(self, passed, reason):
        kind = self._check or self._mode
        report = self._report(kind, bool(passed), reason)
        directory = os.path.join(_repo(), "artifacts", "fleet", kind)
        os.makedirs(directory, exist_ok=True)
        self._stop_bag(directory, report)
        path = os.path.join(directory, "report.json")
        _write_json(path, report)
        manifest = {
            "check": kind,
            "commit": report["commit"],
            "topics": report["bag_topics"],
            "expected_silent": [],
            "rmw_patch": self._rmw,
        }
        _write_json(os.path.join(directory, "manifest.json"), manifest)
        extra = ""
        if kind == "AA" and self._aa.get("window_t0") is not None:
            extra = f" t0={self._aa['window_t0']:.3f} t1={self._aa.get('window_t1', self._now()):.3f}"
        self._publish(f"{kind} done pass={str(bool(passed)).lower()} reason={reason or '-'}{extra}")
        self._mode = "idle"
        self._check = None

    def _report(self, kind, passed, reason):
        stations = []
        for sid, station in self._ledger.stations.items():
            record = dict(station.get("record") or {})
            record["id"] = sid
            record["status"] = station["status"]
            record["owner"] = station.get("final_owner") or station.get("owner")
            record["generation"] = station["generation"]
            record["task_id"] = station.get("task_id")
            record["reassignments"] = station.get("reassignments")
            record["old_owner"] = station.get("old_owner")
            record["old_task_id"] = station.get("old_task_id")
            record["api"] = station.get("api")
            if "deposits" in record and len(record["deposits"]) > 400:
                record["deposits"] = record["deposits"][:400]
            stations.append(record)
        duration = None if self._check_t0 is None else self._now() - self._check_t0
        status = "completed" if passed else "failed"
        if kind == "AB" and passed:
            status = "completed_after_reassignment"
        if kind == "AA":
            status = "stopped" if self._aa.get("job_reason") else status
        return {
            "check": kind,
            "check_kind": "simulated_fleet_print",
            "camera_inspection": False,
            "placeholder_geometry": True,
            "pass": passed,
            "job_pass": False if kind == "AA" else passed,
            "reason": self._aa.get("job_reason") if kind == "AA" and passed else reason,
            "status": status,
            "budgets": budget_block(),
            "budgets_label": "sim-derived",
            "geometry_note": self._layout["geometry_note"],
            "stations": stations,
            "seams": self._seams(),
            "assignments": [
                {
                    "station": sid,
                    "owner": station.get("final_owner") or station.get("owner"),
                    "task_id": station.get("task_id"),
                    "generation": station.get("generation"),
                    "api": station.get("api"),
                }
                for sid, station in self._ledger.stations.items()
            ],
            "ledger_events": self._ledger.events,
            "traffic_waits": self._traffic,
            "nav_results": self._nav_log,
            "min_base_separation_m": self._min_base,
            "min_nozzle_separation_m": self._min_nozzle,
            "min_arm_clearance_m": self._min_arm,
            "collisions": self._collisions,
            "zone_violations": self._zone_violations,
            "fallback_stops": self._fallback_stops,
            "rmw_patch": list(self._rmw),
            "direct_tasks": self._direct,
            "duration_s": duration,
            "rmf_evidence": self._evidence[-200:],
            "adapter_events": self._adapter_events[-200:],
            "both_active_s": self._both_active,
            "both_printing_s": self._both_printing,
            "closed_lanes": list(self._closed_lanes),
            "aa2": self._aa if kind == "AA" else None,
            "dropout": self._ab if kind == "AB" else None,
            "stale": self._stale if kind == "AB" else [],
            "recommission": self._recommission,
            "commit": read_commit(_repo()),
            "bag_topics": _bag_topics(),
            "fleet_name": FLEET_NAME,
            "map_name": MAP_NAME,
        }

    def _write_recover(self):
        directory = os.path.join(_repo(), "artifacts", "fleet", "recover")
        os.makedirs(directory, exist_ok=True)
        _write_json(
            os.path.join(directory, "report.json"),
            {
                "check": "recover",
                "recommission": self._recommission,
                "direct_tasks": [item for item in self._direct if item.get("label") == "recover_placement"],
                "note": "Recommission runs only while both bases are stopped and heartbeats have resumed.",
            },
        )

    def _start_bag(self, kind):
        directory = os.path.join(_repo(), "artifacts", "fleet", kind)
        os.makedirs(directory, exist_ok=True)
        bag_dir = os.path.join(directory, "bag")
        if os.path.exists(bag_dir):
            shutil.rmtree(bag_dir)
        topics = _bag_topics()
        qos_path = os.path.join(directory, "bag_qos.yaml")
        lines = []
        for topic in topics:
            lines.append(f"{topic}:")
            if topic.endswith("joint_states") or topic == "/clock":
                lines.extend(_qos_block("best_effort", 100, "volatile"))
            elif topic.startswith("/task_api") or topic == STATUS_TOPIC:
                lines.extend(_qos_block("reliable", 50, "transient_local"))
            else:
                lines.extend(_qos_block("reliable", 50, "volatile"))
        with open(qos_path, "w", encoding="utf-8") as handle:
            handle.write("\n".join(lines) + "\n")
        log_path = os.path.join(directory, "bag_record.log")
        self._bag_log_path = log_path
        self._bag_log = open(log_path, "w", encoding="utf-8", buffering=1)
        self._bag_dir = bag_dir
        self._bag_counts = {topic: 0 for topic in topics}
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        self._bag = subprocess.Popen(
            recorder_command(
                ["ros2", "bag", "record", "-s", "mcap", "-o", bag_dir, "--qos-profile-overrides-path", qos_path, *topics]
            ),
            stdout=self._bag_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=env,
        )
        wait_for_subscriptions(topics, self._read_bag_log, now=time.monotonic, sleep=self._bag_sleep, poll_exited=self._bag_exited)

    def _stop_bag(self, directory, report):
        proc = self._bag
        if proc is None:
            report["bag_counts"] = {}
            return
        try:
            wait_for_messages(
                [STATUS_TOPIC, "/clock"],
                lambda: self._bag_counts,
                now=time.monotonic,
                sleep=self._bag_sleep,
                poll_exited=self._bag_exited,
            )
        except Exception as exc:
            report["bag_wait_error"] = str(exc)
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
        if self._bag_log is not None:
            self._bag_log.close()
            self._bag_log = None
        self._bag = None
        counts = {}
        for _ in range(10):
            counts = count_closed_topics(self._bag_dir)
            if counts:
                break
            time.sleep(0.2)
        report["bag_counts"] = counts
        try:
            require_recorded_messages(counts, [STATUS_TOPIC, "/clock", "/base_a/joint_states", "/base_b/joint_states"])
            report["bag_closed"] = True
        except Exception as exc:
            report["bag_closed"] = False
            report["bag_error"] = str(exc)

    def _bag_sleep(self, seconds):
        end = time.monotonic() + max(0.0, float(seconds))
        while time.monotonic() < end and rclpy.ok():
            remaining = end - time.monotonic()
            rclpy.spin_once(self, timeout_sec=min(0.05, remaining))

    def _bag_exited(self):
        proc = self._bag
        return proc is None or proc.poll() is not None

    def _read_bag_log(self):
        path = getattr(self, "_bag_log_path", None)
        if not path:
            return ""
        try:
            with open(path, encoding="utf-8", errors="replace") as handle:
                return handle.read()
        except OSError:
            return ""

    def _note_bag(self, topic):
        counts = self._bag_counts
        if counts is not None and topic in counts:
            counts[topic] += 1


def _bag_topics():
    return [
        "/clock",
        STATUS_TOPIC,
        TASK_REQUESTS,
        TASK_RESPONSES,
        "/base_a/joint_states",
        "/base_b/joint_states",
        "/base_a/mobile_base_controller/odom",
        "/base_b/mobile_base_controller/odom",
        "/base_a/mobile_base_controller/cmd_vel",
        "/base_b/mobile_base_controller/cmd_vel",
    ]


def _qos_block(reliability, depth, durability):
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


def _task_id(payload):
    if not isinstance(payload, dict):
        return None
    if payload.get("task_id"):
        return str(payload["task_id"])
    booking = payload.get("booking")
    if isinstance(booking, dict) and booking.get("id"):
        return str(booking["id"])
    state = payload.get("state")
    if isinstance(state, dict):
        found = _task_id(state)
        if found:
            return found
    return None


def _lerp_time(start, end):
    peak = max(abs(float(start[index]) - float(end[index])) for index in range(5))
    return max(0.8, peak / 0.5)


def _write_json(path, document):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(document, handle, indent=2, default=str)
        handle.write("\n")


def main():
    rclpy.init()
    node = FleetCoordinator()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

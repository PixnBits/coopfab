# SPDX-License-Identifier: Apache-2.0
"""Floor-print coordinator for one SO-101 on a placeholder diff-drive base.

The gate is the only publisher on /mobile_base_controller/cmd_vel. It
forwards Nav2 Twist from /cmd_vel_nav, restamped as TwistStamped, only
while the phase is navigating. Every other phase publishes zeros, so
the base does not drive during approach, extrusion, or lift.

Print targets come from the simulated floor-marker datum. Deposited
points and seam joins use the Gazebo base pose times the nozzle FK.
Check X adds a bias larger than the localization gate and refuses
before any arm trajectory. Check Y is an external Twist on
/coopfab/base_motion_command during extrusion: it is not forwarded,
and the arm goal is cancelled.
"""

import json
import math
import os
import shutil
import signal
import subprocess
import time
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from coopfab_twoarm_check.floor_geom import (
    ARM_JOINTS,
    NO_MOTION_JOINT_SPAN_RAD,
    PRINT_SEED,
    PRINT_SPEED_M_S,
    SETTLE_HOLD_S,
    SETTLE_SPEED_M_S,
    SETTLE_YAW_RAD_S,
    STILL_XY_M,
    STILL_YAW_RAD,
    X_BIAS_M,
    arm_to_world,
    base_command_policy,
    budget_block,
    build_floor_job,
    chassis_pose,
    coverage_fraction,
    dist3,
    fk_nozzle,
    localization_ok,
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
from coopfab_twoarm_check.bag_wait import recorder_command, wait_for_messages, wait_for_subscriptions
from coopfab_twoarm_check.floor_ready import (
    NAV_LIFECYCLE_NODES,
    NAV_READY_TIMEOUT_S,
    missing_nav_readiness,
    nav_readiness_error,
    tf_stamp_is_current,
)
from coopfab_twoarm_check.loop import read_commit

COMMAND_TOPIC = "/coopfab/floor_command"
STATUS_TOPIC = "/coopfab/floor_status"
BASE_MOTION_TOPIC = "/coopfab/base_motion_command"
NAV_CMD_TOPIC = "/cmd_vel_nav"
BASE_CMD_TOPIC = "/mobile_base_controller/cmd_vel"
ODOM_TOPIC = "/mobile_base_controller/odom"
NAV_ACTION = "/navigate_to_pose"
ARM_ACTION = "/left_joint_trajectory_controller/follow_joint_trajectory"

STATUS_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=50,
)
JOINT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=20,
)
def _repo():
    env = os.environ.get("COOPFAB_ROOT", "").strip()
    if env:
        return env
    return "/ws/src/coopfab"


def _duration_msg(seconds):
    from builtin_interfaces.msg import Duration

    seconds = max(0.0, float(seconds))
    sec = int(seconds)
    message = Duration()
    message.sec = sec
    message.nanosec = int(round((seconds - sec) * 1e9))
    return message


def _point(value):
    return [round(float(value[0]), 5), round(float(value[1]), 5), round(float(value[2]), 5)]


class FloorCoordinator(Node):
    def __init__(self):
        super().__init__("floor_coordinator")
        self._job = build_floor_job()
        self._phase = "idle"
        self._pending = None
        self._busy = False
        self._gz = None
        self._odom = None
        self._odom_speed = None
        self._pos = {}
        self._vel = {}
        self._joint_hist = deque(maxlen=8000)
        self._nav_twist = None
        self._nav_mono = 0.0
        self._tf_ready = False
        self._ready_announced = False
        self._base_intrusion = False
        self._rejected_linear = None
        self._arm_stopped = False
        self._arm_goals = 0
        self._print_cmd_peak = 0.0
        self._arm_handle = None
        self._base_logged = False
        self._gz_node = None
        self._nav_block = None
        self._life_pending = {}
        self._life_active = {name: False for name in NAV_LIFECYCLE_NODES}

        self._status = self.create_publisher(String, STATUS_TOPIC, STATUS_QOS)
        self._cmd = self.create_publisher(TwistStamped, BASE_CMD_TOPIC, 10)
        self.create_subscription(String, COMMAND_TOPIC, self._on_command, STATUS_QOS)
        self.create_subscription(Twist, BASE_MOTION_TOPIC, self._on_base_motion, 10)
        self.create_subscription(Twist, NAV_CMD_TOPIC, self._on_nav, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, JOINT_QOS)
        self.create_subscription(Odometry, ODOM_TOPIC, self._on_odom, 10)
        self._subscribe_model_pose()
        self._nav = ActionClient(self, NavigateToPose, NAV_ACTION)
        self._arm = ActionClient(self, FollowJointTrajectory, ARM_ACTION)
        self._tf = TransformBroadcaster(self)
        # The node already spin_once's itself. A second spin thread would
        # race that loop. The listener is how this process sees map->odom
        # and odom->base_link, including its own broadcasts.
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=False)
        self._life_clients = {
            name: self.create_client(GetState, f"/{name}/get_state")
            for name in NAV_LIFECYCLE_NODES
        }
        self.create_timer(0.05, self._on_gate)
        self.create_timer(0.05, self._on_tf)

    def run(self):
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            self._log_base_once()
            if not self._ready_announced and self._sensors_ready():
                self._publish("floor ready")
                self._ready_announced = True
            if self._pending and not self._busy:
                kind = self._pending
                self._pending = None
                self._busy = True
                try:
                    self._execute(kind)
                finally:
                    self._busy = False
                    self._phase = "idle"

    def _sensors_ready(self):
        return (
            self._gz is not None
            and self._odom is not None
            and self._tf_ready
            and self._nav.server_is_ready()
            and self._arm.server_is_ready()
            and all(name in self._pos for name in ARM_JOINTS)
        )

    def _publish(self, text):
        message = String()
        message.data = text
        self._status.publish(message)
        self.get_logger().info(text)

    def _on_command(self, msg):
        kind = msg.data.strip().upper()
        if kind not in ("W", "X", "Y"):
            self._publish(f"ignored command={msg.data.strip()}")
            return
        if self._busy or self._pending:
            self._publish(f"busy ignored command={kind}")
            return
        self._pending = kind

    def _on_base_motion(self, msg):
        policy = base_command_policy(self._phase)
        if policy == "refuse":
            self._base_intrusion = True
            self._rejected_linear = float(msg.linear.x)
            self._publish(f"base_motion refused linear_x={msg.linear.x:.3f}")
            return
        # Navigating forwards Nav2 on /cmd_vel_nav, not this external topic.
        # Any other phase holds the wheels at zero via the gate.

    def _on_nav(self, msg):
        self._nav_twist = msg
        self._nav_mono = time.monotonic()

    def _on_joints(self, msg):
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        for index, name in enumerate(msg.name):
            if index < len(msg.position):
                self._pos[name] = float(msg.position[index])
            if index < len(msg.velocity):
                self._vel[name] = float(msg.velocity[index])
        if all(name in self._pos for name in ARM_JOINTS):
            self._joint_hist.append((stamp, {name: self._pos[name] for name in ARM_JOINTS}))
        self._note_bag_message("/joint_states")

    def _on_odom(self, msg):
        pose = msg.pose.pose
        quat = pose.orientation
        self._odom = (
            float(pose.position.x),
            float(pose.position.y),
            yaw_of_quat(quat.x, quat.y, quat.z, quat.w),
        )
        twist = msg.twist.twist
        self._odom_speed = (abs(float(twist.linear.x)), abs(float(twist.angular.z)))

    def _subscribe_model_pose(self):
        """Read the named model pose. The ROS bridge drops entity names."""
        try:
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node as GzNode
        except ImportError as exc:
            self.get_logger().error(f"gz python bindings missing: {exc}")
            return
        self._gz_node = GzNode()
        for topic in ("/world/floor/pose/info", "/world/floor/dynamic_pose/info"):
            ok = self._gz_node.subscribe(Pose_V, topic, self._on_model_pose)
            self.get_logger().info(f"gz pose subscribe {topic} ok={ok}")

    def _on_model_pose(self, msg):
        # gz transport thread. Store a finished tuple; the ROS thread reads it.
        samples = []
        for pose in msg.pose:
            quat = pose.orientation
            samples.append(
                (
                    pose.name,
                    float(pose.position.x),
                    float(pose.position.y),
                    float(pose.position.z),
                    yaw_of_quat(quat.x, quat.y, quat.z, quat.w),
                )
            )
        chosen = chassis_pose(samples)
        if chosen is None:
            return
        self._gz = (chosen[0], chosen[1], chosen[3], chosen[2])

    def _log_base_once(self):
        if self._base_logged or self._gz is None:
            return
        pose = self._gz
        self._base_logged = True
        self.get_logger().info(
            "gz base pose "
            f"x={pose[0]:.3f} y={pose[1]:.3f} z={pose[3]:.3f} yaw={pose[2]:.3f}"
        )

    def _on_gate(self):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_link"
        fresh = self._nav_twist is not None and (time.monotonic() - self._nav_mono) < 0.4
        if self._phase == "navigating" and fresh:
            message.twist = self._nav_twist
        self._cmd.publish(message)
        if self._phase == "printing":
            self._print_cmd_peak = max(
                self._print_cmd_peak,
                abs(message.twist.linear.x),
                abs(message.twist.angular.z),
            )

    def _on_tf(self):
        if self._gz is None or self._odom is None:
            return
        yaw = wrap_pi(self._gz[2] - self._odom[2])
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        rotated_x = cos_yaw * self._odom[0] - sin_yaw * self._odom[1]
        rotated_y = sin_yaw * self._odom[0] + cos_yaw * self._odom[1]
        message = TransformStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.child_frame_id = "odom"
        message.transform.translation.x = self._gz[0] - rotated_x
        message.transform.translation.y = self._gz[1] - rotated_y
        message.transform.translation.z = 0.0
        quat = quat_of_yaw(yaw)
        message.transform.rotation.x = quat[0]
        message.transform.rotation.y = quat[1]
        message.transform.rotation.z = quat[2]
        message.transform.rotation.w = quat[3]
        self._tf.sendTransform(message)
        self._tf_ready = True

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _spin_for(self, seconds):
        end = self._now() + seconds
        wall_end = time.monotonic() + max(5.0, seconds * 8.0)
        while self._now() < end and time.monotonic() < wall_end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)

    def _wait_future(self, future, timeout, label):
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                raise TimeoutError(label)
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result()

    def _arm_tuple(self):
        if any(name not in self._pos for name in ARM_JOINTS):
            return None
        return tuple(self._pos[name] for name in ARM_JOINTS)

    def _arm_speed(self):
        values = [abs(self._vel.get(name, 0.0)) for name in ARM_JOINTS]
        if not values:
            return None
        return max(values)

    def _gz_planar(self):
        if self._gz is None:
            return None
        return (self._gz[0], self._gz[1], self._gz[2])

    def _nozzle_world(self):
        joints = self._arm_tuple()
        if joints is None or self._gz is None:
            return None
        return arm_to_world(self._gz_planar(), fk_nozzle(joints), base_z=self._gz[3])

    def _span(self, t0, t1):
        base = None
        span = 0.0
        count = 0
        for stamp, positions in self._joint_hist:
            if stamp < t0 or stamp > t1:
                continue
            count += 1
            if base is None:
                base = positions
                continue
            span = max(span, max(abs(positions[name] - base[name]) for name in ARM_JOINTS))
        return span, count

    def _execute(self, kind):
        self._phase = "idle"
        self._base_intrusion = False
        self._rejected_linear = None
        self._arm_stopped = False
        self._arm_goals = 0
        self._print_cmd_peak = 0.0
        report_dir = os.path.join(_repo(), "artifacts", "floor", kind)
        os.makedirs(report_dir, exist_ok=True)
        report = None
        try:
            self._start_bag(report_dir)
            try:
                report = self._run(kind)
            except Exception as exc:
                self.get_logger().error(f"{kind} failed: {exc}")
                report = self._blank(kind, False, "exception")
                report["error"] = str(exc)
        except Exception as exc:
            self.get_logger().error(f"{kind} setup failed: {exc}")
            report = self._blank(kind, False, "exception")
            report["error"] = str(exc)
        finally:
            self._phase = "idle"
        report["path"] = os.path.join(report_dir, "report.json")
        self._write_json(report["path"], report)
        self._write_json(
            os.path.join(report_dir, "manifest.json"),
            {
                "commit": read_commit(_repo()),
                "check": kind,
                "check_kind": "simulated_floor_print",
                "camera_inspection": False,
                "result": "pass" if report["pass"] else "fail",
                "report": "report.json",
                "bag": "bag",
                "base_model": self._job["base_model"],
                "budgets_label": "sim-derived",
            },
        )
        try:
            self._stop_bag()
        except Exception as exc:
            self.get_logger().error(f"{kind} bag wait failed: {exc}")
            report["pass"] = False
            report["reason"] = "bag_wait"
            report["error"] = str(exc)
            self._write_json(report["path"], report)
        self._publish(self._done_line(kind, report))

    def _run(self, kind):
        if kind == "W":
            return self._run_w()
        if kind == "X":
            return self._run_x()
        if kind == "Y":
            return self._run_y()
        return self._blank(kind, False, "unknown_command")

    def _run_w(self):
        stations = []
        deposits = []
        for station in self._job["stations"]:
            self._publish(f"W station={station['index']} phase=navigating")
            outcome = self._visit(station, bias_m=0.0, kind="W")
            stations.append(outcome["record"])
            if not outcome["ok"]:
                report = self._blank("W", False, outcome["reason"])
                report["stations"] = stations
                report["failed_station"] = station["index"]
                return report
            deposits.append(outcome["deposits"])
        seams = []
        seam_pass = True
        for index in range(len(deposits) - 1):
            offset = seam_offset(
                deposits[index],
                deposits[index + 1],
                self._job["stations"][index + 1]["world_start"],
                self._job["stations"][index]["world_end"],
            )
            seams.append(None if offset is None else round(offset, 6))
            if offset is None or offset > budget_block()["seam_m"]:
                seam_pass = False
        commanded = [
            (station["world_start"], station["world_end"]) for station in self._job["stations"]
        ]
        flat = [point for segment in deposits for point in segment]
        fraction, samples = coverage_fraction(commanded, flat)
        violations = sum(int(station["violations"]) for station in stations)
        track_pass = all(station["track_pass"] for station in stations)
        loc_pass = all(station["localization_pass"] for station in stations)
        ok = (
            seam_pass
            and track_pass
            and loc_pass
            and violations == 0
            and fraction >= 0.99
            and len(stations) >= 3
            and self._job["path_length_m"] >= 2.0 * self._job["static_reach_m"]
        )
        report = self._blank("W", ok, None if ok else "floor_print")
        report["stations"] = stations
        report["seams_m"] = seams
        report["coverage_fraction"] = round(fraction, 6)
        report["coverage_samples"] = samples
        report["violations"] = violations
        report["deposits"] = [[_point(point) for point in segment] for segment in deposits]
        return report

    def _run_x(self):
        station = self._job["stations"][0]
        self._publish("X station=0 phase=navigating")
        if not self._navigate(station["pose"]):
            report = self._blank("X", False, self._nav_block or "navigation")
            report["failed_station"] = 0
            return report
        settle = self._settle()
        if settle is None:
            report = self._blank("X", False, "settle")
            report["failed_station"] = 0
            return report
        loc = self._localize(station, X_BIAS_M)
        if loc is None:
            report = self._blank("X", False, "no_pose")
            report["failed_station"] = 0
            return report
        goals_before = self._arm_goals
        if localization_ok(loc["xy"], loc["yaw"]):
            report = self._blank("X", False, "bias_within_gate")
            report["failed_station"] = 0
            report["localization_xy_m"] = loc["xy"]
            report["localization_yaw_rad"] = loc["yaw"]
            return report
        self._phase = "refused"
        t0 = self._now()
        self._spin_for(0.6)
        t1 = self._now()
        span, count = self._span(t0, t1)
        report = self._blank("X", False, "localization")
        report["failed_station"] = 0
        report["stations_run"] = 0
        report["localization_xy_m"] = round(loc["xy"], 6)
        report["localization_yaw_rad"] = round(loc["yaw"], 6)
        report["refusal"] = {
            "t0": round(t0, 6),
            "t1": round(t1, 6),
            "span_rad": None if count < 2 else round(span, 6),
            "samples": count,
            "arm_goals": self._arm_goals - goals_before,
            "no_motion_budget_rad": NO_MOTION_JOINT_SPAN_RAD,
        }
        return report

    def _run_y(self):
        station = self._job["stations"][0]
        self._publish("Y station=0 phase=navigating")
        outcome = self._visit(station, bias_m=0.0, kind="Y")
        record = outcome["record"]
        stopped = bool(record.get("arm_stopped"))
        reason = outcome["reason"] or "base_motion_not_injected"
        report = self._blank("Y", False, reason)
        report["stations"] = [record]
        report["failed_station"] = 0
        report["stations_run"] = 0
        report["arm_stopped"] = stopped
        report["violations"] = int(record.get("violations") or 0)
        report["rejected_linear_x"] = self._rejected_linear
        report["print_cmd_peak"] = round(self._print_cmd_peak, 6)
        report["later_stations_run"] = False
        return report

    def _visit(self, station, bias_m, kind):
        record = {
            "index": station["index"],
            "nav_pass": False,
            "settle_s": None,
            "localization_xy_m": None,
            "localization_yaw_rad": None,
            "localization_pass": False,
            "track_pass": False,
            "track_peak_m": None,
            "track_rms_m": None,
            "violations": 0,
            "still_peak_xy_m": None,
            "still_peak_yaw_rad": None,
            "arm_stopped": False,
        }
        if not self._navigate(station["pose"]):
            return {
                "ok": False,
                "reason": self._nav_block or "navigation",
                "record": record,
                "deposits": [],
            }
        record["nav_pass"] = True
        settle = self._settle()
        if settle is None:
            return {"ok": False, "reason": "settle", "record": record, "deposits": []}
        record["settle_s"] = round(settle, 3)
        loc = self._localize(station, bias_m)
        if loc is None:
            return {"ok": False, "reason": "no_pose", "record": record, "deposits": []}
        record["localization_xy_m"] = round(loc["xy"], 6)
        record["localization_yaw_rad"] = round(loc["yaw"], 6)
        record["localization_pass"] = localization_ok(loc["xy"], loc["yaw"])
        if not record["localization_pass"]:
            return {"ok": False, "reason": "localization", "record": record, "deposits": []}
        printed = self._print_segment(station, loc, kind)
        record["violations"] = printed["violations"]
        record["still_peak_xy_m"] = None if printed["peak_xy"] is None else round(printed["peak_xy"], 6)
        record["still_peak_yaw_rad"] = (
            None if printed["peak_yaw"] is None else round(printed["peak_yaw"], 6)
        )
        record["arm_stopped"] = printed["stopped"]
        deposits = printed["deposits"]
        if printed["stopped"]:
            return {
                "ok": False,
                "reason": "base_motion_while_printing",
                "record": record,
                "deposits": deposits,
            }
        commanded = sample_segment(station["world_start"], station["world_end"])
        track = tracking_error(commanded, deposits)
        record["track_pass"] = bool(track["pass"])
        record["track_peak_m"] = None if track["peak_m"] is None else round(track["peak_m"], 6)
        record["track_rms_m"] = None if track["rms_m"] is None else round(track["rms_m"], 6)
        if not printed["reached"]:
            return {"ok": False, "reason": "segment_unreachable", "record": record, "deposits": deposits}
        if not track["pass"]:
            return {"ok": False, "reason": "tracking", "record": record, "deposits": deposits}
        if record["violations"]:
            return {"ok": False, "reason": "base_moved_while_printing", "record": record, "deposits": deposits}
        return {"ok": True, "reason": None, "record": record, "deposits": deposits}

    def _fresh_map_tf(self):
        """Stamp map->odom now. The base is stopped, so the pose is current."""
        self._on_tf()
        for _ in range(4):
            rclpy.spin_once(self, timeout_sec=0.02)
        self._on_tf()

    def _link_current(self, parent, child):
        """True when parent->child is in the buffer at the current sim time.

        Time() is the latest sample. A missing frame raises, which is the
        map-frame failure. The age check uses the existing 2 s tolerance so
        a stamp a few milliseconds behind now still counts as current.
        """
        try:
            stamped = self._tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
        except Exception:
            return False
        stamp = stamped.header.stamp
        stamp_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9
        return tf_stamp_is_current(stamp_s, self._now())

    def _refresh_lifecycle(self):
        """Poll get_state. Keep the last completed reply while one is in flight."""
        for name, client in self._life_clients.items():
            pending = self._life_pending.get(name)
            if pending is not None and pending.done():
                self._life_pending[name] = None
                if pending.exception() is None:
                    result = pending.result()
                    self._life_active[name] = (
                        result is not None
                        and int(result.current_state.id) == State.PRIMARY_STATE_ACTIVE
                    )
            if self._life_pending.get(name) is None and client.service_is_ready():
                self._life_pending[name] = client.call_async(GetState.Request())

    def _nav_gaps(self):
        active = {name for name, ready in self._life_active.items() if ready}
        return missing_nav_readiness(
            map_odom=self._link_current("map", "odom"),
            odom_base=self._link_current("odom", "base_link"),
            active=active,
            localization_published=self._gz is not None,
        )

    def _wait_nav_ready(self):
        """Poll until the chain, the nodes, and localization are ready.

        Returns None when they are, or an error that names the gaps. The
        spin receives TF and lifecycle replies. It is not a sleep before a
        goal, and a failed goal is not sent again.
        """
        deadline = time.monotonic() + NAV_READY_TIMEOUT_S
        announced = None
        gaps = self._nav_gaps()
        while rclpy.ok():
            self._on_tf()
            self._refresh_lifecycle()
            gaps = self._nav_gaps()
            if not gaps:
                return None
            text = ", ".join(gaps)
            if text != announced:
                self.get_logger().info(f"waiting for nav readiness; missing {text}")
                announced = text
            if time.monotonic() >= deadline:
                break
            rclpy.spin_once(self, timeout_sec=0.05)
        return nav_readiness_error(gaps)

    def _navigate(self, pose):
        self._phase = "navigating"
        self._nav_block = None
        error = self._wait_nav_ready()
        if error is not None:
            self._nav_block = error
            self.get_logger().error(error)
            self._phase = "idle"
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = float(pose[0])
        goal.pose.pose.position.y = float(pose[1])
        goal.pose.pose.position.z = 0.0
        quat = quat_of_yaw(float(pose[2]))
        goal.pose.pose.orientation.x = quat[0]
        goal.pose.pose.orientation.y = quat[1]
        goal.pose.pose.orientation.z = quat[2]
        goal.pose.pose.orientation.w = quat[3]
        # One send. A reject, a timeout, or any result other than success
        # fails the check. Do not send the goal again.
        self._fresh_map_tf()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        try:
            send = self._nav.send_goal_async(goal)
            handle = self._wait_future(send, 5.0, "nav goal was not acknowledged")
        except TimeoutError:
            handle = None
        if handle is None or not handle.accepted:
            self.get_logger().error("nav goal rejected after readiness")
            self._phase = "idle"
            return False
        result_future = handle.get_result_async()
        try:
            wrapped = self._wait_future(result_future, 120.0, "nav timed out")
        except TimeoutError:
            self.get_logger().error("nav goal timed out after readiness")
            self._phase = "idle"
            return False
        if wrapped is not None and int(wrapped.status) == GoalStatus.STATUS_SUCCEEDED:
            self._phase = "settling"
            return True
        self.get_logger().error("nav goal failed after readiness")
        self._phase = "idle"
        return False

    def _settle(self):
        self._phase = "settling"
        quiet_since = None
        started = self._now()
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            speed = self._odom_speed
            now = self._now()
            if speed is None:
                quiet_since = None
                continue
            if speed[0] <= SETTLE_SPEED_M_S and speed[1] <= SETTLE_YAW_RAD_S:
                if quiet_since is None:
                    quiet_since = now
                elif now - quiet_since >= SETTLE_HOLD_S:
                    return now - started
            else:
                quiet_since = None
        return None

    def _localize(self, station, bias_m):
        true_pose = self._gz_planar()
        if true_pose is None or self._gz is None:
            return None
        reading = marker_reading(true_pose, station["marker_pose"], bias_m)
        xy_m, yaw_rad = planar_error(reading, true_pose)
        return {
            "true": true_pose,
            "reading": reading,
            "xy": xy_m,
            "yaw": yaw_rad,
            "z": self._gz[3],
        }

    def _print_segment(self, station, loc, kind):
        empty = {
            "stopped": False,
            "reached": False,
            "violations": 0,
            "peak_xy": 0.0,
            "peak_yaw": 0.0,
            "deposits": [],
        }
        arm_start = world_to_arm(loc["reading"], station["world_start"], base_z=loc["z"])
        arm_end = world_to_arm(loc["reading"], station["world_end"], base_z=loc["z"])
        current = self._arm_tuple() or (0.0, 0.0, 0.0, 0.0, 0.0)
        self._phase = "approach"
        self._send_arm([current, PRINT_SEED], self._lerp_time(current, PRINT_SEED), deposit=False)
        if self._base_intrusion:
            empty["stopped"] = self._finish_stop()
            return empty
        measured = self._arm_tuple() or PRINT_SEED
        tip = fk_nozzle(measured)
        if dist3(tip, arm_start) > 0.003:
            samples, achieved = walk_line(measured, tip, arm_start)
            if dist3(achieved, arm_start) > 0.008:
                return empty
            self._send_arm(samples, max(0.4, dist3(tip, arm_start) / PRINT_SPEED_M_S), deposit=False)
            measured = samples[-1]
            if self._base_intrusion:
                empty["stopped"] = self._finish_stop()
                return empty
        samples, achieved = walk_line(measured, arm_start, arm_end)
        reached = dist3(arm_start, achieved) >= 0.9 * float(station["length_m"])
        self._phase = "printing"
        if kind == "Y":
            self._publish(f"Y printing station={station['index']}")
        else:
            self._publish(f"{kind} printing station={station['index']}")
        motion = self._send_arm(
            samples,
            max(1.0, float(station["length_m"]) / PRINT_SPEED_M_S),
            deposit=True,
        )
        if motion["stopped"]:
            motion["reached"] = False
            return motion
        self._phase = "lift"
        current = self._arm_tuple() or samples[-1]
        zeros = (0.0, 0.0, 0.0, 0.0, 0.0)
        self._send_arm([current, zeros], self._lerp_time(current, zeros), deposit=False)
        motion["reached"] = reached
        return motion

    def _lerp_time(self, start, end):
        peak = max(abs(float(start[index]) - float(end[index])) for index in range(5))
        return max(0.8, peak / 0.5)

    def _send_arm(self, samples, duration, deposit):
        points = [tuple(float(value) for value in sample) for sample in samples]
        if len(points) == 1:
            points = [points[0], points[0]]
        trajectory = JointTrajectory()
        trajectory.joint_names = list(ARM_JOINTS)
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
        goal.trajectory.header.stamp = (
            self.get_clock().now() + rclpy.duration.Duration(seconds=0.3)
        ).to_msg()
        self._arm_goals += 1
        send = self._arm.send_goal_async(goal)
        handle = self._wait_future(send, 30.0, "arm goal was not acknowledged")
        if handle is None or not handle.accepted:
            raise RuntimeError("arm trajectory was rejected")
        self._arm_handle = handle
        if deposit and self._base_intrusion:
            self._safe_stop(handle)
            return {
                "stopped": True,
                "reached": False,
                "violations": 0,
                "peak_xy": 0.0,
                "peak_yaw": 0.0,
                "deposits": [],
            }
        result_future = handle.get_result_async()
        pose0 = self._gz_planar()
        deposits = []
        violations = 0
        peak_xy = 0.0
        peak_yaw = 0.0
        deadline = time.monotonic() + max(60.0, total * 8.0)
        while not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.01)
            if deposit and self._base_intrusion:
                self._safe_stop(handle)
                return {
                    "stopped": True,
                    "reached": False,
                    "violations": violations,
                    "peak_xy": peak_xy,
                    "peak_yaw": peak_yaw,
                    "deposits": deposits,
                }
            if deposit:
                world = self._nozzle_world()
                if world is not None:
                    deposits.append(world)
                drift = None
                now = self._gz_planar()
                if pose0 is not None and now is not None:
                    drift = planar_error(now, pose0)
                if drift is not None:
                    peak_xy = max(peak_xy, drift[0])
                    peak_yaw = max(peak_yaw, drift[1])
                    if drift[0] > STILL_XY_M or drift[1] > STILL_YAW_RAD:
                        violations += 1
            if time.monotonic() > deadline:
                handle.cancel_goal_async()
                raise TimeoutError("arm trajectory timed out")
        wrapped = result_future.result()
        if int(wrapped.status) not in (
            GoalStatus.STATUS_SUCCEEDED,
            GoalStatus.STATUS_CANCELED,
        ):
            self.get_logger().warn(f"arm trajectory status {wrapped.status}")
        return {
            "stopped": False,
            "reached": False,
            "violations": violations,
            "peak_xy": peak_xy,
            "peak_yaw": peak_yaw,
            "deposits": deposits,
        }

    def _safe_stop(self, handle):
        self._phase = "stopping"
        try:
            cancel = handle.cancel_goal_async()
            self._wait_future(cancel, 5.0, "arm cancel")
        except Exception as exc:
            self.get_logger().warn(f"arm cancel failed: {exc}")
        self._spin_for(0.3)
        self._arm_stopped = self._hold_here()

    def _finish_stop(self):
        self._phase = "stopping"
        self._arm_stopped = self._hold_here()
        return self._arm_stopped

    def _hold_here(self):
        current = self._arm_tuple()
        if current is None:
            return False
        try:
            self._send_arm([current, current], 0.4, deposit=False)
        except Exception as exc:
            self.get_logger().warn(f"arm hold failed: {exc}")
        self._spin_for(0.3)
        speed = self._arm_speed()
        return speed is not None and speed <= 0.05

    def _blank(self, kind, passed, reason):
        return {
            "check": kind,
            "check_kind": "simulated_floor_print",
            "camera_inspection": False,
            "pass": bool(passed),
            "reason": reason,
            "base_model": self._job["base_model"],
            "base_model_note": self._job["base_model_note"],
            "datum_kind": self._job["datum_kind"],
            "datum_note": self._job["datum_note"],
            "nav_kind": self._job["nav_kind"],
            "map_note": self._job["map_note"],
            "mount_xyz_m": list(self._job["mount_xyz_m"]),
            "placeholder_geometry": True,
            "static_reach_m": round(self._job["static_reach_m"], 6),
            "segment_m": round(self._job["segment_m"], 6),
            "overlap_m": round(self._job["overlap_m"], 6),
            "path_length_m": round(self._job["path_length_m"], 6),
            "station_count": len(self._job["stations"]),
            "budgets": budget_block(),
            "stations": [],
            "seams_m": [],
            "violations": 0,
            "arm_goals": self._arm_goals,
        }

    def _done_line(self, kind, report):
        reason = report.get("reason") or "none"
        parts = [
            f"{kind} done",
            f"pass={str(bool(report['pass'])).lower()}",
            f"reason={reason}",
            f"report={report['path']}",
        ]
        refusal = report.get("refusal")
        if refusal:
            parts.append(f"t0={refusal['t0']:.3f}")
            parts.append(f"t1={refusal['t1']:.3f}")
            parts.append(f"arm_goals={refusal['arm_goals']}")
        if kind == "Y":
            parts.append(f"arm_stopped={str(bool(report.get('arm_stopped'))).lower()}")
            parts.append(f"violations={int(report.get('violations') or 0)}")
        return " ".join(parts)

    def _qos_block(self, reliability, depth):
        return [
            "  history: keep_last",
            f"  depth: {depth}",
            f"  reliability: {reliability}",
            "  durability: volatile",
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
        end = time.monotonic() + max(0.0, float(seconds))
        while time.monotonic() < end and rclpy.ok():
            remaining = end - time.monotonic()
            if remaining <= 0.0:
                break
            rclpy.spin_once(self, timeout_sec=min(0.05, remaining))

    def _read_bag_log(self):
        path = getattr(self, "_bag_log_path", None)
        if not path:
            return ""
        try:
            with open(path, encoding="utf-8", errors="replace") as handle:
                return handle.read()
        except OSError:
            return ""

    def _bag_exited(self):
        proc = getattr(self, "_bag", None)
        return proc is None or proc.poll() is not None

    def _start_bag(self, report_dir):
        bag_dir = os.path.join(report_dir, "bag")
        if os.path.exists(bag_dir):
            shutil.rmtree(bag_dir)
        topics = (
            "/joint_states",
            "/clock",
            STATUS_TOPIC,
            ODOM_TOPIC,
            BASE_CMD_TOPIC,
        )
        qos_path = os.path.join(report_dir, "bag_qos.yaml")
        lines = ["/joint_states:"]
        lines += self._qos_block("best_effort", 100)
        lines.append("/clock:")
        lines += self._qos_block("best_effort", 100)
        for topic in (STATUS_TOPIC, ODOM_TOPIC, BASE_CMD_TOPIC):
            lines.append(f"{topic}:")
            lines += self._qos_block("reliable", 50)
        lines.append("")
        with open(qos_path, "w", encoding="utf-8") as handle:
            handle.write("\n".join(lines))
        log_path = os.path.join(report_dir, "bag_record.log")
        self._bag_log_path = log_path
        self._bag_log = open(log_path, "w", encoding="utf-8", buffering=1)
        self._bag_dir = bag_dir
        # X reads /joint_states. Odom, cmd_vel, floor status, and clock are
        # recorded and are not message-required for the stop gate.
        self._bag_message_topics = ("/joint_states",)
        self._bag_counts = None
        env = os.environ.copy()
        env["PYTHONUNBUFFERED"] = "1"
        self._bag = subprocess.Popen(
            recorder_command(
                [
                    "ros2",
                    "bag",
                    "record",
                    "-s",
                    "mcap",
                    "-o",
                    bag_dir,
                    "--qos-profile-overrides-path",
                    qos_path,
                    *topics,
                ]
            ),
            stdout=self._bag_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            env=env,
        )
        wait_for_subscriptions(
            topics,
            self._read_bag_log,
            now=time.monotonic,
            sleep=self._bag_sleep,
            poll_exited=self._bag_exited,
        )
        self._bag_counts = {"/joint_states": 0}

    def _stop_bag(self):
        proc = getattr(self, "_bag", None)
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
                    poll_exited=self._bag_exited,
                )
        except Exception as exc:
            error = exc
        finally:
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
            log = getattr(self, "_bag_log", None)
            if log is not None:
                log.close()
                self._bag_log = None
            self._bag = None
        if error is not None:
            raise error

    def _write_json(self, path, document):
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(document, handle, indent=2, sort_keys=True)
            handle.write("\n")


def main():
    rclpy.init()
    node = FloorCoordinator()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_bag()
        node.destroy_node()
        rclpy.shutdown()

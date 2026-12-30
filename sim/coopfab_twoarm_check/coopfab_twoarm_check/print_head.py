# SPDX-License-Identifier: Apache-2.0
"""Fake print head: nozzle TCPs trace a short line in the shared band.

No filament, melt, or extrusion physics. While a nozzle is on its
toolpath the node appends the measured TCP to a LINE_STRIP marker on
/coopfab/deposited_path. One arm is in the band at a time; the other
stays outside it.

The line is a damped Jacobian walk on /compute_fk, 2 mm at a time.
MoveIt's ComputeCartesianPath stops after one 5 mm step on this 5-DOF
chain because setFromIK is called with a zero timeout.

Check H: while the right arm is on that line, deactivating the parked
arm's joint_trajectory_controller makes this node cancel the moving
arm's FollowJointTrajectory goal. Commanded motion then stops.
"""

import math
import os
import time
import traceback

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Point, Pose, PoseStamped
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker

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

    def _on_command(self, msg):
        self._command = msg.data.strip()

    def _publish(self, text):
        print(f"print_head: {text}", flush=True)
        msg = String()
        msg.data = text
        self._status_pub.publish(msg)
        log_dir = os.path.join(REPO, "artifacts", "logs")
        os.makedirs(log_dir, exist_ok=True)
        with open(os.path.join(log_dir, "print_head.log"), "a", encoding="utf-8") as handle:
            handle.write(text + "\n")

    def _spin_once(self):
        # Constant timeout so the executor keeps walking the current ready
        # set down to service clients instead of rebuilding it.
        self._executor.spin_once(timeout_sec=0.05)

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
                return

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

    def _valid(self, joints):
        request = GetStateValidity.Request()
        request.robot_state = self._state_msg(joints)
        request.group_name = ""
        response = self._call(self._validity_client, request, 30.0)
        return bool(response.valid)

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

    def _append_deposit(self, point):
        item = Point()
        item.x, item.y, item.z = (float(point[0]), float(point[1]), float(point[2]))
        self._deposit_points.append(item)
        self._marker.header.stamp = self.get_clock().now().to_msg()
        self._marker.points = list(self._deposit_points)
        self._deposit_pub.publish(self._marker)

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
        response = self._call(self._plan_client, request, 60.0)
        code = response.motion_plan_response.error_code.val
        trajectory = response.motion_plan_response.trajectory.joint_trajectory
        if code != 1 or not trajectory.points:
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

    def _jacobian_line(self, side, start, end, seed):
        """Walk the nozzle along the segment. Stop when a step leaves the line.

        Knots are 2 mm apart. A step is kept when the TCP stays within 4 mm
        of the segment, inside the band, and closer to the end.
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
                _dist(current, target) <= 0.0015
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
            if _dist(actual, end) > _dist(achieved, end) - 0.0005:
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

    def _stamp_and_send(self, side, trajectory, deposit, segment, fault_watch):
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
                    actual = self._measured_tcp(side)
                    if actual is not None:
                        self._append_deposit(actual)
                        errors.append(_dist(actual, desired))
            if fault_watch is not None and not announced and elapsed >= 0.0:
                start, end = segment
                self._publish(
                    "H motion started "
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
                        f"H fault seen watch={watch_name} state={watched} "
                        f"t_fault_sim_s={t_fault:.6f}"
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
        if fault_watch is not None:
            if stop_dt is None or fault_time is None or quiet_since is None:
                raise RuntimeError("H motion finished before the arm fault was injected")
            # Same definition the launch test logs as dt_sim_s: sim clock at
            # the first inactive controller sample, to sim clock at the first
            # sample with peak |velocity| <= VEL_STOP_RAD_S.
            t_fault = round(fault_time.nanoseconds / 1e9, 6)
            t_stop = round(quiet_since.nanoseconds / 1e9, 6)
            stop_dt = round(t_stop - t_fault, 6)
            self._publish(
                f"H stopped moving={side} dt_sim_s={stop_dt:.6f} "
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

    def run(self):
        self._wait_ready()
        self._publish("ready")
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
        while rclpy.ok():
            self._spin_once()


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

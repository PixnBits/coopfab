# SPDX-License-Identifier: Apache-2.0
"""Shared-part coordinator. One floor, two bases, one single-layer part.

Subclass of the fleet coordinator so checks Z, AA, and AB keep their
node. Fleet command and inject are ignored here. The shared job uses
its own topics and does not dispatch station work.

Arms are spawned at the print seed by the shared launch. This node does
not send a seed trajectory before the alignment gate. A refusal sends
no arm goal at all.
"""

import json
import math
import os
import shutil
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Float64, String

from coopfab_twoarm_check.bag_wait import (
    count_closed_topics,
    recorder_command,
    require_recorded_messages,
    wait_for_messages,
    wait_for_subscriptions,
)
from coopfab_twoarm_check.fleet_budget import ARM_CLEARANCE_M, BASE_SEPARATION_M, CHECK_LIMIT_S
from coopfab_twoarm_check.fleet_geom import (
    FLEET_NAME,
    _point_box_distance,
    center_distance,
    chassis_overlap,
)
from coopfab_twoarm_check.fleet_logic import (
    detection_within_bound,
    obstacle_closure,
)
from coopfab_twoarm_check.fleet_node import (
    STATUS_QOS,
    TASK_REQUESTS,
    TASK_RESPONSES,
    FleetCoordinator,
    _qos_block,
    _repo,
    _write_json,
)
from coopfab_twoarm_check.fleet_tasks import direct_goto
from coopfab_twoarm_check.floor_geom import (
    PRINT_SEED,
    PRINT_SPEED_M_S,
    SETTLE_HOLD_S,
    SETTLE_SPEED_M_S,
    SETTLE_YAW_RAD_S,
    STILL_XY_M,
    STILL_YAW_RAD,
    arm_to_world,
    dist3,
    fk_nozzle,
    planar_error,
)
from coopfab_twoarm_check.loop import read_commit
from coopfab_twoarm_check.shared_align import synthesize_readings
from coopfab_twoarm_check.shared_part import (
    AI_INJECTION_M,
    ALIGN_DISAGREEMENT_M,
    CHECKPOINT_WRITE_S,
    COVERAGE_MIN,
    FORWARDED_MAG_M_S,
    INNER_TRIGGER_M,
    LABEL_PLACEMENT,
    MIN_DRIVE_M,
    NO_MOTION_HOLD_S,
    PART_ID,
    PART_POSE,
    POST_STOP_HOLD_S,
    SEAM_LOCK_WAIT_S,
    SIMULTANEOUS_EXTRUDE_S,
    STOP_TRAVEL_M,
    STOPPED_JOINT_SPEED_RAD_S,
    SURVIVOR_STOP_S,
    SharedJob,
    band_exit_decision,
    budget_block,
    in_seam_band,
    in_station_window,
    joint_metrics,
    load_checkpoint,
    record_cell_endpoint,
    mount_world,
    path_in_arm,
    score_cell,
    seam_manifest,
    tooth_report,
    trajectory_clearance,
    write_checkpoint,
    align_twist_local,
)

SHARED_STATUS = "/coopfab/shared_status"
SHARED_COMMAND = "/coopfab/shared_command"
SHARED_INJECT = "/coopfab/shared_inject"
CHECKS = ("AD", "AE", "AF", "AG", "AI")
# Leave twenty seconds for the report write inside the 420 s check limit.
CHECK_WALL_S = CHECK_LIMIT_S - 20.0
ARM_WAIT_WALL_S = 30.0


def _extrusion_topic(name):
    return f"/{name}/coopfab/extrusion"


def _bag_topics():
    return [
        "/clock",
        SHARED_STATUS,
        TASK_REQUESTS,
        TASK_RESPONSES,
        "/base_a/joint_states",
        "/base_b/joint_states",
        "/base_a/mobile_base_controller/odom",
        "/base_b/mobile_base_controller/odom",
        "/base_a/mobile_base_controller/cmd_vel",
        "/base_b/mobile_base_controller/cmd_vel",
        _extrusion_topic("base_a"),
        _extrusion_topic("base_b"),
    ]


class SharedPartCoordinator(FleetCoordinator):
    """Drive, align, and print one shared part. Fleet mode stays idle."""

    def __init__(self):
        super().__init__()
        from coopfab_twoarm_check.shared_part import build_shared_layout

        self._layout = build_shared_layout()
        self._wp = {item["name"]: item for item in self._layout["waypoints"]}
        self._shared_pub = self.create_publisher(String, SHARED_STATUS, STATUS_QOS)
        self.create_subscription(String, SHARED_COMMAND, self._on_shared_command, STATUS_QOS)
        self.create_subscription(String, SHARED_INJECT, self._on_shared_inject, STATUS_QOS)
        self._extrude_pub = {
            name: self.create_publisher(Float64, _extrusion_topic(name), 10) for name in ("base_a", "base_b")
        }
        self._step = "boot"
        self._queue = []
        self._job = None
        self._finished = False
        self._wall_t0 = None
        self._reset_run()

    def _reset_run(self):
        self._motion = {}
        self._decision = None
        self._truth = None
        self._align_log = []
        self._parked = {}
        self._drive_from = {}
        self._driven = {}
        self._quiet_since = None
        self._settle_t0 = None
        self._align_t0 = None
        self._gate_wall = None
        self._print_t0 = None
        self._motion_guard = 0.0
        self._motion_hit = None
        self._drift_latched = False
        self._forwarded_peak = 0.0
        self._both_extrude = 0.0
        self._af_announced = False
        self._inner_announced = False
        self._lock_wait_t = None
        self._arm_fault = None
        self._stop_reason = None
        self._stop_origin = None
        self._stop_marks = {}
        self._want_checkpoint = False
        self._checkpoint_path = None
        self._checkpoint_t = None
        self._checkpoint_bytes = None
        self._dropout = None
        self._dropout_handled = False
        self._shared_cancelled = False
        self._observe_until = None
        self._observe_t1 = None
        self._observe_wall = None
        self._ae_t0 = None
        self._ae_t1 = None
        self._ae_submitted = False
        self._ae_refuse_t = None
        self._ae_wall = None
        self._ae_announced = False
        self._ae_wait_wall = None
        self._stale = []
        self._stale_seen = 0
        self._timeline = []
        self._still_xy = {}
        self._still_yaw = {}
        self._min_base = None
        self._min_nozzle = None
        self._min_arm = None
        self._collisions = 0
        self._zone_violations = 0
        self._fallback_stops = 0
        self._collision_latched = False
        self._sep_latched = False
        self._arm_goals0 = 0
        self._setup_plan = None
        self._setup_sent = False
        self._setup_wall = None
        self._closed_lanes = []
        self._detected = {}
        self._fail_reason = None
        self._nav_log = []
        self._score_reason = None

    def _on_command(self, msg):
        """Fleet commands must not start check Z."""

    def _on_inject(self, msg):
        """Fleet inject must not touch the station ledger."""

    def _on_failsafe(self, slot, msg):
        """Stop the heartbeat, and do not treat the cancelled path as a cell."""
        command = msg.data.strip().lower()
        if command == "stop" and self._check in CHECKS:
            slot._shared_cancel = True
            state = self._motion.get(slot.name)
            if state is not None:
                state["extruding"] = False
            if slot.name not in self._stop_marks:
                self._stop_marks[slot.name] = {
                    "t": self._now(),
                    "nozzle": self._nozzle(slot),
                    "travel_m": 0.0,
                }
        super()._on_failsafe(slot, msg)

    def _align_command(self, slot):
        park = self._layout["parks"][slot.name]
        if slot.gz is None:
            return 0.0, 0.0
        return align_twist_local(slot.gz[:3], park)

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
            if self._print_t0 is not None and self._step in ("print", "stopping", "observe"):
                self._forwarded_peak = max(self._forwarded_peak, abs(float(message.twist.linear.x)))

    def _begin_nav(self, slot, payload, execution):
        wanted = self._layout["waypoints_by_robot"][slot.name]
        name = payload.get("name") or ""
        if self._step != "drive" or name not in (wanted, ""):
            slot.execution = execution
            self._finish_execution(slot)
            self._timeline.append({"kind": "ignored_nav", "robot": slot.name, "waypoint": name, "t": self._now()})
            return
        super()._begin_nav(slot, payload, execution)

    def _begin_action(self, slot, payload, execution):
        slot.execution = execution
        self._finish_execution(slot)
        self._timeline.append({"kind": "ignored_action", "robot": slot.name, "t": self._now()})

    def _finish(self, passed, reason):
        if self._check in CHECKS:
            self._finish_shared(bool(passed), reason)
            return
        super()._finish(passed, reason)

    def _fail_print(self, slot, reason):
        self._arm_fault = (slot.name, reason)
        self.get_logger().error(f"{slot.name} shared arm {reason}")

    def _on_dropout(self, slot, now):
        if self._dropout_handled or self._finished:
            return
        delay = None if slot.last_hb is None else now - slot.last_hb
        self._timeline.append(
            {
                "kind": "heartbeat_loss",
                "robot": slot.name,
                "t": now,
                "last_hb": slot.last_hb,
                "delay_s": delay,
            }
        )
        printing = self._job is not None and (self._job.printing or self._step == "print")
        if self._check != "AG" or not printing:
            if self._check and not self._finished:
                self._score_reason = "peer_dropout"
                self._finish_shared(False, "peer_dropout")
            return
        self._dropout_handled = True
        self._dropout = {
            "who": slot.name,
            "t": now,
            "last_hb": slot.last_hb,
            "injection_t": slot.failsafe_t,
            "delay_s": delay,
            "within_bound": delay is not None and detection_within_bound(slot.last_hb, now),
        }
        self._publish_shared(f"AG detected robot={slot.name} t={now:.3f}")
        self._set_commission(slot, False)
        closure = {"lanes": [], "waypoints": [], "lane_names": []}
        if slot.gz is not None:
            closure = obstacle_closure(self._layout, slot.gz)
        self._close_obstacle_lanes(slot, closure)
        self._dropout["closure"] = {
            "lanes": list(closure.get("lanes") or []),
            "waypoints": list(closure.get("waypoints") or []),
            "lane_names": list(closure.get("lane_names") or []),
        }
        if not self._shared_cancelled:
            self._cancel_live(slot)
            self._shared_cancelled = True
        self._job.note_dropout(slot.name)
        self._begin_stop("peer_dropout", checkpoint=True, origin=slot.failsafe_t or now)

    def _cancel_live(self, slot):
        live = ""
        more = slot.robot.more() if slot.robot is not None else None
        if more is not None:
            try:
                live = more.current_task_id() or ""
            except Exception:
                live = ""
        cancelled = []
        for task_id in (live, slot.task_id):
            text = str(task_id or "")
            if text and text not in cancelled:
                self._cancel_rmf(slot, text)
                cancelled.append(text)
        self._timeline.append({"kind": "cancel_task", "robot": slot.name, "ids": cancelled, "t": self._now()})

    def _on_shared_command(self, msg):
        text = msg.data.strip()
        if text not in CHECKS:
            return
        if self._check == text or text in self._queue:
            return
        if self._step not in ("boot", "idle"):
            return
        self._queue.append(text)

    def _on_shared_inject(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            self._publish_shared("reject stale malformed")
            return
        op = str(payload.get("op") or "")
        if op not in ("stale_command", "stale_completion"):
            self._publish_shared(f"reject stale op={op}")
            return
        if self._job is None:
            self._publish_shared("reject stale missing")
            return
        generation = payload.get("generation")
        job_id = payload.get("job_id")
        if generation is None or job_id is None:
            self._publish_shared("reject stale missing")
            return
        before = self._checkpoint_bytes
        accepted = self._job.accept_message(int(generation), str(job_id), op)
        after = self._read_checkpoint_bytes()
        changed = before is not None and after != before
        self._stale.append(
            {
                "op": op,
                "generation": int(generation),
                "job_id": str(job_id),
                "accepted": bool(accepted),
                "checkpoint_changed": bool(changed),
            }
        )
        if not accepted and not changed:
            self._stale_seen += 1
        word = "accept" if accepted else "reject"
        self._publish_shared(f"{word} {op} generation={int(generation)}")

    def _publish_shared(self, text):
        message = String()
        message.data = text
        self._shared_pub.publish(message)
        self._note_bag(SHARED_STATUS)
        self.get_logger().info(text)

    def _publish_extrusion(self):
        for name, publisher in self._extrude_pub.items():
            message = Float64()
            state = self._motion.get(name) or {}
            message.data = 1.0 if state.get("extruding") else 0.0
            publisher.publish(message)
            self._note_bag(_extrusion_topic(name))

    def _tick(self):
        self._publish_tf()
        self._refresh_lifecycle()
        now = self._now()
        dt = 0.0
        if self._prev_sim is not None:
            delta = now - self._prev_sim
            if 0.0 < delta < 1.0:
                dt = delta
        self._prev_sim = now
        self._watch_separation(now)
        self._mark_registered()
        self._watch_dropouts(now)
        self._drain()
        for slot in self._slots.values():
            self._advance(slot, now)
        self._publish_extrusion()
        if not self._ready:
            self._tick_ready()
            return
        if self._step == "idle" and self._queue:
            self._start_check(self._queue.pop(0))
            return
        if (
            self._check
            and not self._finished
            and self._wall_t0 is not None
            and time.monotonic() - self._wall_t0 > CHECK_WALL_S
        ):
            self._finish_shared(False, "timeout")
            return
        if dt and self._step == "print" and self._both_extruding():
            self._both_extrude += dt
        self._observe_band()
        self._watch_still()
        self._watch_injected_stop(now)
        self._track_fault_travel()
        if self._check == "AF" and self._step == "print" and self._both_extruding() and not self._af_announced:
            self._af_announced = True
            self._publish_shared("AF both_extruding")
            self._timeline.append({"kind": "both_extruding", "t": now})
        handler = {
            "drive": self._tick_drive,
            "align": self._tick_align,
            "settle": self._tick_settle,
            "gate": self._tick_gate,
            "ae": self._tick_ae,
            "ai": self._tick_ai,
            "print": self._tick_print,
            "stopping": self._tick_stop,
            "observe": self._tick_observe,
            "setup_seed": self._tick_setup,
        }.get(self._step)
        if handler is not None:
            handler(now)

    def _tick_ready(self):
        text, timed_out = self._readiness()
        if text is None:
            self._ready = True
            self._step = "idle"
            self._mode = "idle"
            for slot in self._slots.values():
                self.get_logger().info(f"shared seed {slot.name} joints={self._arm_tuple(slot)}")
            self._publish_shared("shared ready")
            return
        now_wall = time.monotonic()
        if now_wall - getattr(self, "_ready_log_t", 0.0) >= 5.0:
            self._ready_log_t = now_wall
            self.get_logger().warn(text)
        if timed_out:
            self._publish_shared(text)
            self._fail_reason = text

    def _start_check(self, kind):
        self._reset_run()
        self._check = kind
        self._finished = False
        self._check_t0 = self._now()
        self._wall_t0 = time.monotonic()
        self._arm_goals0 = sum(slot.arm_goals for slot in self._slots.values())
        self._job = SharedJob(kind, read_commit(_repo()))
        for slot in self._slots.values():
            slot.failsafe = False
            slot.hold_gate = True
            slot.arm_stage = None
            if slot.phase == "printing":
                slot.phase = "idle"
        try:
            self._start_shared_bag(kind)
        except Exception as exc:
            self.get_logger().error(f"bag start failed: {exc}")
            self._score_reason = "bag"
            self._publish_shared(f"{kind} done pass=false reason=bag")
            self._step = "idle"
            self._check = None
            self._finished = True
            return
        self._publish_shared(f"{kind} start job={self._job.job_id} generation={self._job.generation}")
        if kind == "AD" or not self._both_in_window():
            self._begin_drive()
            return
        self._publish_shared(f"{kind} reused_parked_poses")
        self._capture_parked()
        self._step = "settle"
        self._settle_t0 = self._now()
        self._quiet_since = None

    def _begin_drive(self):
        self._step = "drive"
        for name, slot in self._slots.items():
            self._drive_from[name] = None if slot.gz is None else slot.gz[:3]
            slot.hold_gate = False
            slot.phase = "idle"
            waypoint = self._layout["waypoints_by_robot"][name]
            yaw = self._layout["yaws"][name]
            self._send_api(
                direct_goto(name, FLEET_NAME, waypoint, yaw, LABEL_PLACEMENT),
                kind=LABEL_PLACEMENT,
            )
        self._timeline.append({"kind": "drive", "t": self._now()})

    def _tick_drive(self, now):
        if self._fail_reason == "navigation":
            self._finish_shared(False, "navigation")
            return
        if not all(self._nav_succeeded(slot) for slot in self._slots.values()):
            return
        for name, slot in self._slots.items():
            start = self._drive_from.get(name)
            if start is not None and slot.gz is not None:
                self._driven[name] = math.hypot(slot.gz[0] - start[0], slot.gz[1] - start[1])
        self._begin_align(now)

    def _nav_succeeded(self, slot):
        if slot.phase != "idle":
            return False
        wanted = self._layout["waypoints_by_robot"][slot.name]
        return any(
            item.get("robot") == slot.name and item.get("waypoint") == wanted and item.get("result") == "succeeded"
            for item in self._nav_log
        )

    def _begin_align(self, now):
        self._step = "align"
        self._align_t0 = now
        for slot in self._slots.values():
            park = self._layout["parks"][slot.name]
            slot.phase = "aligning"
            slot.arm_stage = "align"
            slot.hold_gate = False
            slot.station = {"id": "shared", "pose": park, "align_pose": park}
        self._timeline.append({"kind": "align", "t": now})

    def _tick_align(self, now):
        if self._both_in_window():
            for slot in self._slots.values():
                slot.arm_stage = None
                slot.phase = "idle"
                slot.hold_gate = True
            self._capture_parked()
            self._step = "settle"
            self._settle_t0 = now
            self._quiet_since = None
            self._timeline.append({"kind": "aligned", "t": now})
            return
        if self._align_t0 is not None and now - self._align_t0 > 20.0:
            self._finish_shared(False, "align")

    def _tick_settle(self, now):
        if not self._both_in_window():
            self._begin_align(now)
            return
        quiet = all(self._speed_ok(slot) for slot in self._slots.values())
        if quiet:
            if self._quiet_since is None:
                self._quiet_since = now
            elif now - self._quiet_since >= SETTLE_HOLD_S:
                self._capture_parked()
                self._timeline.append({"kind": "settled", "t": now})
                if self._check == "AE":
                    self._step = "ae"
                    self._ae_wall = time.monotonic()
                elif self._check == "AI":
                    self._step = "ai"
                else:
                    self._step = "gate"
                    self._gate_wall = time.monotonic()
                return
        else:
            self._quiet_since = None
        if self._settle_t0 is not None and now - self._settle_t0 > 30.0:
            self._finish_shared(False, "settle")

    def _tick_gate(self, now):
        if not all(slot.arm_client.server_is_ready() for slot in self._slots.values()):
            if self._gate_wall is not None and time.monotonic() - self._gate_wall > ARM_WAIT_WALL_S:
                self._finish_shared(False, "arm_not_ready")
            return
        if any(self._arm_tuple(slot) is None or slot.gz is None for slot in self._slots.values()):
            if self._gate_wall is not None and time.monotonic() - self._gate_wall > ARM_WAIT_WALL_S:
                self._finish_shared(False, "arm_not_ready")
            return
        self._run_gate(now)

    def _tick_ae(self, now):
        if self._ae_t0 is None:
            self._ae_t0 = now
            self._ae_wall = time.monotonic()
            self._publish_shared(f"AE t0={now:.3f}")
            return
        if not self._ae_submitted:
            if now <= self._ae_t0:
                if time.monotonic() - (self._ae_wall or time.monotonic()) > ARM_WAIT_WALL_S:
                    self._finish_shared(False, "alignment_unavailable")
                return
            readings = self._current_readings(now)
            self._decision = self._job.evaluate(readings, now, truth_poses=self._truth_poses())
            self._truth = self._job.truth
            self._align_log.append({"decision": self._decision, "truth": self._truth})
            commands = self._job.begin_arms(readings, now)
            self._ae_submitted = True
            self._ae_refuse_t = now
            if commands or self._job.reason != "inter_base_alignment":
                self._finish_shared(False, self._job.reason or "arm_command_on_refusal")
                return
            gap = self._decision.get("disagreement_m")
            gap_text = "-" if gap is None else f"{gap:.6f}"
            self._publish_shared(f"AE refused reason={self._job.reason} disagreement_m={gap_text}")
            return
        if now < (self._ae_refuse_t or now) + NO_MOTION_HOLD_S:
            if time.monotonic() - (self._ae_wall or time.monotonic()) > ARM_WAIT_WALL_S:
                self._finish_shared(False, "timeout")
            return
        if self._ae_t1 is None:
            self._ae_t1 = now
        if not self._ae_announced:
            self._ae_announced = True
            self._ae_wait_wall = time.monotonic()
            self._publish_shared(
                f"AE refused reason=inter_base_alignment t0={self._ae_t0:.3f} t1={self._ae_t1:.3f}"
            )
        if not self._refused_command_rejected():
            if time.monotonic() - (self._ae_wait_wall or time.monotonic()) > ARM_WAIT_WALL_S:
                self._finish_shared(False, "refused_command")
            return
        passed, reason = self._score()
        self._finish_shared(passed, reason)

    def _tick_ai(self, now):
        """Refuse the just-over-budget injection before any arm goal.

        The settle already confirmed AD's parked poses. This step does
        not drive and does not wait on an arm server.
        """
        readings = self._current_readings(now)
        self._decision = self._job.evaluate(readings, now, truth_poses=self._truth_poses())
        self._truth = self._job.truth
        self._align_log.append({"decision": self._decision, "truth": self._truth})
        commands = self._job.begin_arms(readings, now)
        if commands or self._job.reason != "inter_base_alignment":
            self._finish_shared(False, self._job.reason or "arm_command_on_refusal")
            return
        passed, reason = self._score()
        self._finish_shared(passed, reason)

    def _run_gate(self, now):
        readings = self._current_readings(now)
        self._decision = self._job.evaluate(readings, now, truth_poses=self._truth_poses())
        self._truth = self._job.truth
        self._align_log.append({"decision": self._decision, "truth": self._truth})
        if not self._decision["ok"]:
            self._job.begin_arms(readings, now)
            self._finish_shared(False, self._decision["reason"] or "inter_base_alignment")
            return
        ready, reason = self._preflight(readings)
        if not ready:
            self._finish_shared(False, reason)
            return
        commands = self._job.begin_arms(readings, now)
        if not commands:
            self._finish_shared(False, self._job.reason or "alignment")
            return
        self._motion_guard = time.monotonic()
        self._step = "print"
        self._print_t0 = now
        for slot in self._slots.values():
            slot.hold_gate = True
            slot.phase = "printing"
            slot.arm_stage = None
        self._timeline.append({"kind": "gate_pass", "t": now, "disagreement_m": self._decision.get("disagreement_m")})
        self._publish_shared(f"{self._check} printing")

    def _tick_print(self, now):
        if self._arm_fault is not None:
            self._begin_stop(self._arm_fault[1], checkpoint=False)
            return
        self._watch_motion()
        if self._step != "print":
            return
        self._watch_nozzle_clearance()
        if self._step != "print":
            return
        self._announce_inner(now)
        for name in ("base_a", "base_b"):
            self._tick_lock(name, now)
            if self._step != "print":
                return
            self._tick_arm(name, now)
            if self._step != "print":
                return
        self._sync_arms(now)

    def _tick_arm(self, name, now):
        state = self._motion.get(name)
        slot = self._slots[name]
        if state is None or state["mode"] in ("hold", "outer_done", "wait", "lock", "done", "frozen"):
            return
        if state["mode"] == "retreat":
            if state.get("retreat_t0") is None:
                state["retreat_t0"] = now
            if self._retreat_overdue(name, now):
                return
        if state.get("settling"):
            if getattr(slot, "_shared_cancel", False) or slot.failsafe or self._arm_fault is not None:
                state["settling"] = False
                state["extruding"] = False
                state["mode"] = "frozen"
                return
            if state["mode"] == "retreat":
                self._retreat_after_action(name, now)
                return
            self._tick_tip_hold(name, now)
            return
        if state.get("flying") or slot.arm_send is not None or slot.arm_result is not None:
            cancelled = bool(getattr(slot, "_shared_cancel", False) or slot.failsafe or self._arm_fault is not None)
            if state.get("extruding") and state.get("cell_id") and not cancelled:
                self._sample_deposit(slot, state["cell_id"])
            if slot.arm_send is not None or slot.arm_result is not None:
                if not self._arm_done(slot):
                    return
            state["flying"] = False
            if cancelled:
                state["extruding"] = False
                state["mode"] = "frozen"
                return
            # The trajectory action succeeds on its joint tolerance before the
            # nozzle has reached the cell end. Hold the last command and keep
            # sampling until the tip is there, or until the bound expires.
            state["settling"] = True
            state["settle_t0"] = now
            state["settle_target"] = self._segment_target(name)
            return
        if not state.get("sent"):
            self._dispatch(name)

    def _tick_tip_hold(self, name, now):
        state = self._motion[name]
        slot = self._slots[name]
        if state.get("extruding") and state.get("cell_id"):
            self._sample_deposit(slot, state["cell_id"])
        tip = self._nozzle(slot)
        target = state.get("settle_target")
        arrived = tip is not None and target is not None and dist3(tip, target) <= 0.0005
        if arrived or now - state["settle_t0"] > 1.5:
            state["settling"] = False
            state["extruding"] = False
            self._on_segment_done(name)

    def _retreat_overdue(self, name, now):
        """Fail when the bound passes and the holder is still inside the band.

        A pose that is outside mid-segment is not an exit. The segment can
        swing back in. The bound itself is not a release.
        """
        state = self._motion[name]
        part_x = self._part_x(name)
        decision = band_exit_decision(
            self._job.lock.holder, name, part_x, now, state.get("retreat_t0")
        )
        if decision != "seam_lock_no_exit":
            return False
        self._job.note_band_pose(name, part_x, now, state.get("retreat_t0"))
        self._publish_retreat(name, "seam_lock_no_exit", part_x)
        self._arm_fault = (name, "seam_lock_no_exit")
        self._begin_stop("seam_lock_no_exit", checkpoint=False)
        return True

    def _retreat_after_action(self, name, now):
        """The retreat action finished. Release only from the measured pose."""
        state = self._motion[name]
        if state.get("retreat_t0") is None:
            state["retreat_t0"] = now
        # The exit event belongs to the holder. Anyone else goes to the seed
        # without releasing and without waiting out the bound.
        if self._job.lock.holder != name:
            state["settling"] = False
            state["extruding"] = False
            state["mode"] = "seed"
            state["sent"] = False
            state["flying"] = False
            return
        part_x = self._part_x(name)
        decision = self._job.note_band_pose(name, part_x, now, state.get("retreat_t0"))
        state["settling"] = False
        state["extruding"] = False
        if decision == "released":
            self._replan_seed(name)
            if self._arm_fault is not None:
                return
            state["mode"] = "seed"
            state["sent"] = False
            state["flying"] = False
            self._timeline.append({"kind": "band_exit", "arm": name, "t": now, "part_x": part_x})
            self._publish_retreat(name, "band_exit", part_x)
            return
        if decision == "seam_lock_no_exit":
            self._publish_retreat(name, "seam_lock_no_exit", part_x)
            self._arm_fault = (name, "seam_lock_no_exit")
            self._begin_stop("seam_lock_no_exit", checkpoint=False)
            return
        # Still inside. An action end is not an exit. Play the next planned
        # segment. Re-plan only after the last segment ends inside the band.
        if state["retreat_i"] + 1 < len(state["retreats"]):
            state["retreat_i"] += 1
            state["sent"] = False
            state["flying"] = False
            state["settling"] = False
            return
        self._continue_retreat(name, part_x, now)

    def _continue_retreat(self, name, part_x, now):
        """Re-send the outside retreat from the measured joints.

        The last planned segment ended inside the band. A path that does not
        leave the band, or a resend that does not move the nozzle, fails.
        The 3 mm walk shortcut is not used here: it would report success
        while the nozzle is still inside.
        """
        state = self._motion[name]
        slot = self._slots[name]
        joints = self._arm_tuple(slot)
        target = self._segment_target(name)
        previous = state.get("continue_x")
        moved = None if previous is None or part_x is None else abs(float(part_x) - float(previous))
        if joints is None or target is None or slot.gz is None or (moved is not None and moved < 0.001):
            self._arm_fault = (name, "seam_lock_no_exit")
            self._begin_stop("seam_lock_no_exit", checkpoint=False)
            return
        suffix = "a" if name == "base_a" else "b"
        datum = self._current_readings(now)[f"datum_{suffix}"]
        arm_target = path_in_arm(datum, [target])[0]
        samples, _achieved = self._walk_line(joints, fk_nozzle(joints), arm_target)
        world_end = arm_to_world(slot.gz[:3], fk_nozzle(samples[-1]), base_z=slot.gz[3])
        if in_seam_band(world_end[0]):
            self._arm_fault = (name, "seam_lock_no_exit")
            self._begin_stop("seam_lock_no_exit", checkpoint=False)
            return
        state["retreats"][state["retreat_i"]] = samples
        state["continue_x"] = part_x
        state["sent"] = False
        state["flying"] = False
        state["settling"] = False
        self._timeline.append({"kind": "retreat_continue", "arm": name, "t": now, "part_x": part_x})
        self._publish_retreat(name, "retreat_continue", part_x)

    def _replan_seed(self, name):
        state = self._motion[name]
        joints = self._arm_tuple(self._slots[name])
        if joints is None:
            self._arm_fault = (name, "segment_unreachable")
            return
        try:
            state["seed"] = self._walk(joints, fk_nozzle(PRINT_SEED))
        except RuntimeError:
            self._arm_fault = (name, "segment_unreachable")

    def _publish_retreat(self, name, kind, part_x):
        shown = "none" if part_x is None else f"{float(part_x):.4f}"
        self._publish_shared(f"{self._check} {kind} arm={name} part_x={shown}")

    def _segment_target(self, name):
        """World point this segment was planned to reach. Part frame is the map."""
        state = self._motion[name]
        owned = [cell for cell in self._job.cells if cell["owner"] == name]
        mode = state["mode"]
        if mode == "approach":
            return owned[0]["start"]
        if mode == "outer":
            return owned[0]["end"]
        if mode == "inner":
            return owned[1 + state["inner_i"]]["end"]
        if mode == "retreat":
            inners = owned[1:]
            return inners[len(inners) - 1 - state["retreat_i"]]["start"]
        if mode == "seed":
            slot = self._slots[name]
            if slot.gz is None:
                return None
            return arm_to_world(slot.gz[:3], fk_nozzle(PRINT_SEED), base_z=slot.gz[3])
        return None

    def _dispatch(self, name):
        state = self._motion[name]
        slot = self._slots[name]
        mode = state["mode"]
        samples = None
        cell_id = None
        extruding = False
        if mode == "approach":
            samples = state["approach"]
        elif mode == "outer":
            cell_id, samples = state["outer"]
            extruding = True
        elif mode == "inner":
            cell_id, samples = state["inners"][state["inner_i"]]
            extruding = True
        elif mode == "retreat":
            samples = state["retreats"][state["retreat_i"]]
        elif mode == "seed":
            samples = state["seed"]
        if not samples:
            self._arm_fault = (name, "segment_unreachable")
            return
        if extruding:
            self._job.mark_active(name, cell_id)
        state["cell_id"] = cell_id
        state["extruding"] = extruding
        state["sent"] = True
        state["flying"] = True
        slot._shared_cancel = False
        slot.phase = "printing"
        slot.hold_gate = True
        slot.arm_stage = "shared"
        self._send_arm(slot, samples, self._path_duration(samples))

    def _on_segment_done(self, name):
        state = self._motion[name]
        mode = state["mode"]
        state["sent"] = False
        if mode == "approach":
            state["mode"] = "hold"
            return
        if mode == "outer":
            self._finish_cell(name, state["cell_id"])
            state["mode"] = "outer_done"
            return
        if mode == "inner":
            self._finish_cell(name, state["cell_id"])
            state["inner_i"] += 1
            if state["inner_i"] >= len(state["inners"]):
                state["mode"] = "retreat"
                state["retreat_i"] = 0
                state["retreat_t0"] = self._now()
            else:
                state["extruding"] = True
            return
        if mode == "retreat":
            # Segment completion is not a band exit. The measured pose is.
            self._retreat_after_action(name, self._now())
            return
        if mode == "seed":
            state["mode"] = "done"

    def _sync_arms(self, now):
        left = self._motion.get("base_a")
        right = self._motion.get("base_b")
        if left is None or right is None:
            return
        if left["mode"] == "hold" and right["mode"] == "hold":
            left["mode"] = "outer"
            right["mode"] = "outer"
            left["sent"] = False
            right["sent"] = False
            return
        if left["mode"] == "outer_done" and right["mode"] == "outer_done":
            if self._check == "AF":
                self._finish_shared(False, "base_motion_not_injected")
                return
            right["mode"] = "wait"
            left["mode"] = "lock"
            self._lock_wait_t = None
            return
        if left["mode"] == "done" and right["mode"] == "wait":
            right["mode"] = "lock"
            self._lock_wait_t = None
            return
        if left["mode"] == "done" and right["mode"] == "done" and self._check == "AD":
            passed, reason = self._score()
            self._finish_shared(passed, reason)

    def _tick_lock(self, name, now):
        state = self._motion.get(name)
        if state is None or state["mode"] != "lock":
            return
        peer = "base_b" if name == "base_a" else "base_a"
        peer_x = self._part_x(peer)
        peer_in = peer_x is not None and in_seam_band(peer_x)
        readings = self._current_readings(now)
        result = self._job.request_lock(name, peer_in, readings, now)
        self._align_log.append({"decision": {"ok": result == "granted", "reason": self._job.reason}, "truth": self._job.truth})
        if result == "granted":
            state["mode"] = "inner"
            state["inner_i"] = 0
            state["sent"] = False
            self._lock_wait_t = None
            self._timeline.append({"kind": "lock_grant", "arm": name, "t": now})
            return
        if result == "stop":
            self._begin_stop(self._job.reason or "inter_base_alignment", checkpoint=True)
            return
        if self._lock_wait_t is None:
            self._lock_wait_t = now
        elif now - self._lock_wait_t > SEAM_LOCK_WAIT_S:
            self._begin_stop("seam_lock_timeout", checkpoint=True)

    def _announce_inner(self, now):
        if self._check != "AG" or self._inner_announced or self._job is None:
            return
        if self._job.lock.holder != "base_a":
            return
        if not self._outers_completed():
            return
        length = self._inner_length("base_a")
        if length < INNER_TRIGGER_M:
            return
        self._inner_announced = True
        self._publish_shared(f"AG inner_ready extruded_m={length:.4f} lock=base_a")
        self._timeline.append({"kind": "inner_ready", "t": now, "extruded_m": length})

    def _watch_motion(self):
        if self._job is None or not self._job.printing or self._motion_hit is not None:
            return
        for slot in self._slots.values():
            twist = slot.nav_twist
            if twist is None or slot.nav_mono <= self._motion_guard:
                continue
            if time.monotonic() - slot.nav_mono > 0.4:
                continue
            magnitude = abs(float(twist.linear.x))
            angular = abs(float(twist.angular.z))
            if magnitude < FORWARDED_MAG_M_S and angular < 0.3:
                continue
            now = self._now()
            self._motion_hit = {
                "robot": slot.name,
                "linear_x": magnitude,
                "angular_z": angular,
                "t": now,
            }
            self._job.note_base_event("command")
            self._timeline.append({"kind": "base_command_rejected", "robot": slot.name, "t": now, "linear_x": magnitude})
            self._publish_shared(f"{self._check} rejected robot={slot.name} mag={magnitude:.3f}")
            self._begin_stop("base_motion_while_printing", checkpoint=False, origin=now)
            return

    def _refused_command_rejected(self):
        if self._job is None:
            return False
        return any(
            (not item["accepted"]) and item["job_id"] == self._job.job_id and item["op"] == "stale_command"
            for item in self._stale
        )

    def _watch_injected_stop(self, now):
        """Time a fail-safe stop from injection. Detection stays heartbeat loss."""
        for name, slot in self._slots.items():
            if not slot.failsafe:
                continue
            mark = self._stop_marks.get(name)
            if mark is None:
                continue
            self._track_one_travel(name, mark)
            if "stopped_t" in mark or not self._arm_quiet(slot):
                continue
            mark["stopped_t"] = now
            mark["speed"] = self._joint_speed(slot)

    def _track_one_travel(self, name, mark):
        origin = mark.get("nozzle")
        current = self._nozzle(self._slots[name])
        if origin is None or current is None:
            return
        mark["travel_m"] = max(float(mark.get("travel_m") or 0.0), dist3(origin, current))

    def _watch_still(self):
        if self._print_t0 is None:
            return
        for name, slot in self._slots.items():
            parked = self._parked.get(name)
            if parked is None or slot.gz is None:
                continue
            drift_xy, drift_yaw = planar_error(slot.gz[:3], parked)
            self._still_xy[name] = max(self._still_xy.get(name, 0.0), drift_xy)
            self._still_yaw[name] = max(self._still_yaw.get(name, 0.0), drift_yaw)
            if self._drift_latched or self._step != "print" or not (self._job and self._job.printing):
                continue
            if drift_xy > STILL_XY_M or drift_yaw > STILL_YAW_RAD:
                self._drift_latched = True
                now = self._now()
                self._job.note_base_event("drift")
                self._timeline.append({"kind": "drift", "robot": name, "t": now, "xy_m": drift_xy, "yaw_rad": drift_yaw})
                self._begin_stop("base_motion_while_printing", checkpoint=False, origin=now)

    def _watch_nozzle_clearance(self):
        gap = self._nozzle_gap(self._slots["base_a"], self._slots["base_b"])
        if gap is None or gap > 0.10:
            return
        self._timeline.append({"kind": "clearance_breach", "t": self._now(), "gap_m": gap})
        self._begin_stop("clearance", checkpoint=False)

    def _begin_stop(self, reason, checkpoint, origin=None):
        if self._step in ("stopping", "observe", "setup_seed") or self._finished:
            return
        now = self._now()
        self._stop_reason = reason
        self._want_checkpoint = bool(checkpoint)
        self._stop_origin = now if origin is None else origin
        for name, slot in self._slots.items():
            prior = self._stop_marks.get(name)
            if prior is None:
                self._stop_marks[name] = {"t": now, "nozzle": self._nozzle(slot), "travel_m": 0.0}
            slot._shared_cancel = True
            self._cancel_motion(slot, "dropout" if reason == "peer_dropout" else "base_motion")
            state = self._motion.get(name)
            if state is not None:
                state["extruding"] = False
                state["mode"] = "frozen"
                state["flying"] = False
        self._step = "stopping"
        self._timeline.append({"kind": "stop", "reason": reason, "t": now})

    def _tick_stop(self, now):
        pending = False
        for name, slot in self._slots.items():
            if slot.arm_send is not None or slot.arm_result is not None:
                self._arm_done(slot)
                if slot.arm_send is not None or slot.arm_result is not None:
                    pending = True
            mark = self._stop_marks.setdefault(name, {"t": now, "nozzle": self._nozzle(slot), "travel_m": 0.0})
            if not self._arm_quiet(slot):
                pending = True
            elif "stopped_t" not in mark:
                mark["stopped_t"] = now
                mark["speed"] = self._joint_speed(slot)
        if pending and self._stop_origin is not None and now - self._stop_origin < 2.0:
            return
        self._both_stopped_t = max(
            (mark.get("stopped_t") or now) for mark in self._stop_marks.values()
        ) if self._stop_marks else now
        if self._want_checkpoint and self._checkpoint_path is None:
            self._write_stop_checkpoint(now)
        self._step = "observe"
        self._observe_until = now + POST_STOP_HOLD_S
        self._observe_wall = time.monotonic()
        self._timeline.append({"kind": "arms_stopped", "t": self._both_stopped_t})

    def _tick_observe(self, now):
        if self._observe_until is None:
            self._observe_until = now + POST_STOP_HOLD_S
            self._observe_wall = time.monotonic()
        held = now >= self._observe_until
        stales_ok = self._stale_seen >= 2 or self._check != "AG"
        if held and stales_ok:
            self._observe_t1 = now
            passed, reason = self._score()
            self._finish_shared(passed, reason)
            return
        if self._observe_wall is not None and time.monotonic() - self._observe_wall > ARM_WAIT_WALL_S:
            self._observe_t1 = now
            self._finish_shared(False, "timeout" if self._check != "AG" or self._stale_seen >= 2 else "stale_timeout")

    def _tick_setup(self, now):
        if self._setup_wall is None:
            self._setup_wall = time.monotonic()
        if time.monotonic() - self._setup_wall > 60.0:
            self._publish_shared("setup transition=print_seed done")
            self._publish_done(self._done_pass, self._done_reason)
            self._go_idle()
            return
        if not self._setup_plan:
            self._setup_plan = self._seed_plan()
            if not self._setup_plan:
                self._publish_shared("setup transition=print_seed done")
                self._publish_done(self._done_pass, self._done_reason)
                self._go_idle()
                return
        pending = False
        for name, samples in list(self._setup_plan.items()):
            slot = self._slots[name]
            if isinstance(samples, tuple) and samples and samples[0] == "wait":
                other = self._slots["base_a"]
                if self._setup_plan.get("base_a") is None and other.arm_send is None and other.arm_result is None:
                    self._setup_plan[name] = samples[1]
                else:
                    pending = True
                continue
            if slot.arm_send is not None or slot.arm_result is not None:
                if not self._arm_done(slot):
                    pending = True
                continue
            if samples is not None:
                slot._shared_cancel = False
                slot.phase = "printing"
                slot.hold_gate = True
                self._send_arm(slot, samples, self._path_duration(samples))
                self._setup_plan[name] = None
                pending = True
        if not pending:
            self._publish_shared("setup transition=print_seed done")
            self._publish_done(self._done_pass, self._done_reason)
            self._go_idle()

    def _write_stop_checkpoint(self, now):
        stopped = self._both_stopped_t if hasattr(self, "_both_stopped_t") else now
        if now - stopped > CHECKPOINT_WRITE_S:
            self._score_reason = self._score_reason or "checkpoint_late"
        # A checkpoint is not a band exit. The holder stays with the stopped arm.
        self._job.clear_lock_after_stop()
        try:
            self._job.evaluate(self._current_readings(now), now, truth_poses=self._truth_poses())
        except Exception:
            pass
        poses = {name: None if slot.gz is None else slot.gz[:3] for name, slot in self._slots.items()}
        joints = {name: self._arm_tuple(slot) or PRINT_SEED for name, slot in self._slots.items()}
        nozzles = {name: self._nozzle(slot) for name, slot in self._slots.items()}
        injection = None if self._dropout is None else self._dropout.get("injection_t")
        last_hb = None if self._dropout is None else self._dropout.get("last_hb")
        detected = None if self._dropout is None else self._dropout.get("t")
        document = self._job.snapshot(
            poses,
            joints,
            nozzles,
            {"injection": injection, "last_heartbeat": last_hb, "detection": detected, "stop": stopped},
        )
        directory = os.path.join(_repo(), "artifacts", "shared_part", self._check or "AG")
        self._checkpoint_path = write_checkpoint(directory, document)
        self._checkpoint_t = now
        self._checkpoint_bytes = self._read_checkpoint_bytes()
        old = self._job.generation - 1
        self._publish_shared(
            f"AG checkpoint generation={self._job.generation} old={old} job={self._job.job_id}"
        )
        self._timeline.append({"kind": "checkpoint", "t": now, "path": self._checkpoint_path})

    def _read_checkpoint_bytes(self):
        if not self._checkpoint_path or not os.path.isfile(self._checkpoint_path):
            return None
        with open(self._checkpoint_path, "rb") as handle:
            return handle.read()

    def _finish_shared(self, passed, reason):
        if self._finished:
            return
        self._finished = True
        for slot in self._slots.values():
            slot.hold_gate = True
            slot.arm_stage = None
            slot.phase = "idle"
            slot._shared_cancel = True
            self._cancel_motion(slot, "check_end")
        if self._job is not None and passed and self._check == "AD":
            self._complete_job()
        if self._job is not None and not passed and not self._job.closed:
            self._job._close("failed", reason or self._score_reason or "failed", resumable=False)
        report = self._build_report(bool(passed), reason)
        directory = os.path.join(_repo(), "artifacts", "shared_part", self._check or "shared")
        os.makedirs(directory, exist_ok=True)
        self._stop_shared_bag(directory, report)
        if not report.get("bag_closed", False):
            report["pass"] = False
            report["reason"] = report.get("reason") or "bag"
            passed = False
            reason = report["reason"]
        _write_json(os.path.join(directory, "report.json"), report)
        manifest = {
            "check": self._check,
            "commit": report["commit"],
            "topics": report["bag_topics"],
            "expected_silent": report["expected_silent"],
            "rmw_patch": self._rmw,
            "seam": seam_manifest(),
            "geometry_note": self._layout["geometry_note"],
            "reused_parked_poses": self._check != "AD",
        }
        _write_json(os.path.join(directory, "manifest.json"), manifest)
        self._done_pass = bool(passed)
        self._done_reason = reason
        if self._check == "AF":
            self._step = "setup_seed"
            self._setup_plan = None
            self._setup_wall = time.monotonic()
            return
        self._publish_done(bool(passed), reason)
        self._go_idle()

    def _publish_done(self, passed, reason):
        kind = self._check or "shared"
        extra = ""
        if kind == "AE" and self._ae_t0 is not None:
            extra = f" t0={self._ae_t0:.3f} t1={(self._ae_t1 or self._now()):.3f}"
        if kind == "AI":
            gap = None if self._decision is None else self._decision.get("disagreement_m")
            gap_text = "-" if gap is None else f"{gap:.6f}"
            extra = f" disagreement_m={gap_text} arm_goals={self._arm_goal_delta()}"
        if kind == "AG" and getattr(self, "_both_stopped_t", None) is not None:
            extra = f" t_stop={self._both_stopped_t:.3f} t_end={(self._observe_t1 or self._now()):.3f}"
        job_pass = False if self._job is None else bool(self._job.job_pass)
        status = "-" if self._job is None else self._job.status
        self._publish_shared(
            f"{kind} done pass={str(bool(passed)).lower()} job_pass={str(job_pass).lower()} "
            f"status={status} reason={reason or '-'}{extra}"
        )

    def _go_idle(self):
        self._step = "idle"
        self._check = None
        self._mode = "idle"

    def _complete_job(self):
        job = self._job
        if job is None or job.closed:
            return
        job.status = "completed"
        job.job_pass = True
        job.closed = True
        job.printing = False
        job.reason = None
        job.generation += 1

    def _score(self):
        common_ok, common_reason = self._common_ok()
        if self._check == "AD":
            return self._score_ad(common_ok, common_reason)
        if self._check == "AE":
            return self._score_ae(common_ok, common_reason)
        if self._check == "AI":
            return self._score_ai(common_ok, common_reason)
        if self._check == "AF":
            return self._score_af(common_ok, common_reason)
        if self._check == "AG":
            return self._score_ag(common_ok, common_reason)
        return False, "check"

    def _common_ok(self):
        if self._collisions:
            return False, "collision"
        if self._zone_violations:
            return False, "zone"
        if self._fallback_stops:
            return False, "fallback_stop"
        if self._job is not None and self._job.lock.violations:
            return False, "seam_lock"
        if self._min_base is None or self._min_base < BASE_SEPARATION_M:
            return False, "base_separation"
        if self._min_nozzle is None or self._min_nozzle <= 0.10:
            return False, "nozzle_clearance"
        if self._min_arm is None or self._min_arm < ARM_CLEARANCE_M:
            return False, "arm_clearance"
        if self._drift_latched:
            return False, "base_motion_while_printing"
        for name in ("base_a", "base_b"):
            if self._still_xy.get(name, 0.0) > STILL_XY_M or self._still_yaw.get(name, 0.0) > STILL_YAW_RAD:
                return False, "stillness"
        return True, None

    def _score_ad(self, common_ok, common_reason):
        if not common_ok:
            return False, common_reason
        if self._arm_fault is not None:
            return False, self._arm_fault[1]
        if any(self._driven.get(name, 0.0) < MIN_DRIVE_M for name in ("base_a", "base_b")):
            return False, "drive"
        gap = None if self._decision is None else self._decision.get("disagreement_m")
        truth = None if self._truth is None else self._truth.get("disagreement_m")
        if gap is None or gap > ALIGN_DISAGREEMENT_M:
            return False, "inter_base_alignment"
        if truth is None or truth > ALIGN_DISAGREEMENT_M:
            return False, "truth_alignment"
        if self._both_extrude < SIMULTANEOUS_EXTRUDE_S:
            return False, "simultaneous_extrude"
        cells = self._job.cells
        if any(cell["state"] != "completed" or cell["owner"] not in ("base_a", "base_b") for cell in cells):
            return False, "cells"
        if len({cell["part_id"] for cell in cells}) != 1:
            return False, "part_id"
        for row in self._cell_rows():
            if not row["track_pass"] or row["coverage"] < COVERAGE_MIN:
                return False, "tracking" if not row["track_pass"] else "coverage"
        if not all(row["pass"] for row in joint_metrics(cells, self._job.deposits)):
            return False, "seam"
        for tooth in tooth_report(cells, self._job.deposits):
            if tooth["crossing_m"] is None or tooth["crossing_m"] <= 0.0:
                return False, "tooth"
        if not self._teeth_opposite():
            return False, "tooth"
        grants, releases = self._lock_counts()
        if grants < 2 or grants != releases:
            return False, "seam_lock"
        return True, None

    def _score_ae(self, common_ok, common_reason):
        if not common_ok:
            return False, common_reason
        if self._job.status != "refused" or self._job.reason != "inter_base_alignment" or self._job.job_pass:
            return False, self._job.reason or "inter_base_alignment"
        gap = None if self._decision is None else self._decision.get("disagreement_m")
        if gap is None or abs(gap - 0.003) > 0.0001:
            return False, "inter_base_alignment"
        if self._arm_goal_delta() != 0 or self._job.arm_commands:
            return False, "arm_moved"
        if any(self._job.deposits[cell["id"]] for cell in self._job.cells):
            return False, "extrusion"
        if self._ae_t0 is None or self._ae_t1 is None or self._ae_t1 - self._ae_t0 < NO_MOTION_HOLD_S:
            return False, "no_motion_window"
        if not self._refused_command_rejected():
            return False, "refused_command"
        return True, "inter_base_alignment"

    def _score_ai(self, common_ok, common_reason):
        if not common_ok:
            return False, common_reason
        if self._job.status != "refused" or self._job.reason != "inter_base_alignment" or self._job.job_pass:
            return False, self._job.reason or "inter_base_alignment"
        gap = None if self._decision is None else self._decision.get("disagreement_m")
        # A pure translation's seam-point gap equals the injected length.
        if gap is None or gap <= ALIGN_DISAGREEMENT_M or abs(gap - AI_INJECTION_M) > 1e-9:
            return False, "inter_base_alignment"
        if self._arm_goal_delta() != 0 or self._job.arm_commands:
            return False, "arm_moved"
        if any(self._job.deposits[cell["id"]] for cell in self._job.cells):
            return False, "extrusion"
        return True, "inter_base_alignment"

    def _score_af(self, common_ok, common_reason):
        if self._motion_hit is None:
            return False, "base_motion_not_injected"
        if not common_ok:
            return False, common_reason
        if self._job.reason != "base_motion_while_printing" or self._job.job_pass:
            return False, self._job.reason or "base_motion_while_printing"
        if self._forwarded_peak >= FORWARDED_MAG_M_S:
            return False, "forwarded"
        command_t = self._motion_hit["t"]
        for name, mark in self._stop_marks.items():
            stopped = mark.get("stopped_t")
            if stopped is None or stopped - command_t > SURVIVOR_STOP_S:
                return False, "stop_late"
            if mark.get("travel_m", 1.0) >= STOP_TRAVEL_M:
                return False, "stop_travel"
            speed = mark.get("speed")
            if speed is None or speed > STOPPED_JOINT_SPEED_RAD_S:
                return False, "joint_speed"
        for cell in self._job.cells:
            if cell["role"] != "outer" and cell["state"] == "completed":
                return False, "later_cell"
        return True, "base_motion_while_printing"

    def _score_ag(self, common_ok, common_reason):
        if not common_ok:
            return False, common_reason
        if self._dropout is None or not self._dropout.get("within_bound"):
            return False, "heartbeat"
        if self._job.status != "interrupted" or self._job.reason != "peer_dropout" or not self._job.resumable:
            return False, self._job.reason or "peer_dropout"
        if self._job.job_pass:
            return False, "job_pass"
        injection = self._dropout.get("injection_t")
        detected = self._dropout.get("t")
        who = self._dropout.get("who")
        if injection is None or detected is None or who not in self._stop_marks:
            return False, "dropout"
        survivor = "base_a" if who == "base_b" else "base_b"
        dropped_stop = self._stop_marks[who].get("stopped_t")
        survivor_stop = self._stop_marks.get(survivor, {}).get("stopped_t")
        if dropped_stop is None or dropped_stop - injection > SURVIVOR_STOP_S:
            return False, "dropped_stop"
        if survivor_stop is None or survivor_stop - detected > SURVIVOR_STOP_S:
            return False, "survivor_stop"
        for name, mark in self._stop_marks.items():
            if mark.get("travel_m", 1.0) >= STOP_TRAVEL_M:
                return False, "stop_travel"
        if self._checkpoint_path is None or self._checkpoint_t is None:
            return False, "checkpoint"
        if self._checkpoint_t - (getattr(self, "_both_stopped_t", self._checkpoint_t)) > CHECKPOINT_WRITE_S:
            return False, "checkpoint_late"
        try:
            loaded = load_checkpoint(self._checkpoint_path, self._job.geometry_hash)
        except Exception as exc:
            self._timeline.append({"kind": "checkpoint_load_failed", "error": str(exc)})
            return False, "checkpoint"
        states = {cell["id"]: cell["state"] for cell in self._job.cells}
        if states.get("base_a-outer") != "completed" or states.get("base_b-outer") != "completed":
            return False, "ledger"
        if states.get("base_a-inner-0") != "interrupted":
            return False, "ledger"
        for cell_id, state in states.items():
            if cell_id.startswith("base_b-inner") and state != "pending":
                return False, "ledger"
            if cell_id in ("base_a-inner-1", "base_a-inner-2") and state != "pending":
                return False, "ledger"
        if any(item["state"] == "completed" for item in loaded["unfinished"]):
            return False, "checkpoint"
        if self._stale_seen < 2 or any(item["accepted"] or item["checkpoint_changed"] for item in self._stale):
            return False, "stale"
        if not (self._dropout.get("closure") or {}).get("lanes"):
            return False, "lanes"
        if self._observe_t1 is None or self._both_stopped_t is None:
            return False, "observe"
        if self._observe_t1 - self._both_stopped_t < POST_STOP_HOLD_S:
            return False, "observe"
        return True, "peer_dropout"

    def _build_report(self, passed, reason):
        job = self._job
        duration = None if self._check_t0 is None else self._now() - self._check_t0
        silent = []
        if self._check != "AD":
            silent = [TASK_REQUESTS, TASK_RESPONSES]
        return {
            "check": self._check,
            "check_kind": "simulated_shared_part",
            "camera_inspection": False,
            "placeholder_geometry": True,
            "pass": bool(passed),
            "job_pass": False if job is None else bool(job.job_pass),
            "reason": reason,
            "status": None if job is None else job.status,
            "resumable": False if job is None else bool(job.resumable),
            "job_id": None if job is None else job.job_id,
            "part_id": PART_ID,
            "budgets": budget_block(),
            "budgets_label": "sim-derived",
            "geometry_note": self._layout["geometry_note"],
            "seam": seam_manifest(),
            "alignment": self._decision,
            "truth_alignment": self._truth,
            "align_log": self._align_log,
            "cells": self._cell_rows(),
            "joints": [] if job is None else joint_metrics(job.cells, job.deposits),
            "teeth": [] if job is None else tooth_report(job.cells, job.deposits),
            "lock_events": [] if job is None else list(job.lock.events),
            "lock_violations": [] if job is None else list(job.lock.violations),
            "lock_grants": self._lock_counts()[0],
            "lock_releases": self._lock_counts()[1],
            "arm_commands": [] if job is None else list(job.arm_commands),
            "arm_goals": self._arm_goal_delta(),
            "driven_m": self._driven,
            "simultaneous_extrude_s": self._both_extrude,
            "min_base_separation_m": self._min_base,
            "min_nozzle_separation_m": self._min_nozzle,
            "min_arm_clearance_m": self._min_arm,
            "collisions": self._collisions,
            "zone_violations": self._zone_violations,
            "fallback_stops": self._fallback_stops,
            "still_peak_xy_m": self._still_xy,
            "still_peak_yaw_rad": self._still_yaw,
            "forwarded_peak_m_s": self._forwarded_peak,
            "base_command": self._motion_hit,
            "stop_marks": self._stop_marks,
            "dropout": self._dropout,
            "checkpoint": self._checkpoint_path,
            "stale": self._stale,
            "timeline": self._timeline,
            "nav_results": self._nav_log,
            "direct_tasks": self._direct,
            "rmf_evidence": self._evidence[-200:],
            "rmw_patch": list(self._rmw),
            "duration_s": duration,
            "commit": read_commit(_repo()),
            "bag_topics": _bag_topics(),
            "expected_silent": silent,
            "windows": {
                "ae_t0": self._ae_t0,
                "ae_t1": self._ae_t1,
                "stop_t": getattr(self, "_both_stopped_t", None),
                "observe_t": self._observe_t1,
            },
            "fleet_name": FLEET_NAME,
            "part_frame": "map",
        }

    def _cell_rows(self):
        if self._job is None:
            return []
        rows = []
        for cell in self._job.cells:
            row = score_cell(cell, self._job.deposits.get(cell["id"]) or [])
            row["part_id"] = cell["part_id"]
            rows.append(row)
        return rows

    def _lock_counts(self):
        if self._job is None:
            return 0, 0
        grants = sum(1 for event in self._job.lock.events if event.get("event") == "grant")
        releases = sum(1 for event in self._job.lock.events if event.get("event") == "release")
        return grants, releases

    def _arm_goal_delta(self):
        return sum(slot.arm_goals for slot in self._slots.values()) - self._arm_goals0

    def _teeth_opposite(self):
        rows = tooth_report(self._job.cells, self._job.deposits)
        by_owner = {row["owner"]: row.get("mean_y_m") for row in rows}
        left = by_owner.get("base_a")
        right = by_owner.get("base_b")
        if left is None or right is None:
            return False
        return left > 0.0 and right < 0.0

    def _outers_completed(self):
        states = {cell["id"]: cell["state"] for cell in self._job.cells}
        return states.get("base_a-outer") == "completed" and states.get("base_b-outer") == "completed"

    def _inner_length(self, owner):
        total = 0.0
        for cell in self._job.cells:
            if cell["owner"] != owner or cell["role"] == "outer":
                continue
            points = self._job.deposits.get(cell["id"]) or []
            total += _polyline(points)
        return total

    def _both_extruding(self):
        return all((self._motion.get(name) or {}).get("extruding") for name in ("base_a", "base_b"))

    def _preflight(self, readings):
        try:
            self._motion = {
                "base_a": self._build_motion("base_a", readings["datum_a"]),
                "base_b": self._build_motion("base_b", readings["datum_b"]),
            }
        except RuntimeError as exc:
            return False, str(exc)
        left = self._motion["base_a"]
        right = self._motion["base_b"]
        checks = [
            trajectory_clearance(left["approach_world"], right["approach_world"]),
            trajectory_clearance(left["outer_world"], right["outer_world"]),
        ]
        peer_b = right["outer_world"][-1:]
        peer_a = left["outer_world"][-1:]
        seed_a = left["seed_world"][-1:]
        for samples in left["inner_world"] + left["retreat_world"]:
            checks.append(trajectory_clearance(samples, peer_b))
        checks.append(trajectory_clearance(left["seed_world"], peer_b))
        for samples in right["inner_world"] + right["retreat_world"] + [right["seed_world"]]:
            checks.append(trajectory_clearance(samples, seed_a or peer_a))
        worst = None
        for item in checks:
            if not item["ok"]:
                return False, item["reason"] or "clearance"
            if item["min_m"] is not None:
                worst = item["min_m"] if worst is None else min(worst, item["min_m"])
        self._timeline.append({"kind": "preflight", "min_nozzle_m": worst})
        return True, None

    def _build_motion(self, name, datum):
        slot = self._slots[name]
        pose = slot.gz[:3]
        joints = self._arm_tuple(slot)
        if joints is None:
            raise RuntimeError("segment_unreachable")
        owned = [cell for cell in self._job.cells if cell["owner"] == name]
        outer = owned[0]
        inners = owned[1:]
        approach = self._walk(joints, path_in_arm(datum, [outer["start"]])[0])
        joints = approach[-1]
        outer_samples = self._walk_segment(joints, datum, outer["start"], outer["end"])
        joints = outer_samples[-1]
        inner_samples = []
        for cell in inners:
            samples = self._walk_segment(joints, datum, cell["start"], cell["end"])
            inner_samples.append(samples)
            joints = samples[-1]
        retreat_targets = [cell["start"] for cell in reversed(inners)]
        retreat_samples = []
        for target in retreat_targets:
            samples = self._walk(joints, path_in_arm(datum, [target])[0])
            retreat_samples.append(samples)
            joints = samples[-1]
        seed = self._walk(joints, fk_nozzle(PRINT_SEED))
        return {
            "mode": "approach",
            "sent": False,
            "flying": False,
            "extruding": False,
            "cell_id": None,
            "inner_i": 0,
            "retreat_i": 0,
            "approach": approach,
            "outer": (outer["id"], outer_samples),
            "inners": [(cell["id"], samples) for cell, samples in zip(inners, inner_samples)],
            "retreats": retreat_samples,
            "seed": seed,
            "approach_world": self._world_samples(pose, slot, approach),
            "outer_world": self._world_samples(pose, slot, outer_samples),
            "inner_world": [self._world_samples(pose, slot, samples) for samples in inner_samples],
            "retreat_world": [self._world_samples(pose, slot, samples) for samples in retreat_samples],
            "seed_world": self._world_samples(pose, slot, seed),
        }

    def _walk(self, joints, target):
        start = fk_nozzle(joints)
        if dist3(start, target) <= 0.003:
            return [joints, joints]
        samples, achieved = self._walk_line(joints, start, target)
        if dist3(achieved, target) > 0.008:
            raise RuntimeError("segment_unreachable")
        return samples

    def _walk_segment(self, joints, datum, start_part, end_part):
        start_arm, end_arm = path_in_arm(datum, [start_part, end_part])
        tip = fk_nozzle(joints)
        if dist3(tip, start_arm) > 0.008:
            joints_path = self._walk(joints, start_arm)
            joints = joints_path[-1]
        samples, achieved = self._walk_line(joints, start_arm, end_arm)
        if dist3(achieved, end_arm) > 0.008:
            raise RuntimeError("segment_unreachable")
        return samples

    def _walk_line(self, joints, start, end):
        from coopfab_twoarm_check.floor_geom import walk_line

        # The default walk stops about 1.5 mm short. The seam budget is 1 mm
        # between the two endpoints, so this job asks the walker to arrive.
        return walk_line(joints, start, end, progress_m=0.00005, arrive_m=0.00025)

    def _world_samples(self, pose, slot, samples):
        base_z = SPAWN_Z_OF(slot)
        return [arm_to_world(pose, fk_nozzle(joints), base_z=base_z) for joints in samples]

    def _seed_plan(self):
        worlds = {}
        samples = {}
        for name, slot in self._slots.items():
            joints = self._arm_tuple(slot)
            if joints is None or slot.gz is None:
                return {}
            path = self._walk_safe(joints, fk_nozzle(PRINT_SEED))
            if path is None:
                return {}
            samples[name] = path
            worlds[name] = self._world_samples(slot.gz[:3], slot, path)
        both = trajectory_clearance(worlds["base_a"], worlds["base_b"])
        if both["ok"]:
            return {"base_a": samples["base_a"], "base_b": samples["base_b"]}
        return {"base_a": samples["base_a"], "base_b": ("wait", samples["base_b"])}

    def _walk_safe(self, joints, target):
        try:
            return self._walk(joints, target)
        except RuntimeError:
            return None

    def _sample_deposit(self, slot, cell_id):
        world = self._nozzle(slot)
        if world is None or self._job is None:
            return
        now = self._now()
        last = getattr(slot, "_deposit_last", None)
        if last is not None and now - last < 0.05:
            return
        self._job.deposits[cell_id].append(world)
        slot._deposit_last = now

    def _finish_cell(self, name, cell_id):
        slot = self._slots[name]
        world = self._nozzle(slot)
        if world is not None and cell_id in self._job.deposits:
            record_cell_endpoint(self._job.deposits[cell_id], world)
        self._job.mark_completed(cell_id)
        self._timeline.append({"kind": "cell_done", "id": cell_id, "t": self._now()})

    def _path_duration(self, samples):
        if len(samples) < 2:
            return 0.4
        length = 0.0
        previous = fk_nozzle(samples[0])
        for sample in samples[1:]:
            tip = fk_nozzle(sample)
            length += dist3(previous, tip)
            previous = tip
        return max(0.4, length / PRINT_SPEED_M_S)

    def _current_readings(self, now):
        errors = self._job.errors
        return synthesize_readings(
            PART_POSE,
            self._slots["base_a"].gz[:3],
            self._slots["base_b"].gz[:3],
            errors["base_a"],
            errors["base_b"],
            errors["pair"],
            now,
        )

    def _truth_poses(self):
        return {name: slot.gz[:3] for name, slot in self._slots.items()}

    def _both_in_window(self):
        for name, slot in self._slots.items():
            if slot.gz is None or not in_station_window(slot.gz[:3], self._layout["parks"][name]):
                return False
        return True

    def _capture_parked(self):
        for name, slot in self._slots.items():
            if slot.gz is not None:
                self._parked[name] = slot.gz[:3]

    def _speed_ok(self, slot):
        speed = slot.odom_speed
        if speed is None:
            return False
        return speed[0] <= SETTLE_SPEED_M_S and speed[1] <= SETTLE_YAW_RAD_S

    def _nozzle(self, slot):
        joints = self._arm_tuple(slot)
        if joints is None or slot.gz is None:
            return None
        return arm_to_world(slot.gz[:3], fk_nozzle(joints), base_z=slot.gz[3])

    def _part_x(self, name):
        point = self._nozzle(self._slots[name])
        if point is None:
            return None
        return point[0]

    def _joint_speed(self, slot):
        if slot.vel and all(name in slot.vel for name in slot.joints):
            return max(abs(float(slot.vel[name])) for name in slot.joints)
        hist = list(slot.joint_hist)
        if len(hist) < 2:
            return None
        end_t, end_pos = hist[-1]
        start_t, start_pos = hist[0]
        for stamp, positions in reversed(hist):
            if end_t - stamp >= 0.1:
                start_t, start_pos = stamp, positions
                break
        dt = end_t - start_t
        if dt <= 1e-4:
            return None
        speeds = []
        for name in slot.joints:
            if name in end_pos and name in start_pos:
                speeds.append(abs(end_pos[name] - start_pos[name]) / dt)
        if not speeds:
            return None
        return max(speeds)

    def _arm_quiet(self, slot):
        if (slot.arm_send is not None or slot.arm_result is not None) and not getattr(slot, "_shared_cancel", False):
            return False
        speed = self._joint_speed(slot)
        if speed is None:
            return slot.arm_send is None and slot.arm_result is None
        return speed <= STOPPED_JOINT_SPEED_RAD_S

    def _track_fault_travel(self):
        for name, mark in self._stop_marks.items():
            self._track_one_travel(name, mark)

    def _observe_band(self):
        if self._job is None:
            return
        left = self._part_x("base_a")
        right = self._part_x("base_b")
        left_in = left is not None and in_seam_band(left)
        right_in = right is not None and in_seam_band(right)
        holder = self._job.lock.holder
        # ZoneLock.observe names the arms left and right. Grants use base ids.
        mapped = {"base_a": "left", "base_b": "right"}.get(holder, holder)
        self._job.lock.holder = mapped
        try:
            self._job.lock.observe(left_in, right_in)
        finally:
            self._job.lock.holder = holder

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
        clearance = self._arm_clearance_pair(slots[0], slots[1])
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
                self._timeline.append({"kind": "fallback_stop", "distance_m": dist, "t": now})
            for slot in slots:
                if slot.phase == "navigating":
                    slot.hold_gate = True
        elif not too_close:
            self._sep_latched = False

    def _arm_clearance_pair(self, left, right):
        values = []
        for slot, other in ((left, right), (right, left)):
            if slot.gz is None or other.gz is None:
                continue
            mount = mount_world(slot.gz[:3])
            values.append(_point_box_distance(mount[:2], other.gz[:3]))
            joints = self._arm_tuple(slot)
            if joints is not None:
                tip = arm_to_world(slot.gz[:3], fk_nozzle(joints), base_z=slot.gz[3])
                values.append(_point_box_distance(tip[:2], other.gz[:3]))
        if not values:
            return None
        return min(values)

    def _start_shared_bag(self, kind):
        directory = os.path.join(_repo(), "artifacts", "shared_part", kind)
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
            elif topic.startswith("/task_api") or topic == SHARED_STATUS:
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
        wait_for_subscriptions(
            topics, self._read_bag_log, now=time.monotonic, sleep=self._bag_sleep, poll_exited=self._bag_exited
        )

    def _stop_shared_bag(self, directory, report):
        proc = self._bag
        if proc is None:
            report["bag_counts"] = {}
            report["bag_closed"] = False
            return
        required = [SHARED_STATUS, "/clock", "/base_a/joint_states", "/base_b/joint_states"]
        if self._check == "AD":
            required.append(TASK_REQUESTS)
        try:
            wait_for_messages(
                required,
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
            require_recorded_messages(counts, required)
            report["bag_closed"] = True
        except Exception as exc:
            report["bag_closed"] = False
            report["bag_error"] = str(exc)


def SPAWN_Z_OF(slot):
    if slot.gz is not None and len(slot.gz) > 3:
        return float(slot.gz[3])
    from coopfab_twoarm_check.floor_geom import SPAWN_Z

    return SPAWN_Z


def _polyline(points):
    if len(points) < 2:
        return 0.0
    return sum(dist3(left, right) for left, right in zip(points, points[1:]))


def main():
    rclpy.init()
    node = SharedPartCoordinator()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

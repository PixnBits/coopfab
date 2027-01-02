# SPDX-License-Identifier: Apache-2.0
"""Fleet decisions that do not need rclpy or Gazebo.

Readiness takes a clock reading from the caller. The ledger is the
station owner. A late command or a late completion from an old
generation is rejected and does not change the current owner. A
mid-print dropout does not mark the station complete.
"""

import math

from coopfab_twoarm_check.fleet_budget import (
    AA2_FAIL_S,
    BRINGUP_READY_S,
    HEARTBEAT_DETECT_S,
    HEARTBEAT_LOSS_S,
)
from coopfab_twoarm_check.fleet_geom import _segment_distance, chassis_center, reachable
from coopfab_twoarm_check.floor_geom import localization_ok
from coopfab_twoarm_check.floor_ready import missing_nav_readiness, nav_readiness_error

# Radius already used to close lanes around a stopped chassis. Bypass
# lanes are inside this radius too. A hold with no mutex is still occupied
# when the chassis center is inside it.
OBSTACLE_LANE_M = 0.35

RMF_PROCESSES = (
    "rmf_traffic_schedule",
    "rmf_task_dispatcher",
    "mutex_group_supervisor",
    "fleet_adapter",
)

# A get_state reply dropped during Nav2 startup must not pin that node
# as inactive for the rest of bring-up. Two seconds is the same freshness
# bound as TF. The 180 s bring-up cap still fails a node that never activates.
LIFECYCLE_POLL_S = 2.0
# How long one change_state reply is awaited. The RMW can discard that
# reply after the node has already transitioned. This is not a second
# request and it is not the 180 s bring-up cap.
LIFECYCLE_REPLY_S = 5.0

# lifecycle_msgs/msg/Transition and State primary ids. Kept here so the
# bring-up decision can be tested without rclpy.
TRANSITION_CONFIGURE = 1
TRANSITION_ACTIVATE = 3
STATE_UNCONFIGURED = 1
STATE_INACTIVE = 2
STATE_ACTIVE = 3
TRANSITION_EXPECTS = {
    TRANSITION_CONFIGURE: STATE_INACTIVE,
    TRANSITION_ACTIVATE: STATE_ACTIVE,
}
TRANSITION_LABEL = {
    TRANSITION_CONFIGURE: "Configuring",
    TRANSITION_ACTIVATE: "Activating",
}
_STATE_NAME = {
    STATE_UNCONFIGURED: "unconfigured",
    STATE_INACTIVE: "inactive",
    STATE_ACTIVE: "active",
    4: "finalized",
}


def lifecycle_poll_stale(sent_s, now_s, timeout_s=LIFECYCLE_POLL_S):
    """True when a get_state reply has not arrived and another poll is due."""
    if sent_s is None:
        return False
    return float(now_s) - float(sent_s) >= float(timeout_s)


def bringup_order(node_names):
    """Configure every node, then activate every node. Same order as Nav2."""
    steps = []
    for transition in (TRANSITION_CONFIGURE, TRANSITION_ACTIVATE):
        expected = TRANSITION_EXPECTS[transition]
        for name in node_names:
            steps.append((name, transition, expected))
    return steps


def transition_decision(state_id, expected, reply_success, timed_out):
    """Decide one requested transition. Never means "send it again".

    ``done`` when get_state is already the expected state, including when
    the change_state reply was discarded. ``wait`` while the reply or the
    state is still unknown and the bring-up budget remains. ``lifecycle_transition``
    when the service refused or the budget ended without the expected state.
    """
    if state_id is not None and int(state_id) == int(expected):
        return "done"
    if reply_success is False:
        return "lifecycle_transition"
    if timed_out:
        return "lifecycle_transition"
    return "wait"


def lifecycle_transition_reason(node_name, transition, state_id):
    """Named failure for a transition that did not reach its state."""
    label = "configure" if int(transition) == TRANSITION_CONFIGURE else "activate"
    if state_id is None:
        state = "unknown"
    else:
        state = _STATE_NAME.get(int(state_id), str(int(state_id)))
    return (
        f"lifecycle_transition: {node_name} {label} did not reach the expected state "
        f"(last {state})"
    )


def accept_fleet_command(mode, queued, text):
    """Keep one copy of a command.

    The launch test publishes each command three times so one of them
    arrives. A second copy must not start the check again: that start
    deletes the bag the finished check just closed.
    """
    text = str(text or "").strip()
    if not text:
        return False
    if str(mode or "").lower() == text.lower():
        return False
    if queued and queued[-1] == text:
        return False
    return True


def missing_fleet_readiness(bases, rmf_up, *, now_s, started_s, timeout_s=BRINGUP_READY_S):
    """Name every gap. goals_sent stays a caller concern: this never sends.

    ``bases`` is a list of dicts with name, map_odom, odom_base, active,
    localization. ``rmf_up`` maps a process name to a bool. ``now_s`` and
    ``started_s`` are the injected clock. The error is None only when
    nothing is missing. After ``timeout_s`` the same gaps are a failure.
    """
    gaps = []
    for base in bases:
        local = missing_nav_readiness(
            map_odom=bool(base.get("map_odom")),
            odom_base=bool(base.get("odom_base")),
            active=base.get("active") or (),
            localization_published=bool(base.get("localization")),
        )
        for item in local:
            gaps.append(f"{base['name']}: {item}")
        if not base.get("heartbeat"):
            gaps.append(f"{base['name']}: heartbeat")
        if not base.get("registered"):
            gaps.append(f"{base['name']}: rmf_registration")
    for name in RMF_PROCESSES:
        if not rmf_up.get(name):
            gaps.append(f"rmf: {name}")
    if not gaps:
        return None, False
    elapsed = float(now_s) - float(started_s)
    timed_out = elapsed >= float(timeout_s)
    text = "fleet not ready: " + ", ".join(gaps)
    if timed_out:
        text = text + f" (timeout {timeout_s:.0f}s)"
    return text, timed_out


def nav_readiness_line(base_name, gaps):
    """Prefix the existing single-base sentence with the base name."""
    text = nav_readiness_error(gaps)
    if text is None:
        return None
    return f"{base_name}: {text}"


def send_nav_if_ready(ready_error, sends):
    """One send after readiness. A gap does not increment the counter."""
    if ready_error is not None:
        return sends, False
    return sends + 1, True


def print_job_settled(states):
    """True when every robot has finished its task and is stopped.

    A print check that ends during a retreat closes the bag on the
    executor and the next check starts on a live Nav2 goal. Each entry
    is (phase, stopped, task_id, pending).
    """
    if not states:
        return False
    for phase, stopped, task_id, pending in states:
        if phase != "idle" or not stopped or pending or task_id:
            return False
    return True


def dropout_task_ids(stored_task_id, current_task_id):
    """Ids to cancel when a base drops out.

    ``stored_task_id`` is the last print this base ran. ``current_task_id``
    is the compose task still underway. The print-zone mutex is held by
    the underway task. Cancelling only the stored id leaves that lock.
    """
    found = []
    for item in (current_task_id, stored_task_id):
        text = str(item or "")
        if text and text not in found:
            found.append(text)
    return found


def reassignment_received(phase, station_id, reassigned_ids, response_kind):
    """The survivor has the new work.

    A station it already finished does not count. The dispatcher accepting
    the replacement request does, and so does navigating or printing one
    of the reassigned stations.
    """
    if response_kind == "reassign":
        return True
    if station_id in reassigned_ids and phase in ("navigating", "act_print", "act_print_seq"):
        return True
    return False


def obstacle_closure(layout, pose, radius=OBSTACLE_LANE_M):
    """Lanes and waypoints a stopped chassis occupies.

    Both directions of a lane are included, and so are bypass lanes.
    A holding point inside the radius is occupied even though it has no mutex.
    """
    if pose is None:
        return {"lanes": [], "waypoints": [], "lane_names": []}
    if len(pose) >= 3:
        point = chassis_center(pose)
    else:
        point = (float(pose[0]), float(pose[1]))
    lanes = []
    names = []
    seen = set()
    for lane in layout["lanes"]:
        begin = layout["waypoints"][lane["begin"]]
        end = layout["waypoints"][lane["end"]]
        dist = _segment_distance(point[0], point[1], begin["x"], begin["y"], end["x"], end["y"])
        if dist >= float(radius):
            continue
        lanes.append(int(lane["index"]))
        pair = tuple(sorted((lane["begin_name"], lane["end_name"])))
        if pair not in seen:
            seen.add(pair)
            names.append(f"{pair[0]}-{pair[1]}")
    waypoints = []
    for waypoint in layout["waypoints"]:
        dist = math.hypot(waypoint["x"] - point[0], waypoint["y"] - point[1])
        if dist < float(radius):
            waypoints.append(waypoint["name"])
    return {"lanes": lanes, "waypoints": waypoints, "lane_names": names}


def retreat_for_block(layout, station, closure):
    """Keep the station retreat when that hold is free and still reachable.

    An occupied hold is replaced by the nearest free holding point the
    closed lanes still leave reachable from the station.
    """
    closed = closure.get("lanes") or []
    blocked = set(closure.get("waypoints") or [])
    current = station["retreat"]
    reached = reachable(layout, station["waypoint"], closed)
    if current not in blocked and current in reached:
        return current
    origin = None
    candidates = []
    for waypoint in layout["waypoints"]:
        if waypoint["name"] == station["waypoint"]:
            origin = waypoint
        if not waypoint.get("holding"):
            continue
        if waypoint["name"] in blocked or waypoint["name"] not in reached:
            continue
        candidates.append(waypoint)
    if not candidates or origin is None:
        return current

    def _key(waypoint):
        return (
            math.hypot(waypoint["x"] - origin["x"], waypoint["y"] - origin["y"]),
            waypoint["name"],
        )

    return min(candidates, key=_key)["name"]


def task_ids_to_cancel(pending, current_ids, mode):
    """Task ids from one check, plus whatever each robot is still running.

    Direct requests use the request id as the task id. Dispatched tasks
    use the id from the response. Cancelling both clears the queue
    before the next check sends its own goals.
    """
    found = set()
    for item in pending:
        if item.get("mode") != mode:
            continue
        if item.get("task_id"):
            found.add(str(item["task_id"]))
        if item.get("request_id"):
            found.add(str(item["request_id"]))
    for current in current_ids:
        if current:
            found.add(str(current))
    return sorted(found)


def navigation_failure_counts(goal_check, active_check):
    """A Nav2 abort fails only the check that issued that goal."""
    if not active_check:
        return False
    return goal_check == active_check


def nav_result_policy(status, sends):
    """A reject, abort, or timeout fails and is not resent.

    ``sends`` must already be 1. The caller does not get permission to
    send again.
    """
    if sends != 1:
        return {"ok": False, "reason": "navigation", "resend": False, "sends": sends}
    if status == "succeeded":
        return {"ok": True, "reason": None, "resend": False, "sends": sends}
    return {"ok": False, "reason": "navigation", "resend": False, "sends": sends}


def localization_decision(xy_m, yaw_rad):
    """Refuse the print before any arm motion when the datum is outside the gate."""
    if localization_ok(xy_m, yaw_rad):
        return {"print": True, "arm_motion": True, "reason": None, "arm_goals": 0}
    return {"print": False, "arm_motion": False, "reason": "localization", "arm_goals": 0}


def printing_motion_decision(phase, event):
    """A base-motion event during printing stops that arm.

    The fleet treats this like a dropout of the printing base. The
    station is not complete. If no other base is healthy the job fails.
    """
    if phase == "printing" and event == "base_motion":
        return {
            "arm": "stop",
            "extruding": False,
            "station_complete": False,
            "dropout": True,
            "reason": "base_motion_while_printing",
        }
    return {
        "arm": "keep",
        "extruding": phase == "printing",
        "station_complete": False,
        "dropout": False,
        "reason": None,
    }


def mid_print_dropout(status):
    """Stop extrusion and cancel the arm. Do not mark the station complete."""
    if status != "printing":
        raise ValueError(status)
    return {
        "extruding": False,
        "arm": "cancel",
        "status": "printing",
        "completed": False,
        "reason": "mid_print_dropout",
    }


def heartbeat_lost(last_receipt_s, now_s, loss_s=HEARTBEAT_LOSS_S):
    if last_receipt_s is None or now_s is None:
        return False
    return float(now_s) - float(last_receipt_s) >= float(loss_s)


def detection_within_bound(last_receipt_s, detected_s, bound_s=HEARTBEAT_DETECT_S):
    return float(detected_s) - float(last_receipt_s) <= float(bound_s)


def aa2_deadline(detected_s, now_s, limit_s=AA2_FAIL_S):
    """True once the safe-failure window has been exceeded."""
    return float(now_s) - float(detected_s) > float(limit_s)


class Ledger:
    """One owner generation per station. Completed stations are not reprinted."""

    def __init__(self, station_ids):
        self.stations = {
            sid: {
                "id": sid,
                "status": "pending",
                "owner": None,
                "generation": 0,
                "task_id": None,
                "reassignments": 0,
                "old_owner": None,
                "old_task_id": None,
                "api": None,
            }
            for sid in station_ids
        }
        self.events = []
        self.job_status = "running"
        self.job_reason = None
        self.active_owner = {}

    def _record(self, kind, **fields):
        event = {"kind": kind}
        event.update(fields)
        self.events.append(event)
        return event

    def assign(self, sid, owner, task_id):
        station = self.stations[sid]
        if station["status"] == "completed":
            self._record("reject_reprint", station=sid, owner=owner, task_id=task_id)
            return False
        current = station["owner"]
        if current is not None and current != owner and station["status"] in ("assigned", "printing"):
            self._record("reject_second_owner", station=sid, owner=owner, current=current)
            return False
        station["generation"] += 1
        station["owner"] = owner
        station["task_id"] = task_id
        station["status"] = "assigned"
        self.active_owner[sid] = owner
        self._record(
            "assigned",
            station=sid,
            owner=owner,
            task_id=task_id,
            generation=station["generation"],
        )
        return True

    def mark_printing(self, sid, owner, generation):
        station = self.stations[sid]
        if not self._matches(station, owner, generation) or station["status"] == "completed":
            self._record("reject_printing", station=sid, owner=owner, generation=generation)
            return False
        station["status"] = "printing"
        self.active_owner[sid] = owner
        self._record("printing", station=sid, owner=owner, generation=generation)
        return True

    def mark_completed(self, sid, owner, generation):
        station = self.stations[sid]
        if station["status"] == "completed":
            self._record("reject_reprint", station=sid, owner=owner, generation=generation)
            return False
        if not self._matches(station, owner, generation):
            self._record("reject_completion", station=sid, owner=owner, generation=generation)
            return False
        station["status"] = "completed"
        station["owner"] = None
        self.active_owner.pop(sid, None)
        self._record("completed", station=sid, owner=owner, generation=generation)
        return True

    def reassign(self, sid, new_owner, new_task_id, api):
        """At most one reassignment. The new generation invalidates the old owner."""
        station = self.stations[sid]
        if station["status"] == "completed":
            self._record("reject_reprint", station=sid, owner=new_owner)
            return False
        if station["reassignments"] >= 1:
            self._record("reject_second_reassignment", station=sid, owner=new_owner)
            return False
        old_owner = station["owner"]
        old_task = station["task_id"]
        old_generation = station["generation"]
        station["reassignments"] = 1
        station["old_owner"] = old_owner
        station["old_task_id"] = old_task
        station["api"] = api
        station["generation"] = old_generation + 1
        station["owner"] = new_owner
        station["task_id"] = new_task_id
        station["status"] = "reassigned"
        if new_owner:
            self.active_owner[sid] = new_owner
        else:
            self.active_owner.pop(sid, None)
        self._record(
            "reassigned",
            station=sid,
            old_owner=old_owner,
            new_owner=new_owner,
            old_task_id=old_task,
            new_task_id=new_task_id,
            old_generation=old_generation,
            generation=station["generation"],
            api=api,
        )
        return True

    def note_survivor(self, sid, owner, task_id):
        """The survivor started work that reassignment already recorded."""
        station = self.stations[sid]
        if station["status"] == "completed":
            return False
        if station["owner"] not in (None, owner) and station["reassignments"] == 0:
            return self.reassign(sid, owner, task_id, "rmf_reassign_observed")
        if station["owner"] == owner:
            station["task_id"] = task_id or station["task_id"]
            if station["status"] in ("pending", "reassigned"):
                station["status"] = "assigned"
                self.active_owner[sid] = owner
            return True
        if station["owner"] is None and station["status"] in ("pending", "reassigned"):
            return self.assign(sid, owner, task_id)
        self._record("reject_second_owner", station=sid, owner=owner, current=station["owner"])
        return False

    def drop_owner(self, owner):
        """Unfinished stations keep their ids and are not marked complete."""
        released = []
        for sid, station in self.stations.items():
            if station["owner"] != owner:
                continue
            if station["status"] == "completed":
                continue
            station["status"] = "pending" if station["status"] != "printing" else "printing"
            if sid in self.active_owner and self.active_owner[sid] == owner:
                self.active_owner.pop(sid, None)
            released.append(sid)
        self._record("dropout", owner=owner, stations=list(released))
        return released

    def fail_job(self, reason):
        self.job_status = "failed"
        self.job_reason = reason
        self.active_owner.clear()
        for station in self.stations.values():
            if station["status"] != "completed":
                station["owner"] = None
        self._record("job_failed", reason=reason)
        return False

    def stale_command(self, sid, owner, generation):
        station = self.stations[sid]
        if self._matches(station, owner, generation) and station["status"] not in ("completed",):
            return True
        self._record("reject_stale_command", station=sid, owner=owner, generation=generation)
        return False

    def stale_completion(self, sid, owner, generation):
        """Reject. The snapshot of every station is unchanged on failure."""
        station = self.stations[sid]
        before = dict(station)
        owners = dict(self.active_owner)
        accepted = self.mark_completed(sid, owner, generation)
        if accepted:
            return True
        station.clear()
        station.update(before)
        self.active_owner.clear()
        self.active_owner.update(owners)
        return False

    def unfinished_owned_by(self, owner):
        return [
            sid
            for sid, station in self.stations.items()
            if station["owner"] == owner and station["status"] != "completed"
        ]

    def one_active_owner(self, sid):
        owners = set()
        station = self.stations[sid]
        if station["status"] in ("assigned", "printing", "reassigned") and station["owner"]:
            owners.add(station["owner"])
        if self.active_owner.get(sid):
            owners.add(self.active_owner[sid])
        return len(owners) <= 1

    @staticmethod
    def _matches(station, owner, generation):
        return station["owner"] == owner and int(station["generation"]) == int(generation)

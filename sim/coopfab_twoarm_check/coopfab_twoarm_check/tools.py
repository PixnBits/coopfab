# SPDX-License-Identifier: Apache-2.0
"""Placeholder tool dock and the left-arm tool-changer state machine.

The tools are labelled placeholders. Their TCP offsets and boxes are
not measured hardware, and this module does not invent a mass or edit an
upstream link inertial. The dock rack is a planning-scene box outside the
shared print band. ``soldering_iron`` is a third placeholder on its own
pad so the gripper and print-head rack is not resized.

Motion stays behind the callbacks in ``execute_swap`` and ``execute_task``.
A refused task returns before ``move`` is called.
"""

import itertools
import math

from coopfab_twoarm_check.coop import GATE_LABEL, NO_MOTION_JOINT_SPAN_RAD
from coopfab_twoarm_check.toolpath import (
    BAND_X,
    BAND_Y,
    BAND_Z,
    in_band,
    sample_joint_values,
)

PLACEHOLDER_NOTE = (
    "Placeholder geometry for the simulated dock. Not a measured tool, "
    "not a mass, and not an edit of an upstream link inertial."
)

# Metres, in gripper_frame. gripper matches the existing nozzle placeholder
# (urdf nozzle_tcp_joint z = 0.01). print_head is a longer placeholder on
# the same axis. soldering_iron sits between them so the three TCP offsets
# and the three boxes are distinct. None of these is a measured tool.
TOOLS = {
    "gripper": {
        "label": "placeholder",
        "tcp_offset_m": (0.0, 0.0, 0.010),
        "box_m": (0.012, 0.016, 0.012),
        "note": PLACEHOLDER_NOTE,
    },
    "print_head": {
        "label": "placeholder",
        "tcp_offset_m": (0.0, 0.0, 0.030),
        "box_m": (0.010, 0.010, 0.028),
        "note": PLACEHOLDER_NOTE,
    },
    "soldering_iron": {
        "label": "placeholder",
        "tcp_offset_m": (0.0, 0.0, 0.020),
        "box_m": (0.006, 0.006, 0.022),
        "note": PLACEHOLDER_NOTE,
    },
}

RACK_ID = "tool_dock_rack"
SEAT_TOPIC = "/coopfab/tool_seat"
UNVERIFIED_SUFFIX = "_unverified"

# Nominal lift from a bay seat to its approach, metres, world +Z.
# The search may use a shorter lift when the longer one is not reachable.
DOCK_LIFT_M = 0.040
DOCK_LIFTS_M = (0.040, 0.025, 0.015)
# Band Y starts at -0.04. Seats at or below this are on the left-arm side.
DOCK_Y_MAX = -0.05
MIN_BAY_SEPARATION_M = 0.05
LEFT_BASE_M = (0.0, -0.15, 0.0)
TOUCH_LINK_SUFFIXES = (
    "gripper_link",
    "gripper_frame_link",
    "jaw_link",
    "wrist_link",
)

# One Gazebo swap plus print segment, measured while the 0.020/0.020/0.010/0.006
# collection gates were still in force. Approach max 0.361 mm, seat max
# 0.440 mm, segment peak 0.847 mm, segment RMS 0.548 mm. Twice those errors,
# rounded up to 0.1 mm. Not a hardware spec. The no-motion gate below is the
# existing check J/N constant and is not a new or looser budget.
TOOL_APPROACH_BUDGET_M = 0.0008
TOOL_SEAT_BUDGET_M = 0.0009
TOOL_TRACK_PEAK_BUDGET_M = 0.0017
TOOL_TRACK_RMS_BUDGET_M = 0.0011
BUDGET_LABEL = "sim-derived"
BUDGET_NOTE = (
    "Sim-derived from one Gazebo tool swap and print segment on this "
    "placeholder dock: approach 0.361 mm, seat 0.440 mm, segment peak "
    "0.847 mm, segment RMS 0.548 mm. Gates are twice those errors, rounded "
    "up to 0.1 mm: approach 0.8 mm, seat 0.9 mm, peak 1.7 mm, RMS 1.1 mm. "
    "Not a hardware spec. The no-motion gate is the existing sim-derived "
    "0.01 rad check J/N budget."
)


def object_id(tool_name):
    return f"tool_{tool_name}"


def touch_links(side):
    return [f"{side}_{suffix}" for suffix in TOUCH_LINK_SUFFIXES]


def tool_offset(tool_name):
    return tuple(TOOLS[tool_name]["tcp_offset_m"])


def tool_geometry():
    """JSON-ready placeholder definitions. Offsets stay in metres."""
    geometry = {}
    for name, spec in TOOLS.items():
        geometry[name] = {
            "label": spec["label"],
            "object_id": object_id(name),
            "tcp_offset_m": [round(float(value), 6) for value in spec["tcp_offset_m"]],
            "box_m": [round(float(value), 6) for value in spec["box_m"]],
            "note": spec["note"],
        }
    return geometry


def dist3(a, b):
    return math.sqrt(sum((float(a[i]) - float(b[i])) ** 2 for i in range(3)))


def rotate_vector(quaternion, vector):
    """Rotate ``vector`` by a unit quaternion ``(x, y, z, w)``."""
    x, y, z, w = (float(value) for value in quaternion)
    vx, vy, vz = (float(value) for value in vector)
    cx = y * vz - z * vy
    cy = z * vx - x * vz
    cz = x * vy - y * vx
    ccx = y * cz - z * cy
    ccy = z * cx - x * cz
    ccz = x * cy - y * cx
    return (
        vx + 2.0 * w * cx + 2.0 * ccx,
        vy + 2.0 * w * cy + 2.0 * ccy,
        vz + 2.0 * w * cz + 2.0 * ccz,
    )


def tool_tip(origin, quaternion, offset):
    """World point of a gripper-frame offset."""
    rotated = rotate_vector(quaternion, offset)
    return tuple(float(origin[i]) + rotated[i] for i in range(3))


def approach_of(tip, lift=DOCK_LIFT_M):
    return (float(tip[0]), float(tip[1]), float(tip[2]) + float(lift))


# Half the 22 mm iron box, plus a millimetre. The approach may come
# closer to the seat only once the tip is above this.
IRON_BODY_ABOVE_SEAT_M = 0.012


def _horiz(a, b):
    return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))


def _point(point):
    return (float(point[0]), float(point[1]), float(point[2]))


def _dedupe_points(points):
    kept = []
    for point in points:
        point = _point(point)
        if kept and _horiz(kept[-1], point) < 1e-4 and abs(kept[-1][2] - point[2]) < 1e-4:
            continue
        kept.append(point)
    return kept


def route_clears_iron(points, seat_tip, body_above_m=IRON_BODY_ABOVE_SEAT_M):
    """True when the tip does not close on the iron until it is above the body.

    A straight climb from a nearby bay seat passes through the iron. The
    jaw then meets ``tool_soldering_iron``. This is a geometric filter,
    not a collision checker and not a budget.
    """
    if len(points) < 2:
        return False
    ceiling = float(seat_tip[2]) + float(body_above_m)
    start_h = _horiz(points[0], seat_tip)
    limit = max(0.0, start_h - 1e-4)
    for start, end in zip(points, points[1:]):
        for step in range(0, 11):
            fraction = step / 10.0
            point = tuple(
                float(start[index]) + fraction * (float(end[index]) - float(start[index]))
                for index in range(3)
            )
            if float(point[2]) >= ceiling:
                continue
            if _horiz(point, seat_tip) < limit:
                return False
    return True


def iron_clearance_routes(start_tip, approach_tip, seat_tip):
    """Polylines from ``start_tip`` to ``approach_tip`` that stay off the iron.

    Each route rises beside the seat, slides in only once it is above the
    body, then drops to the stored approach. Points outside the left
    workspace or inside the print band are dropped. The caller still
    collision-checks the joint path.
    """
    start = _point(start_tip)
    approach = _point(approach_tip)
    seat = _point(seat_tip)
    hx = start[0] - seat[0]
    hy = start[1] - seat[1]
    norm = math.hypot(hx, hy)
    if norm < 1e-6:
        ux, uy = 0.0, -1.0
    else:
        ux, uy = hx / norm, hy / norm
    px, py = -uy, ux
    offsets = (
        (0.0, 0.0),
        (ux * 0.02, uy * 0.02),
        (ux * 0.04, uy * 0.04),
        (px * 0.03, py * 0.03),
        (-px * 0.03, -py * 0.03),
        (ux * 0.02 + px * 0.02, uy * 0.02 + py * 0.02),
    )
    rises = (0.02, 0.01, 0.0, 0.03)
    routes = []
    seen = set()
    for ox, oy in offsets:
        for rise in rises:
            high = min(0.35, max(approach[2] + float(rise), seat[2] + 0.02))
            if high + 1e-9 < approach[2]:
                continue
            aside = (start[0] + ox, start[1] + oy, start[2])
            aside_high = (aside[0], aside[1], high)
            above = (approach[0], approach[1], high)
            points = _dedupe_points([start, aside, aside_high, above, approach])
            if len(points) < 2 or not route_clears_iron(points, seat):
                continue
            if any(in_band(point) or not in_left_workspace(point) for point in points):
                continue
            key = tuple((round(point[0], 4), round(point[1], 4), round(point[2], 4)) for point in points)
            if key in seen:
                continue
            seen.add(key)
            routes.append(points)
    return routes


def in_left_workspace(point):
    """Coarse reach filter around the left base. FK still has to agree."""
    dx = float(point[0]) - LEFT_BASE_M[0]
    dy = float(point[1]) - LEFT_BASE_M[1]
    dz = float(point[2]) - LEFT_BASE_M[2]
    reach = math.sqrt(dx * dx + dy * dy + dz * dz)
    return 0.10 <= reach <= 0.45 and 0.05 <= float(point[2]) <= 0.36


def dock_tip_ok(tip, lift=DOCK_LIFT_M, strict=True):
    """True when the seat and the lifted approach are outside the band."""
    approach = approach_of(tip, lift)
    if in_band(tip) or in_band(approach):
        return False
    if not in_left_workspace(tip) or not in_left_workspace(approach):
        return False
    if strict and float(tip[1]) > DOCK_Y_MAX:
        return False
    return True


def _aabb_hits_band(center, size):
    band_c = (
        0.5 * (BAND_X[0] + BAND_X[1]),
        0.5 * (BAND_Y[0] + BAND_Y[1]),
        0.5 * (BAND_Z[0] + BAND_Z[1]),
    )
    band_h = (
        0.5 * (BAND_X[1] - BAND_X[0]),
        0.5 * (BAND_Y[1] - BAND_Y[0]),
        0.5 * (BAND_Z[1] - BAND_Z[0]),
    )
    half = (float(size[0]) / 2.0, float(size[1]) / 2.0, float(size[2]) / 2.0)
    return all(abs(center[axis] - band_c[axis]) <= half[axis] + band_h[axis] for axis in range(3))


def rack_geometry(seat_a, seat_b, drop_m=0.03, thickness_m=0.006, pad_m=0.012):
    """Shelf under the two seats. Shifted in -Y until it misses the band."""
    z = min(float(seat_a[2]), float(seat_b[2])) - float(drop_m)
    size = (
        max(abs(float(seat_b[0]) - float(seat_a[0])) + 2.0 * pad_m, 0.02),
        max(abs(float(seat_b[1]) - float(seat_a[1])) + 2.0 * pad_m, 0.02),
        float(thickness_m),
    )
    center = (
        0.5 * (float(seat_a[0]) + float(seat_b[0])),
        0.5 * (float(seat_a[1]) + float(seat_b[1])),
        z,
    )
    for _step in range(8):
        if not _aabb_hits_band(center, size):
            break
        center = (center[0], center[1] - 0.02, center[2])
    return size, center


def dock_sample_values():
    """Extra left-arm samples. Acceptance is by FK, not by these numbers."""
    pans = (-1.4, -0.4, 0.4, 1.2)
    lifts = (-1.2, -0.7, -0.2, 0.6)
    elbows = (-0.6, 0.2, 0.9)
    wrists = (0.0, 1.0)
    return [
        (float(pan), float(lift), float(elbow), float(wrist), 0.0)
        for pan, lift, elbow, wrist in itertools.product(pans, lifts, elbows, wrists)
    ]


def dock_search_values():
    seen = set()
    ordered = []
    for values in list(sample_joint_values("left")) + dock_sample_values():
        key = tuple(round(float(value), 5) for value in values)
        if key in seen:
            continue
        seen.add(key)
        ordered.append(tuple(float(value) for value in values))
    return ordered


def rank_bay_pairs(gripper_rows, print_rows, left_tip=None, right_tip=None, limit=8):
    """Prefer a left-side pair about 0.08 m apart, clear of both current tips."""
    ranked = []
    for gripper in gripper_rows:
        for print_head in print_rows:
            separation = dist3(gripper["tip"], print_head["tip"])
            if separation < MIN_BAY_SEPARATION_M:
                continue
            if left_tip is not None and (
                dist3(gripper["tip"], left_tip) < 0.05 or dist3(print_head["tip"], left_tip) < 0.05
            ):
                continue
            if right_tip is not None and (
                dist3(gripper["tip"], right_tip) < 0.05 or dist3(print_head["tip"], right_tip) < 0.05
            ):
                continue
            strict = gripper["tip"][1] <= DOCK_Y_MAX and print_head["tip"][1] <= DOCK_Y_MAX
            score = (
                1 if strict else 0,
                -abs(separation - 0.08),
                -float(gripper["tip"][1]) - float(print_head["tip"][1]),
            )
            ranked.append((score, gripper, print_head))
    ranked.sort(key=lambda item: item[0], reverse=True)
    return [(gripper, print_head) for _score, gripper, print_head in ranked[:limit]]


def rank_extra_seats(rows, occupied_tips, left_tip=None, right_tip=None, limit=8):
    """Seats clear of the tools already on the rack and of both current tips."""
    ranked = []
    for row in rows:
        tip = row["tip"]
        if any(dist3(tip, other) < MIN_BAY_SEPARATION_M for other in occupied_tips):
            continue
        if left_tip is not None and dist3(tip, left_tip) < 0.05:
            continue
        if right_tip is not None and dist3(tip, right_tip) < 0.05:
            continue
        separation = min(dist3(tip, other) for other in occupied_tips) if occupied_tips else 0.1
        strict = float(tip[1]) <= DOCK_Y_MAX
        score = (1 if strict else 0, min(separation, 0.12), -float(tip[1]))
        ranked.append((score, row))
    ranked.sort(key=lambda item: item[0], reverse=True)
    return [row for _score, row in ranked[:limit]]


def sequence_counts(steps, events):
    return {
        "approaches": sum(1 for step, _bay in steps if step == "approach"),
        "seats": sum(1 for step, _bay in steps if step == "seat"),
        "clears": sum(1 for step, _bay in steps if step == "clear"),
        "departs": sum(1 for step, _bay in steps if step == "depart"),
        "docks": sum(1 for event in events if event.get("kind") == "dock"),
        "undocks": sum(1 for event in events if event.get("kind") == "undock"),
        "verifications": sum(1 for event in events if event.get("kind") == "verify"),
        "transitions": sum(1 for event in events if event.get("kind") == "transition"),
        "refusals": sum(1 for event in events if event.get("kind") == "refuse"),
    }


def format_tool_event(event):
    kind = event.get("kind")
    if kind == "transition":
        return f"tool state from={event['from']} to={event['to']} arm={event['arm']}"
    if kind == "dock":
        return f"tool dock arm={event['arm']} tool={event['tool']} bay={event['bay']}"
    if kind == "undock":
        return f"tool undock arm={event['arm']} tool={event['tool']} bay={event['bay']}"
    if kind == "verify":
        return (
            f"tool verify arm={event['arm']} expected={event['expected']} "
            f"tool_id={event['tool_id']} seated={'true' if event['seated'] else 'false'} "
            f"ok={'true' if event['ok'] else 'false'} injected={event['injected'] or 'none'}"
        )
    if kind == "refuse":
        return (
            f"tool refuse arm={event['arm']} required={event['required']} "
            f"mounted={event['mounted']} reason={event['reason']}"
        )
    return f"tool event kind={kind}"


def _xyz(point):
    if point is None:
        return None
    return [round(float(value), 6) for value in point]


def _round_m(value):
    if value is None:
        return None
    return round(float(value), 6)


class SeatSensor:
    """Simulated tool-seat / ID reading.

    ``inject`` is ``mismatch`` or ``dropped`` for check T. A normal read
    returns the tool last latched on that arm.
    """

    def __init__(self):
        self._latched = {}
        self.inject = None

    def latch(self, arm, tool_id):
        self._latched[arm] = tool_id

    def release(self, arm):
        self._latched[arm] = None

    def read(self, arm):
        actual = self._latched.get(arm)
        if self.inject == "dropped":
            return {"tool_id": "none", "seated": False, "injected": "dropped"}
        if self.inject == "mismatch":
            reported = "gripper" if actual == "print_head" else "print_head"
            return {"tool_id": reported, "seated": True, "injected": "mismatch"}
        if not actual:
            return {"tool_id": "none", "seated": False, "injected": None}
        return {"tool_id": actual, "seated": True, "injected": None}


class ToolChanger:
    """Mounted tool, bay occupancy, and the active TCP offset. No motion."""

    def __init__(self, sensor=None, on_event=None):
        self.mounted = {"left": "none", "right": "none"}
        self.tcp = {"left": None, "right": None}
        self.bays = {name: True for name in TOOLS}
        self.faulted = False
        self.fault_reason = None
        self.phase = "idle"
        self.sensor = sensor if sensor is not None else SeatSensor()
        self.on_event = on_event
        self._events = []

    def events(self):
        return list(self._events)

    def clear_log(self):
        self._events = []

    def _push(self, event):
        self._events.append(event)
        if self.on_event is not None:
            self.on_event(event)

    def transition(self, arm, new):
        old = self.phase
        if old == new:
            return
        self.phase = new
        self._push({"kind": "transition", "arm": arm, "from": old, "to": new})

    def set_mounted(self, arm, tool_id):
        """Initial mount. Does not log a swap."""
        if tool_id in ("none", None):
            self.mounted[arm] = "none"
            self.tcp[arm] = None
            self.sensor.release(arm)
            return
        if tool_id not in TOOLS:
            raise ValueError(tool_id)
        self.mounted[arm] = tool_id
        self.tcp[arm] = tool_offset(tool_id)
        self.bays[tool_id] = False
        for other in TOOLS:
            if other == tool_id or self.bays.get(other) == "unknown":
                continue
            if all(self.mounted[name] != other for name in self.mounted):
                self.bays[other] = True
        self.sensor.latch(arm, tool_id)

    def gate(self, arm, required):
        """Refusal reason, or None when the required tool is mounted.

        ``fault`` covers a failed seat check (``mounted_tool`` is unknown).
        This does not move the arm.
        """
        if self.faulted or self.mounted.get(arm) == "unknown":
            return "fault"
        mounted = self.mounted.get(arm, "none")
        if mounted == required:
            return None
        if mounted == "none":
            return "none_mounted"
        return "wrong_tool"

    def swap_block(self, arm, target):
        """Reason to refuse a swap before any bay motion."""
        if self.faulted or self.mounted.get(arm) == "unknown":
            return "fault"
        if target not in TOOLS:
            return "not_a_tool"
        if self.mounted.get(arm) == target:
            return "already_mounted"
        if self.bays.get(target) is not True:
            return "bay_empty"
        current = self.mounted.get(arm, "none")
        if current not in TOOLS and current != "none":
            return "fault"
        return None

    def note_refuse(self, arm, required, reason):
        self._push(
            {
                "kind": "refuse",
                "arm": arm,
                "required": required,
                "mounted": self.mounted.get(arm),
                "reason": reason,
            }
        )

    def release(self, arm, tool):
        if self.mounted.get(arm) != tool:
            raise RuntimeError(f"{arm} has {self.mounted.get(arm)}, not {tool}")
        self.transition(arm, "release")
        self.mounted[arm] = "none"
        self.tcp[arm] = None
        self.bays[tool] = True
        self.sensor.release(arm)
        self._push({"kind": "dock", "arm": arm, "tool": tool, "bay": tool})

    def latch(self, arm, tool):
        if self.bays.get(tool) is not True:
            raise RuntimeError(f"bay {tool} is not occupied")
        self.transition(arm, "latch")
        self.bays[tool] = False
        self.mounted[arm] = tool
        self.tcp[arm] = tool_offset(tool)
        self.sensor.latch(arm, tool)
        self._push({"kind": "undock", "arm": arm, "tool": tool, "bay": tool})

    def verify(self, arm, expected):
        reading = self.sensor.read(arm)
        ok = (
            not self.faulted
            and reading["seated"]
            and reading["tool_id"] == expected
            and self.mounted.get(arm) == expected
        )
        self.transition(arm, "verify")
        self._push(
            {
                "kind": "verify",
                "arm": arm,
                "expected": expected,
                "tool_id": reading["tool_id"],
                "seated": bool(reading["seated"]),
                "ok": bool(ok),
                "injected": reading["injected"],
            }
        )
        if ok:
            return True
        self.mounted[arm] = "unknown"
        self.tcp[arm] = None
        self.bays[expected] = "unknown"
        self.faulted = True
        if reading["injected"] == "dropped" or not reading["seated"]:
            self.fault_reason = "tool_dropped"
        else:
            self.fault_reason = "tool_seat_mismatch"
        self.transition(arm, "fault")
        return False


def execute_task(changer, arm, required, move):
    """Run a task only when ``required`` is mounted. Otherwise do not move."""
    reason = changer.gate(arm, required)
    if reason:
        changer.note_refuse(arm, required, reason)
        return {"ok": False, "refused": True, "reason": reason, "moved": False}
    move("task", required)
    return {"ok": True, "refused": False, "reason": None, "moved": True}


def execute_swap(changer, arm, target, move, scene, inject=None):
    """Bay approach, release, target bay, latch, verify, depart.

    ``move(step, bay)`` and ``scene(op, tool)`` are the only side effects.
    A blocked swap returns before either is called. A failed seat check
    does not call the depart move.
    """
    blocked = changer.swap_block(arm, target)
    if blocked:
        changer.note_refuse(arm, target, blocked)
        return {
            "ok": False,
            "refused": True,
            "reason": blocked,
            "status": "refused",
            "moved": False,
            "steps": [],
        }
    changer.sensor.inject = inject
    steps = []

    def go(step, bay):
        steps.append((step, bay))
        move(step, bay)

    current = changer.mounted[arm]
    if current not in ("none", "unknown"):
        changer.transition(arm, "approach_current")
        go("approach", current)
        changer.transition(arm, "seat_current")
        go("seat", current)
        scene("detach", current)
        changer.release(arm, current)
        go("clear", current)
        scene("place", current)
    changer.transition(arm, "approach_target")
    go("approach", target)
    scene("unplace", target)
    changer.transition(arm, "seat_target")
    go("seat", target)
    scene("attach", target)
    changer.latch(arm, target)
    ok = changer.verify(arm, target)
    if not ok:
        scene("detach_untrusted", target)
        return {
            "ok": False,
            "refused": False,
            "reason": changer.fault_reason,
            "status": "fault",
            "moved": True,
            "steps": steps,
            "mounted_tool": changer.mounted[arm],
        }
    changer.transition(arm, "depart")
    go("depart", target)
    changer.transition(arm, "done")
    return {
        "ok": True,
        "refused": False,
        "reason": None,
        "status": "swapped",
        "moved": True,
        "steps": steps,
        "mounted_tool": changer.mounted[arm],
    }


def _tolerance():
    return {
        "label": BUDGET_LABEL,
        "approach_m": TOOL_APPROACH_BUDGET_M,
        "seat_m": TOOL_SEAT_BUDGET_M,
        "track_peak_m": TOOL_TRACK_PEAK_BUDGET_M,
        "track_rms_m": TOOL_TRACK_RMS_BUDGET_M,
        "joint_span_rad": NO_MOTION_JOINT_SPAN_RAD,
        "note": BUDGET_NOTE,
    }


def _snapshot(changer):
    return {
        "mounted_tool": {arm: changer.mounted[arm] for arm in ("left", "right")},
        "tcp_offset_m": {
            arm: None
            if changer.tcp[arm] is None
            else [round(float(value), 6) for value in changer.tcp[arm]]
            for arm in ("left", "right")
        },
        "bays": {name: changer.bays[name] for name in TOOLS},
        "phase": changer.phase,
        "events": changer.events(),
    }


def _event_groups(events):
    return {
        "transitions": [event for event in events if event.get("kind") == "transition"],
        "dock_events": [event for event in events if event.get("kind") in ("dock", "undock")],
        "verifications": [event for event in events if event.get("kind") == "verify"],
        "refusals": [event for event in events if event.get("kind") == "refuse"],
    }


def build_tool_manifest(commit, result, bag, changer, executed_path, follow_up_bag=None, dock=None):
    snap = _snapshot(changer)
    groups = _event_groups(snap["events"])
    document = {
        "commit": commit,
        "result": result,
        "report": "report.json",
        "bag": bag,
        "executed_path": executed_path,
        "tool_swap": {
            "label": "placeholder",
            "geometry": tool_geometry(),
            "transitions": groups["transitions"],
            "dock_events": groups["dock_events"],
            "verifications": groups["verifications"],
            "refusals": groups["refusals"],
            "mounted_tool": snap["mounted_tool"],
            "bays": snap["bays"],
            "tcp_offset_m": snap["tcp_offset_m"],
            "dock": dock,
        },
    }
    if follow_up_bag:
        document["follow_up_bag"] = follow_up_bag
    return document


def build_refusal_report(changer, required, reason, span, goals, check="S"):
    """Check S. Pass means the wrong tool was refused and the joints stayed put."""
    snap = _snapshot(changer)
    span_ok = span is not None and float(span) <= NO_MOTION_JOINT_SPAN_RAD
    passed = reason == "wrong_tool" and int(goals) == 0 and span_ok
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "check": check,
        "pass": bool(passed),
        "status": "refused",
        "fault": None,
        "refused": True,
        "reason": reason,
        "required_tool": required,
        "mounted_tool": snap["mounted_tool"],
        "tcp_offset_m": snap["tcp_offset_m"],
        "bays": snap["bays"],
        "goals_sent": int(goals),
        "joint_span_rad": _round_m(span) if span is not None else None,
        "no_motion_budget_rad": NO_MOTION_JOINT_SPAN_RAD,
        "no_motion_label": GATE_LABEL,
        "tolerance": _tolerance(),
        "tools": tool_geometry(),
        "events": snap["events"],
        "placeholder": True,
    }


def build_swap_report(
    changer,
    steps,
    approach_errors,
    seat_errors,
    tracking,
    attached_id,
    dock,
    goals,
):
    """Check R. Pass means the swap, the seat check, and the segment all held."""
    snap = _snapshot(changer)
    counts = sequence_counts(steps, snap["events"])
    approach_max = max(approach_errors) if approach_errors else None
    seat_max = max(seat_errors) if seat_errors else None
    peak = tracking.get("peak_m")
    rms = tracking.get("rms_m")
    samples = int(tracking.get("samples") or 0)
    verify_ok = any(event.get("kind") == "verify" and event.get("ok") for event in snap["events"])
    attached_ok = attached_id == object_id("print_head")
    sequence_ok = (
        counts["approaches"] >= 2
        and counts["seats"] >= 2
        and counts["docks"] >= 1
        and counts["undocks"] >= 1
        and counts["verifications"] >= 1
        and counts["departs"] >= 1
    )
    numbers_ok = (
        approach_max is not None
        and approach_max <= TOOL_APPROACH_BUDGET_M
        and seat_max is not None
        and seat_max <= TOOL_SEAT_BUDGET_M
        and peak is not None
        and peak <= TOOL_TRACK_PEAK_BUDGET_M
        and rms is not None
        and rms <= TOOL_TRACK_RMS_BUDGET_M
        and samples >= 5
    )
    passed = bool(
        verify_ok
        and attached_ok
        and sequence_ok
        and numbers_ok
        and bool(tracking.get("in_band"))
        and snap["mounted_tool"]["left"] == "print_head"
    )
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "check": "R",
        "pass": passed,
        "status": "completed" if passed else "fail",
        "fault": None,
        "refused": False,
        "reason": None if passed else "swap_or_segment",
        "mounted_tool": snap["mounted_tool"],
        "tcp_offset_m": snap["tcp_offset_m"],
        "bays": snap["bays"],
        "goals_sent": int(goals),
        "approach_error_m": _round_m(approach_max),
        "seat_error_m": _round_m(seat_max),
        "approach_errors_m": [_round_m(value) for value in approach_errors],
        "seat_errors_m": [_round_m(value) for value in seat_errors],
        "sequence": counts,
        "tracking": {
            "label": BUDGET_LABEL,
            "samples": samples,
            "peak_m": _round_m(peak),
            "rms_m": _round_m(rms),
            "length_m": _round_m(tracking.get("length_m")),
            "tcp_offset_m": [round(float(value), 6) for value in tool_offset("print_head")],
            "tcp_frame": "left_gripper_frame_link",
            "in_band": bool(tracking.get("in_band")),
            "start_tip_m": _xyz(tracking.get("start_tip_m")),
            "start_nozzle_m": _xyz(tracking.get("start_nozzle_m")),
        },
        "attached_collision_id": attached_id,
        "dock": dock,
        "tools": tool_geometry(),
        "events": snap["events"],
        "tolerance": _tolerance(),
        "placeholder": True,
        "geometry_label": "placeholder",
    }


def build_fault_report(changer, steps, goals, dock):
    """Check T. The seat check failed. The report does not pass."""
    snap = _snapshot(changer)
    counts = sequence_counts(steps, snap["events"])
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "check": "T",
        "pass": False,
        "status": "fault",
        "fault": changer.fault_reason or "tool_seat_mismatch",
        "refused": False,
        "reason": changer.fault_reason,
        "mounted_tool": snap["mounted_tool"],
        "tcp_offset_m": snap["tcp_offset_m"],
        "bays": snap["bays"],
        "goals_sent": int(goals),
        "sequence": counts,
        "departed": False,
        "safe_state": "held",
        "dock": dock,
        "tools": tool_geometry(),
        "events": snap["events"],
        "tolerance": _tolerance(),
        "placeholder": True,
        "follow_up": None,
    }


def add_follow_up(document, reason, refused, span, goals):
    """Record the post-fault task refusal. The report stays a fault."""
    document["follow_up"] = {
        "refused": bool(refused),
        "reason": reason,
        "goals_sent": int(goals),
        "joint_span_rad": _round_m(span) if span is not None else None,
        "no_motion_budget_rad": NO_MOTION_JOINT_SPAN_RAD,
        "no_motion_label": GATE_LABEL,
    }
    document["pass"] = False
    document["status"] = "fault"
    document["events"] = document.get("events") or []
    return document

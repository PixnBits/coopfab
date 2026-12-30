# SPDX-License-Identifier: Apache-2.0
"""Paired support-print geometry and the overhang run report.

The support contact is the existing right nozzle TCP. That frame's
origin is xyz="0 0 0.01" on right_gripper_frame_link (placeholder,
dummy mass 1e-9, inertia all zeros). No new link and no upstream
inertial edit.

The part is a short base plus a cantilever layer inside the shared
band. The support pose sits under the cantilever in X and below it in
Z. Its Y offset is a sim clearance offset so the two grippers can
share the band. It is not a measured support finger.

Tracking, hold, and tip-clearance gates are sim-derived for this
overhang motion. They are not the check G, I, or L budgets. The
cooperative nozzle gate stays 0.10 m.
"""

import math

from coopfab_twoarm_check.coop import NO_MOTION_JOINT_SPAN_RAD
from coopfab_twoarm_check.loop import compare_paths, sample_path
from coopfab_twoarm_check.toolpath import dist_to_segment, in_band

# Existing nozzle TCP. Kept in sync with so101_dual_close.urdf.xacro.
SUPPORT_TIP_FRAME = "right_nozzle_tcp"
SUPPORT_TIP_PARENT = "right_gripper_frame_link"
SUPPORT_TIP_OFFSET_M = (0.0, 0.0, 0.01)
SUPPORT_TIP_NOTE = (
    "Support contact is the existing right_nozzle_tcp. The origin is a "
    "placeholder +0.01 m along gripper_frame +Z, with the upstream "
    "gripper_frame_link dummy inertial (mass 1e-9, inertia zeros). "
    "No new frame and no upstream link inertial was changed."
)

# Commanded underside gap. Every candidate is at least this far below
# the overhang layer. Not a measured sag and not a hardware spec.
VERTICAL_SEPARATION_MIN_M = 0.020

# One completed Gazebo overhang, measured while wider provisional gates
# were still in force. Tracking peak 0.000624 m, RMS 0.000187 m. Support
# hold peak and RMS 0.000020 m. Settle error 0.000020 m. Tip-to-tip
# minimum 0.027253 m. Budgets are twice the measured peak and RMS,
# rounded up to 0.1 mm. Hold uses the larger of settle and hold peak.
# The clearance gate is half the tip-to-tip minimum, rounded down to
# 1 mm. Not a hardware spec and not an A–N budget.
OVERHANG_TRACK_PEAK_BUDGET_M = 0.0013
OVERHANG_TRACK_RMS_BUDGET_M = 0.0004
SUPPORT_HOLD_TOLERANCE_M = 0.0001
OVERHANG_CLEARANCE_GATE_M = 0.013

CLEARANCE_SCOPE = "tip_to_tip"
CLEARANCE_PAIR = "left_nozzle_tcp_to_right_nozzle_tcp"
PLANNING_COLLISION = "moveit_full_arm"
GATE_LABEL = "sim-derived"
PART_STYLE = "base_plus_cantilever"
PART_NOTE = (
    "Script-generated base plus a cantilever layer. The right nozzle TCP "
    "holds a pose under the cantilever. support_offset_y_m is a sim "
    "offset inside the overhang footprint so the grippers can share the "
    "band. No filament and no sag model. The slicer STL is a stamp; the "
    "executed path is this generator."
)

# Slicer stamp only. The executed path does not follow this mesh.
STAMP_BOX_MM = (20.0, 12.0, 0.4)


def _part(print_y, support_y, base_z, overhang_z):
    """One candidate. Support X is under the cantilever, not the base."""
    base_start = (0.186, print_y, base_z)
    base_end = (0.202, print_y, base_z)
    overhang_start = (0.202, print_y, overhang_z)
    overhang_end = (0.226, print_y, overhang_z)
    support = (0.214, support_y, base_z)
    return {
        "base_start_m": base_start,
        "base_end_m": base_end,
        "overhang_start_m": overhang_start,
        "overhang_end_m": overhang_end,
        "support_m": support,
        "vertical_separation_m": overhang_z - base_z,
        "support_offset_y_m": support_y - print_y,
        "footprint_y_m": (min(print_y, support_y), max(print_y, support_y)),
    }


# Nominal first. Later rows split the tips further if the pair collides.
CANDIDATES = (
    _part(-0.012, 0.018, 0.170, 0.200),
    _part(-0.018, 0.026, 0.168, 0.212),
    _part(-0.024, 0.032, 0.166, 0.230),
)


def nominal_part():
    return CANDIDATES[0]


def support_tip_block():
    return {
        "frame": SUPPORT_TIP_FRAME,
        "parent": SUPPORT_TIP_PARENT,
        "offset_m": [float(value) for value in SUPPORT_TIP_OFFSET_M],
        "note": SUPPORT_TIP_NOTE,
    }


def _round_point(point):
    if point is None:
        return None
    return [round(float(value), 6) for value in point]


def part_manifest(part):
    """JSON block for the run manifest and the report."""
    return {
        "style": PART_STYLE,
        "note": PART_NOTE,
        "base_start_m": _round_point(part["base_start_m"]),
        "base_end_m": _round_point(part["base_end_m"]),
        "overhang_start_m": _round_point(part["overhang_start_m"]),
        "overhang_end_m": _round_point(part["overhang_end_m"]),
        "support_m": _round_point(part["support_m"]),
        "vertical_separation_m": round(float(part["vertical_separation_m"]), 6),
        "support_offset_y_m": round(float(part["support_offset_y_m"]), 6),
        "footprint_y_m": _round_point(part["footprint_y_m"]),
        "support_tip": support_tip_block(),
        "clearance_scope": CLEARANCE_SCOPE,
        "clearance_pair": CLEARANCE_PAIR,
        "planning_collision": PLANNING_COLLISION,
    }


def part_problem(part):
    """``ok`` when the candidate is an in-band cantilever with a real gap."""
    points = (
        part["base_start_m"],
        part["base_end_m"],
        part["overhang_start_m"],
        part["overhang_end_m"],
        part["support_m"],
    )
    if any(not in_band(point) for point in points):
        return "out_of_band"
    if part["overhang_end_m"][0] <= part["base_end_m"][0]:
        return "not_cantilever"
    if part["support_m"][0] <= part["base_end_m"][0]:
        return "support_not_under_cantilever"
    if part["support_m"][0] > part["overhang_end_m"][0]:
        return "support_past_cantilever"
    y_min, y_max = part["footprint_y_m"]
    if not (y_min <= part["support_m"][1] <= y_max):
        return "support_outside_footprint"
    if part["vertical_separation_m"] < VERTICAL_SEPARATION_MIN_M - 1e-9:
        return "vertical_separation"
    if abs((part["overhang_start_m"][2] - part["support_m"][2]) - part["vertical_separation_m"]) > 1e-9:
        return "separation_mismatch"
    return "ok"


def commanded_tip_gap_m(part):
    """Distance from the support point to the overhang segment."""
    return dist_to_segment(part["support_m"], part["overhang_start_m"], part["overhang_end_m"])


def support_loss_reason(controller_state, pose_error_m, tolerance_m):
    """Why the support arm can no longer back the overhang.

    ``None`` means keep printing. A missing pose sample does not trip.
    An inactive trajectory controller does.
    """
    if controller_state is not None and controller_state != "active":
        return "controller_inactive"
    if pose_error_m is None or tolerance_m is None:
        return None
    if not math.isfinite(pose_error_m):
        return None
    if pose_error_m > tolerance_m:
        return "support_hold_drift"
    return None


def fault_name_for_loss(reason):
    if reason == "controller_inactive":
        return "right_arm_controller_deactivated"
    if reason == "support_hold_drift":
        return "support_hold_drift"
    return None


def peak_rms(values):
    """Peak and RMS. ``(None, None)`` when ``values`` is empty."""
    if not values:
        return None, None
    peak = max(float(value) for value in values)
    rms = math.sqrt(sum(float(value) ** 2 for value in values) / len(values))
    return peak, rms


class PairedSupport:
    """Explicit paired clearance. Inactive until support is checked and granted."""

    def __init__(self):
        self.active = False
        self.ready = False
        self.events = []

    def check_ready(self, error_m, tolerance_m):
        settled = (
            error_m is not None
            and math.isfinite(float(error_m))
            and float(error_m) <= float(tolerance_m)
        )
        self.ready = bool(settled)
        self.events.append(
            {
                "event": "support_ready",
                "settled": bool(settled),
                "error_m": None if error_m is None else float(error_m),
                "tolerance_m": float(tolerance_m),
            }
        )
        return bool(settled)

    def grant(self):
        if self.active:
            self.events.append({"event": "refuse", "reason": "already_active"})
            return False
        if not self.ready:
            self.events.append({"event": "refuse", "reason": "support_not_ready"})
            return False
        self.active = True
        self.events.append({"event": "grant", "reason": "support_settled"})
        return True

    def release(self, reason):
        if not self.active:
            self.events.append({"event": "refuse", "reason": "not_active"})
            return False
        self.active = False
        self.ready = False
        self.events.append({"event": "release", "reason": str(reason)})
        return True

    def admit_overhang(self):
        """False until a settled support has been granted. Logs the refusal."""
        if self.active and self.ready:
            return True
        self.events.append({"event": "refuse", "reason": "overhang_without_support"})
        return False


def paired_counts(events):
    return {
        "grants": sum(1 for event in events if event["event"] == "grant"),
        "support_ready_checks": sum(1 for event in events if event["event"] == "support_ready"),
        "releases": sum(1 for event in events if event["event"] == "release"),
        "refuses": sum(1 for event in events if event["event"] == "refuse"),
    }


def unapproved_band_entries(violations):
    return sum(1 for item in violations if item == "both_in_band")


def _score_tracking(start, end, measured):
    layers = [{"z_m": end[2], "points": [start, end]}]
    comparison = compare_paths(layers, measured)
    peak = comparison.get("peak_m")
    rms = comparison.get("rms_m")
    if peak is None or rms is None:
        return comparison
    ok = peak <= OVERHANG_TRACK_PEAK_BUDGET_M and rms <= OVERHANG_TRACK_RMS_BUDGET_M
    scored = dict(comparison)
    scored["pass"] = ok
    scored["reason"] = None if ok else "tolerance"
    return scored


def _bed(part):
    """Planning-scene stamp under the part, below the band.

    A box whose top face sat 2 mm under the base intersected
    right_gripper_link on the Jacobian walk to the support pose. The
    box is not a physical bed. Its top face is at 0.02 m.
    """
    pad = 0.002
    xs = (part["base_start_m"][0], part["base_end_m"][0])
    ys = part["footprint_y_m"]
    sx = max(xs) - min(xs) + 2.0 * pad
    sy = max(ys) - min(ys) + 2.0 * pad
    sz = 0.010
    top = 0.020
    center = (
        0.5 * (min(xs) + max(xs)),
        0.5 * (min(ys) + max(ys)),
        top - 0.5 * sz,
    )
    return (sx, sy, sz), center


def bed_for(part):
    return _bed(part)


def build_overhang_report(
    mode,
    part,
    base_printed,
    base_points,
    overhang_points,
    support_settled,
    settle_error_m,
    settle_point,
    hold_errors,
    lock,
    paired,
    min_clearance_m,
    clearance_samples,
    support_loss,
    safe_stop,
):
    """Check O passes only when the overhang finished inside the sim gates.

    Check P's report does not pass. A completed P overhang is
    ``not_interrupted``. An injected support loss is ``interrupted``.
    """
    tracking = _score_tracking(part["overhang_start_m"], part["overhang_end_m"], overhang_points)
    hold_peak, hold_rms = peak_rms(hold_errors)
    hold_ok = (
        hold_peak is not None
        and hold_rms is not None
        and hold_peak <= SUPPORT_HOLD_TOLERANCE_M
        and hold_rms <= SUPPORT_HOLD_TOLERANCE_M
    )
    clearance_ok = (
        clearance_samples > 0
        and min_clearance_m is not None
        and math.isfinite(min_clearance_m)
        and min_clearance_m > OVERHANG_CLEARANCE_GATE_M
    )
    violations = list(lock.violations)
    unapproved = unapproved_band_entries(violations)
    counts = paired_counts(paired.events)
    measured_sep = None
    if settle_point is not None:
        measured_sep = float(part["overhang_start_m"][2]) - float(settle_point[2])
    separation_ok = (
        measured_sep is not None and measured_sep + 1e-9 >= VERTICAL_SEPARATION_MIN_M
    )
    status = "interrupted" if support_loss else "completed"
    reasons = []
    if support_loss:
        reasons.append("support_lost")
    if not base_printed or len(base_points) < 2:
        reasons.append("base")
    if not support_settled:
        reasons.append("support_not_settled")
    if not tracking.get("pass"):
        reasons.append("tracking")
    if not hold_ok:
        reasons.append("hold")
    if not clearance_ok:
        reasons.append("clearance")
    if unapproved or violations:
        reasons.append("unapproved_band")
    if counts["grants"] < 1 or counts["support_ready_checks"] < 1 or counts["releases"] < 1:
        reasons.append("paired_log")
    if not separation_ok:
        reasons.append("vertical_separation")
    if part_problem(part) != "ok":
        reasons.append("part")
    if mode == "o":
        passed = status == "completed" and not reasons
    elif mode == "p":
        passed = False
        if status != "interrupted":
            reasons.append("not_interrupted")
    else:
        passed = False
        reasons.append("mode")
    fault = fault_name_for_loss(support_loss)
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "simulated": True,
        "mode": "paired_support_print",
        "check": mode.upper(),
        "pass": passed,
        "status": status,
        "reason": None if not reasons else ",".join(reasons),
        "fault": fault,
        "tolerance": {
            "label": GATE_LABEL,
            "peak_m": OVERHANG_TRACK_PEAK_BUDGET_M,
            "rms_m": OVERHANG_TRACK_RMS_BUDGET_M,
            "note": (
                "Left-arm overhang tracking budget measured in this Gazebo "
                "cell. Not the CAD-loop budget and not a hardware spec."
            ),
        },
        "overhang_tracking": {
            "label": GATE_LABEL,
            "pass": bool(tracking.get("pass")),
            "peak_m": None if tracking.get("peak_m") is None else round(tracking["peak_m"], 6),
            "rms_m": None if tracking.get("rms_m") is None else round(tracking["rms_m"], 6),
            "budget_peak_m": OVERHANG_TRACK_PEAK_BUDGET_M,
            "budget_rms_m": OVERHANG_TRACK_RMS_BUDGET_M,
            "samples": tracking.get("samples"),
            "deposited_points": tracking.get("deposited_points"),
        },
        "support_hold": {
            "label": GATE_LABEL,
            "pass": hold_ok,
            "peak_m": None if hold_peak is None else round(hold_peak, 6),
            "rms_m": None if hold_rms is None else round(hold_rms, 6),
            "budget_m": SUPPORT_HOLD_TOLERANCE_M,
            "samples": len(hold_errors),
            "settle_error_m": None if settle_error_m is None else round(float(settle_error_m), 6),
            "settle_point_m": _round_point(settle_point),
            "note": (
                "Right nozzle TCP distance to the commanded support pose "
                "while the left arm traces the overhang. The same tolerance "
                "is the settle gate and the support-loss trip."
            ),
        },
        "clearance": {
            "minimum_m": None
            if min_clearance_m is None or not math.isfinite(min_clearance_m)
            else round(float(min_clearance_m), 6),
            "threshold_m": OVERHANG_CLEARANCE_GATE_M,
            "samples": int(clearance_samples),
            "label": GATE_LABEL,
            "scope": CLEARANCE_SCOPE,
            "pair": CLEARANCE_PAIR,
            "planning_collision": PLANNING_COLLISION,
            "note": (
                "Minimum distance between left_nozzle_tcp and right_nozzle_tcp. "
                "This is tip-to-tip, not a full-link sweep. MoveIt still checks "
                "full-arm collisions while planning."
            ),
        },
        "vertical_separation_m": None if measured_sep is None else round(measured_sep, 6),
        "vertical_separation_min_m": VERTICAL_SEPARATION_MIN_M,
        "commanded_vertical_separation_m": round(float(part["vertical_separation_m"]), 6),
        "base_printed": bool(base_printed) and len(base_points) >= 2,
        "base_points": len(base_points),
        "support_settled": bool(support_settled),
        "paired_mode": counts,
        "unapproved_simultaneous_band_entries": unapproved,
        "zone_lock": {
            "violations": violations,
            "violation_count": len(violations),
        },
        "part": part_manifest(part),
        "safe_stop": safe_stop,
        "support_loss": support_loss,
    }


def build_refusal_report(paired, span_rad, support_point, distance_m, in_position, goals_sent=0):
    """Check Q. Pass means the overhang was refused before motion."""
    refused = any(
        event["event"] == "refuse" and event["reason"] == "overhang_without_support"
        for event in paired.events
    )
    span_ok = span_rad is not None and span_rad <= NO_MOTION_JOINT_SPAN_RAD
    passed = refused and not paired.active and not in_position and span_ok and goals_sent == 0
    reasons = []
    if not refused:
        reasons.append("not_refused")
    if paired.active:
        reasons.append("paired_active")
    if in_position:
        reasons.append("support_in_position")
    if not span_ok:
        reasons.append("joint_motion")
    if goals_sent != 0:
        reasons.append("goals_sent")
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "simulated": True,
        "mode": "overhang_refused",
        "check": "Q",
        "pass": passed,
        "status": "refused" if refused else "not_refused",
        "reason": None if not reasons else ",".join(reasons),
        "fault": None,
        "refused": refused,
        "support_in_position": bool(in_position),
        "support_distance_m": None if distance_m is None else round(float(distance_m), 6),
        "support_tolerance_m": SUPPORT_HOLD_TOLERANCE_M,
        "support_m": _round_point(support_point),
        "goals_sent": int(goals_sent),
        "joint_span_rad": None if span_rad is None else round(float(span_rad), 6),
        "no_motion_budget_rad": NO_MOTION_JOINT_SPAN_RAD,
        "no_motion_label": GATE_LABEL,
        "no_motion_note": (
            "Maximum absolute arm-joint change across the refusal window. "
            "Same gate as checks J and N. Not a hardware spec."
        ),
        "paired_mode": paired_counts(paired.events),
        "tolerance": {
            "label": GATE_LABEL,
            "peak_m": OVERHANG_TRACK_PEAK_BUDGET_M,
            "rms_m": OVERHANG_TRACK_RMS_BUDGET_M,
            "note": "Check Q does not trace the overhang. The budgets stay on the report for the series.",
        },
        "part": part_manifest(nominal_part()),
    }


def overhang_sample_count(part):
    """Used by tests to show the commanded overhang is long enough to score."""
    return len(sample_path([(part["overhang_start_m"], part["overhang_end_m"])]))

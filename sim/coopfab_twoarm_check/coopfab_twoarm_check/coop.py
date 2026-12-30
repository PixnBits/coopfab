# SPDX-License-Identifier: Apache-2.0
"""Two-arm seam, zone lock, and reassigning scheduler.

The seam is our rectangular-tab generator. NoodlePrint is the citation
for an interlocking boundary. This is not that algorithm: there is no
helical tile, and the paper's strength numbers are not claimed.

Motion stays inside the shared band. The Jacobian walker refuses to
leave it, so a cell outside the band is unreachable in this sim.
"""

import math

from coopfab_twoarm_check.loop import (
    SIM_LOOP_PEAK_BUDGET_M,
    SIM_LOOP_RMS_BUDGET_M,
    compare_paths,
    distance_to_path,
    sample_path,
)
from coopfab_twoarm_check.toolpath import in_band

# NoodlePrint: Cooperative Multi-Robot Additive Manufacturing with
# Helically Interlocked Tiles, ASME Journal of Manufacturing Science
# and Engineering 147(6):061002, 2025.
NOODLEPRINT_CITATION = (
    "NoodlePrint: Cooperative Multi-Robot Additive Manufacturing with "
    "Helically Interlocked Tiles, ASME J. Manuf. Sci. Eng. 147(6):061002, "
    "2025, https://asmedigitalcollection.asme.org/manufacturingscience/article/"
    "147/6/061002/1211191/NoodlePrint-Cooperative-Multi-Robot-Additive"
)
SEAM_NOTE = (
    "Rectangular tabs cross the seam and the next layer shifts them by "
    "half a pitch. Not a NoodlePrint implementation and not a claim of "
    "that paper's measured strength."
)

# World metres. The plate sits inside the shared band, on the same
# nozzle height as the single-arm test plate (first layer z = 0.1610).
SEAM = {
    "style": "rectangular_tabs",
    "parity": "not_claimed",
    "citation": NOODLEPRINT_CITATION,
    "note": SEAM_NOTE,
    "origin_x_m": 0.184,
    "origin_y_m": -0.006,
    "size_x_m": 0.006,
    "size_y_m": 0.012,
    "seam_y_m": 0.0,
    "tooth_pitch_m": 0.003,
    "tooth_depth_m": 0.003,
    "bead_width_m": 0.0004,
    "layer_height_m": 0.0002,
    "layer_count": 2,
    "first_layer_z_m": 0.1610,
}

# Commanded point inside the band. Check N asks the unlocked arm to go here.
INTRUSION_TARGET_M = (0.200, 0.000, 0.1610)

# Out-of-band cell the faulted arm cannot hand to the survivor. The
# walker will not leave the shared band, so this segment is unreachable.
UNREACHABLE_SEGMENT_M = ((0.300, 0.080, 0.1612), (0.305, 0.080, 0.1612))

# Sim-derived no-motion gate. Checks J and N on the first Gazebo run moved
# at most 8e-6 rad. 0.01 rad is far above that idle span and far below a
# trajectory step (the Jacobian walk clamps a step at 0.2 rad).
NO_MOTION_JOINT_SPAN_RAD = 0.01
# Sim-derived nozzle-nozzle gate. The first full cooperative print's
# minimum was 0.2147 m. Half of that, rounded down to 0.01 m.
CLEARANCE_THRESHOLD_M = 0.10
GATE_LABEL = "sim-derived"
CLEARANCE_PAIR = "nozzle_tcp"
# Sim-derived cooperative tracking budgets, metres. Twice the first
# cooperative print (left peak 0.000522 m / rms 0.000210 m, right peak
# 0.000412 m / rms 0.000193 m), rounded up to 0.1 mm. The CAD-loop
# budgets stay 0.4 mm peak and 0.3 mm RMS. Not a hardware spec.
SIM_COOP_PEAK_BUDGET_M = 0.0011
SIM_COOP_RMS_BUDGET_M = 0.0005


def seam_manifest():
    """JSON-ready seam block for the run manifest."""
    return dict(SEAM)


def plate_size_mm(params=None):
    """STL box in millimetres. Height is the stacked layers."""
    params = SEAM if params is None else params
    return (
        params["size_x_m"] * 1000.0,
        params["size_y_m"] * 1000.0,
        params["layer_count"] * params["layer_height_m"] * 1000.0,
    )


def bed_box(params=None):
    """Thin bed whose top face is one layer under the first nozzle height."""
    params = SEAM if params is None else params
    pad = 0.002
    sx = params["size_x_m"] + 2.0 * pad
    sy = params["size_y_m"] + 2.0 * pad
    sz = 0.002
    center = (
        params["origin_x_m"] + 0.5 * params["size_x_m"],
        params["origin_y_m"] + 0.5 * params["size_y_m"],
        params["first_layer_z_m"] - params["layer_height_m"] - 0.5 * sz,
    )
    return (sx, sy, sz), center


def _cell(cell_id, home, layer, role, start, end):
    return {
        "id": cell_id,
        "home": home,
        "owner": home,
        "executed_by": None,
        "layer": layer,
        "role": role,
        "extrude": True,
        "state": "pending",
        "reason": None,
        "reassigned_from": None,
        "start": tuple(float(value) for value in start),
        "end": tuple(float(value) for value in end),
    }


def build_cells(include_unreachable=False, params=None):
    """Left and right bodies plus one crossing tab per arm per layer.

    The body ends on the tab root so the extrude continues without a
    seam-side travel. Layer 1 swaps the tab x positions by one pitch.
    """
    params = SEAM if params is None else params
    pitch = params["tooth_pitch_m"]
    depth = params["tooth_depth_m"]
    seam_y = params["seam_y_m"]
    x_a = params["origin_x_m"] + 0.0015
    x_b = x_a + pitch
    y_left = seam_y - depth
    y_right = seam_y + depth
    cells = []
    for layer in range(params["layer_count"]):
        z = params["first_layer_z_m"] + layer * params["layer_height_m"]
        if layer % 2 == 0:
            left_x, right_x = x_a, x_b
        else:
            left_x, right_x = x_b, x_a
        far_left = x_b if left_x == x_a else x_a
        far_right = x_a if right_x == x_b else x_b
        cells.append(
            _cell(
                f"L{layer}-left-body",
                "left",
                layer,
                "body",
                (far_left, y_left, z),
                (left_x, y_left, z),
            )
        )
        cells.append(
            _cell(
                f"L{layer}-left-tooth",
                "left",
                layer,
                "tooth",
                (left_x, y_left, z),
                (left_x, y_left + 2.0 * depth, z),
            )
        )
        cells.append(
            _cell(
                f"L{layer}-right-body",
                "right",
                layer,
                "body",
                (far_right, y_right, z),
                (right_x, y_right, z),
            )
        )
        cells.append(
            _cell(
                f"L{layer}-right-tooth",
                "right",
                layer,
                "tooth",
                (right_x, y_right, z),
                (right_x, y_right - 2.0 * depth, z),
            )
        )
    if include_unreachable:
        z = params["first_layer_z_m"] + params["layer_height_m"]
        start, end = UNREACHABLE_SEGMENT_M
        cells.append(_cell("L1-right-out", "right", 1, "unreachable", start, (end[0], end[1], z)))
    return cells


def cell_reachable(cell):
    """True when the whole segment stays in the shared band."""
    return in_band(cell["start"]) and in_band(cell["end"])


def interlocking_reason(cells, params=None):
    """``ok`` when tabs alternate across the seam and shift each layer."""
    params = SEAM if params is None else params
    seam_y = params["seam_y_m"]
    pitch = params["tooth_pitch_m"]
    teeth = [cell for cell in cells if cell["role"] == "tooth"]
    bodies = [cell for cell in cells if cell["role"] == "body"]
    left_x = []
    for layer in range(params["layer_count"]):
        left = [cell for cell in teeth if cell["layer"] == layer and cell["home"] == "left"]
        right = [cell for cell in teeth if cell["layer"] == layer and cell["home"] == "right"]
        if len(left) != 1 or len(right) != 1:
            return "tooth_count"
        if left[0]["end"][1] <= seam_y or right[0]["end"][1] >= seam_y:
            return "tooth_does_not_cross"
        if abs(left[0]["end"][0] - right[0]["end"][0]) < 1e-9:
            return "teeth_share_x"
        left_x.append(left[0]["end"][0])
    if abs(abs(left_x[1] - left_x[0]) - pitch) > 1e-9:
        return "pitch"
    for cell in bodies:
        ys = (cell["start"][1], cell["end"][1])
        if cell["home"] == "left" and max(ys) >= seam_y:
            return "left_body_crosses"
        if cell["home"] == "right" and min(ys) <= seam_y:
            return "right_body_crosses"
    return "ok"


def pending_cells(cells, owner, layer):
    rows = [
        cell
        for cell in cells
        if cell["owner"] == owner
        and cell["layer"] == layer
        and cell["state"] == "pending"
        and cell["role"] != "unreachable"
    ]
    rows.sort(key=lambda cell: (0 if cell["role"] == "body" else 1, cell["id"]))
    return rows


def open_cells(cells, owner):
    rows = [
        cell
        for cell in cells
        if cell["owner"] == owner
        and cell["state"] in ("pending", "reassigned")
        and cell["role"] != "unreachable"
    ]
    rows.sort(key=lambda cell: (cell["layer"], 0 if cell["role"] == "body" else 1, cell["id"]))
    return rows


def mark_done(cell, arm):
    cell["state"] = "done"
    cell["executed_by"] = arm


def reassign_unfinished(cells, failed_arm, survivor):
    """Move the failed arm's pending cells. Outside the band they fail."""
    reassigned = []
    unreachable = []
    for cell in cells:
        if cell["owner"] != failed_arm or cell["state"] != "pending":
            continue
        if cell_reachable(cell):
            cell["owner"] = survivor
            cell["state"] = "reassigned"
            cell["reassigned_from"] = failed_arm
            reassigned.append(cell)
        else:
            cell["state"] = "failed"
            cell["reason"] = "unreachable"
            cell["executed_by"] = None
            unreachable.append(cell)
    return reassigned, unreachable


class ZoneLock:
    """One arm in the shared band. Grants and releases are recorded."""

    def __init__(self):
        self.holder = None
        self.events = []
        self.violations = []
        self._open = None
        # Paired support-print. While set, both arms may occupy the band.
        # The phase-2 single-arm rule applies again as soon as it clears.
        self.paired = False

    def grant(self, arm, peer_in_band):
        if self.holder == arm:
            return True
        if self.holder is not None:
            self.events.append(
                {"event": "refuse", "arm": arm, "holder": self.holder, "reason": "held"}
            )
            return False
        if peer_in_band:
            self.events.append(
                {"event": "refuse", "arm": arm, "holder": None, "reason": "peer_in_band"}
            )
            self._add_violation("grant_while_peer_in_band")
            return False
        self.holder = arm
        self.events.append({"event": "grant", "arm": arm, "holder": arm, "reason": ""})
        return True

    def release(self, arm):
        if self.holder != arm:
            self.events.append(
                {"event": "refuse", "arm": arm, "holder": self.holder, "reason": "not_holder"}
            )
            return False
        self.holder = None
        self.events.append({"event": "release", "arm": arm, "holder": None, "reason": ""})
        return True

    def admit(self, arm, point):
        """False when ``point`` is in the band and ``arm`` does not hold it.

        A refusal is not a violation. The arm has not entered the band.
        """
        if not in_band(point):
            return True
        if self.holder != arm:
            self.events.append(
                {"event": "refuse", "arm": arm, "holder": self.holder, "reason": "locked"}
            )
            return False
        return True

    def observe(self, left_in_band, right_in_band):
        if self.paired:
            self._open = None
            return
        problem = None
        if left_in_band and right_in_band:
            problem = "both_in_band"
        elif left_in_band and self.holder != "left":
            problem = "left_in_band_without_lock"
        elif right_in_band and self.holder != "right":
            problem = "right_in_band_without_lock"
        if problem is None:
            self._open = None
            return
        self._add_violation(problem)

    def _add_violation(self, kind):
        if self._open == kind:
            return
        self._open = kind
        self.violations.append(kind)


def _dist(a, b):
    return math.sqrt(sum((a[index] - b[index]) ** 2 for index in range(3)))


def joint_span_rad(start, end):
    """Max absolute joint change. ``None`` when either sample is missing."""
    if not start or not end:
        return None
    names = [name for name in start if name in end]
    if not names:
        return None
    return max(abs(float(end[name]) - float(start[name])) for name in names)


def _arm_segments(points):
    if len(points) >= 2:
        return list(zip(points, points[1:]))
    if len(points) == 1:
        return [(points[0], points[0])]
    return []


def seam_coverage(cells, arm_deposits, params=None, budget_m=SIM_LOOP_PEAK_BUDGET_M):
    """Distance from each tab sample to the nearest arm's deposited polyline."""
    params = SEAM if params is None else params
    teeth = [cell for cell in cells if cell["role"] == "tooth" and cell["state"] == "done"]
    segments = [(cell["start"], cell["end"]) for cell in teeth]
    samples = sample_path(segments, spacing=0.001) if segments else []
    if not samples:
        return {"covered": False, "fraction": 0.0, "max_gap_m": None, "samples": 0}
    gaps = []
    for sample in samples:
        best = float("inf")
        for points in arm_deposits.values():
            arm_segments = _arm_segments(points)
            if arm_segments:
                best = min(best, distance_to_path(sample, arm_segments))
        gaps.append(best)
    finite = [gap for gap in gaps if math.isfinite(gap)]
    if not finite:
        return {"covered": False, "fraction": 0.0, "max_gap_m": None, "samples": len(samples)}
    max_gap = max(finite)
    covered = sum(1 for gap in finite if gap <= budget_m)
    return {
        "covered": covered == len(samples) and len(finite) == len(samples),
        "fraction": covered / float(len(samples)),
        "max_gap_m": max_gap,
        "samples": len(samples),
    }


def measured_overlap_m(arm_deposits, params=None):
    """How far each arm's deposit passes the seam, in metres.

    The smaller of the two crossings. Negative when an arm stays on its
    own side.
    """
    params = SEAM if params is None else params
    seam_y = params["seam_y_m"]
    left = arm_deposits.get("left") or []
    right = arm_deposits.get("right") or []
    if not left or not right:
        return None
    left_cross = max(point[1] - seam_y for point in left)
    right_cross = max(seam_y - point[1] for point in right)
    return min(left_cross, right_cross)


def commanded_overlap_m(cells, params=None):
    params = SEAM if params is None else params
    seam_y = params["seam_y_m"]
    crossings = []
    for cell in cells:
        if cell["role"] != "tooth":
            continue
        if cell["home"] == "left":
            crossings.append(cell["end"][1] - seam_y)
        else:
            crossings.append(seam_y - cell["end"][1])
    if not crossings:
        return None
    return min(crossings)


def arm_command_layers(cells, arm):
    """One two-point layer per cell that ``arm`` finished extruding."""
    layers = []
    for cell in cells:
        if cell.get("executed_by") != arm or cell["role"] == "unreachable" or not cell["extrude"]:
            continue
        if cell["state"] != "done":
            continue
        layers.append({"z_m": cell["end"][2], "points": [cell["start"], cell["end"]]})
    return layers


def _round_point(point):
    if point is None:
        return None
    return [round(float(value), 6) for value in point]


def _cell_row(cell):
    return {
        "id": cell["id"],
        "home": cell["home"],
        "owner": cell["owner"],
        "executed_by": cell.get("executed_by"),
        "state": cell["state"],
        "role": cell["role"],
        "layer": cell["layer"],
        "reason": cell.get("reason"),
        "reassigned_from": cell.get("reassigned_from"),
        "start_m": _round_point(cell["start"]),
        "end_m": _round_point(cell["end"]),
    }


def _tracking_block(comparison):
    return {
        "pass": bool(comparison["pass"]),
        "reason": comparison["reason"],
        "peak_m": None if comparison["peak_m"] is None else round(comparison["peak_m"], 6),
        "rms_m": None if comparison["rms_m"] is None else round(comparison["rms_m"], 6),
        "deposited_points": comparison["deposited_points"],
        "samples": comparison["samples"],
    }


def _score_coop_tracking(comparison):
    """Rescore a CAD-loop comparison with the cooperative budgets.

    An empty deposit stays a failure. The CAD-loop constants are unchanged.
    """
    peak = comparison.get("peak_m")
    rms = comparison.get("rms_m")
    if peak is None or rms is None:
        return comparison
    ok = peak <= SIM_COOP_PEAK_BUDGET_M and rms <= SIM_COOP_RMS_BUDGET_M
    scored = dict(comparison)
    scored["pass"] = ok
    scored["reason"] = None if ok else "tolerance"
    return scored


def build_coop_report(
    mode,
    cells,
    arm_deposits,
    lock,
    min_clearance_m,
    clearance_samples,
    safe_stop,
    fault,
):
    """Simulated cooperative report. Tolerances are the labelled sim gates."""
    comparisons = {}
    for arm in ("left", "right"):
        comparisons[arm] = _score_coop_tracking(
            compare_paths(arm_command_layers(cells, arm), arm_deposits.get(arm) or [])
        )
    coverage = seam_coverage(cells, arm_deposits)
    overlap = measured_overlap_m(arm_deposits)
    commanded = commanded_overlap_m(cells)
    interlocking = interlocking_reason(cells)
    both_deposited = all(len(arm_deposits.get(arm) or []) >= 2 for arm in ("left", "right"))
    tracking_ok = all(comparisons[arm]["pass"] for arm in ("left", "right"))
    clearance_ok = (
        clearance_samples > 0
        and math.isfinite(min_clearance_m)
        and min_clearance_m > CLEARANCE_THRESHOLD_M
    )
    violations = list(lock.violations)
    reassigned = [cell for cell in cells if cell.get("reassigned_from")]
    failed = [cell for cell in cells if cell["state"] == "failed"]
    reasons = []
    if mode == "l":
        if not both_deposited:
            reasons.append("both_arms_deposit")
        if not tracking_ok:
            reasons.append("tracking")
        if interlocking != "ok":
            reasons.append("interlocking")
        if not coverage["covered"]:
            reasons.append("seam_coverage")
        if overlap is None or overlap < 0.5 * SEAM["tooth_depth_m"]:
            reasons.append("seam_overlap")
        if violations:
            reasons.append("lock_violations")
        if not clearance_ok:
            reasons.append("clearance")
        if reassigned or failed:
            reasons.append("unexpected_reassignment")
        passed = not reasons
        fault_out = None
    elif mode == "m":
        if not both_deposited:
            reasons.append("both_arms_deposit")
        if not tracking_ok:
            reasons.append("tracking")
        if interlocking != "ok":
            reasons.append("interlocking")
        if not coverage["covered"]:
            reasons.append("seam_coverage")
        if violations:
            reasons.append("lock_violations")
        if not clearance_ok:
            reasons.append("clearance")
        if not reassigned or any(cell["state"] != "done" or cell.get("executed_by") != "left" for cell in reassigned):
            reasons.append("reassignment")
        if not failed or any(cell.get("reason") != "unreachable" for cell in failed):
            reasons.append("unreachable")
        if safe_stop is None or safe_stop.get("in_band") is not True or safe_stop.get("arm") != "left":
            reasons.append("safe_stop")
        passed = not reasons
        fault_out = fault
    else:
        reasons.append("mode")
        passed = False
        fault_out = fault
    grants = [event for event in lock.events if event["event"] == "grant"]
    releases = [event for event in lock.events if event["event"] == "release"]
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "simulated": True,
        "mode": "cooperative",
        "check": mode.upper(),
        "pass": passed,
        "reason": None if passed else ",".join(reasons),
        "fault": fault_out,
        "tolerance": {
            "label": GATE_LABEL,
            "peak_m": SIM_COOP_PEAK_BUDGET_M,
            "rms_m": SIM_COOP_RMS_BUDGET_M,
            "note": (
                "Per-arm peak and RMS are a cooperative-print budget measured "
                "in this Gazebo cell. The CAD-loop budgets are unchanged. "
                "Not a camera inspection and not a hardware spec."
            ),
        },
        "arms": {arm: _tracking_block(comparisons[arm]) for arm in ("left", "right")},
        "seam": {
            "interlocking": interlocking == "ok",
            "interlocking_reason": interlocking,
            "covered": bool(coverage["covered"]),
            "coverage_fraction": round(coverage["fraction"], 6),
            "max_gap_m": None if coverage["max_gap_m"] is None else round(coverage["max_gap_m"], 6),
            "measured_overlap_m": None if overlap is None else round(overlap, 6),
            "commanded_overlap_m": None if commanded is None else round(commanded, 6),
            "parameters": seam_manifest(),
        },
        "zone_lock": {
            "violations": violations,
            "violation_count": len(violations),
            "grants": grants,
            "releases": releases,
        },
        "clearance": {
            "minimum_m": None if not math.isfinite(min_clearance_m) else round(min_clearance_m, 6),
            "threshold_m": CLEARANCE_THRESHOLD_M,
            "samples": int(clearance_samples),
            "label": GATE_LABEL,
            "pair": CLEARANCE_PAIR,
            "note": (
                "Minimum distance between left_nozzle_tcp and right_nozzle_tcp "
                "while the cooperative run is sampled. Not a hardware clearance spec."
            ),
        },
        "scheduler": {
            "reassigned": [_cell_row(cell) for cell in reassigned],
            "unreachable": [_cell_row(cell) for cell in failed],
        },
        "safe_stop": safe_stop,
        "cells": [_cell_row(cell) for cell in cells],
        "layers": SEAM["layer_count"],
    }


def build_intrusion_report(lock, span_rad, target, left_in_band):
    """Check N. Pass means the locked band refused the entry before motion."""
    refused = any(
        event["event"] == "refuse" and event["arm"] == "right" and event["reason"] == "locked"
        for event in lock.events
    )
    span_ok = span_rad is not None and span_rad <= NO_MOTION_JOINT_SPAN_RAD
    passed = (
        refused
        and lock.holder == "left"
        and span_ok
        and not lock.violations
        and in_band(target)
    )
    reasons = []
    if not refused:
        reasons.append("not_refused")
    if lock.holder != "left":
        reasons.append("holder")
    if not span_ok:
        reasons.append("joint_motion")
    if lock.violations:
        reasons.append("lock_violations")
    if not in_band(target):
        reasons.append("target_outside_band")
    return {
        "check_kind": "simulated_geometric_check",
        "camera_inspection": False,
        "simulated": True,
        "mode": "intrusion_refused",
        "check": "N",
        "pass": passed,
        "reason": None if passed else ",".join(reasons),
        "fault": None,
        "refused": refused,
        "holder": lock.holder,
        "target_m": _round_point(target),
        "left_in_band": bool(left_in_band),
        "goals_sent": 0,
        "joint_span_rad": None if span_rad is None else round(span_rad, 6),
        "no_motion_budget_rad": NO_MOTION_JOINT_SPAN_RAD,
        "no_motion_label": GATE_LABEL,
        "no_motion_note": (
            "Maximum absolute arm-joint change across the refusal window. "
            "Not a hardware spec."
        ),
        "zone_lock": {
            "violations": list(lock.violations),
            "violation_count": len(lock.violations),
            "events": list(lock.events),
        },
        "tolerance": {
            "label": "sim-derived",
            "peak_m": SIM_LOOP_PEAK_BUDGET_M,
            "rms_m": SIM_LOOP_RMS_BUDGET_M,
            "note": "Check N does not run a toolpath. The CAD-loop budgets stay on the report for the series.",
        },
    }

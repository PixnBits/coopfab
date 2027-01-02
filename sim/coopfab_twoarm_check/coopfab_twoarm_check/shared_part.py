# SPDX-License-Identifier: Apache-2.0
"""One shared floor part for two mobile bases. No rclpy and no Gazebo.

The seam is the existing rectangular-tab generator, turned into the part
frame. NoodlePrint is the citation for an interlocking boundary. This is
not that algorithm. Only layer 0 is executed. The second layer exists so
``interlocking_reason`` can check the generator.

Readings are synthesized from Gazebo. A common error on both sources
would go undetected. Navigation and the parking creep still use the
existing simulated localization. This is not camera, lidar, or SLAM.
"""

import hashlib
import json
import math
import os
import uuid

from coopfab_twoarm_check.coop import (
    CLEARANCE_THRESHOLD_M,
    NOODLEPRINT_CITATION,
    SEAM,
    SEAM_NOTE,
    ZoneLock,
    build_cells,
    interlocking_reason,
)
from coopfab_twoarm_check.fleet_budget import AA2_FAIL_S, DROPOUT_STOP_S
from coopfab_twoarm_check.fleet_geom import (
    FLEET_NAME,
    LANE_SPEED,
    MAP_NAME,
    PRINT_ALIGN_BACK_M,
    PRINT_ALIGN_X_M,
    PRINT_ALIGN_Y_M,
    PRINT_ALIGN_YAW_RAD,
    _graph_yaml,
    align_twist,
)
from coopfab_twoarm_check.fleet_logic import nav_result_policy
from coopfab_twoarm_check.floor_geom import (
    MOUNT_XYZ,
    PRINT_SEED,
    PRINT_SPEED_M_S,
    SEAM_TOLERANCE_M,
    SPAWN_Z,
    STILL_XY_M,
    STILL_YAW_RAD,
    TRACK_PEAK_BUDGET_M,
    TRACK_RMS_BUDGET_M,
    arm_to_world,
    coverage_fraction,
    dist3,
    fk_nozzle,
    tracking_error,
    world_to_arm,
    wrap_pi,
)
from coopfab_twoarm_check.floor_ready import NAV_READY_TIMEOUT_S, NAV_TF_MAX_AGE_S
from coopfab_twoarm_check.shared_align import (
    ALIGN_DISAGREEMENT_M,
    alignment_decision,
    synthesize_readings,
    transform_point,
    truth_alignment,
)

PART_ID = "shared-part"
SCHEMA_VERSION = 1
# Seam band in the part frame. The bench band in toolpath.in_band is unchanged.
SEAM_BAND_X_M = 0.130
# Outer cell sits outside the band. 0.140 is the waiting pose.
OUTER_START_X_M = 0.160
OUTER_JOIN_X_M = 0.140
MIN_DRIVE_M = 0.20
SPAWN_BEHIND_M = 0.30
# Same numeric value as the floor tracking peak. Sim-derived proposal.
JOINT_NOMINAL_M = TRACK_PEAK_BUDGET_M
SIMULTANEOUS_EXTRUDE_S = 0.5
SURVIVOR_STOP_S = DROPOUT_STOP_S
CHECKPOINT_WRITE_S = 2.0
SEAM_LOCK_WAIT_S = AA2_FAIL_S
# Failure bound for a retreat that never leaves the seam band. Not a release.
# The outside retreat is about 7 s at 0.02 m/s; this leaves one continuation.
RETREAT_EXIT_S = 20.0
# Nominal AD/AF/AG yaw is 0.00025 rad (about 0.000197 m at the seam points).
# The old 0.001 rad yaw is the labelled edge, about 0.000486 m.
NOMINAL_ERROR_A = (-0.0001, 0.0, 0.0)
NOMINAL_ERROR_B = (0.0001, 0.0001, 0.00025)
LEGACY_EDGE_ERROR_A = (-0.0001, 0.0, 0.0)
LEGACY_EDGE_ERROR_B = (0.0001, 0.0001, 0.001)
# AI chooses this map through the injection override. A pure base_b
# translation of 0.6 mm. The seam-point gap equals that length at any
# park pose, just over the unchanged 0.5 mm budget. Nominal yaw is not
# in this map.
AI_INJECTION_M = 0.0006
AI_ALIGNMENT_OVERRIDE = {
    "base_a": (0.0, 0.0, 0.0),
    "base_b": (AI_INJECTION_M, 0.0, 0.0),
    "pair": (0.0, 0.0, 0.0),
}
STOP_TRAVEL_M = 0.025
STOPPED_JOINT_SPEED_RAD_S = 0.05
FORWARDED_MAG_M_S = 0.05
NO_MOTION_HOLD_S = 0.5
POST_STOP_HOLD_S = 1.0
READING_WAIT_WALL_S = 30.0
COVERAGE_MIN = 0.99
INNER_TRIGGER_M = 0.020
PART_POSE = (0.0, 0.0, 0.0)
# Open-RMF conflicts when one footprint circle enters the other vicinity.
# The side waypoints are 0.74 m apart. The fleet file's 0.50 m vicinity
# makes that pair unschedulable (0.30 + 0.50). These apply only to the
# shared-part fleet file. The scored separation floor stays 0.60 m.
SHARED_FOOTPRINT_M = 0.30
SHARED_VICINITY_M = 0.32

# Lateral offsets that put both seed nozzles on part y = 0.
_TIP = fk_nozzle(PRINT_SEED)
BASE_A_WAYPOINT = (-0.370, -_TIP[1])
BASE_B_WAYPOINT = (0.370, _TIP[1])
LABEL_PLACEMENT = "shared_part_placement"

SHARED_SEAM = dict(SEAM)
SHARED_SEAM.update(
    {
        "origin_x_m": -0.0115,
        "origin_y_m": -0.006,
        "size_x_m": 0.020,
        "size_y_m": 0.012,
        "seam_y_m": 0.0,
        "tooth_pitch_m": 0.020,
        "tooth_depth_m": 0.006,
        "parity": "not_claimed",
        "citation": NOODLEPRINT_CITATION,
        "note": SEAM_NOTE,
        "executed_layers": 1,
        "frame": "part",
    }
)

PRINT_Z_M = SPAWN_Z + MOUNT_XYZ[2] + _TIP[2]


def seam_manifest():
    """Seam block for the run manifest. Rectangular tabs, parity not claimed."""
    return dict(SHARED_SEAM)


def budget_block():
    """New gates plus the imported ones this slice reuses. All sim-derived."""
    return {
        "label": "sim-derived",
        "note": (
            "Shared-part gates reuse the floor tracking, seam, stillness, "
            "settle, and clearance numbers. The inter-base disagreement, "
            "joint-to-nominal distance, simultaneous extrusion, survivor "
            "stop, checkpoint write, and seam-lock wait are sim-derived "
            "proposals for this placeholder. Not a hardware spec."
        ),
        "alignment_disagreement_m": ALIGN_DISAGREEMENT_M,
        "joint_nominal_m": JOINT_NOMINAL_M,
        "seam_m": SEAM_TOLERANCE_M,
        "track_peak_m": TRACK_PEAK_BUDGET_M,
        "track_rms_m": TRACK_RMS_BUDGET_M,
        "coverage_min": COVERAGE_MIN,
        "simultaneous_extrude_s": SIMULTANEOUS_EXTRUDE_S,
        "survivor_stop_s": SURVIVOR_STOP_S,
        "checkpoint_write_s": CHECKPOINT_WRITE_S,
        "seam_lock_wait_s": SEAM_LOCK_WAIT_S,
        "retreat_exit_s": RETREAT_EXIT_S,
        "stop_travel_m": STOP_TRAVEL_M,
        "stopped_joint_speed_rad_s": STOPPED_JOINT_SPEED_RAD_S,
        "forwarded_mag_m_s": FORWARDED_MAG_M_S,
        "still_xy_m": STILL_XY_M,
        "still_yaw_rad": STILL_YAW_RAD,
        "nozzle_clearance_m": CLEARANCE_THRESHOLD_M,
        "tf_max_age_s": NAV_TF_MAX_AGE_S,
        "nav_ready_s": NAV_READY_TIMEOUT_S,
        "reading_wait_wall_s": READING_WAIT_WALL_S,
    }


def _injection_map(override):
    """Copy one ``{base_a, base_b, pair}`` error map. Each pose is (x, y, yaw)."""
    mapped = {}
    for key in ("base_a", "base_b", "pair"):
        pose = override[key]
        mapped[key] = (float(pose[0]), float(pose[1]), float(pose[2]))
    return mapped


def injected_errors(check, override=None):
    """Deterministic local-frame errors for one check. Identity is (0, 0, 0).

    ``override`` chooses the injection for this call. It is a map of
    ``base_a``, ``base_b``, and ``pair`` poses ``(x_m, y_m, yaw_rad)`` and
    it replaces the table only for this call. Omit it and AD, AF, and AG
    keep the nominal 0.00025 rad yaw. Check AI selects
    ``AI_ALIGNMENT_OVERRIDE`` when the caller does not pass its own map.
    """
    if check == "AI" and override is None:
        override = AI_ALIGNMENT_OVERRIDE
    if override is not None:
        return _injection_map(override)
    if check == "AE":
        return _injection_map({"base_a": (0.0, 0.0, 0.0), "base_b": (0.003, 0.0, 0.0), "pair": (0.0, 0.0, 0.0)})
    if check in ("AD", "AF", "AG"):
        return _injection_map({"base_a": NOMINAL_ERROR_A, "base_b": NOMINAL_ERROR_B, "pair": (0.0, 0.0, 0.0)})
    return _injection_map({"base_a": (0.0, 0.0, 0.0), "base_b": (0.0, 0.0, 0.0), "pair": (0.0, 0.0, 0.0)})


def _rotate_part(point):
    """part_x = coop_y, part_y = -coop_x, z is the floor print height."""
    return (float(point[1]), -float(point[0]), PRINT_Z_M)


def _cell(cell_id, owner, role, start, end, layer, source):
    return {
        "id": cell_id,
        "part_id": PART_ID,
        "owner": owner,
        "home": "left" if owner == "base_a" else "right",
        "role": role,
        "layer": layer,
        "source": source,
        "extrude": True,
        "state": "pending",
        "start": tuple(start),
        "end": tuple(end),
    }


def generator_cells():
    """Two coop layers. ``interlocking_reason`` must return ok."""
    cells = build_cells(params=SHARED_SEAM)
    reason = interlocking_reason(cells, params=SHARED_SEAM)
    if reason != "ok":
        raise RuntimeError(f"shared seam generator failed: {reason}")
    return cells


def build_executed_cells():
    """Layer 0 in the part frame, plus one outer segment on each body.

    base_a is the left arm and base_b is the right arm. Eight cells, one
    part id. The outer segment is outside the seam band.
    """
    layer0 = [cell for cell in generator_cells() if cell["layer"] == 0]
    by_home = {}
    for cell in layer0:
        by_home.setdefault(cell["home"], {})[cell["role"]] = cell
    executed = []
    for home, owner, sign in (("left", "base_a", -1.0), ("right", "base_b", 1.0)):
        body = by_home[home]["body"]
        tooth = by_home[home]["tooth"]
        body_start = _rotate_part(body["start"])
        body_end = _rotate_part(body["end"])
        tooth_start = _rotate_part(tooth["start"])
        tooth_end = _rotate_part(tooth["end"])
        join = (sign * OUTER_JOIN_X_M, body_start[1], PRINT_Z_M)
        outer_start = (sign * OUTER_START_X_M, body_start[1], PRINT_Z_M)
        executed.append(_cell(f"{owner}-outer", owner, "outer", outer_start, join, 0, "prepend"))
        executed.append(_cell(f"{owner}-inner-0", owner, "body", join, body_start, 0, "prepend"))
        executed.append(_cell(f"{owner}-inner-1", owner, "body", body_start, body_end, 0, "generator"))
        executed.append(_cell(f"{owner}-inner-2", owner, "tooth", tooth_start, tooth_end, 0, "generator"))
    return executed


def reference_points(cells=None):
    """Two joints and two tooth roots, in the part frame, xy only."""
    cells = build_executed_cells() if cells is None else cells
    teeth = [cell for cell in cells if cell["role"] == "tooth"]
    roots = [(cell["start"][0], cell["start"][1]) for cell in teeth]
    joints = []
    for tooth in teeth:
        end = (tooth["end"][0], tooth["end"][1])
        for other in cells:
            if other["owner"] == tooth["owner"]:
                continue
            other_end = (other["end"][0], other["end"][1])
            if math.hypot(end[0] - other_end[0], end[1] - other_end[1]) < 1e-9:
                joints.append(end)
    if len(joints) != 2 or len(roots) != 2:
        raise RuntimeError(f"expected 2 joints and 2 roots, got {joints} {roots}")
    return joints + roots


def geometry_hash(cells=None):
    cells = build_executed_cells() if cells is None else cells
    payload = {
        "part_id": PART_ID,
        "seam": {key: SHARED_SEAM[key] for key in sorted(SHARED_SEAM) if key != "note"},
        "cells": [
            {
                "id": cell["id"],
                "owner": cell["owner"],
                "start": [round(float(value), 9) for value in cell["start"]],
                "end": [round(float(value), 9) for value in cell["end"]],
            }
            for cell in cells
        ],
    }
    raw = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


def in_seam_band(part_x):
    return abs(float(part_x)) <= SEAM_BAND_X_M


def band_exit_decision(holder, arm, part_x, now_s, started_s, limit_s=RETREAT_EXIT_S):
    """Decide a retreat observation from the measured pose.

    ``released`` only when ``arm`` holds the lock and ``part_x`` is outside
    the seam band. ``seam_lock_no_exit`` when that pose is still inside as
    the bound passes. Otherwise ``holding``.

    A checkpoint, a command, and a timer are not inputs. None of them is a
    release. The bound is a failure, not a release.
    """
    outside = part_x is not None and not in_seam_band(part_x)
    if holder == arm and outside:
        return "released"
    overdue = (
        holder == arm
        and started_s is not None
        and (float(now_s) - float(started_s)) >= float(limit_s)
    )
    if overdue and not outside:
        return "seam_lock_no_exit"
    return "holding"


def part_point_to_world(point, part_pose=PART_POSE):
    xy = transform_point(part_pose, point)
    z = PRINT_Z_M if len(point) < 3 else float(point[2])
    return (xy[0], xy[1], z)


def estimated_base_pose(datum, part_pose=PART_POSE):
    """T_map_base_est = T_map_part ∘ D_i."""
    from coopfab_twoarm_check.shared_align import compose

    return compose(part_pose, datum)


def path_in_arm(datum, part_points, part_pose=PART_POSE):
    """Arm-frame points from this base's datum. Truth is not an input."""
    base_pose = estimated_base_pose(datum, part_pose)
    arm_points = []
    for point in part_points:
        world = part_point_to_world(point, part_pose)
        arm_points.append(world_to_arm(base_pose, world, base_z=SPAWN_Z))
    return arm_points


def nozzle_world(base_pose, joints):
    return arm_to_world(base_pose, fk_nozzle(joints), base_z=SPAWN_Z)


def mount_world(base_pose):
    """arm_to_world already adds MOUNT_XYZ, so the arm point is the origin."""
    return arm_to_world(base_pose, (0.0, 0.0, 0.0), base_z=SPAWN_Z)


def trajectory_clearance(samples_a, samples_b, threshold_m=CLEARANCE_THRESHOLD_M):
    """Min nozzle gap over every sample pair. Below the threshold is a refuse.

    The comparison is strict, matching the cooperative nozzle gate. An
    empty sample list cannot pass.
    """
    if not samples_a or not samples_b:
        return {"ok": False, "reason": "clearance", "min_m": None, "action": "refuse"}
    worst = float("inf")
    for left in samples_a:
        for right in samples_b:
            worst = min(worst, dist3(left, right))
    if worst <= float(threshold_m):
        return {"ok": False, "reason": "clearance", "min_m": worst, "action": "refuse"}
    return {"ok": True, "reason": None, "min_m": worst, "action": "allow"}


def trajectory_against_peer(samples, peer_position, peer_holds_lock, threshold_m=CLEARANCE_THRESHOLD_M):
    """Wait while the peer holds the seam lock. Otherwise apply the gap gate."""
    if peer_holds_lock:
        return {"ok": False, "reason": "seam_lock", "min_m": None, "action": "wait"}
    if peer_position is None:
        return {"ok": False, "reason": "clearance", "min_m": None, "action": "refuse"}
    return trajectory_clearance(samples, [peer_position], threshold_m)


def local_error(pose, target):
    """Along-heading, lateral, and wrapped yaw of ``pose`` relative to ``target``."""
    dx = float(pose[0]) - float(target[0])
    dy = float(pose[1]) - float(target[1])
    yaw = float(target[2])
    c, s = math.cos(yaw), math.sin(yaw)
    along = c * dx + s * dy
    lateral = -s * dx + c * dy
    return along, lateral, wrap_pi(float(pose[2]) - yaw)


def in_station_window(pose, target):
    """Parking window in the station frame. Along, then lateral, then yaw."""
    along, lateral, dyaw = local_error(pose, target)
    return (
        abs(along) <= PRINT_ALIGN_X_M
        and abs(lateral) <= PRINT_ALIGN_Y_M
        and abs(dyaw) <= PRINT_ALIGN_YAW_RAD
    )


def align_twist_local(pose, target):
    """Creep in the station frame. Reuses the fleet twist on the local axes."""
    along, lateral, dyaw = local_error(pose, target)
    return align_twist((along, lateral, dyaw), (0.0, 0.0, 0.0))


def park_pose(waypoint, yaw):
    """Creep backward along the base heading by the existing 0.010 m."""
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        float(waypoint[0]) - PRINT_ALIGN_BACK_M * c,
        float(waypoint[1]) - PRINT_ALIGN_BACK_M * s,
        float(yaw),
    )


def spawn_pose(waypoint, yaw):
    """0.30 m behind the RMF waypoint, facing the part."""
    c, s = math.cos(yaw), math.sin(yaw)
    return (
        float(waypoint[0]) - SPAWN_BEHIND_M * c,
        float(waypoint[1]) - SPAWN_BEHIND_M * s,
        float(yaw),
    )


def _waypoint(name, x, y, **options):
    return {
        "name": name,
        "x": float(x),
        "y": float(y),
        "mutex": options.get("mutex"),
        "holding": bool(options.get("holding")),
        "charger": bool(options.get("charger")),
        "parking": bool(options.get("parking")),
    }


def _lane(index, begin, end, names, bypass):
    return {
        "index": index,
        "begin": begin,
        "end": end,
        "begin_name": names[begin],
        "end_name": names[end],
        "mutex": None,
        "bypass": bool(bypass),
        "speed_limit": LANE_SPEED,
    }


def _fleet_yaml():
    return f"""rmf_fleet:
  name: coopfab
  limits:
    linear: [0.22, 0.5]
    angular: [0.6, 1.0]
  profile:
    footprint: {SHARED_FOOTPRINT_M:.2f}
    vicinity: {SHARED_VICINITY_M:.2f}
  reversible: false
  battery_system:
    voltage: 12.0
    capacity: 24.0
    charging_current: 5.0
  mechanical_system:
    mass: 12.0
    moment_of_inertia: 0.2
    friction_coefficient: 0.22
  ambient_system:
    power: 20.0
  tool_system:
    power: 0.0
  recharge_threshold: 0.01
  recharge_soc: 1.0
  publish_fleet_state: 2.0
  account_for_battery_drain: false
  task_capabilities:
    loop: false
    delivery: false
  actions: ["coopfab_print"]
  finishing_request: nothing
  responsive_wait: false
  reassign_task_interval: 86400
  robots:
    base_a:
      charger: a_spawn
    base_b:
      charger: b_spawn
"""


def build_shared_layout():
    """Two straight lanes on the existing floor. Fleet defaults are not used."""
    yaw_a = 0.0
    yaw_b = math.pi
    spawn_a = spawn_pose(BASE_A_WAYPOINT, yaw_a)
    spawn_b = spawn_pose(BASE_B_WAYPOINT, yaw_b)
    park_a = park_pose(BASE_A_WAYPOINT, yaw_a)
    park_b = park_pose(BASE_B_WAYPOINT, yaw_b)
    names = ["a_spawn", "a_side", "a_bypass", "b_spawn", "b_side", "b_bypass"]
    waypoints = [
        _waypoint("a_spawn", spawn_a[0], spawn_a[1], holding=True, charger=True, parking=True),
        _waypoint("a_side", BASE_A_WAYPOINT[0], BASE_A_WAYPOINT[1]),
        _waypoint("a_bypass", BASE_A_WAYPOINT[0], BASE_A_WAYPOINT[1] - 0.25),
        _waypoint("b_spawn", spawn_b[0], spawn_b[1], holding=True, charger=True, parking=True),
        _waypoint("b_side", BASE_B_WAYPOINT[0], BASE_B_WAYPOINT[1]),
        _waypoint("b_bypass", BASE_B_WAYPOINT[0], BASE_B_WAYPOINT[1] - 0.25),
    ]
    undirected = (
        ("a_spawn", "a_side", False),
        ("a_side", "a_bypass", True),
        ("b_spawn", "b_side", False),
        ("b_side", "b_bypass", True),
    )
    index_of = {name: index for index, name in enumerate(names)}
    lanes = []
    bypass = []
    for begin, end, is_bypass in undirected:
        for src, dst in ((begin, end), (end, begin)):
            lane_index = len(lanes)
            lanes.append(_lane(lane_index, index_of[src], index_of[dst], names, is_bypass))
            if is_bypass:
                bypass.append(lane_index)
    return {
        "map_name": MAP_NAME,
        "fleet_name": FLEET_NAME,
        "waypoints": waypoints,
        "lanes": lanes,
        "bypass_lane_indices": bypass,
        "zones": {},
        "spawns": {"base_a": spawn_a, "base_b": spawn_b},
        "parks": {"base_a": park_a, "base_b": park_b},
        "waypoints_by_robot": {"base_a": "a_side", "base_b": "b_side"},
        "yaws": {"base_a": yaw_a, "base_b": yaw_b},
        "graph_yaml": _graph_yaml(waypoints, lanes),
        "fleet_yaml": _fleet_yaml(),
        "lane_half_width_m": 0.20,
        "geometry_note": (
            "Placeholder chassis. One shared part at the map origin. "
            "base_a parks west facing east. base_b parks east facing west. "
            "Arm collision tags are stripped on spawn. Clearance is a "
            "geometric proxy: the mount point and the nozzle against the "
            "other chassis. Readings are synthesized from Gazebo."
        ),
    }


def cell_length(cell):
    return dist3(cell["start"], cell["end"])


def polyline_length(points):
    if len(points) < 2:
        return 0.0
    return sum(dist3(left, right) for left, right in zip(points, points[1:]))


def record_cell_endpoint(points, world):
    """Append the pose where the cell finished. Scoring reads the last deposit.

    Samples are 0.05 s apart. The tip hold can accept the cell between two
    samples, inside 0.5 mm of the cell end and still inside 0.5 mm of the
    previous sample. Dropping that pose makes the seam gap use the short
    sample. A pose already stored is not duplicated.
    """
    if world is None:
        return points
    if not points or dist3(points[-1], world) > 1e-9:
        points.append(world)
    return points


def score_cell(cell, deposits):
    """Tracking and coverage for one cell. Deposits of other cells are ignored."""
    commanded = [cell["start"], cell["end"]]
    track = tracking_error(commanded, deposits)
    coverage, count = coverage_fraction([(cell["start"], cell["end"])], deposits)
    return {
        "id": cell["id"],
        "owner": cell["owner"],
        "role": cell["role"],
        "state": cell["state"],
        "track_peak_m": track.get("peak_m"),
        "track_rms_m": track.get("rms_m"),
        "track_pass": bool(track.get("pass")),
        "coverage": coverage,
        "coverage_samples": count,
        "deposits": deposits,
    }


def joint_metrics(cells, deposits):
    """Both cross-base joints. Endpoints are the last deposit of each cell."""
    by_id = {cell["id"]: cell for cell in cells}
    pairs = (("base_a-inner-2", "base_b-inner-0"), ("base_b-inner-2", "base_a-inner-0"))
    rows = []
    for left_id, right_id in pairs:
        nominal = by_id[left_id]["end"]
        left = deposits.get(left_id) or []
        right = deposits.get(right_id) or []
        if not left or not right:
            rows.append(
                {
                    "nominal": nominal,
                    "owners": [by_id[left_id]["owner"], by_id[right_id]["owner"]],
                    "gap_m": None,
                    "left_to_nominal_m": None,
                    "right_to_nominal_m": None,
                    "pass": False,
                }
            )
            continue
        gap = dist3(left[-1], right[-1])
        left_nom = dist3(left[-1], nominal)
        right_nom = dist3(right[-1], nominal)
        rows.append(
            {
                "nominal": nominal,
                "owners": [by_id[left_id]["owner"], by_id[right_id]["owner"]],
                "cell_ids": [left_id, right_id],
                "gap_m": gap,
                "left_to_nominal_m": left_nom,
                "right_to_nominal_m": right_nom,
                "pass": gap <= SEAM_TOLERANCE_M and left_nom <= JOINT_NOMINAL_M and right_nom <= JOINT_NOMINAL_M,
            }
        )
    return rows


def tooth_report(cells, deposits):
    rows = []
    for cell in cells:
        if cell["role"] != "tooth":
            continue
        points = deposits.get(cell["id"]) or []
        if not points:
            rows.append({"id": cell["id"], "owner": cell["owner"], "crossing_m": None, "mean_y_m": None})
            continue
        xs = [point[0] for point in points]
        ys = [point[1] for point in points]
        crossing = max(xs) if cell["owner"] == "base_a" else -min(xs)
        rows.append(
            {
                "id": cell["id"],
                "owner": cell["owner"],
                "crossing_m": crossing,
                "mean_y_m": sum(ys) / float(len(ys)),
            }
        )
    return rows


def apply_nav_result(sends, status):
    """One Nav2 result. A reject, abort, or timeout is not resent."""
    decision = nav_result_policy(status, sends)
    return {"sends": sends, "resend": False, **decision}


def base_motion_decision(printing, kind):
    """A commanded twist or actual drift during printing stops both arms."""
    if printing and kind in ("command", "drift"):
        return {
            "stop": True,
            "extruding": False,
            "forward": False,
            "reason": "base_motion_while_printing",
            "reassign": False,
        }
    return {"stop": False, "extruding": bool(printing), "forward": not printing, "reason": None, "reassign": False}


def dropout_decision(who):
    """Stop, keep the partial ledger, and allow a future resume. No motion."""
    return {
        "status": "interrupted",
        "job_pass": False,
        "resumable": True,
        "reason": "peer_dropout",
        "move_bases": False,
        "reassign": False,
        "complete_part": False,
        "who": who,
    }


def _copy_cell(cell):
    copied = dict(cell)
    copied["start"] = tuple(cell["start"])
    copied["end"] = tuple(cell["end"])
    return copied


class SharedJob:
    """Ledger, lock, and checkpoint for one shared-part job. No motion."""

    def __init__(self, check, commit, errors=None, job_id=None):
        self.check = check
        self.commit = commit
        self.errors = injected_errors(check, override=errors)
        self.job_id = job_id or f"{check.lower()}-{uuid.uuid4().hex[:12]}"
        self.part_id = PART_ID
        self.generation = 1
        self.cells = [_copy_cell(cell) for cell in build_executed_cells()]
        self.geometry_hash = geometry_hash(self.cells)
        self.points = reference_points(self.cells)
        self.lock = ZoneLock()
        self.deposits = {cell["id"]: [] for cell in self.cells}
        self.status = "running"
        self.job_pass = False
        self.reason = None
        self.resumable = False
        self.closed = False
        self.printing = False
        self.arm_commands = []
        self.events = []
        self.readings = None
        self.truth = None
        self.holder_at_stop = None
        self.checkpoint = None
        self.active_cell = {name: None for name in ("base_a", "base_b")}
        self.fault = {}

    def cell(self, cell_id):
        for item in self.cells:
            if item["id"] == cell_id:
                return item
        return None

    def evaluate(self, readings, now_s, truth_poses=None):
        """Gate on ``readings`` only. ``truth_poses`` is stored for the scorer."""
        decision = alignment_decision(readings, now_s, self.points)
        self.readings = readings
        if truth_poses is not None and readings.get("datum_a") is not None:
            self.truth = truth_alignment(
                readings["datum_a"],
                readings["datum_b"],
                truth_poses["base_a"],
                truth_poses["base_b"],
                PART_POSE,
                self.points,
            )
        return decision

    def begin_arms(self, readings, now_s):
        """No arm command unless the gate passes."""
        decision = self.evaluate(readings, now_s)
        if not decision["ok"]:
            self._close("refused", decision["reason"], resumable=False)
            return []
        self.printing = True
        command = {"kind": "approach", "t": now_s}
        self.arm_commands.append(command)
        return [command]

    def request_lock(self, arm, peer_in_band, readings, now_s):
        """Recompute alignment, then ask the zone lock.

        A peer still in the band is a refusal and is not a lock violation.
        The coordinator waits instead of granting over the peer.
        The next grant also waits while this lock is held. Only a measured
        band exit clears the holder.
        """
        decision = self.evaluate(readings, now_s)
        if not decision["ok"]:
            self.holder_at_stop = self.lock.holder
            self._close("interrupted", decision["reason"] or "inter_base_alignment", resumable=True)
            self.events.append({"kind": "lock_stop", "arm": arm, "reason": self.reason})
            return "stop"
        if peer_in_band or self.lock.holder not in (None, arm):
            self.events.append(
                {
                    "kind": "lock_refused",
                    "arm": arm,
                    "peer_in_band": bool(peer_in_band),
                    "holder": self.lock.holder,
                }
            )
            return "refused"
        if self.lock.holder != arm and not self.lock.grant(arm, False):
            return "refused"
        return "granted"

    def clear_lock_after_stop(self):
        """Record the holder. A stop or a checkpoint does not release the lock."""
        self.holder_at_stop = self.lock.holder
        return self.holder_at_stop

    def release_lock(self, arm, nozzle_part_x):
        if in_seam_band(nozzle_part_x):
            return False
        return self.lock.release(arm)

    def note_band_pose(self, arm, part_x, now_s, started_s, limit_s=RETREAT_EXIT_S):
        """Apply ``band_exit_decision`` and release only on a proven exit."""
        decision = band_exit_decision(self.lock.holder, arm, part_x, now_s, started_s, limit_s)
        if decision == "released":
            if not self.release_lock(arm, part_x):
                return "holding"
            self.events.append(
                {"kind": "band_exit", "arm": arm, "part_x": float(part_x), "t": float(now_s)}
            )
            return "released"
        if decision == "seam_lock_no_exit":
            if not any(
                item.get("kind") == "seam_lock_no_exit" and item.get("arm") == arm for item in self.events
            ):
                self.events.append(
                    {
                        "kind": "seam_lock_no_exit",
                        "arm": arm,
                        "part_x": None if part_x is None else float(part_x),
                        "t": float(now_s),
                    }
                )
            return "seam_lock_no_exit"
        return "holding"

    def note_base_event(self, kind):
        decision = base_motion_decision(self.printing, kind)
        if decision["stop"]:
            self._close("stopped", decision["reason"], resumable=False)
            self.events.append({"kind": kind, "accepted": False, "reason": decision["reason"]})
        return decision

    def note_dropout(self, who):
        decision = dropout_decision(who)
        active = self.active_cell.get(who if who in self.active_cell else "base_a")
        for name, cell_id in list(self.active_cell.items()):
            if cell_id is None:
                continue
            cell = self.cell(cell_id)
            if cell is not None and cell["state"] == "pending":
                cell["state"] = "interrupted"
        if active is not None:
            cell = self.cell(active)
            if cell is not None and cell["state"] != "completed":
                cell["state"] = "interrupted"
        self.holder_at_stop = self.lock.holder
        self.printing = False
        self._close("interrupted", decision["reason"], resumable=True)
        self.fault = decision
        self.events.append({"kind": "dropout", "who": who, "move": False})
        return decision

    def mark_completed(self, cell_id):
        cell = self.cell(cell_id)
        if cell is None or cell["state"] != "pending":
            return False
        cell["state"] = "completed"
        if self.active_cell.get(cell["owner"]) == cell_id:
            self.active_cell[cell["owner"]] = None
        return True

    def mark_active(self, owner, cell_id):
        self.active_cell[owner] = cell_id

    def accept_message(self, generation, job_id, kind):
        accepted = (not self.closed) and str(job_id) == self.job_id and int(generation) == self.generation
        self.events.append(
            {
                "kind": kind,
                "accepted": accepted,
                "generation": int(generation),
                "job_id": job_id,
            }
        )
        return accepted

    def unfinished(self):
        rows = []
        for cell in self.cells:
            if cell["state"] == "completed":
                continue
            rows.append(
                {
                    "id": cell["id"],
                    "owner": cell["owner"],
                    "state": cell["state"],
                    "operator_review": cell["state"] == "interrupted",
                }
            )
        return rows

    def snapshot(self, poses, joints, nozzles, timestamps):
        self.checkpoint = {
            "schema_version": SCHEMA_VERSION,
            "commit": self.commit,
            "job_id": self.job_id,
            "part_id": self.part_id,
            "geometry_hash": self.geometry_hash,
            "job_generation": self.generation,
            "fault_reason": self.reason,
            "status": self.status,
            "timestamps": dict(timestamps),
            "bases": {
                name: {
                    "pose": None if poses.get(name) is None else [float(value) for value in poses[name][:3]],
                    "alignment": _pose_list(self.readings.get(f"datum_{name[-1]}") if self.readings else None),
                }
                for name in ("base_a", "base_b")
            },
            "pairwise": _pose_list(self.readings.get("pairwise") if self.readings else None),
            "cells": [
                {
                    "id": cell["id"],
                    "owner": cell["owner"],
                    "state": cell["state"],
                    "role": cell["role"],
                }
                for cell in self.cells
            ],
            "deposited_paths": {key: [_point_list(point) for point in points] for key, points in self.deposits.items()},
            "last_nozzle_world": {name: _point_list(point) for name, point in nozzles.items()},
            "arm_joints": {name: _point_list(values) for name, values in joints.items()},
            "seam_lock_history": list(self.lock.events),
            "lock_holder_at_stop": self.holder_at_stop,
        }
        if self.readings is not None:
            self.checkpoint["bases"]["base_a"]["alignment"] = _pose_list(self.readings.get("datum_a"))
            self.checkpoint["bases"]["base_b"]["alignment"] = _pose_list(self.readings.get("datum_b"))
        return self.checkpoint

    def _close(self, status, reason, resumable):
        if self.closed:
            return
        self.status = status
        self.reason = reason
        self.resumable = bool(resumable)
        self.job_pass = False
        self.closed = True
        self.printing = False
        self.generation += 1


def _pose_list(pose):
    if pose is None:
        return None
    return [float(pose[0]), float(pose[1]), float(pose[2])]


def _point_list(point):
    if point is None:
        return None
    return [float(value) for value in point]


def write_checkpoint(directory, document):
    """Atomic write: a temp file in the same directory, then rename."""
    os.makedirs(directory, exist_ok=True)
    target = os.path.join(directory, "checkpoint.json")
    temporary = os.path.join(directory, f".checkpoint-{uuid.uuid4().hex}.tmp")
    with open(temporary, "w", encoding="utf-8") as handle:
        json.dump(document, handle, indent=2, sort_keys=True)
        handle.write("\n")
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temporary, target)
    return target


class CheckpointError(ValueError):
    """The checkpoint cannot be loaded. Nothing is reprinted."""


def load_checkpoint(path, expected_hash, schema=SCHEMA_VERSION):
    """Validate a checkpoint and list unfinished cells. Does not move a robot.

    Completed cells are never returned. Interrupted cells require operator
    review because continuing a partial segment is not implemented.
    """
    try:
        with open(path, encoding="utf-8") as handle:
            document = json.load(handle)
    except (OSError, json.JSONDecodeError) as exc:
        raise CheckpointError(f"corrupt checkpoint: {exc}") from exc
    if not isinstance(document, dict):
        raise CheckpointError("corrupt checkpoint: not an object")
    if document.get("schema_version") != schema:
        raise CheckpointError(f"unknown schema: {document.get('schema_version')}")
    if document.get("geometry_hash") != expected_hash:
        raise CheckpointError("geometry mismatch")
    required = ("job_id", "part_id", "cells", "job_generation", "fault_reason")
    if any(key not in document for key in required):
        raise CheckpointError("corrupt checkpoint: missing fields")
    if not isinstance(document["cells"], list):
        raise CheckpointError("corrupt checkpoint: cells")
    unfinished = []
    for cell in document["cells"]:
        if not isinstance(cell, dict) or "id" not in cell or "state" not in cell:
            raise CheckpointError("corrupt checkpoint: cell")
        state = cell["state"]
        if state == "completed":
            continue
        if state not in ("interrupted", "pending"):
            raise CheckpointError(f"unknown cell state: {state}")
        unfinished.append(
            {
                "id": cell["id"],
                "owner": cell.get("owner"),
                "state": state,
                "operator_review": state == "interrupted",
            }
        )
    return {"unfinished": unfinished, "document": document}


def connected_joints(cells):
    """True when each tooth end meets the other base's inner extension."""
    by_id = {cell["id"]: cell for cell in cells}
    pairs = (("base_a-inner-2", "base_b-inner-0"), ("base_b-inner-2", "base_a-inner-0"))
    for left_id, right_id in pairs:
        if dist3(by_id[left_id]["end"], by_id[right_id]["end"]) > 1e-9:
            return False
    return True


def owners_are_exclusive(cells):
    seen = set()
    for cell in cells:
        if cell["id"] in seen or cell["part_id"] != PART_ID:
            return False
        seen.add(cell["id"])
        if cell["owner"] not in ("base_a", "base_b"):
            return False
    return len(seen) == 8

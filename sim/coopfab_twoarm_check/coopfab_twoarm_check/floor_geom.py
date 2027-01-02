# SPDX-License-Identifier: Apache-2.0
"""Floor-path geometry for one SO-101 on a placeholder diff-drive base.

The arm chain is the pinned so_arm101_macro.xacro (ros2_so_arm e166df9).
The chassis, wheels, caster, and arm_mount offset are placeholders.
No filament, no camera, and no upstream inertial edits.

Static reach is the longest straight floor segment the numerical
Jacobian can hold from the print seed. The job path is longer than
twice that reach and is split across at least three stations.
"""

import math

from coopfab_twoarm_check.toolpath import clip_joint, min_norm_dq

# Placeholder mount, metres, base_link -> arm_mount -> left_base_link.
# Not a measured bracket. The arm macro is included at the mount origin.
MOUNT_XYZ = (0.16, 0.0, 0.10)
# base_link is the wheel-axle frame. Spawn this far above the floor.
SPAWN_Z = 0.05
WHEEL_RADIUS_M = 0.05
WHEEL_SEPARATION_M = 0.24

BASE_MODEL = "placeholder_diff_drive"
BASE_MODEL_NOTE = (
    "Placeholder chassis, two driven wheels, and one caster. "
    "Not a TurtleBot description. The existing left_ SO-101 is fixed "
    "on arm_mount. Upstream arm inertials are not edited. No camera."
)
DATUM_KIND = "simulated_floor_marker"
DATUM_NOTE = (
    "Each station has a surveyed marker pose in the map. The reading is "
    "the Gazebo base pose expressed in that marker frame, with an optional "
    "injected bias, then written back into the map. It is not a camera."
)
NAV_KIND = "nav2_static_map"
MAP_NOTE = (
    "Static occupancy map of a small walled floor. No SLAM. "
    "Nav2 uses the map frame. map->odom is the simulated correction "
    "from the Gazebo base pose and wheel odometry."
)

# Print seed in the arm frame. Chosen so a floor-height line stays
# outside the placeholder chassis. Wrist roll stays 0.
PRINT_SEED = (1.0, 1.2, 1.0, -0.3, 0.0)
ARM_JOINTS = (
    "left_shoulder_pan_joint",
    "left_shoulder_lift_joint",
    "left_elbow_flex_joint",
    "left_wrist_flex_joint",
    "left_wrist_roll_joint",
)

# From one Gazebo floor run with wider collection gates still in force.
# Worst tracking was peak 0.530 mm and RMS 0.083 mm. Both seams were
# 0.042 mm. Base drift while extruding was 0. The datum with no bias
# matched the Gazebo pose. Twice the tracking error, rounded up, with
# extra room because those errors sit on the numerical floor. Stillness
# stays above zero so float noise is not a violation. Check X's bias is
# 0.20 m above the xy gate. Not a hardware spec.
LOC_XY_TOLERANCE_M = 0.01
LOC_YAW_TOLERANCE_RAD = 0.05
SEAM_TOLERANCE_M = 0.001
TRACK_PEAK_BUDGET_M = 0.002
TRACK_RMS_BUDGET_M = 0.001
STILL_XY_M = 0.005
STILL_YAW_RAD = 0.02
SETTLE_SPEED_M_S = 0.02
SETTLE_YAW_RAD_S = 0.08
SETTLE_HOLD_S = 0.8
# Always above the localization gate, including after that gate is tightened.
X_BIAS_M = 0.20 + LOC_XY_TOLERANCE_M
PRINT_SPEED_M_S = 0.02
STATION_COUNT = 3
# No-motion proof for a refused segment. Same gate checks J/N/Q/S use.
NO_MOTION_JOINT_SPAN_RAD = 0.01

_STEPS = (
    ((0.0388353, -8.97657e-09, 0.0624), (3.14159, 4.18253e-17, -3.14159), 0),
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0), 1),
    ((-0.11257, -0.028, 1.73763e-16), (-3.63608e-16, 8.74301e-16, 1.5708), 2),
    ((-0.1349, 0.0052, 3.62355e-17), (-1.41553e-15, 4.91611e-15, -1.57), 3),
    ((0.0, -0.0611, 0.0181), (-1.57, 3.14, 0), 4),
    ((-0.0079, -0.000218121, -0.0981274), (0.0, 3.14159, 0.0), None),
    ((0.0, 0.0, 0.01), (0.0, 0.0, 0.0), None),
)


def _rx(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _ry(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mul(a, b):
    return tuple(
        tuple(sum(a[row][k] * b[k][col] for k in range(3)) for col in range(3))
        for row in range(3)
    )


def _rpy(roll, pitch, yaw):
    return _mul(_rz(yaw), _mul(_ry(pitch), _rx(roll)))


def _apply(rot, vec):
    return tuple(sum(rot[row][k] * vec[k] for k in range(3)) for row in range(3))


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def wrap_pi(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


# Spawn name. pose/info publishes this model in the world frame. Link poses
# in the same message are parent-relative: base_link is at the local origin
# and the drive wheels sit at y = +/- separation/2 beside it. An unnamed
# list therefore selects the origin, not the chassis.
CHASSIS_ENTITY = "mobile_so101"


def chassis_pose(named_poses, entity=CHASSIS_ENTITY):
    """Return (x, y, z, yaw) for the named world-frame model, or None."""
    for name, x, y, z, yaw in named_poses:
        if name == entity:
            return (float(x), float(y), float(z), float(yaw))
    return None


def dist3(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def fk_nozzle(joints):
    """Nozzle xyz in the left_base_link frame. ``joints`` is five arm values."""
    rot = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    pos = (0.0, 0.0, 0.0)
    for xyz, rpy, index in _STEPS:
        pos = _add(pos, _apply(rot, xyz))
        rot = _mul(rot, _rpy(*rpy))
        if index is not None:
            c, s = math.cos(joints[index]), math.sin(joints[index])
            rot = _mul(rot, ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0)))
    return pos


def _as_map(values):
    return {name: float(values[index]) for index, name in enumerate(ARM_JOINTS)}


def _as_tuple(joints):
    if isinstance(joints, dict):
        return tuple(float(joints[name]) for name in ARM_JOINTS)
    return tuple(float(value) for value in joints)


def _jacobian_step(joints, delta):
    current = fk_nozzle(joints)
    mapped = _as_map(joints)
    columns = []
    for name in ARM_JOINTS:
        bumped = dict(mapped)
        bumped[name] = clip_joint(name, mapped[name] + 1e-3)
        eps = bumped[name] - mapped[name]
        if abs(eps) < 1e-8:
            bumped[name] = clip_joint(name, mapped[name] - 1e-3)
            eps = bumped[name] - mapped[name]
        if abs(eps) < 1e-8:
            columns.append((0.0, 0.0, 0.0))
            continue
        point = fk_nozzle(_as_tuple(bumped))
        columns.append(tuple((point[i] - current[i]) / eps for i in range(3)))
    return min_norm_dq(columns, delta)


def walk_line(seed, start, end, tube_m=0.008, progress_m=0.0004, arrive_m=0.0015):
    """Walk the nozzle from ``start`` toward ``end``. Return samples and the end pose.

    Samples are joint tuples. The first sample is ``seed``. A step that
    leaves the tube or stops closing on the end is dropped.
    """
    joints = _as_tuple(seed)
    length = dist3(start, end)
    steps = max(1, int(math.ceil(length / 0.004)))
    samples = [joints]
    achieved = fk_nozzle(joints)
    for index in range(1, steps + 1):
        fraction = index / float(steps)
        target = tuple(start[i] + (end[i] - start[i]) * fraction for i in range(3))
        updated = False
        for _inner in range(4):
            current = fk_nozzle(joints)
            if dist3(current, target) <= arrive_m:
                break
            delta = tuple(target[i] - current[i] for i in range(3))
            step = _jacobian_step(joints, delta)
            peak = max(abs(value) for value in step)
            if peak > 0.12:
                step = tuple(value * (0.12 / peak) for value in step)
            mapped = _as_map(joints)
            for name, inc in zip(ARM_JOINTS, step):
                mapped[name] = clip_joint(name, mapped[name] + inc)
            joints = _as_tuple(mapped)
            updated = True
        actual = fk_nozzle(joints)
        length_sq = max(length * length, 1e-12)
        proj = sum((actual[i] - start[i]) * (end[i] - start[i]) for i in range(3)) / length_sq
        proj = min(1.0, max(0.0, proj))
        closest = tuple(start[i] + proj * (end[i] - start[i]) for i in range(3))
        if dist3(actual, closest) > tube_m:
            break
        if dist3(actual, end) > dist3(achieved, end) - progress_m and updated:
            break
        samples.append(joints)
        achieved = actual
    return samples, achieved


def static_reach_m(limit_m=0.55):
    """Longest +x floor line the print seed can hold, in metres."""
    start = fk_nozzle(PRINT_SEED)
    end = (start[0] + limit_m, start[1], start[2])
    _samples, achieved = walk_line(PRINT_SEED, start, end, tube_m=0.008)
    return dist3(start, achieved)


def _segment_length(reach):
    """Station segment shorter than the static reach, with a path past 2x reach."""
    seg = 0.70 * reach
    overlap = min(0.04, 0.12 * seg)
    for _ in range(40):
        total = STATION_COUNT * seg - (STATION_COUNT - 1) * overlap
        if total >= 2.05 * reach:
            break
        if seg < 0.88 * reach:
            seg = min(0.88 * reach, seg + 0.005)
        elif overlap > 0.02:
            overlap = max(0.02, overlap - 0.005)
        else:
            break
    return seg, overlap


def arm_to_world(base_xy_yaw, arm_point, base_z=SPAWN_Z):
    """Map an arm-frame point through the mount and a planar base pose."""
    bx = MOUNT_XYZ[0] + arm_point[0]
    by = MOUNT_XYZ[1] + arm_point[1]
    bz = MOUNT_XYZ[2] + arm_point[2]
    c, s = math.cos(base_xy_yaw[2]), math.sin(base_xy_yaw[2])
    return (
        base_xy_yaw[0] + c * bx - s * by,
        base_xy_yaw[1] + s * bx + c * by,
        base_z + bz,
    )


def world_to_arm(base_xy_yaw, world_point, base_z=SPAWN_Z):
    """Inverse of ``arm_to_world`` for a level base."""
    dx = world_point[0] - base_xy_yaw[0]
    dy = world_point[1] - base_xy_yaw[1]
    dz = world_point[2] - base_z
    c, s = math.cos(base_xy_yaw[2]), math.sin(base_xy_yaw[2])
    bx = c * dx + s * dy
    by = -s * dx + c * dy
    return (bx - MOUNT_XYZ[0], by - MOUNT_XYZ[1], dz - MOUNT_XYZ[2])


def build_floor_job():
    """One straight floor path, three or more overlapping station segments."""
    reach = static_reach_m()
    if reach < 0.20:
        raise RuntimeError(f"static reach {reach:.3f} m is too short to split")
    seg, overlap = _segment_length(reach)
    seed_tip = fk_nozzle(PRINT_SEED)
    path_y = seed_tip[1]
    path_z = SPAWN_Z + MOUNT_XYZ[2] + seed_tip[2]
    x0 = 0.0
    stations = []
    for index in range(STATION_COUNT):
        xs = x0 + index * (seg - overlap)
        xe = xs + seg
        start_w = (xs, path_y, path_z)
        end_w = (xe, path_y, path_z)
        # Park so the seed tip sits on the segment start when yaw is 0.
        rx = xs - MOUNT_XYZ[0] - seed_tip[0]
        pose = (rx, 0.0, 0.0)
        stations.append(
            {
                "index": index,
                "pose": pose,
                "marker_pose": pose,
                "world_start": start_w,
                "world_end": end_w,
                "length_m": seg,
            }
        )
    path_length = stations[-1]["world_end"][0] - stations[0]["world_start"][0]
    start = (stations[0]["pose"][0] - 0.55, 0.0, 0.0)
    return {
        "base_model": BASE_MODEL,
        "base_model_note": BASE_MODEL_NOTE,
        "datum_kind": DATUM_KIND,
        "datum_note": DATUM_NOTE,
        "nav_kind": NAV_KIND,
        "map_note": MAP_NOTE,
        "mount_xyz_m": MOUNT_XYZ,
        "spawn_z_m": SPAWN_Z,
        "wheel_radius_m": WHEEL_RADIUS_M,
        "wheel_separation_m": WHEEL_SEPARATION_M,
        "static_reach_m": reach,
        "segment_m": seg,
        "overlap_m": overlap,
        "path_length_m": path_length,
        "path_z_m": path_z,
        "stations": stations,
        "start_pose": start,
        "print_seed": PRINT_SEED,
        "budgets_label": "sim-derived",
    }


def yaw_of_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quat_of_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def planar_error(reported, expected):
    """Return (xy metres, absolute yaw radians) between two (x, y, yaw) poses."""
    dx = reported[0] - expected[0]
    dy = reported[1] - expected[1]
    return math.hypot(dx, dy), abs(wrap_pi(reported[2] - expected[2]))


def marker_reading(base_pose, marker_pose, bias_m=0.0):
    """Simulated marker reading of ``base_pose``, plus a bias along marker +x.

    ``bias_m`` is the check-X injection. Zero bias returns the base pose.
    """
    dx = base_pose[0] - marker_pose[0]
    dy = base_pose[1] - marker_pose[1]
    c, s = math.cos(marker_pose[2]), math.sin(marker_pose[2])
    local_x = c * dx + s * dy + bias_m
    local_y = -s * dx + c * dy
    local_yaw = wrap_pi(base_pose[2] - marker_pose[2])
    return (
        marker_pose[0] + c * local_x - s * local_y,
        marker_pose[1] + s * local_x + c * local_y,
        wrap_pi(marker_pose[2] + local_yaw),
    )


def localization_ok(xy_m, yaw_rad):
    return xy_m <= LOC_XY_TOLERANCE_M and yaw_rad <= LOC_YAW_TOLERANCE_RAD


def base_command_policy(phase):
    """What the coordinator does with a base-velocity command.

    Printing refuses it. Navigating may forward it. Every other phase
    holds the wheels at zero.
    """
    if phase == "printing":
        return "refuse"
    if phase == "navigating":
        return "forward"
    return "hold"


def _project_distance(point, start, end):
    length_sq = sum((end[i] - start[i]) ** 2 for i in range(3))
    if length_sq < 1e-12:
        return dist3(point, start)
    fraction = sum((point[i] - start[i]) * (end[i] - start[i]) for i in range(3)) / length_sq
    fraction = min(1.0, max(0.0, fraction))
    projected = tuple(start[i] + fraction * (end[i] - start[i]) for i in range(3))
    return dist3(point, projected)


def distance_to_polyline(point, polyline):
    if len(polyline) < 2:
        if not polyline:
            return float("inf")
        return dist3(point, polyline[0])
    return min(_project_distance(point, a, b) for a, b in zip(polyline, polyline[1:]))


def sample_segment(start, end, spacing=0.005):
    length = dist3(start, end)
    steps = max(1, int(math.ceil(length / spacing)))
    return [
        tuple(start[i] + (end[i] - start[i]) * (index / float(steps)) for i in range(3))
        for index in range(steps + 1)
    ]


def tracking_error(commanded, deposited):
    """Peak and RMS distance from commanded samples to the deposited polyline."""
    if len(deposited) < 2 or len(commanded) < 2:
        return {"pass": False, "reason": "no_deposited_path", "peak_m": None, "rms_m": None, "samples": len(commanded)}
    distances = [distance_to_polyline(point, deposited) for point in commanded]
    peak = max(distances)
    rms = math.sqrt(sum(value * value for value in distances) / len(distances))
    ok = peak <= TRACK_PEAK_BUDGET_M and rms <= TRACK_RMS_BUDGET_M
    return {
        "pass": ok,
        "reason": None if ok else "tolerance",
        "peak_m": peak,
        "rms_m": rms,
        "samples": len(commanded),
        "within_budget": sum(1 for value in distances if value <= TRACK_PEAK_BUDGET_M),
    }


def seam_offset(deposit_a, deposit_b, world_start_b, world_end_a):
    """World-frame gap at the overlap midpoint of two deposited polylines.

    The path runs along +x. The overlap is the x interval shared by the
    end of segment A and the start of segment B. Returns None when either
    deposit does not span that x.
    """
    overlap_x = 0.5 * (world_start_b[0] + world_end_a[0])

    def at_x(polyline):
        for left, right in zip(polyline, polyline[1:]):
            lo, hi = (left, right) if left[0] <= right[0] else (right, left)
            if lo[0] - 1e-6 <= overlap_x <= hi[0] + 1e-6 and abs(hi[0] - lo[0]) > 1e-9:
                fraction = (overlap_x - lo[0]) / (hi[0] - lo[0])
                return tuple(lo[i] + fraction * (hi[i] - lo[i]) for i in range(3))
        return None

    point_a = at_x(deposit_a)
    point_b = at_x(deposit_b)
    if point_a is None or point_b is None:
        return None
    return dist3(point_a, point_b)


def coverage_fraction(commanded_segments, deposited, budget_m=TRACK_PEAK_BUDGET_M):
    samples = []
    for start, end in commanded_segments:
        samples.extend(sample_segment(start, end))
    if not samples or len(deposited) < 2:
        return 0.0, 0
    inside = sum(1 for point in samples if distance_to_polyline(point, deposited) <= budget_m)
    return inside / float(len(samples)), len(samples)


def budget_block():
    return {
        "label": "sim-derived",
        "localization_xy_m": LOC_XY_TOLERANCE_M,
        "localization_yaw_rad": LOC_YAW_TOLERANCE_RAD,
        "seam_m": SEAM_TOLERANCE_M,
        "track_peak_m": TRACK_PEAK_BUDGET_M,
        "track_rms_m": TRACK_RMS_BUDGET_M,
        "still_xy_m": STILL_XY_M,
        "still_yaw_rad": STILL_YAW_RAD,
        "no_motion_rad": NO_MOTION_JOINT_SPAN_RAD,
        "note": (
            "Gates from one Gazebo floor run in this cell: tracking peak "
            "0.530 mm and RMS 0.083 mm, seams 0.042 mm, base drift 0. "
            "Not a hardware spec."
        ),
    }

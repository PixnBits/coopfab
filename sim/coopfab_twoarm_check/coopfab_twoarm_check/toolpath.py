# SPDX-License-Identifier: Apache-2.0
"""Shared-band toolpath geometry for the fake print head.

The nozzle offset matches urdf/so101_dual_close.urdf.xacro
(nozzle_tcp_joint origin z = 0.01 m). Reach seeds are the SRDF group
state "reach". Ready seeds are zeros, which the launch test treats as
outside the band.
"""

import itertools

# Placeholder, metres, gripper_frame +Z. Not a measured wrist mount.
NOZZLE_PLACEHOLDER_OFFSET_Z_M = 0.01

# World frame, metres. Same box as the mock launch test.
BAND_X = (0.16, 0.26)
BAND_Y = (-0.04, 0.04)
BAND_Z = (0.16, 0.26)

ARM_JOINT_SUFFIXES = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_flex_joint",
    "wrist_flex_joint",
    "wrist_roll_joint",
)

READY = (0.0, 0.0, 0.0, 0.0, 0.0)
LEFT_REACH = (-0.8, -0.6, 0.14, 1.3, 0.0)
RIGHT_REACH = (0.8, -0.6, 0.14, 1.3, 0.0)

# Short line the nozzle TCP follows while "extruding". Metres.
LINE_LENGTH_M = 0.04
MIN_LINE_M = 0.015
# Commanded TCP speed along the line. Slow so the sim position loop can track.
PRINT_SPEED_M_S = 0.01
# End the segment this far inside the band face so the command stays in-band.
BAND_MARGIN_M = 0.002
# The first in-band seed is 1.2 mm above BAND_Z[0]. Lift, elbow, and wrist
# flex move the nozzle by 0.5895 m/rad together, so the arm has to stop
# inside this of the seed or the nozzle can cross the floor. ±0.02 rad,
# the planner box, reaches about z = 0.149.
ARRIVE_JOINT_TOL_RAD = 0.001
# Extra time on the exact-seed point so the last segment is not a jump.
APPROACH_GOAL_TAIL_S = 0.2

DEPOSITED_TOPIC = "/coopfab/deposited_path"
STATUS_TOPIC = "/coopfab/print_status"
COMMAND_TOPIC = "/coopfab/print_command"
DESIRED_TOPIC = "/coopfab/{side}/nozzle_desired"

AXES = {
    "+x": (1.0, 0.0, 0.0),
    "-x": (-1.0, 0.0, 0.0),
    "+y": (0.0, 1.0, 0.0),
    "-y": (0.0, -1.0, 0.0),
}

# Position limits copied from so_arm101_macro.xacro in the pinned description
# (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll).
JOINT_LIMITS = {
    "shoulder_pan_joint": (-1.91986, 1.91986),
    "shoulder_lift_joint": (-1.74533, 1.74533),
    "elbow_flex_joint": (-1.69, 1.54),
    "wrist_flex_joint": (-1.6, 1.6),
    "wrist_roll_joint": (-2.3, 2.3),
}


def arm_joint_names(side):
    return [f"{side}_{suffix}" for suffix in ARM_JOINT_SUFFIXES]


def arm_joint_map(side, values):
    return {name: float(value) for name, value in zip(arm_joint_names(side), values)}


def reach_joints(side):
    return arm_joint_map(side, LEFT_REACH if side == "left" else RIGHT_REACH)


def ready_joints(side):
    return arm_joint_map(side, READY)


def in_band(point):
    return (
        BAND_X[0] <= point[0] <= BAND_X[1]
        and BAND_Y[0] <= point[1] <= BAND_Y[1]
        and BAND_Z[0] <= point[2] <= BAND_Z[1]
    )


def _room(point, axis):
    direction = AXES[axis]
    # Distance to the band face along this axis, before the margin.
    if direction[0] > 0:
        span = BAND_X[1] - point[0]
    elif direction[0] < 0:
        span = point[0] - BAND_X[0]
    elif direction[1] > 0:
        span = BAND_Y[1] - point[1]
    else:
        span = point[1] - BAND_Y[0]
    return span - BAND_MARGIN_M


def segment_from(point, prefer_length=LINE_LENGTH_M, axis=None):
    """Pick an in-band axis-aligned segment that starts at point.

    With axis None, use the direction that has the most room. Returns
    (end_xyz, length_m, axis_name) or None when that axis has less than
    MIN_LINE_M of room. Z is held constant.
    """
    if not in_band(point):
        return None
    if axis is None:
        ranked = sorted(AXES, key=lambda name: _room(point, name), reverse=True)
    else:
        ranked = [axis]
    for axis in ranked:
        room = _room(point, axis)
        if room < MIN_LINE_M:
            continue
        length = min(prefer_length, room)
        direction = AXES[axis]
        end = (
            point[0] + direction[0] * length,
            point[1] + direction[1] * length,
            point[2] + direction[2] * length,
        )
        if in_band(end):
            return end, length, axis
    return None


def sample_joint_values(side):
    """Joint-space candidates. Acceptance is by FK, not by these numbers.

    Same grid the mock launch test uses, with the reach seed first.
    """
    if side == "left":
        pans = (-0.8, 0.0, 1.4)
    else:
        pans = (0.8, 0.0, -1.4)
    lifts = (-1.4, -1.0, -0.6, 1.2)
    elbows = (-1.2, 0.14, 0.91, 1.3)
    wrists = (0.0, 0.87, 1.3)
    seeds = [LEFT_REACH if side == "left" else RIGHT_REACH, READY]
    grid = list(itertools.product(pans, lifts, elbows, wrists))
    ordered = []
    seen = set()
    for values in seeds + [(pan, lift, elbow, wrist, 0.0) for pan, lift, elbow, wrist in grid]:
        key = tuple(round(value, 5) for value in values)
        if key in seen:
            continue
        seen.add(key)
        ordered.append(values)
    return ordered


def clip_joint(name, value):
    """Clamp one prefixed arm joint to the upstream URDF position limit."""
    suffix = name.split("_", 1)[1]
    lower, upper = JOINT_LIMITS[suffix]
    return min(upper, max(lower, value))


def dist_to_segment(point, start, end):
    length_sq = sum((end[i] - start[i]) ** 2 for i in range(3))
    if length_sq < 1e-12:
        return math_dist(point, start)
    fraction = sum((point[i] - start[i]) * (end[i] - start[i]) for i in range(3)) / length_sq
    fraction = min(1.0, max(0.0, fraction))
    projected = tuple(start[i] + fraction * (end[i] - start[i]) for i in range(3))
    return math_dist(point, projected)


def math_dist(a, b):
    return sum((a[i] - b[i]) ** 2 for i in range(3)) ** 0.5


def g_wait_outcome(status_lines, print_head_exited):
    """Return ``done``, ``dead``, or ``wait`` for check G.

    A dead print head will not publish ``G done``. Callers stop on
    ``dead`` instead of sitting out the toolpath timeout.
    """
    if any(line.startswith("G done") for line in status_lines):
        return "done"
    if print_head_exited:
        return "dead"
    return "wait"


def with_exact_joint_goal(points, goal_positions, extra_s=APPROACH_GOAL_TAIL_S):
    """Return approach samples whose last point is the requested joints.

    ``points`` is a list of ``(positions, time_from_start_s)``. MoveIt's
    joint goal is a box. The controller follows the last sample, so a
    sample inside that box is not the seed. Append the seed ``extra_s``
    later when the plan did not already end on it.
    """
    if not points:
        raise ValueError("approach trajectory has no points")
    goal = tuple(float(value) for value in goal_positions)
    last_pos, last_t = points[-1][0], points[-1][1]
    if len(last_pos) != len(goal):
        raise ValueError("goal size does not match the trajectory")
    if all(abs(have - want) <= 1e-9 for have, want in zip(last_pos, goal)):
        return list(points)
    return list(points) + [(goal, float(last_t) + float(extra_s))]


def solve3(matrix, target):
    """Solve a 3x3 system. Returns zeros when the matrix is singular."""
    rows = [list(matrix[row]) + [target[row]] for row in range(3)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda row: abs(rows[row][col]))
        rows[col], rows[pivot] = rows[pivot], rows[col]
        if abs(rows[col][col]) < 1e-12:
            return (0.0, 0.0, 0.0)
        for row in range(col + 1, 3):
            factor = rows[row][col] / rows[col][col]
            for index in range(col, 4):
                rows[row][index] -= factor * rows[col][index]
    solution = [0.0, 0.0, 0.0]
    for row in range(2, -1, -1):
        value = rows[row][3]
        for col in range(row + 1, 3):
            value -= rows[row][col] * solution[col]
        solution[row] = value / rows[row][row]
    return tuple(solution)


def min_norm_dq(columns, delta, damping=1e-4):
    """Minimum-norm joint step for a 3xN Jacobian given as columns.

    Solves (J J^T + damping I) y = delta, then dq = J^T y.
    """
    gram = [[0.0, 0.0, 0.0] for _row in range(3)]
    for column in columns:
        for row in range(3):
            for col in range(3):
                gram[row][col] += column[row] * column[col]
    for index in range(3):
        gram[index][index] += damping
    weights = solve3(gram, delta)
    return tuple(sum(column[index] * weights[index] for index in range(3)) for column in columns)

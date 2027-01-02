# SPDX-License-Identifier: Apache-2.0
"""Planar relative alignment for two mobile bases. No rclpy and no Gazebo.

T_XY maps coordinates from frame Y into frame X. A pose is (x, y, yaw).
The alignment gate sees only the synthetic readings. Ground truth is a
separate report for the scorer.
"""

import math

from coopfab_twoarm_check.floor_geom import wrap_pi
from coopfab_twoarm_check.floor_ready import NAV_TF_MAX_AGE_S

# Half of the 1 mm seam tolerance. Sim-derived proposal, not a hardware spec.
ALIGN_DISAGREEMENT_M = 0.0005
READING_FRESH_S = NAV_TF_MAX_AGE_S


def compose(left, right):
    """Return ``left ∘ right``."""
    ax, ay, ayaw = (float(left[0]), float(left[1]), float(left[2]))
    bx, by, byaw = (float(right[0]), float(right[1]), float(right[2]))
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (ax + c * bx - s * by, ay + s * bx + c * by, wrap_pi(ayaw + byaw))


def inverse(pose):
    x, y, yaw = (float(pose[0]), float(pose[1]), float(pose[2]))
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, wrap_pi(-yaw))


def transform_point(pose, point):
    """Map a 2D point through ``pose``."""
    x, y, yaw = (float(pose[0]), float(pose[1]), float(pose[2]))
    px, py = float(point[0]), float(point[1])
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * px - s * py, y + s * px + c * py)


def _finite_pose(pose):
    if pose is None or len(pose) < 3:
        return False
    return all(math.isfinite(float(pose[index])) for index in range(3))


def datum_reading(part_pose, base_pose, error):
    """D_i = inverse(T_map_part) ∘ T_map_base ∘ E_i.

    ``error`` is applied in the base frame.
    """
    return compose(inverse(part_pose), compose(base_pose, error))


def pairwise_reading(pose_a, pose_b, error_pair):
    """R = inverse(T_map_base_a) ∘ T_map_base_b ∘ E_pair."""
    return compose(inverse(pose_a), compose(pose_b, error_pair))


def relative_from_datums(datum_a, datum_b):
    """R_hat = inverse(D_a) ∘ D_b."""
    return compose(inverse(datum_a), datum_b)


def disagreement(r_hat, measured, points_part, datum_b):
    """Max seam-point gap between R_hat and the measured relative pose.

    Each part-frame point is pulled into base_b with inverse(D_b), then
    pushed through both relative poses. Also returns the wrapped yaw gap.
    """
    worst = 0.0
    for point in points_part:
        local = transform_point(inverse(datum_b), point)
        left = transform_point(r_hat, local)
        right = transform_point(measured, local)
        worst = max(worst, math.hypot(left[0] - right[0], left[1] - right[1]))
    yaw = abs(wrap_pi(float(r_hat[2]) - float(measured[2])))
    return worst, yaw


def truth_alignment(datum_a, datum_b, pose_a, pose_b, part_pose, points_part):
    """Scorer-only comparison of R_hat with the Gazebo relative pose.

    The gate must not call this. ``pose_*`` are Gazebo base poses.
    """
    r_hat = relative_from_datums(datum_a, datum_b)
    true_rel = pairwise_reading(pose_a, pose_b, (0.0, 0.0, 0.0))
    gap, yaw = disagreement(r_hat, true_rel, points_part, datum_b)
    true_a = datum_reading(part_pose, pose_a, (0.0, 0.0, 0.0))
    true_b = datum_reading(part_pose, pose_b, (0.0, 0.0, 0.0))
    return {
        "disagreement_m": gap,
        "yaw_rad": yaw,
        "relative_translation_m": math.hypot(r_hat[0] - true_rel[0], r_hat[1] - true_rel[1]),
        "relative_yaw_rad": abs(wrap_pi(r_hat[2] - true_rel[2])),
        "datum_error_a_m": math.hypot(datum_a[0] - true_a[0], datum_a[1] - true_a[1]),
        "datum_error_b_m": math.hypot(datum_b[0] - true_b[0], datum_b[1] - true_b[1]),
        "datum_error_a_yaw_rad": abs(wrap_pi(datum_a[2] - true_a[2])),
        "datum_error_b_yaw_rad": abs(wrap_pi(datum_b[2] - true_b[2])),
    }


def _stamp_gap(stamps):
    finite = [float(item) for item in stamps if item is not None and math.isfinite(float(item))]
    if len(finite) < 2:
        return 0.0
    return max(finite) - min(finite)


def alignment_decision(readings, now_s, points_part, budget_m=ALIGN_DISAGREEMENT_M, fresh_s=READING_FRESH_S):
    """Decide from readings only.

    Missing, non-finite, or stale readings refuse with
    ``alignment_unavailable``. Non-finite is immediate. An over-budget
    reading refuses immediately with ``inter_base_alignment``. A value
    exactly on the budget passes.
    """
    if not isinstance(readings, dict):
        return _unavailable(True, "missing")
    datum_a = readings.get("datum_a")
    datum_b = readings.get("datum_b")
    measured = readings.get("pairwise")
    stamps = (readings.get("stamp_a"), readings.get("stamp_b"), readings.get("stamp_pair"))
    poses = (datum_a, datum_b, measured)
    if any(item is None for item in poses) or any(item is None for item in stamps):
        return _unavailable(False, "missing")
    if any(not _finite_pose(item) for item in poses) or any(
        not math.isfinite(float(item)) for item in stamps
    ):
        return _unavailable(True, "non_finite")
    now = float(now_s)
    if any(now - float(stamp) > float(fresh_s) for stamp in stamps):
        return _unavailable(False, "stale")
    if _stamp_gap(stamps) > float(fresh_s):
        return _unavailable(False, "spread")
    r_hat = relative_from_datums(datum_a, datum_b)
    gap, yaw = disagreement(r_hat, measured, points_part, datum_b)
    if gap > float(budget_m):
        return {
            "ok": False,
            "reason": "inter_base_alignment",
            "immediate": True,
            "detail": "over_budget",
            "disagreement_m": gap,
            "yaw_rad": yaw,
            "arm_commands": [],
        }
    return {
        "ok": True,
        "reason": None,
        "immediate": False,
        "detail": "within_budget",
        "disagreement_m": gap,
        "yaw_rad": yaw,
        "arm_commands": None,
    }


def _unavailable(immediate, detail):
    return {
        "ok": False,
        "reason": "alignment_unavailable",
        "immediate": bool(immediate),
        "detail": detail,
        "disagreement_m": None,
        "yaw_rad": None,
        "arm_commands": [],
    }


def synthesize_readings(part_pose, pose_a, pose_b, error_a, error_b, error_pair, stamp):
    """Build the two readings the gate is allowed to see."""
    return {
        "datum_a": datum_reading(part_pose, pose_a, error_a),
        "datum_b": datum_reading(part_pose, pose_b, error_b),
        "pairwise": pairwise_reading(pose_a, pose_b, error_pair),
        "stamp_a": float(stamp),
        "stamp_b": float(stamp),
        "stamp_pair": float(stamp),
    }

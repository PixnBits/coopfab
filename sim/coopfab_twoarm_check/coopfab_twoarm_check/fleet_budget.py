# SPDX-License-Identifier: Apache-2.0
"""Sim-derived fleet budgets. Not a hardware spec.

Existing floor and cooperative gates are imported, not copied, so a
change to those numbers shows up here. The new values are the handoff
proposals. Freeze them before acceptance runs.
"""

from coopfab_twoarm_check.coop import CLEARANCE_THRESHOLD_M
from coopfab_twoarm_check.floor_geom import (
    LOC_XY_TOLERANCE_M,
    LOC_YAW_TOLERANCE_RAD,
    NO_MOTION_JOINT_SPAN_RAD,
    SEAM_TOLERANCE_M,
    SETTLE_HOLD_S,
    SETTLE_SPEED_M_S,
    SETTLE_YAW_RAD_S,
    STILL_XY_M,
    STILL_YAW_RAD,
    TRACK_PEAK_BUDGET_M,
    TRACK_RMS_BUDGET_M,
)
from coopfab_twoarm_check.floor_ready import NAV_READY_TIMEOUT_S, NAV_TF_MAX_AGE_S

# Chassis box is 0.32 x 0.26 m. Circumscribed radius is about 0.206 m,
# so the boxes touch near 0.412 m. 0.60 m is the center gap used here.
BASE_SEPARATION_M = 0.60
ARM_CLEARANCE_M = CLEARANCE_THRESHOLD_M
HEARTBEAT_PERIOD_S = 0.2
HEARTBEAT_LOSS_S = 1.0
HEARTBEAT_DETECT_S = 2.0
DROPOUT_STOP_S = 1.0
REASSIGN_S = 30.0
AA2_FAIL_S = 60.0
CHECK_LIMIT_S = 420.0
READY_TIMEOUT_S = 180.0
BRINGUP_READY_S = NAV_READY_TIMEOUT_S

LABEL = "sim-derived"
NOTE = (
    "Fleet gates reuse the floor seam, tracking, stillness, settle, and "
    "localization numbers and the 0.10 m cooperative clearance. The base "
    "separation, heartbeat, reassignment, and blockage limits are "
    "sim-derived proposals for this placeholder fleet. Not a hardware spec."
)


def budget_block():
    return {
        "label": LABEL,
        "note": NOTE,
        "seam_m": SEAM_TOLERANCE_M,
        "track_peak_m": TRACK_PEAK_BUDGET_M,
        "track_rms_m": TRACK_RMS_BUDGET_M,
        "coverage_min": 0.99,
        "still_xy_m": STILL_XY_M,
        "still_yaw_rad": STILL_YAW_RAD,
        "settle_speed_m_s": SETTLE_SPEED_M_S,
        "settle_yaw_rad_s": SETTLE_YAW_RAD_S,
        "settle_hold_s": SETTLE_HOLD_S,
        "localization_xy_m": LOC_XY_TOLERANCE_M,
        "localization_yaw_rad": LOC_YAW_TOLERANCE_RAD,
        "no_motion_rad": NO_MOTION_JOINT_SPAN_RAD,
        "arm_clearance_m": ARM_CLEARANCE_M,
        "base_separation_m": BASE_SEPARATION_M,
        "heartbeat_period_s": HEARTBEAT_PERIOD_S,
        "heartbeat_loss_s": HEARTBEAT_LOSS_S,
        "heartbeat_detect_s": HEARTBEAT_DETECT_S,
        "dropout_stop_s": DROPOUT_STOP_S,
        "reassign_s": REASSIGN_S,
        "aa2_fail_s": AA2_FAIL_S,
        "check_limit_s": CHECK_LIMIT_S,
        "nav_ready_s": NAV_READY_TIMEOUT_S,
        "tf_max_age_s": NAV_TF_MAX_AGE_S,
        "bringup_ready_s": READY_TIMEOUT_S,
    }

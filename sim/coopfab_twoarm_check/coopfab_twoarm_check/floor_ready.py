# SPDX-License-Identifier: Apache-2.0
"""Readiness for a floor Nav2 goal. No rclpy.

A goal is sent only after the map chain, the navigator, and localization
are all present. This module names what is still missing. It does not
send a goal and it does not decide whether a sent goal succeeded.
"""

# Wall bound for the poll. Same order as the other floor waits.
NAV_READY_TIMEOUT_S = 30.0
# Existing Nav2 transform_tolerance in config/nav2_floor.yaml. A resolved
# stamp inside this window of sim time is current. Not a pass budget.
NAV_TF_MAX_AGE_S = 2.0
# The navigator plus the servers a NavigateToPose goal needs. The lifecycle
# manager also starts map_server and behavior_server; those are not required
# here because the check only needs to name these three.
NAV_LIFECYCLE_NODES = (
    "bt_navigator",
    "controller_server",
    "planner_server",
)


def tf_stamp_is_current(stamp_s, now_s, max_age_s=NAV_TF_MAX_AGE_S):
    """True when a resolved TF stamp is within the Nav2 tolerance of now.

    now_s <= 0 means the sim clock has not started, so the chain is not
    current yet. A missing lookup has no stamp and is not current.
    """
    if stamp_s is None or now_s is None or now_s <= 0.0:
        return False
    return abs(float(now_s) - float(stamp_s)) <= float(max_age_s)


def missing_nav_readiness(
    *,
    map_odom,
    odom_base,
    active,
    localization_published,
    nodes=NAV_LIFECYCLE_NODES,
):
    """Return the gaps that still block a goal, in a stable order.

    map_odom is false when map->odom cannot be resolved at the current sim
    time, including when the map frame is absent. odom_base is the
    odom->base_link link. active is the set of lifecycle nodes that have
    reported state active. localization_published is true after the
    localization source has published at least once.
    """
    missing = []
    if not map_odom:
        missing.append("map->odom")
    if not odom_base:
        missing.append("odom->base_link")
    active = set(active)
    for name in nodes:
        if name not in active:
            missing.append(name)
    if not localization_published:
        missing.append("localization")
    return tuple(missing)


def nav_readiness_error(missing):
    """None when nothing is missing. Otherwise one sentence naming the gaps."""
    if not missing:
        return None
    return "nav not ready: " + ", ".join(missing)

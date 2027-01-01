# SPDX-License-Identifier: Apache-2.0
"""Open-RMF task JSON for the fleet. No rclpy.

Station work is a dispatched compose task: go to the station, perform
the CoopFab print, then retreat to a holding point. Direct compose
tasks are placement and the AA corridor setup only. The caller labels
those in the report.
"""

PRINT_ACTION = "coopfab_print"
# A print is about 25 s. The estimate stays above that so the task
# does not expire while the arm is still moving.
PRINT_DURATION_MS = 90000


def go_to_place(waypoint, yaw):
    return {
        "activity": {
            "category": "go_to_place",
            "description": {
                "waypoint": waypoint,
                "orientation": float(yaw),
            },
        }
    }


def perform_print(station_id):
    return {
        "activity": {
            "category": "perform_action",
            "description": {
                "category": PRINT_ACTION,
                "description": {"station_id": station_id},
                "unix_millis_action_duration_estimate": PRINT_DURATION_MS,
            },
        }
    }


def compose_station(station):
    """Go, print, retreat. The waypoint yaw is the park yaw."""
    yaw = float(station["pose"][2])
    return {
        "category": station["id"],
        "phases": [
            go_to_place(station["waypoint"], yaw),
            perform_print(station["id"]),
            go_to_place(station["retreat"], yaw),
        ],
    }


def compose_goto(waypoint, yaw, label):
    return {
        "category": label,
        "phases": [go_to_place(waypoint, yaw)],
    }


def dispatch_station(station, fleet_name):
    return {
        "type": "dispatch_task_request",
        "request": {
            "category": "compose",
            "description": compose_station(station),
            "fleet_name": fleet_name,
        },
    }


def direct_goto(robot, fleet_name, waypoint, yaw, label):
    return {
        "type": "robot_task_request",
        "fleet": fleet_name,
        "robot": robot,
        "request": {
            "category": "compose",
            "description": compose_goto(waypoint, yaw, label),
        },
    }


def cancel_task(task_id):
    return {"type": "cancel_task_request", "task_id": task_id}


def station_id_from_action(description):
    """Pull station_id out of the perform_action payload the adapter hands us."""
    payload = description
    if isinstance(payload, str):
        import json

        try:
            payload = json.loads(payload)
        except ValueError:
            return None
    if not isinstance(payload, dict):
        return None
    if "station_id" in payload:
        return str(payload["station_id"])
    inner = payload.get("description")
    if isinstance(inner, dict) and "station_id" in inner:
        return str(inner["station_id"])
    return None

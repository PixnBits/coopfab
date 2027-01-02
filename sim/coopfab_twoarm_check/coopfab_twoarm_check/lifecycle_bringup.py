# SPDX-License-Identifier: Apache-2.0
"""Bring Nav2 lifecycle nodes up without waiting forever on one reply.

Nav2's lifecycle manager calls change_state and then waits with no timeout.
The patched RMW can discard that reply after the node has already
transitioned ("client will not receive response"). The manager then never
activates the rest of the stack. accept-fix-1 sat there until the 180 s
fleet-ready cap, with base_a's planner, controller, and navigator still
inactive.

This process sends each transition once. The node state is the result.
A discarded reply whose get_state is already the expected state is
success. The transition is not sent again. The wait is the existing
180 s bring-up cap.
"""

import sys
import time

import rclpy
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.node import Node

from coopfab_twoarm_check.fleet_budget import READY_TIMEOUT_S
from coopfab_twoarm_check.fleet_logic import (
    LIFECYCLE_POLL_S,
    LIFECYCLE_REPLY_S,
    TRANSITION_LABEL,
    bringup_order,
    lifecycle_transition_reason,
    transition_decision,
)


class BringupError(RuntimeError):
    """A lifecycle node did not reach the state its one transition asked for."""


def _slice(deadline):
    return max(0.0, min(LIFECYCLE_POLL_S, deadline - time.monotonic()))


def _read_state(node, client, last, deadline):
    """One get_state. A missing reply leaves the previous observation."""
    if not client.service_is_ready() or time.monotonic() >= deadline:
        return last
    future = client.call_async(GetState.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=_slice(deadline))
    if not future.done():
        client.remove_pending_request(future)
        return last
    try:
        result = future.result()
    except Exception:
        return last
    if result is None:
        return last
    return int(result.current_state.id)


def _transition(node, name, change, get, transition, expected, deadline):
    node.get_logger().info(f"{TRANSITION_LABEL[transition]} {name}")
    sent = False
    future = None
    sent_at = None
    reply_success = None
    last_state = None
    while rclpy.ok():
        timed_out = time.monotonic() >= deadline
        last_state = _read_state(node, get, last_state, deadline)
        decision = transition_decision(last_state, expected, reply_success, timed_out)
        if decision == "done":
            if future is not None and not future.done():
                change.remove_pending_request(future)
            elif reply_success is None and sent:
                node.get_logger().info(
                    f"change_state reply missing for {name}; state is already {last_state}"
                )
            return
        if decision == "lifecycle_transition":
            raise BringupError(lifecycle_transition_reason(name, transition, last_state))
        if not sent:
            if not change.service_is_ready():
                rclpy.spin_once(node, timeout_sec=_slice(deadline))
                continue
            request = ChangeState.Request()
            request.transition.id = int(transition)
            future = change.call_async(request)
            sent = True
            sent_at = time.monotonic()
            continue
        if future is not None:
            rclpy.spin_until_future_complete(node, future, timeout_sec=_slice(deadline))
            if future.done():
                try:
                    result = future.result()
                except Exception:
                    result = None
                reply_success = None if result is None else bool(result.success)
                future = None
            elif sent_at is not None and time.monotonic() - sent_at >= LIFECYCLE_REPLY_S:
                change.remove_pending_request(future)
                future = None
                reply_success = None
        else:
            rclpy.spin_once(node, timeout_sec=_slice(deadline))
    raise BringupError(lifecycle_transition_reason(name, transition, last_state))


def bring_up(node, names, deadline):
    """Configure then activate ``names``. Raise BringupError on a missed state."""
    clients = {
        name: (
            node.create_client(ChangeState, f"{name}/change_state"),
            node.create_client(GetState, f"{name}/get_state"),
        )
        for name in names
    }
    for name, transition, expected in bringup_order(names):
        change, get = clients[name]
        _transition(node, name, change, get, transition, expected, deadline)


def main(argv=None):
    rclpy.init(args=argv)
    node = Node("lifecycle_bringup")
    try:
        node.declare_parameter("node_names", [""])
        node.declare_parameter("autostart", True)
        names = [item for item in node.get_parameter("node_names").value if item]
        if not bool(node.get_parameter("autostart").value):
            rclpy.spin(node)
            return 0
        if not names:
            node.get_logger().error("lifecycle_transition: node_names is empty")
            return 1
        deadline = time.monotonic() + float(READY_TIMEOUT_S)
        try:
            bring_up(node, names, deadline)
        except BringupError as exc:
            node.get_logger().error(str(exc))
            return 1
        node.get_logger().info("Managed nodes are active")
        rclpy.spin(node)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())

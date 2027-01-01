# SPDX-License-Identifier: Apache-2.0
"""Bounded controller_manager clients.

One outstanding request per client. Read-only calls (list_controllers,
list_hardware_components) resend about once a second until the overall
timeout. switch_controller changes state. A dropped reply is not sent
again until list_controllers shows the controllers are not already in the
requested state. The request's own timeout stays 5 s, so each switch
attempt waits longer than that before the reply is treated as dropped.

This package does not call load_controller or configure_controller.
Launch spawners are the upstream controller_manager spawner.
"""

import os
import time

from controller_manager_msgs.srv import ListControllers, SwitchController

# Modest poll. The overall call budget is the caller's timeout.
READ_ATTEMPT_S = 1.0
# Server-side switch timeout is request.timeout.sec (5). Wait past that
# so a second switch is not issued while the first is still running.
SWITCH_ATTEMPT_S = 7.0
PATCH_MARKER = b"COOPFAB_RMW_ISSUE4_PATCH"
RMW_LIB = "librmw_fastrtps_shared_cpp.so"


def call_bounded(spin_until, client, request, timeout, attempt_s=READ_ATTEMPT_S):
    """Send one request at a time. Resend when the reply does not arrive."""
    deadline = time.monotonic() + timeout
    remaining = deadline - time.monotonic()
    if remaining <= 0 or not client.wait_for_service(timeout_sec=remaining):
        raise TimeoutError(f"service not available: {client.srv_name}")
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"service call failed: {client.srv_name}")
        future = client.call_async(request)
        spin_until(future, min(attempt_s, remaining))
        if future.done():
            result = future.result()
            if result is not None:
                return result
        client.remove_pending_request(future)


def _states(listed):
    return {controller.name: controller.state for controller in listed.controller}


def _already_switched(listed, deactivate, activate):
    states = _states(listed)
    for name in activate:
        if states.get(name) != "active":
            return False
    for name in deactivate:
        if states.get(name) == "active":
            return False
    return True


def switch_idempotent(spin_until, list_client, switch_client, deactivate, activate, timeout):
    """Switch controllers. A lost reply checks state before switching again."""
    deadline = time.monotonic() + timeout
    request = SwitchController.Request()
    request.activate_controllers = list(activate)
    request.deactivate_controllers = list(deactivate)
    request.strictness = SwitchController.Request.STRICT
    request.activate_asap = True
    request.timeout.sec = 5
    request.timeout.nanosec = 0
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("service call failed: /controller_manager/switch_controller")
        listed = call_bounded(
            spin_until,
            list_client,
            ListControllers.Request(),
            remaining,
            READ_ATTEMPT_S,
        )
        if _already_switched(listed, deactivate, activate):
            response = SwitchController.Response()
            response.ok = True
            response.message = "already in the requested state"
            return response
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("service call failed: /controller_manager/switch_controller")
        future = switch_client.call_async(request)
        spin_until(future, min(SWITCH_ATTEMPT_S, remaining))
        if future.done():
            result = future.result()
            if result is not None:
                return result
        switch_client.remove_pending_request(future)


def _mapped_lib(maps_text, needle):
    for line in maps_text.splitlines():
        if needle not in line:
            continue
        parts = line.split(None, 5)
        if len(parts) < 6:
            continue
        path = parts[5].strip()
        if path.endswith(" (deleted)"):
            path = path[: -len(" (deleted)")]
        return path
    return None


def require_patched_rmw(role):
    """The process named by role has the patched rmw library mapped."""
    if role not in ("mock", "gz", "fleet"):
        raise ValueError(role)
    found = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        proc = os.path.join("/proc", entry)
        try:
            with open(os.path.join(proc, "cmdline"), "rb") as handle:
                command = handle.read().replace(b"\x00", b" ")
            with open(os.path.join(proc, "maps"), encoding="utf-8", errors="replace") as handle:
                maps_text = handle.read()
        except OSError:
            continue
        if RMW_LIB not in maps_text:
            continue
        if role == "mock" and b"ros2_control_node" not in command:
            continue
        if role == "gz" and "gz_ros2_control" not in maps_text:
            continue
        # Both fleet bases load gz_ros2_control inside one gz sim process.
        # A separate controller_manager process, if one exists, must carry
        # the same marker. The loop raises when a mapped library lacks it.
        if role == "fleet":
            in_gz = "gz_ros2_control" in maps_text
            in_cm = b"controller_manager" in command
            if not in_gz and not in_cm:
                continue
        path = _mapped_lib(maps_text, RMW_LIB)
        if not path:
            continue
        with open(path, "rb") as handle:
            blob = handle.read()
        if PATCH_MARKER not in blob:
            raise AssertionError(f"pid {entry} loaded {path} without {PATCH_MARKER.decode()}")
        found.append(f"{entry}:{path}")
    if not found:
        raise AssertionError(f"no {role} process has {RMW_LIB} mapped")
    return found

# SPDX-License-Identifier: Apache-2.0
"""Run the upstream controller_manager spawner, and retry a dropped reply.

The spawner stops after three service replies are missed. A failed reply
write used to abort controller_manager. The simulation image turns that
failure into a timeout, so this wrapper tries again until the 180 s
bring-up budget ends. Any other spawner failure is returned at once.

A retry reads list_controllers first. Controllers that are already active
are left alone. Inactive controllers are activated and not configured
again. Controllers that are absent or still unconfigured go back to the
spawner, which loads a controller only when it is not already loaded.
The upstream helper can still send one state-changing call up to three
times inside a single process before this wrapper sees the exit.

Launch runs `<prefix>/lib/controller_manager/spawner`. That file is not on
PATH, so this wrapper resolves the same path from AMENT_PREFIX_PATH.
"""

import os
import re
import subprocess
import sys
import time

BUDGET_S = 180.0
_STATES = {"active", "inactive", "unconfigured", "finalized"}
_ANSI = re.compile(r"\x1b\[[0-9;]*m")
_DROPPED = re.compile(
    r"Failed getting a result from calling \S+"
    r"|Could not successfully call service \S+"
)


class ResumeError(Exception):
    """Controller state is not one this wrapper can resume."""


def upstream_spawner():
    """Return the spawner launch would execute, or None.

    The first executable match wins, which is the ROS overlay order.
    """
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not prefix:
            continue
        candidate = os.path.join(prefix, "lib", "controller_manager", "spawner")
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return None


def is_dropped_reply(text):
    """True when the spawner gave up because a service reply did not arrive."""
    return _DROPPED.search(text or "") is not None


def split_spawn_args(argv):
    """Split leading controller names from the spawner's option tail."""
    names = []
    index = 0
    while index < len(argv) and not str(argv[index]).startswith("-"):
        names.append(argv[index])
        index += 1
    return names, argv[index:]


def controller_manager_name(flags):
    """Return the controller manager named by the spawner arguments."""
    index = 0
    while index < len(flags):
        if flags[index] in ("-c", "--controller-manager") and index + 1 < len(flags):
            return flags[index + 1]
        index += 1
    return "controller_manager"


def parse_controller_states(text):
    """Map controller name to lifecycle state from `ros2 control list_controllers`."""
    states = {}
    for raw in _ANSI.sub("", text or "").splitlines():
        parts = raw.split()
        if len(parts) >= 3 and parts[-1] in _STATES:
            states[parts[0]] = parts[-1]
    return states


def retry_plan(names, states):
    """Return (spawn_names, activate_names) that do not repeat a finished step.

    Absent and unconfigured controllers still need the spawner. Inactive
    controllers are already configured, so they are only activated. Active
    controllers are done.
    """
    spawn = []
    activate = []
    for name in names:
        state = states.get(name)
        if state is None or state == "unconfigured":
            spawn.append(name)
        elif state == "inactive":
            activate.append(name)
        elif state == "active":
            continue
        else:
            raise ResumeError(f"{name} is {state}")
    return spawn, activate


def resume_commands(spawner, names, flags, states):
    """Commands for one resume. Empty means every requested controller is active."""
    spawn, activate = retry_plan(names, states)
    manager = controller_manager_name(flags)
    commands = []
    if spawn:
        commands.append([spawner, *spawn, *flags])
    for name in activate:
        commands.append(
            [
                "ros2",
                "control",
                "set_controller_state",
                name,
                "active",
                "--controller-manager",
                manager,
            ]
        )
    return commands


def _emit(text):
    if not text:
        return
    sys.stdout.write(text)
    if not text.endswith("\n"):
        sys.stdout.write("\n")
    sys.stdout.flush()


def _pause(deadline):
    pause = min(1.0, max(0.0, deadline - time.monotonic()))
    if pause > 0.0:
        time.sleep(pause)


def _run(command, deadline):
    """Run one command to completion. Return (rc, output), or (None, "") if the budget is spent."""
    if time.monotonic() >= deadline:
        print("retry_spawner: bring-up budget exhausted", flush=True)
        return None, ""
    try:
        proc = subprocess.run(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
    except FileNotFoundError:
        print(f"retry_spawner: command not found: {command[0]}", flush=True)
        return 127, ""
    output = proc.stdout or ""
    _emit(output)
    return proc.returncode, output


def _list_states(manager, deadline):
    """Read controller states. Retry only when that read's reply is dropped."""
    command = [
        "ros2",
        "control",
        "list_controllers",
        "--controller-manager",
        manager,
    ]
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            print("retry_spawner: bring-up budget exhausted", flush=True)
            return None
        try:
            proc = subprocess.run(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=min(45.0, remaining),
            )
        except subprocess.TimeoutExpired as exc:
            output = exc.stdout or ""
            if isinstance(output, bytes):
                output = output.decode(errors="replace")
            _emit(output)
            print("retry_spawner: list_controllers timed out", flush=True)
            _pause(deadline)
            continue
        except FileNotFoundError:
            print("retry_spawner: ros2 is not on PATH", flush=True)
            return None
        output = proc.stdout or ""
        _emit(output)
        if proc.returncode == 0:
            return parse_controller_states(output)
        if is_dropped_reply(output):
            print("retry_spawner: list_controllers reply dropped, trying again", flush=True)
            _pause(deadline)
            continue
        print(f"retry_spawner: list_controllers exited {proc.returncode}", flush=True)
        return None


def main():
    spawner = upstream_spawner()
    if spawner is None:
        print(
            "retry_spawner: controller_manager spawner is not on AMENT_PREFIX_PATH",
            flush=True,
        )
        return 1
    names, flags = split_spawn_args(sys.argv[1:])
    deadline = time.monotonic() + BUDGET_S
    rc, output = _run([spawner, *sys.argv[1:]], deadline)
    if rc is None:
        return 1
    if rc == 0:
        return 0
    if not is_dropped_reply(output):
        print(f"retry_spawner: spawner exited {rc}, not a dropped reply", flush=True)
        return rc
    if not names:
        print(
            "retry_spawner: dropped reply, but controller names were not positional",
            flush=True,
        )
        return rc
    print(
        "retry_spawner: dropped reply; resuming steps that have not taken effect",
        flush=True,
    )
    manager = controller_manager_name(flags)
    while True:
        states = _list_states(manager, deadline)
        if states is None:
            return 1
        try:
            commands = resume_commands(spawner, names, flags, states)
        except ResumeError as exc:
            print(f"retry_spawner: not resuming: {exc}", flush=True)
            return 1
        if not commands:
            print("retry_spawner: requested controllers are already active", flush=True)
            return 0
        dropped = False
        for command in commands:
            rc, output = _run(command, deadline)
            if rc is None:
                return 1
            if rc == 0:
                continue
            if is_dropped_reply(output):
                print("retry_spawner: dropped reply, trying again", flush=True)
                dropped = True
                break
            print(f"retry_spawner: command exited {rc}, not a dropped reply", flush=True)
            return rc
        if not dropped:
            return 0
        _pause(deadline)


if __name__ == "__main__":
    sys.exit(main())

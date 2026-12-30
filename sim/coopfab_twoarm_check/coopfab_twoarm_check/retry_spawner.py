# SPDX-License-Identifier: Apache-2.0
"""Run the upstream controller_manager spawner until it succeeds.

The spawner stops after three service replies are dropped. A failed reply
write used to abort controller_manager; the simulation image drops that
reply instead, so the spawner has to try again. Each run is a new process.
The upstream spawner lists controllers before load, configure, or switch,
so a repeat does not send a second state change when the first one already
happened and only the reply was lost.

The wall-clock budget matches the 180 s bring-up wait in the launch tests.
An attempt that is already running is allowed to finish.

Launch runs `<prefix>/lib/controller_manager/spawner`. That file is not on
PATH, so this wrapper resolves the same path from AMENT_PREFIX_PATH.
"""

import os
import subprocess
import sys
import time

BUDGET_S = 180.0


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


def main():
    spawner = upstream_spawner()
    if spawner is None:
        print(
            "retry_spawner: controller_manager spawner is not on AMENT_PREFIX_PATH",
            flush=True,
        )
        return 1
    deadline = time.monotonic() + BUDGET_S
    command = [spawner, *sys.argv[1:]]
    while True:
        if time.monotonic() >= deadline:
            print("retry_spawner: bring-up budget exhausted", flush=True)
            return 1
        try:
            rc = subprocess.call(command)
        except FileNotFoundError:
            print(f"retry_spawner: spawner disappeared: {spawner}", flush=True)
            return 1
        if rc == 0:
            return 0
        print(f"retry_spawner: spawner exited {rc}, trying again", flush=True)
        pause = min(1.0, max(0.0, deadline - time.monotonic()))
        time.sleep(pause)


if __name__ == "__main__":
    sys.exit(main())

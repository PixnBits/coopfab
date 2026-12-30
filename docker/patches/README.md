# Simulation-image patch for issue #4

`rmw-fastrtps-8.4.5-issue4-drop-reply.patch` changes one function in
`rmw_fastrtps_shared_cpp` `rmw_response.cpp`.

## What

When `DataWriter::write()` fails while sending a service reply, upstream
8.4.5 sets `RMW_SET_ERROR_MSG("cannot publish data")` and returns
`RMW_RET_ERROR`. `rclcpp` `Service::send_response` throws on that return.
`ros2_control_node` and the Gazebo `gz_ros2_control` plugin both call
`Executor::spin()` with no handler, so the process aborts.

The patch logs a distinct warning and returns `RMW_RET_TIMEOUT` instead.
That is the non-fatal path already added for the discovery-race timeout
([ros2/rclcpp#2280](https://github.com/ros2/rclcpp/pull/2280)). The reply is
dropped. Clients resend. The warning text contains
`COOPFAB_RMW_ISSUE4_PATCH` so it is not the discovery-race message
`client will not receive response`.

The image builds that change from upstream commit
`6bba0a746ba362ead10585bf4f4bbc49d62e0955` (package version 8.4.5, the
version installed from the snapshot) and replaces only
`librmw_fastrtps_shared_cpp.so`. The build fails if that deb is not 8.4.5
or the patch does not apply. Both `ros2_control_node` and the
`gz_ros2_control` plugin load this library. The tests read `/proc/pid/maps`
and require the marker in the mapped file.

`docker/issue4_force_reply_write_fail.cpp` is a test-only `LD_PRELOAD`.
`docker/proof_issue4_reply_fail.sh` turns it on. `docker/run_tests.sh` does
not.

## Why this library

`Service::send_response` is inline in a header and is already compiled into
`libcontroller_manager.so`, which both processes use. Patching the header
alone does not change the running binary. The rmw shared library is mapped
into both processes.

## Upstream

No released Jazzy package turns this write failure into a non-fatal drop.
On the `jazzy` branch, `rmw_response.cpp` still returns `RMW_RET_ERROR` for
`cannot publish data`. Related discussion:

- [ros2/rclcpp#2196](https://github.com/ros2/rclcpp/issues/2196) (exception path)
- [ros2/rclcpp#2760](https://github.com/ros2/rclcpp/issues/2760) (open timeout form)
- [ros2/rmw_fastrtps#704](https://github.com/ros2/rmw_fastrtps/pull/704) and
  [#706](https://github.com/ros2/rmw_fastrtps/pull/706) (the `RMW_RET_TIMEOUT` path)
- [ros2/ros2#1253](https://github.com/ros2/ros2/issues/1253)
- [ros-controls/ros2_control#1566](https://github.com/ros-controls/ros2_control/issues/1566)

## Remove this once upstream is fixed

1. Delete this directory's patch, the Dockerfile `RUN` that fetches commit
   `6bba0a74` and copies `librmw_fastrtps_shared_cpp.so`, and the
   `require_patched_rmw` calls in the launch tests.
2. Rebuild the simulation image from the fixed apt packages.
3. The client resend in `cm_client.py` and `print_head.py` can stay. It is
   safe when a reply is dropped after a successful `switch_controller`:
   state is read before the call is sent again. This tree does not call
   `load_controller` or `configure_controller` itself. The launch uses the
   upstream `controller_manager` spawner, which gives up after 3 dropped
   replies. `retry_spawner` runs `<prefix>/lib/controller_manager/spawner`
   from `AMENT_PREFIX_PATH`. Only a missing service reply is tried again,
   and only until the 180 s bring-up budget ends. Any other spawner failure
   is returned at once. Before a retry, controller state is read. Active
   controllers are not loaded, configured, or switched again. Inactive
   controllers are activated and not configured again. The name `spawner`
   is not on `PATH`.

## Scope

Simulation image only. Re-evaluate before any real-hardware use. The ROS
packages come from the 2026-11-16 Jazzy snapshot
(`http://snapshots.ros.org/jazzy/2026-11-16/ubuntu`, suite `noble`,
component `main`), signed by `4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA`
(expires 2027-06-01). Snapshots receive no security updates and are
retained for at least six months.

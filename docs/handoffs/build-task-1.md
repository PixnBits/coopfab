# Build task 1: CoopFab two-arm collision check (simulation only)

**For:** Senior Coder. **Where:** Nick's Linux desktop (Framework, Ubuntu 26.04) only, via the Grok Build CLI at `/home/pixnbits/.grok/bin/grok`. Never cloud VMs. **Deliver:** one PR. **Approved by Nick:** 2026-11-29 (containers; public repo; Apache-2.0 code / CERN-OHL-S-2.0 hardware).
Save long outputs (build logs, test logs) to files under `artifacts/logs/` and report only a one-line result plus the file path.

## 0. Preflight (stop and report if it fails)
- Run `docker --version` and `podman --version`. Use whichever exists (the commands below are identical with `podman`). **If neither exists, stop and report. Don't install a container engine without Nick's go.**
- Run `gh auth status`. Must be logged in as `PixnBits`. If not, stop and report.
- **No host apt installs of ROS** or anything else.

## 1. Repo setup
- `gh repo create PixnBits/coopfab --public --description "Open-source multi-arm cooperative 3D printing / hobbyist manufacturing cell"` (PixnBits is a user account), then clone to `~/coopfab`.
- Initial commit on `main`, containing only:
  - `LICENSE`: Apache-2.0 (code).
  - `LICENSE-HARDWARE`: CERN-OHL-S-2.0 full text, applies to `hardware/`.
  - `README.md`: one paragraph on the vision, a license note (code Apache-2.0, hardware CERN-OHL-S-2.0), and a link to `docs/phase0-architecture.md`.
  - `docs/phase0-architecture.md`: copy of CoopFab's doc (provided with this handoff).
  - `.gitignore`: includes `artifacts/`, `build/`, `install/`, `log/`.
- All task work goes on branch `build-task-1`, PR into `main`.

## 2. Files to add (in the PR)
- `docker/Dockerfile`: `FROM ros:jazzy-ros-base-noble`. apt-install `ros-jazzy-moveit ros-jazzy-dual-arm-panda-moveit-config ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap ros-jazzy-launch-testing-ros ros-jazzy-ros2-control ros-jazzy-ros2-controllers python3-pytest`. `mkdir -m 777 /ws`. Set `ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. No GPU, no GUI packages.
- `docker/run_tests.sh`: sources `/opt/ros/jazzy/setup.bash`, then in `/ws` runs `colcon build`, `colcon test`, `colcon test-result --verbose`, with logs to `/ws/src/coopfab/artifacts/logs/`. Exits non-zero on failure.
- `sim/coopfab_twoarm_check/` (ament_python):
  - `launch/headless.launch.py`: the same nodes as `dual_arm_panda_moveit_config`'s `demo.launch.py` **minus RViz**: `move_group`, `robot_state_publisher`, `ros2_control_node` (mock hardware), and spawners for `joint_state_broadcaster`, `left_arm_controller`, `right_arm_controller`. Build them with `MoveItConfigsBuilder("dual_arm_panda")`.
  - `coopfab_twoarm_check/watchdog.py`: subscribes to `/joint_states` and publishes `/coopfab/watchdog` (`std_msgs/String` `OK|STALE`) at 10 Hz. STALE is published if no message arrives for more than 0.5 s.
  - `test/test_twoarm.py`: a launch_testing test covering checks A–E below. It records `/joint_states`, `/monitored_planning_scene` and `/coopfab/watchdog` via `ros2 bag record -s mcap -o artifacts/bag_<timestamp>`.
  - `README.md`: how to run.

## 3. Test commands (run from `~/coopfab`)
```bash
docker build -t coopfab-sim:jazzy -f docker/Dockerfile . > artifacts/logs/docker_build.log 2>&1; echo "build exit $?"
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD":/ws/src/coopfab coopfab-sim:jazzy bash /ws/src/coopfab/docker/run_tests.sh
```
(Run `mkdir -p artifacts/logs` first.) If DDS discovery fails under `--network none`, rerun without that flag. `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` stays set. Note the fallback in the PR.

## 4. Acceptance checks (all must pass in `colcon test-result`)
- **A.** Both arms start on mock hardware. All three controllers are active, and `/joint_states` contains `left_*` and `right_*` joints.
- **B.** Add a "part" box collision object. A state with both end-effectors in the shared band is reported **invalid** by `/check_state_validity` (left/right contact). A separated state is **valid**.
- **C.** With the right arm parked in the band, planning `left_panda_arm` to a goal near the band returns a plan that is collision-free (re-validated waypoint by waypoint) **or** a planning failure. A colliding plan is a test failure.
- **D.** Deactivate `joint_state_broadcaster` via `controller_manager` (switch_controller). `/coopfab/watchdog` must report `STALE` within **1 s**, then `OK` after reactivation.
- **E.** A non-empty rosbag2 (mcap) exists in `artifacts/`, and `git status` shows `artifacts/` ignored.

## 5. Out of scope
Real hardware; serial/USB passthrough; heaters or extruders; GPU or `/dev/dri`; RViz/GUI (optional only); cloud VMs; network services; external CDNs; Reeb/NoodlePrint planners; RMF; host apt installs; installing a container engine.

## 6. Report back
PR URL; one line per check A–E (pass/fail); which container engine was used; whether the `--network none` fallback was needed; paths to logs and bag.

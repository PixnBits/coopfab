# coopfab_twoarm_check

Headless dual SO-101 check on mock hardware (`mock_components/GenericSystem`). MoveIt plans both arms. A watchdog reports whether `/joint_states` is fresh. The launch test records an mcap bag under `artifacts/`.

There is no upstream `so_arm101_moveit_config`. This package composes one the way the MoveIt 2 dual-arm tutorial does: a prefixed xacro, one SRDF group per arm, and one controller per arm. Prefixes are fixed in the xacro (`left_` / `right_`). Upstream's bringup maps a namespace onto the prefix; this launch does not.

## Pins

- Description package `so_arm101_description` from [ros-physical-ai/ros2_so_arm](https://github.com/ros-physical-ai/ros2_so_arm) at `e166df9d51f43b24da9b99047c6c51c306bda74f`. The image fetches that commit and colcon-installs only that package into `/opt/so_arm_ws`. Meshes are not copied into this repo.
- `ros-jazzy-feetech-ros2-driver` `0.2.2-1noble.20261105.145749` is installed from apt. That version matches `package.xml` at feetech git `18aed7fb26d3e2b4c0b47762f39d8698b7032422`. Mock hardware does not load the plugin. The description package exec-depends on it, and `ros2_control_hardware_type:=real` on `urdf/so101_dual_close.urdf.xacro` is the swap onto the real driver.
- Gripper controller plugin: `parallel_gripper_action_controller/GripperActionController` (`ros-jazzy-parallel-gripper-controller` `4.43.1-1noble.20261105.143416`), parameter `joint` and `allow_stalling: true`. MoveIt is told those controllers are `GripperCommand`.
- `ros-jazzy-position-controllers` `4.43.1-1noble.20261105.145637` is installed because the upstream description exec-depends on it. This launch does not spawn a forward position controller.

## Arm placement

`urdf/so101_dual_close.urdf.xacro` includes `so_arm101_macro.xacro` twice. Base origins (world frame, metres):

| Link | xyz (m) | rpy |
|---|---|---|
| `left_base_link` | `0 -0.15 0` | `0 0 0` |
| `right_base_link` | `0 0.15 0` | `0 0 0` |

The bases are 0.30 m apart along world Y. Both face the same way. Forward kinematics of the pinned macro puts an outstretched gripper tip about 0.39 m from the base (sampled poses reach about 0.48 m along local +X).

Shared band (world frame, metres), a box between the bases that both `gripper_frame_link` tips can reach. The band centre is about 0.33 m from each base.

- x in [0.16, 0.26]
- y in [-0.04, 0.04]
- z in [0.16, 0.26]

The launch test adds a small "part" box in that band at `(0.245, 0.03, 0.245)` m, size `0.02 x 0.02 x 0.02` m. It stands in for a printed part and does not fill the band, so a tip can sit in the band without entering the box. Joint values for the colliding and separated poses are searched at runtime and checked with `/check_state_validity`.

## Names

| | Left | Right |
|---|---|---|
| ros2_control system | `left_SO_ARM101` | `right_SO_ARM101` |
| Arm group | `left_arm` (chain `left_base_link` → `left_gripper_frame_link`, 5 joints) | `right_arm` |
| Gripper group | `left_gripper` (`left_gripper_joint`) | `right_gripper` |
| Joint-state broadcaster | `left_joint_state_broadcaster` | `right_joint_state_broadcaster` |
| Trajectory controller | `left_joint_trajectory_controller` | `right_joint_trajectory_controller` |
| Gripper controller | `left_gripper_controller` | `right_gripper_controller` |

Arm joints: `shoulder_pan_joint`, `shoulder_lift_joint`, `elbow_flex_joint`, `wrist_flex_joint`, `wrist_roll_joint`, plus `gripper_joint`. Kinematics for the arm groups are KDL with `position_only_ik: true` (a 5-DOF arm cannot meet an arbitrary pose). Each broadcaster lists that arm's joints and the `position` and `velocity` interfaces (joint_state_broadcaster publishes every state interface if either list is empty) and both publish `/joint_states`, so the topic carries distinct `left_` and `right_` names. `move_group` and the watchdog consume that topic.

`config/so101_dual.srdf` disables collisions only between links of the same arm (adjacent parent/child links, and any always-colliding same-arm pairs added later). Left links stay collidable with right links. `scripts/generate_disable_collisions.py` rewrites that block from the adjacent list plus an optional JSON tally of same-arm contact fractions (a pair at or above 95% is `Default`). Cross-arm keys in the tally are ignored.

## Run the container test

From the repo root, on a machine that already has Docker:

```bash
mkdir -p artifacts/logs
docker build -t coopfab-sim:jazzy -f docker/Dockerfile .
docker run --rm --network none --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$PWD":/ws/src/coopfab coopfab-sim:jazzy \
  bash /ws/src/coopfab/docker/run_tests.sh
```

The image sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, so DDS stays on loopback. Loopback still works with `--network none`.

`colcon` runs in `/ws`. The bag is `artifacts/bag_<timestamp>/` inside the repo (`COOPFAB_ROOT`, default `/ws/src/coopfab`). `artifacts/` is gitignored. Colcon logs are copied to `artifacts/logs/`.

MoveIt and ros2_control can take tens of seconds to start. The launch test waits up to 180 s for the controllers and the MoveIt services.

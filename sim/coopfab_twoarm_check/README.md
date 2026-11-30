# coopfab_twoarm_check

Headless dual-Panda check on mock hardware (`mock_components/GenericSystem`). MoveIt plans both arms. A watchdog reports whether `/joint_states` is fresh. The launch test records an mcap bag under `artifacts/`.

## Arm placement

The stock `dual_arm_panda_moveit_config` xacro puts the bases at `y = -1.5` and `y = +1.5` (3 m apart). A Panda cannot reach the midline from there, so the arms cannot touch in a shared band.

`urdf/dual_panda_close.urdf.xacro` includes the stock `panda_arm` macro and overrides the base origins:

| Link | xyz (m) | rpy |
|---|---|---|
| `left_panda_link0` | `0 -0.35 0` | `0 0 0` |
| `right_panda_link0` | `0 0.35 0` | `0 0 0` |

The bases are 0.70 m apart along world Y.

Shared band (world frame, metres), the region between the bases that both flanges can reach. The band centre is about 0.64 m from each base. A Panda's reach is about 0.855 m.

- x in [0.25, 0.50]
- y in [-0.10, 0.10]
- z in [0.18, 0.58]

The launch test adds a small "part" box in that band at `(0.46, 0, 0.22)` m, size `0.04 x 0.04 x 0.06` m. It stands in for a printed part. Joint values for the colliding and separated poses are searched at runtime and checked with `/check_state_validity`. `left_panda_link8` has no collision mesh; arm–arm contact shows up on the hands and the other arm links.

Controller and joint names are the stock 3.1.0 names: `left_panda_joint1..7`, `right_panda_joint1..7`, groups `left_panda_arm` and `right_panda_arm`, controllers `joint_state_broadcaster`, `left_arm_controller`, `right_arm_controller`.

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

If discovery fails under `--network none`, keep that network mode and add `-e ROS_LOCALHOST_ONLY=1` to the `docker run` line. Do not switch the test onto the host network for this check.

`colcon` runs in `/ws`. The bag is `artifacts/bag_<timestamp>/` inside the repo (`COOPFAB_ROOT`, default `/ws/src/coopfab`). `artifacts/` is gitignored. Colcon logs are copied to `artifacts/logs/`.

MoveIt and ros2_control can take tens of seconds to start. The launch test waits up to 180 s for the controllers and the MoveIt services.

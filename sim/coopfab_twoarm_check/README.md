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

## Nozzle TCP

Each arm has a fixed frame `{side}_nozzle_tcp` on `{side}_gripper_frame_link`. The origin is a placeholder `0 0 0.01` m in that frame: +10 mm along gripper-frame +Z, which continues out from the wrist (`gripper_frame_joint` is `rpy="0 3.14159 0"` with its origin mostly along gripper-link -Z). This is not a measured hotend mount. The link copies the upstream `gripper_frame_link` dummy inertial (mass `1e-9`, inertia all zeros) and has no collision mesh. Arm link masses, inertias, and collision meshes stay the ones in `so_arm101_macro.xacro` at `e166df9d`.

## Gazebo (optional, not the default)

`launch/headless_gz.launch.py` is the physics bringup. `launch/headless.launch.py` is unchanged and still uses `mock_components`. The Gazebo launch:

- runs server-only `gz sim -s -r` with `gz-physics-bullet-featherstone-plugin` (no gz-gui, no RViz, no GPU). That engine rejects two world-fixed roots in one model (gz-physics#550), so the Gazebo URDF fixes `right_base_link` to `left_base_link` at `0 0.30 0` m. The world pose stays `(0, 0.15, 0)`. Mock bringup still fixes both bases to `world`.
- spawns the same dual xacro with `ros2_control_hardware_type:=gazebo` and `gz_ros2_control/GazeboSimSystem`
- bridges `/clock`, sets `use_sim_time` on the ROS graph, and keeps `GZ_IP=127.0.0.1`
- starts the same six controllers, `robot_state_publisher`, the watchdog, MoveIt, and `fake_print_head`

`fake_print_head` drives one nozzle at a time along a short line inside the shared band and publishes the measured TCP as a `visualization_msgs/Marker` line strip on `/coopfab/deposited_path`. There is no filament or extrusion model. The world file omits the ground plane because the base meshes sit on `z=0`.

Check G's Cartesian tolerance is a budget measured in this sim: peak 1.7 mm and RMS 1.1 mm. That is twice the print-head peak of 0.814 mm and RMS of 0.528 mm from the measurement run, rounded up to 0.1 mm. It is not a hardware spec. Check H deactivates the parked arm's trajectory controller; the print head cancels the arm that is still on the line.

## Simulated CAD loop

`scripts/cad_to_part.sh PART.stl` is the one unattended command. It slices the mesh with Ubuntu noble `slic3r` `1.3.0+dfsg1-5build6` and moves `left_nozzle_tcp` through the layers in headless Gazebo. The right arm stays parked. Finished layers are MoveIt collision objects. There is no filament physics.

The JSON report is a simulated geometric check: `check_kind` is `simulated_geometric_check` and `camera_inspection` is false. The tolerance is sim-derived from this Gazebo cell. It is not a camera inspection and not a hardware spec.

Checks I, J, and K run in the Gazebo launch test after F–H. I requires the report to pass. J rejects an unreachable plate before any trajectory goal. The launch test measures the arm-joint span on its own `/joint_states` subscription and reads the same span back out of the loop bag. `goals=0` is recorded and is not that proof. The bag recorder is waited on until it has subscribed to every topic that bag records, and it is not stopped until each topic that check reads has a message. A `ros2 topic echo` that exits because the topic type is not known yet is started again, with a bounded backoff. After the recorder stops, the message count is read from the closed mcap pieces; a required topic that is absent still fails and the error names it. Checks J, N, Q, S, and the T follow-up also wait until that bag contains a `/joint_states` sample from each arm before they move or refuse. K drops the simulated extrusion rate and requires the report to fail. Checks A–H, including check G's arrival, keep their budgets. `launch/headless.launch.py` is still the mock-hardware default.

## Cooperative print (simulated)

Checks L, M, and N run in the same Gazebo test after K. Mock bringup stays the default.

The part is a small script-generated plate inside the shared band. `coop.py` builds an interlocking seam of rectangular tabs: each tab crosses the seam, and the next layer shifts the tabs by half a pitch. This is our generator. NoodlePrint (ASME Journal of Manufacturing Science and Engineering 147(6):061002, 2025) is the citation for an interlocking boundary. It is not a claim of that paper's geometry or strength. The seam parameters, including that citation and `parity: not_claimed`, are written on the run manifest. Slic3r still slices the plate so the pinned slicer stays on the manifest. The executed path is the generator (`executed_path: seam_generator`), not the slicer polyline.

The print head is the zone-lock coordinator. It grants the shared band to one arm only while the other nozzle is outside, and it logs every `lock grant` and `lock release`. A nozzle in the band without holding the lock, or both nozzles in the band, is a violation. A refused command is not a violation.

The placeholder bed stays in the planning scene for approaches that start outside the band. At nozzle height the gripper mesh intersects that box, so a departure temporarily removes it, plans to the ready pose, and puts the box back. A resume that is already in the band uses the Jacobian walker instead of a MoveIt plan from the print pose.

The scheduler is the same cell list. On check M the test deactivates `right_joint_trajectory_controller` while the left nozzle is extruding in the band. The left arm stops. Reachable unfinished cells are printed by the left arm. A cell outside the band is marked failed, because the Jacobian walker will not leave the band.

Check N, before L, holds the lock for the left arm and commands a right-arm target inside the band. The coordinator refuses it and sends no trajectory. The pass proof is the joint span, as in check J.

The nozzle-nozzle clearance gate is 0.10 m and the no-motion joint gate is 0.01 rad (`CLEARANCE_THRESHOLD_M`, `NO_MOTION_JOINT_SPAN_RAD` in `coop.py`). Both are sim-derived from this Gazebo cell: the first cooperative print's minimum nozzle gap was 0.2147 m, and checks J and N moved at most 8e-6 rad. Cooperative tracking uses its own budgets, peak 1.1 mm and RMS 0.5 mm, twice that print's error rounded up to 0.1 mm. Checks I and K keep peak 0.4 mm and RMS 0.3 mm. None of these is a hardware spec. The JSON report is a simulated geometric check.

## Paired support-print (simulated)

Checks Q, O, and P run in the same Gazebo test. Q is before M. O reactivates the right trajectory controller that M left inactive. P is last. Mock bringup stays the default. There is no filament and no sag model.

The part is a script-generated base plus a cantilever layer inside the shared band (`overhang.py`). The support contact is the existing `right_nozzle_tcp` (placeholder origin `0 0 0.01` m on `right_gripper_frame_link`, dummy mass `1e-9`, inertia all zeros). No new frame and no upstream inertial edit. `support_offset_y_m` is a sim offset so the two grippers can share the band. It is not a measured finger. Slic3r slices a small stamp box so the pinned slicer stays on the O and P manifests. The executed path is `overhang_generator`, not that mesh. Q does not slice.

Normal printing still uses the one-arm zone lock. Before the overhang, the right arm moves to the underside pose and must settle inside `SUPPORT_HOLD_TOLERANCE_M`. Only then does the coordinator grant paired mode and let the left arm trace above it. The grant, the ready check, and the release are logged. An overhang while that grant is absent is refused before any trajectory. Check Q proves the refusal with the joint span on the launch test's `/joint_states` subscription and in the rosbag2 bag. `goals=0` is recorded and is not that proof.

While the left arm traces, the print head watches the right trajectory controller and the support pose. If that controller is not active, or the pose drifts past the same tolerance, the left goal is cancelled. Check P deactivates `right_joint_trajectory_controller` during the overhang. The left arm must stop within 0.025 m with joint speed at or below 0.05 rad/s, and the overhang report is `interrupted` with `pass: false`. The check passes when that stop is safe and the report does not claim a finished overhang.

Paired mode is the only time both nozzles may occupy the band. `both_in_band` while paired mode is off is an unapproved entry and must stay 0. The reported clearance is tip-to-tip (`left_nozzle_tcp` to `right_nozzle_tcp`). MoveIt still checks full-arm collisions during planning. The overhang clearance gate is `OVERHANG_CLEARANCE_GATE_M`. It is not `CLEARANCE_THRESHOLD_M` (that 0.10 m cooperative gate is unchanged). Tracking uses `OVERHANG_TRACK_PEAK_BUDGET_M` and `OVERHANG_TRACK_RMS_BUDGET_M`, not the check G or CAD-loop budgets.

The placeholder bed is a planning-scene box under the part footprint with its top face at 0.02 m, below the band. A box at nozzle height intersected `right_gripper_link` on the walk to the support pose. Departures still remove that box, plan to the ready pose, and put it back. A pose that is already in the band uses the Jacobian walker.

The overhang gates in `overhang.py` come from one completed Gazebo overhang in this cell, taken while wider provisional gates were still in force. Left-arm tracking was peak 0.624 mm and RMS 0.187 mm. Right-arm support hold was peak 0.020 mm and RMS 0.020 mm, and the settle error was 0.020 mm. The tip-to-tip minimum was 27.253 mm. Tracking and hold are twice those errors, rounded up to 0.1 mm: peak 1.3 mm, RMS 0.4 mm, and hold 0.1 mm (twice the larger of the settle error and the hold peak). The same 0.1 mm is the settle gate and the support-loss trip. The tip-clearance gate is half that minimum, rounded down to 1 mm, which is 13 mm. Commanded vertical separation stays at least 20 mm. None of these is a hardware spec. Checks G, I, K, L, and M keep their existing budgets.

Checks S, R, and T run after P in that same Gazebo test. Two placeholder tools, `gripper` and `print_head`, have TCP offsets `(0, 0, 0.010)` m and `(0, 0, 0.030)` m on `gripper_frame` and distinct placeholder boxes. They are not measured hardware, and no upstream link inertial is edited. A placeholder rack sits outside the print band, one bay per tool. Check S commands a `print_head` task while `gripper` is mounted. The coordinator refuses before any motion. The proof is the live and bag `/joint_states` span against the existing 0.01 rad gate, not `goals=0`. Check R swaps to `print_head` through the dock, checks the seat id and the attached collision object, then traces a short in-band segment on that TCP. Check T injects a seat mismatch on the swap back. The arm stays put with `mounted_tool=unknown`, the follow-up task is refused, and the report is `pass: false` / `status: fault`. The tool gates in `tools.py` come from one Gazebo swap and segment measured while wider collection gates were in force: approach 0.361 mm, seat 0.440 mm, segment peak 0.847 mm, segment RMS 0.548 mm. Twice those errors, rounded up to 0.1 mm, is approach 0.8 mm, seat 0.9 mm, peak 1.7 mm, and RMS 1.1 mm. None of these is a hardware spec. MoveIt applies an attached object before world objects in the same diff, and a detach puts the body back in the world, so attach is one diff and detach is followed by a separate world removal.

Checks U and V run after T in that same Gazebo test. U is one Phase 5 job: print a short carrier path with `print_head`, swap to `gripper` and remove a placeholder support tab, pick a placeholder component from a feeder bay and place it on the carrier, swap to `soldering_iron`, hold a simulated dwell on the pad, then query a simulated functional-test jig. V runs the job again with the simulated tip temperature forced out of band after the iron is mounted. The pad move is refused, the functional test does not run, and the report is `pass: false` with `failing_stage: solder`. The refusal proof is the live `/joint_states` span over that hold against the existing 0.01 rad gate, plus `refusal_goals=0`. The whole-job bag still contains the earlier stage motion, so that bag's joint span is not the refusal proof.

`soldering_iron` is a third placeholder: TCP `(0, 0, 0.020)` m and box `6 × 6 × 22` mm. It has no extra shelf. A box under the seat met the jaw, and so did a direct climb into the iron itself. The approach rises beside the iron and slides in above the body. Every sample on that leg is collision-checked. The gripper and print-head rack is not resized. The feeder, component, support tab, test jig, tip temperature, and jig reply are placeholders. There is no heater model. Print peak and RMS reuse the sim-derived tool-segment gates (1.7 mm and 1.1 mm). Placement and the solder pad reuse the sim-derived dock-seat gate (0.9 mm). Checks A–T keep those numbers.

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

## Mobile floor print (simulated)

Checks W, X, and Y run in `launch/headless_floor.launch.py`, not in the dual-arm launches. Mock bringup stays the default. Checks A–V and their budgets are unchanged.

One `left_` SO-101 is fixed on a placeholder diff-drive chassis (`base_model: placeholder_diff_drive`). It is not a TurtleBot. `arm_mount` is at `(0.16, 0, 0.10)` m in `base_link`. The wheels are 0.05 m radius, 0.24 m apart. A 0.02 m caster sits at `(-0.12, 0, -0.03)` m. The nozzle TCP stays the placeholder `0 0 0.01` m frame. Upstream arm inertials are not edited. There is no camera and no filament model. Arm collision tags are removed on the Gazebo spawn string so the gripper mesh does not hit the floor bead. The chassis, wheels, and caster still collide.

Nav2 uses a static 5 m map. There is no SLAM and no lidar. `map` to `odom` is the simulated correction from the Gazebo base pose and wheel odometry. The print datum is a separate simulated floor marker: the Gazebo pose written in the station frame, plus an optional bias. It is not a camera. Deposited paths and seam joins use that Gazebo pose times nozzle FK, in the world frame.

The script path is longer than twice the arm's static reach from the print seed and is split across three stations with overlap. The base gate is the only publisher to `mobile_base_controller/cmd_vel`. It forwards Nav2 only while navigating and publishes zero twist while the arm approaches, extrudes, or lifts.

W completes every station, checks each seam against the sim-derived seam gate, and requires zero base motion during extrusion. X navigates to the first station, then adds a bias above the localization gate and refuses that segment before any arm trajectory. The launch test proves the refusal with the `/joint_states` span over that window, live and in the bag. `arm_goals=0` is recorded and is not the proof. Y publishes a base twist during the first segment. The gate does not forward it, the arm goal is cancelled, later stations do not run, and the report is `pass: false` with `reason: base_motion_while_printing`.

The gates in `floor_geom.py` are sim-derived from one Gazebo run of this cell, taken while wider collection gates were still in force. Worst-station tracking was peak 0.530 mm and RMS 0.083 mm. Both seams were 0.042 mm. The base did not move while extruding. The frozen gates are peak 2 mm, RMS 1 mm, and seam 1 mm: twice the tracking error, rounded up, with extra room because those errors sit on the numerical floor. Stillness is 5 mm and 0.02 rad so a zero measurement is not a float-noise failure. The unbiased marker matched the Gazebo pose, so the localization gates are 10 mm and 0.05 rad. Check X adds 0.20 m on top of the xy gate. The 0.01 rad no-motion gate is unchanged. None of these is a hardware spec. The chassis, mount, caster, and print height are placeholder geometry.

## Two-base fleet (simulated)

Checks Z, AA, and AB run in `launch/headless_fleet.launch.py`. Check AC is the host unit test `test_fleet_unit.py` and does not start Gazebo. Mock bringup stays the default. Checks A–Y and their budgets are unchanged. The floor coordinator is not modified.

Two copies of the same placeholder diff-drive chassis share the existing 5 m floor. Each carries one SO-101. Entity names are `base_a` and `base_b`. Frames are `base_a/odom`, `base_a/base_link`, and the same pair for `base_b`. They share one `map` frame and one `/clock`. Arm and wheel joint names are prefixed so the two models can share a world. Arm collision tags are removed on each spawn string, using that robot's arm prefix. The chassis, wheels, and caster still collide. There is no camera and no filament model.

Open-RMF allocates the four station tasks and negotiates the shared corridor. Both robots are one fleet. The adapter is Easy Full Control. The mock bidder is not started. A normal station task is a compose request: drive to the station, run the existing settle, localize, print, and lift sequence, then retreat to a hold. Direct tasks are used only to place a robot or to set up the AA corridor conflict, and the report labels them. For that conflict the print-path and bypass lanes are closed, and the goals are the outside holds a_east and b_west, so the routes oppose through the corridor and neither robot parks on the other's entry. Those lanes open again before the path print. The blocked-corridor check cancels its outstanding tasks and waits until both bases are stopped before it reports done. Nav2 does not see the other robot. Each granted leg is one NavigateToPose goal on a generated lane tube. `floor_map.pgm` is not edited. The arm reaches a station only when the base is on the west side of that waypoint, inside about 2 cm, while Nav2 may stop 2 cm past it. After a granted leg succeeds, the base gate creeps to 1 cm west of the waypoint before the arm moves. The base cannot strafe, so a sideways miss is driven in reverse or forward and the print heading is corrected only once the base is inside the box. That creep is not a second Nav2 goal and it does not teleport the base. The four tasks are submitted as a0, b1, b0, a1. Open-RMF still bids every task. a0 and b1 are the stations nearest the two spawns, so those bids start together on different paths. a0 then retreats to b_west and b1 retreats to a_east. The executor chooses the queued station from that pose, which is the partner on the other path. The print check ends after those retreat tasks have finished and both bases are stopped. base_a starts at a_west facing east. base_b starts at b_east facing west, because the fleet is not reversible and the first leg from b_east to b1 heads west. Station park headings stay at yaw 0. A simulated separation gate watches Gazebo poses and can stop a base before the clearance budgets break. If that gate fires during a check, the check fails.

Localization for both bases is the Gazebo-pose reading against the simulated floor marker. It is not a camera. A bad reading refuses the print before the arm moves. Base motion while extruding stops that arm and is handled like a dropout. The unit tests cover both cases. The Gazebo checks use an unbiased marker.

Each base publishes its own heartbeat. The coordinator treats a missing heartbeat as the dropout. It does not read the fail-safe latch as that signal. The simulated fail-safe, once the test asks for it, stops that base's wheels, cancels its arm, stops extrusion, and stops the heartbeat. The base stays where it stopped. It is not teleported out of the way. The underway compose task is cancelled by its current task id, through the dispatcher and `cancel_task`, before the lanes around the stopped base are closed. The id stored from the last print is not that task, and leaving it active keeps the print-zone mutex. Every lane the stopped chassis overlaps is closed, including the bypass. A retreat whose holding point is inside that area is dispatched to another free hold, so Nav2 is not asked to drive through the stopped base. The separation gate is not what keeps that retreat clear. The underway station is then one new dispatched compose task. A queued station whose retreat hold is occupied is replaced the same way. Other queued stations are left to `reassign_dispatched_tasks`. While both bases are stopped and the heartbeat is back, a later recovery may recommission the base through `set_commission`. The report names that call.

The new fleet numbers in `fleet_budget.py` are sim-derived proposals for this placeholder pair. They reuse the floor seam, tracking, stillness, settle, and localization gates and the 0.10 m cooperative clearance. They are not a hardware spec. Center separation is 0.60 m. Heartbeat loss is 1.0 s, and detection must fall inside 2.0 s. Reassignment must reach the surviving base within 30 s. The blocked-corridor job must stop within 60 s of detection.

## Shared part (simulated)

Checks AD, AE, AI, AF, and AG run in `launch/headless_shared_part.launch.py`. Check AH is `test/test_shared_part_unit.py` and does not start Gazebo. Mock bringup stays the default. Checks A–AC and their budgets are unchanged. `build_fleet_layout()` is not modified. `launch/headless_fleet.launch.py` is modified: its lifecycle manager is `lifecycle_bringup` instead of `nav2_lifecycle_manager`.

Simulation tradeoffs, in the order a review should see them:

- Datum and pairwise readings are synthesized from the Gazebo base poses plus a deterministic local-frame error. Nominal AD, AF, and AG use 0.1 mm translations and 0.00025 rad of yaw on base_b, about 0.000197 m at the seam points. The old 0.001 rad yaw is a labelled unit case at about 0.000486 m. Check AI uses the alignment-injection override to select a 0.6 mm base_b translation instead of that yaw. A common error on both sources would go undetected. This is not a camera, lidar, marker, or SLAM.
- Navigation and the final parking creep still use the existing simulated localization. The alignment gate does not correct the arm path. An error inside the budget is printed as commanded.
- Arm clearance is a geometric proxy. The shared launch strips arm collision tags. The mount point passed into `arm_to_world` is the arm origin, because that helper already adds the mount. The fleet checks still pass the mount offset and are left as they are.
- There is no filament, melt, or bead. Coverage and seams are the nozzle path.
- The generator is the existing rectangular-tab seam, turned into the part frame. NoodlePrint is the citation. This is not that algorithm. `parity` is `not_claimed`. Only layer 0 is executed. The second generated layer exists so the interlocking check can see the boundary.
- A dropout saves a checkpoint and stops. This slice does not resume, complete, or reassign the part.
- Placement is a labelled direct task (`shared_part_placement`), not a bid. AE, AI, AF, and AG reuse the parked poses from AD. Nothing is teleported during a check.
- Chassis, mount, caster, and print height are the existing placeholders.
- Arms spawn at the print seed. `gz_ros2_control` applies the position state interface `initial_value` as a joint reset and as the hold command. The SDF axis `initial_position` tag has no implementation here, and a zero spawn points each nozzle into the other chassis, inside the 0.10 m proxy. The alignment gate has to pass before the first arm goal. The seed is a spawn state, not a trajectory.
- The shared-part fleet profile uses a 0.30 m footprint and a 0.32 m vicinity. Open-RMF treats a plan as a conflict when one footprint enters the other vicinity. The side goals are 0.74 m apart, so the fleet default vicinity of 0.50 m (conflict distance 0.80 m) cannot schedule both arrivals. The fleet checks still use 0.50 m. The scored base separation stays 0.60 m.
- The new gates in `shared_part.py` are sim-derived proposals for this placeholder. They reuse the floor seam, tracking, stillness, settle, and clearance numbers. They are not a hardware spec.

Both bases park on opposite sides of one part at the map origin. base_a faces east. base_b faces west. The fleet is not reversible, so each base drives forward from a spawn 0.30 m behind its waypoint. The part frame is the map. Eight cells, one part id. The outer cells extrude together. Each base then takes the seam lock alone, prints its inner cells, and retreats along the printed line. The lock releases only when that holder's measured nozzle is outside the seam band. A checkpoint, a command, and a timer do not release it. The next grant waits for that exit. A retreat that is still inside after 20 s fails with `seam_lock_no_exit` and does not release. A dropout while the lock is held records the holder and stops the survivor. The seam score uses the nozzle pose when the cell finishes, including an arrival that falls between the 0.05 s deposit samples.

AE adds 3 mm to base_b's datum and must refuse before any arm trajectory, including the move to the print seed. A command that still names that refused job is rejected and does not continue the job. AI selects a 0.6 mm base_b translation through the alignment-injection override and must refuse with `inter_base_alignment` before any arm goal. The 0.5 mm budget and the nominal 0.00025 rad yaw are unchanged. AF commands a base twist on `/base_b/cmd_vel_nav` while both outer cells extrude. The gate does not forward it. AG stops base_b's heartbeat with the existing fail-safe while base_a holds the seam lock, then checks the survivor stop and the checkpoint. The check passes when that interruption meets every criterion. The job stays interrupted and resumable.

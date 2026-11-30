# CoopFab — Phase 0 Architecture (draft v0.1)

**Current focus: Phase 0 decisions made, Build task 1 ready / Next action: run handoff-build-task-1.md on Nick's desktop and deliver one PR (Senior Coder)**

Drafted 29 Nov 2026 (America/Phoenix), v0.2 after Nick's decisions. Sources checked the same day. Nothing has been bought, powered or installed.

## Decisions (2026-11-29)
1. **Dev environment: containers.** No host apt install of ROS. The base image is `ros:jazzy-ros-base-noble` (Ubuntu 24.04), see §2.
2. **Coordination: layered hybrid approved.** Zone lock plus interlocking seam plus a simple scheduler; RMF deferred to P6 (§1).
3. **Arms: SO-101 in sim first, PAROL6 as the accuracy option.** No purchase.
4. **Repo: public `PixnBits/coopfab`.** Code is Apache-2.0. Hardware is **CERN-OHL-S-2.0**: strongly reciprocal, so modified hardware designs stay open (open-by-default), and it matches PAROL6's hardware license.
5. **No host ROS install.** Everything builds and tests inside the container. Task 1 needs no GPU and no GUI.

---

## 1. Coordination model

**Recommendation: a layered hybrid.** Each layer is added only when its phase needs it.

| Layer | What it does | When |
|---|---|---|
| L1 Motion safety (always on) | One MoveIt 2 planning scene holds both arms and the growing part as collision objects. A simple **zone lock** on the shared seam band is the fallback: one arm in the band at a time. | P1–P2 |
| L2 Work split | **Planar zone partition plus an interlocking seam** at the boundary, in the NoodlePrint style. Layer-wise "wait-and-go" sync. Reeb-style tree search only if utilization becomes the bottleneck. | P2 |
| L3 Task allocation | A small ROS 2 action-based scheduler: "arm X failed, so reassign its remaining cells". **No Open-RMF** until mobile bases arrive. | P2 (simple); RMF in P6 |

| Option | Pros (hobbyist, 2–3 fixed arms) | Cons |
|---|---|---|
| Shared-volume partitioning (zones/time slots) | Simplest. Easy to verify. Easy to inject faults into. | Arms idle while waiting. Plain planar seams are weak (see below). |
| Interlocking seams ([NoodlePrint](https://asmedigitalcollection.asme.org/manufacturingscience/article/147/6/061002/1211191/NoodlePrint-Cooperative-Multi-Robot-Additive), ASME JMSE 2025) | Directly targets the P2 bend test. As the inter-cell gap grew, high-interlock VoroNoodles lost only **5.3% bending / 13.7% tensile** strength. Chunked (planar) seams lost up to **23.0% / 79.5%**. Shown with 2- and 3-robot systems. Sync was a Python "wait-and-go" over LAN, polled every 100 ms, which is easy to copy. | **No public code found.** Data is "upon reasonable request". The gap/strength tests were **single-robot prints** of segmented parts. The hardware was custom SCARA printers, not arms. We would write our own seam generator. |
| Reeb decomposition ([IROS 2024](https://ieeexplore.ieee.org/document/10801992/), [project page](https://sites.google.com/view/multi-arm-reeb)) | **Mean 72% better extruder utilization** than a single extruder over 14 models. Completes all of them, where baselines deadlock on more than half. Demonstrated on a two-arm system. | **No public code found.** It is a tree-search planner, so it costs real effort. Its main failure mode is **deadlock** (an arm trapped between the part and the other arm). That goes into our failure taxonomy. |
| RMF-style fleet scheduling ([Open-RMF](https://github.com/open-rmf/rmf_demos), [book](https://osrf.github.io/ros2multirobotbook)) | Mature, Apache-2.0, task bidding and reallocation. `ros-lyrical-rmf-*` binaries exist. | Built for fleets sharing building space (traffic, doors, lifts). That is overkill for two bolted-down arms *(my assessment)*. Its scheduling does not replace swept-volume arm collision checks. Fits P6. |

**Why this choice:** the bend test is the usual failure point. Seam geometry is the one lever with published strength evidence, so L2 gets it. Zone locks keep P2 debuggable. Utilization optimization (Reeb) is a later upgrade, not a prerequisite.

## 2. Middleware, distro, simulator

**Decision: ROS 2 Jazzy + MoveIt 2 + ros2_control in a container on Nick's Ubuntu 26.04 desktop. Use `mock_components` first and Gazebo for physics. MuJoCo is optional.**

- **Container base: `ros:jazzy-ros-base-noble`.** This is the official Docker Hub `ros` image, updated 20 Nov 2026, amd64/arm64. The image ships ROS but not MoveIt, so the Dockerfile apt-installs these Jazzy (Ubuntu 24.04 "noble") packages, all present in the ROS apt index on 29 Nov 2026: `ros-jazzy-moveit` 2.12.4, `ros-jazzy-dual-arm-panda-moveit-config` 3.1.0, `ros-jazzy-rosbag2` plus `rosbag2-storage-mcap`, `ros-jazzy-launch-testing-ros`, `ros-jazzy-ros2-control`, and `ros-jazzy-feetech-ros2-driver` (the SO-101 servo driver, for later).
- **Why Jazzy over Lyrical:** the SO-101 package's CI tests Jazzy, not Lyrical. Jazzy is supported to May 2029. Inside a container, the host's Ubuntu 26.04 doesn't matter.
- **Alternatives that also exist:** `ros:lyrical` / `ros:lyrical-ros-base-resolute`, `osrf/ros:jazzy-desktop` (with RViz), and `moveit/moveit2:jazzy-release` / `lyrical-release`. If the official image ever breaks, switch to `moveit/moveit2:jazzy-release`.
- **Container engine:** Docker or Podman, whichever is on Nick's desktop is **unknown**. Senior Coder checks first and stops if neither is installed. No engine install without Nick's go. RViz/GUI is optional; tests are headless.

- **Native-host background (not chosen; kept for reference).** MoveIt 2 binaries are offered for [Lyrical and Rolling on Ubuntu 26.04](https://moveit.ai/install-moveit2/binary/). Lyrical was released 22 May 2026 with EOL May 2031 ([MoveIt distribution table](https://moveit.ai/about/distribution/)). The ROS apt index for Ubuntu 26.04 ("resolute", amd64) lists `ros-lyrical-moveit` 2.15.2, `ros2-control` 6.10.1, `dual-arm-panda-moveit-config`, `ros-gz-sim` / `gz-ros2-control` (gz-sim 10.5), `mujoco-ros2-control` (MuJoCo 3.12), `rosbag2`, `v4l2-camera`, `rmf-fleet-adapter` and `robotraconteur` (checked 29 Nov 2026). Jazzy and Humble target Ubuntu 24.04 and 22.04, so Nick's host can only run them in a container. Kilted reaches EOL Dec 2026, so skip it.
- **Arm packages and distros.** [PAROL6-ROS2-MOVEIT](https://github.com/Source-Robotics/PAROL6-ROS2-MOVEIT) is "tested on Ubuntu 22.04 / Humble". [ros2_so_arm](https://github.com/ros-physical-ai/ros2_so_arm) CI covers jazzy, kilted and rolling. The Jazzy container sidesteps the Lyrical gap. PAROL6 (Humble) can get its own Humble container later if needed. GUI work later may need `/dev/dri` passed through for Mesa rendering on AMD; that is not needed for task 1 and is untested.
- **Multi-arm.** Use the **MoveIt 2** [Dual Arms tutorial](https://moveit.picknik.ai/main/doc/examples/dual_arms/dual_arms_tutorial.html) (prefixed xacro, one SRDF group per arm, `Ros2ControlManager`). ⚠️ The link in our source list ([multiple_robot_arms_tutorial](https://moveit.github.io/moveit_tutorials/doc/multiple_robot_arms/multiple_robot_arms_tutorial.html)) is live but is the **MoveIt 1 / Noetic** page. Don't follow it.
- **Simulator.** Use `mock_components` (no physics) for collision and planning logic in Build task 1. Gazebo comes next for integration, because ros2_so_arm supports `hardware_type:=mock_components|gazebo|mujoco|real` and RMF demos use Gazebo. MuJoCo stays optional for LeRobot/[Assembler 0](https://github.com/jackvial/assembler0)-style learning. Neither simulator models filament. We represent deposited beads as collision objects added to the planning scene, layer by layer.
- **Alternatives considered.** [Robot Raconteur](https://github.com/robotraconteur/robotraconteur) (Apache-2.0, core of the open [multi-robot WAAM architecture](https://arxiv.org/abs/2408.04677)) is a possible bridge later, not the core. **Klipper/Marlin G-code streaming** is not a coordinator, but it is the likely **extruder/heater MCU firmware** behind a ROS 2 node. Syncing extrusion rate to arm tool-tip speed is a top design risk. **LeRobot** is good for SO-101 teleop and imitation learning, but wrong for precise toolpaths.
- **Host GPU (Radeon 8060S, gfx1151, no NVIDIA).** Gazebo and RViz render through Mesa, with no CUDA needed. The CAXTON repo pins PyTorch 1.7.1 / CUDA 11.3 / Lightning 1.1.4 (old Python), so it must be ported either way. AMD's ROCm 10.2.0 (released 18 Nov 2026) lists gfx1151 / Radeon 8060S with PyTorch 2.15.0 wheels ([install](https://rocm.docs.amd.com/projects/ai-ecosystem/en/latest/frameworks/pytorch/install.html), [release notes](https://rocm.docs.amd.com/en/develop/about/release-notes.html)). ROCm support for **Ubuntu 26.04 specifically: unverified**. CPU inference is the fallback.

## 3. Failure taxonomy and day-one observability

**Recommendation:** use rosbag2 for everything and add one camera per nozzle plus an overview camera from day one. Log "CAXTON-ready" data from the start: frames plus the commanded flow, speed, Z and temperature. Add a live model later. [CAXTON](https://github.com/cam-cambridge/caxton) (MIT) is **training code only**. No checkpoint ships in the repo (`samples.py` needs `CHECKPOINT_PATH`). Its published accuracy is 84.3% average over four parameters (flow, lateral speed, Z offset, hotend temp).

| Failure | Detection signal | Day-one hook | Response | Sim fault injection |
|---|---|---|---|---|
| Arm–arm / arm–part collision | Planning-scene collision check; joint tracking error | `/monitored_planning_scene`, `/joint_states` in rosbag2 | Refuse plan; hold both arms | Command goals into the shared band; remove part collision object |
| Planner deadlock (Reeb's main failure) | No valid plan for N s while work remains | Scheduler state topic | Back off one arm; replan; else pause | Seed both arms into the trap pose |
| Seam weakness | Seam gap or offset from camera; P2 bend test (physical) | Seam-band frames tagged by layer | Flag part; adjust overlap | Offset one arm's seam path by 7.5–50% of nozzle width (NoodlePrint's gap range) |
| Extrusion failure (clog, under-extrusion, runout) | Camera; extruder motor current or encoder (if fitted) | Nozzle camera + commanded E rate | Pause arm; reassign cells (L3) | Drop or scale the simulated E-rate topic |
| Thermal drift / runaway | Thermistor vs setpoint | Temperature topic logged | Firmware thermal protection (hardware); pause | Publish drifting fake thermistor |
| Calibration / registration drift between arms | Fiducial in overview camera; seam misalignment | Overview camera + TF tree logged | Re-register; NoodlePrint reports small layer-1 misalignment "healed" by interlock | Add an offset to one arm's base TF mid-run |
| Comms loss (USB/serial/network) | Stale topic watchdog | Heartbeat topic | Safe-stop that arm; others finish own cells | Kill or pause the joint-state publisher |
| Arm fault (servo/stepper stall, overload) | Controller error; tracking error | ros2_control state | Deactivate controller; reassign | Deactivate the controller via `controller_manager` |
| Camera loss / occlusion | Frame-rate drop; blank frames | Camera stats topic | Degrade to blind mode with warning | Stop the image publisher |

Power loss and E-stop exist on real hardware only. They are listed for P1 and are out of scope for sim.

## 4. Starting hardware stack (simulation first)

**Recommendation: buy nothing in Phase 0.** Model two **SO-101** arms in sim first, because it has the best-maintained ROS 2 package with mock, Gazebo and MuJoCo modes. Keep **PAROL6** as the print-accuracy option. Decide what to buy at the start of P1, with Nick.

| Arm | ROS 2 / MoveIt 2 status (verified) | Spec notes (source) | Price (verified 29 Nov 2026 unless noted) |
|---|---|---|---|
| SO-101 ([TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100), Apache-2.0) | [ros2_so_arm](https://github.com/ros-physical-ai/ros2_so_arm) (BSD-3): MoveIt config; CI on jazzy, kilted and rolling | 5+1 DOF, STS3215 bus servos, 12-bit magnetic encoders, 500 g payload ([Seeed](https://www.seeedstudio.com/SO-101-Assembled-Kit-Pro-p-6691.html)). Repeatability not published, so print accuracy is the risk. | Seeed servo kit, no printed parts: $237.41. Assembled leader+follower kit with USB cam: $284.05 ([OpenRobotKits](https://openrobotkits.com/robots/so-101/)). |
| PAROL6 ([repo](https://github.com/Source-Robotics/PAROL6-Desktop-robot-arm), CERN-OHL-S-2.0) | [PAROL6-ROS2-MOVEIT](https://github.com/Source-Robotics/PAROL6-ROS2-MOVEIT) (MIT): MoveIt sim demo, real-robot ros2_control bridge; tested on Humble only | 6 DOF steppers, 0.1 mm repeatability claimed, 408 mm reach ([OpenRobotKits](https://openrobotkits.com/robots/parol6/)) | Kit €2,378.81 (out of stock); partial kit €1,188.81; assembled €3,570; control board €471.24 with drivers ([OpenRobotKits](https://openrobotkits.com/robots/parol6/); [source-robotics.com](https://source-robotics.com/products/parol6-robotic-arm-kit) returned 403 to curl) |
| RR1 ([repo](https://github.com/surynek/RR1), AGPL-3.0) | **No ROS mention in the README.** The source list says "ROS-based control + multi-robot sim available": **unverified**. Last push Jul 2024. | NEMA 23/17 steppers, planetary gearboxes, joint encoders, Arduino Due | none found |

- **Controllers:** the arms use their own boards (SO-101 servo driver board; PAROL6 control board). The extruder and heater go on a separate Klipper/Marlin MCU. Board choice and price are **unverified**.
- **Extruder approach:** a lightweight hotend on the arm, with Bowden feed from a fixed extruder or a small direct drive. Hotend and extruder mass must be checked against payload (SO-101: 500 g). Masses and prices are **unverified**.
- **Cameras:** a UVC USB camera per nozzle plus one overview camera, via `v4l2_camera`. The Seeed assembled SO-101 kit includes one 32×32 mm USB camera. Other camera prices are **unverified**.
- **Draft parts list (for P1, not bought):** 2× arm (see table) · 2× hotend + extruder (unverified) · 1× extruder/heater MCU (unverified) · 3× USB camera (unverified) · PSUs per arm vendor (unverified) · E-stop (unverified) · 1× bend-test fixture (printed).

## 5. Phase 0 exit criteria and Build task 1

**Phase 0 is done when all of these are checked:**
- [x] Nick has approved the coordination model (§1), dev environment (containers, §2), and arm family for sim (§4) on 2026-11-29.
- [ ] The failure taxonomy (§3) has a sim fault-injection method per row, or "hardware only" marked.
- [ ] The draft parts list exists, with every price verified and dated or marked unverified. Nothing purchased.
- [ ] The repo `PixnBits/coopfab` is created public with Apache-2.0 (code) and CERN-OHL-S-2.0 (hardware). Approved; Senior Coder does this in Build task 1.
- [ ] **Build task 1 passes** its container test commands on Nick's desktop, with the rosbag2 artifact saved, delivered as one PR.

**Build task 1 (simulation only, for Senior Coder):** the full handoff is in [`handoff-build-task-1.md`](handoff-build-task-1.md).
- **Scope:** create public `PixnBits/coopfab`. Add a container image (`docker/Dockerfile`, base `ros:jazzy-ros-base-noble`). Add `sim/coopfab_twoarm_check/`, which brings up a headless dual-Panda placeholder on mock hardware and checks:
  - a shared-band pose is flagged as a collision, and a separated pose is not;
  - planning one arm with the other parked in the band gives a collision-free plan or a refusal;
  - a joint-state watchdog flags staleness within 1 s;
  - rosbag2 output lands in the gitignored `artifacts/`.
- **Build task 2 (next):** swap the Panda placeholder for two prefixed SO-101 models from ros2_so_arm (Jazzy).

## Decisions needed from Nick
All five were answered on 2026-11-29; see **Decisions** at the top. Next decision point: what to buy at the start of P1.

## Unverified / open
Docker vs Podman on Nick's desktop (Senior Coder checks) · whether DDS discovery works under `--network none` (the handoff has a fallback) · RR1 ROS support · ROCm on Ubuntu 26.04 · whether ros2_so_arm and PAROL6 packages build on Lyrical · SO-101 repeatability · extruder, hotend, MCU, camera and PSU prices and masses · Reeb and NoodlePrint code (none found) · PCBSolderRobot is at [chaffybird56/PCBSolderRobot](https://github.com/chaffybird56/PCBSolderRobot) (not reviewed; P5) · the tandfonline "online cooperative printing" link returned 403 to curl (not dead, just not checked).

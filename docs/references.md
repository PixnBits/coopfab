# Supporting Materials for Collaborative Manufacturing Roadmap

Curated research, papers, open-source projects, and frameworks that map to the multi-arm collaborative 3D printing → hybrid manufacturing (print + assemble + solder + test) vision.

## Phase 2: Multi-Arm Coordination & Collision-Aware Printing

### Academic Foundations
- **Coordinated Multi-arm 3D Printing using Reeb Decomposition** (IROS 2024)  
  72% better extruder utilization vs single-head. Hardware demo with two arms. Dramatically reduces search space via Reeb graph.  
  https://ieeexplore.ieee.org/document/10801992/

- **NoodlePrint: Cooperative Multi-Robot Additive Manufacturing with Helically Interlocked Tiles** (ASME J. Manuf. Sci. Eng., 2025)  
  Helically interlocked VoroNoodles segmentation. Robust to gaps between segments (bending/tensile tests confirm joint strength even with gaps — excellent for fault tolerance). Demonstrated with 2–3 robots on arbitrary geometries.  
  https://asmedigitalcollection.asme.org/manufacturingscience/article/147/6/061002/1211191/NoodlePrint-Cooperative-Multi-Robot-Additive  
  Video: https://www.youtube.com/watch?v=1Gqky1RUabU

- **Online cooperative printing by mobile robots** (Virtual and Physical Prototyping, 2023)  
  Real-time toolpath allocation + collision avoidance. ROS + Marlin on mobile robots. 37–71% time reduction.  
  https://www.tandfonline.com/doi/full/10.1080/17452759.2023.2276257

- **Development of a novel gantry system for cooperative printing** (2024)  
  Multi-arm (MA) independent printheads with Intermediate Point Method for collision avoidance. Significant time reduction.  
  https://www.tandfonline.com/doi/full/10.1080/17452759.2024.2305208

### ROS Coordination Stack
- **MoveIt 2 multi-robot arms tutorial** (official)  
  Model multiple arms, configure controllers, plan with separate or combined move groups.  
  https://moveit.github.io/moveit_tutorials/doc/multiple_robot_arms/multiple_robot_arms_tutorial.html

- **Open-RMF (Robot Middleware Framework)**  
  Fleet-level scheduling, task allocation, traffic management, heterogeneous robots on ROS 2. Open source.  
  Demos: https://github.com/open-rmf/rmf_demos  
  Book: https://osrf.github.io/ros2multirobotbook

- **Open-Source Software Architecture for Multi-Robot Wire Arc Additive Manufacturing (WAAM)** (arXiv 2024)  
  End-to-end CAD → sliced → motion-planned → printed metal parts with in-process sensing. Uses Robot Raconteur middleware (vendor-agnostic).  
  https://arxiv.org/abs/2408.04677

## Phase 1 / Hardware Platforms (Desktop Arms for Multi-Arm Cells)

- **RR1 (Real Robot One)** — Explicitly designed for multi-robot desktop Industry 4.0  
  6+1 DOF, mostly 3D-printed, closed-loop with encoders, custom planetary gearboxes. ROS-based control + multi-robot simulation available.  
  https://github.com/surynek/RR1  
  Hackaday: https://hackaday.io/project/196907-rr1-real-robot-one-revision-2

- **PAROL6** — High-performance 6-axis desktop arm  
  ~0.1 mm repeatability, good payload, full ROS 2 + MoveIt integration, excellent documentation and BOM.  
  https://github.com/Source-Robotics/PAROL6-Desktop-robot-arm  
  ROS2/MoveIt: https://github.com/PCrnjak/PAROL6-ROS2-MOVEIT  
  Docs: https://docs.source-robotics.com/PAROL-docs/1.1/

- **SO-ARM100 / SO-ARM101** (LeRobot ecosystem)  
  Extremely low cost (~$200–240 kit), 6 DOF, strong ROS 2 / MoveIt packages, popular for embodied AI and teleop. Easy to print multiple.  
  ROS2 package: https://github.com/JafarAbdi/ros2_so_arm  
  Another: https://github.com/Pavankv92/lerobot_ws

- **AlohaMini2** — Dual-arm mobile with lift, under $1k self-build, LeRobot-ready.  
  https://github.com/liyiteng/AlohaMini

- **BCN3D Moveo** — Classic educational fully 3D-printed arm.  
  https://github.com/BCN3D/BCN3D-Moveo

## Phase 4–5: Tool Swapping, Pick-and-Place, Soldering, Assembly

- **OpenPnP** — Mature open-source SMT pick-and-place software + large community hardware designs (LumenPnP, etc.). Multi-controller, multi-nozzle capable. Marlin multi-axis forks exist.  
  https://openpnp.org/  
  https://github.com/openpnp/openpnp  
  Multi-axis Marlin for OpenPnP: https://github.com/paloky/Marlin_9axis_OpenPnP

- **PCBSolderRobot** — Vision-guided autonomous soldering with AI joint quality classifier.  
  (McMaster capstone; search GitHub for PCBSolderRobot)

- **CAXTON** — Multi-head neural net for real-time 3D printing error detection and correction (flow, speed, Z-offset, temperature). Fleet learning.  
  Nature Communications 2022. Code: https://github.com/cam-cambridge/caxton

## Phase 3: Support Arm for Overhangs / Support-Free Printing

Direct “one arm holds the underside while the other prints” is still relatively underexplored in literature, but related work on assistive robots for support-free multi-axis printing exists. The coordination frameworks above (MoveIt multi-arm, RMF, Reeb/NoodlePrint partitioning) are the practical starting points for implementing a holding arm that tracks the growing part.

## Cross-Cutting: Observability & Fault Tolerance

- NoodlePrint’s demonstrated robustness to inter-segment gaps is the strongest current evidence that seams can survive partial failures.
- CAXTON provides a concrete path for per-nozzle visual monitoring and closed-loop correction.
- RMF’s task bidding / reallocation model is a good template for “if this arm fails, reassign its remaining volume.”

## Recommended Starting Stack for Phase 2

1. Hardware: Two PAROL6 or two RR1 (or SO-ARM101 for lower cost / higher risk).
2. Middleware: ROS 2 + MoveIt 2 (multi-arm tutorial) + optional RMF for higher-level task allocation.
3. Slicing / partitioning: Start with Reeb decomposition concepts or NoodlePrint-style cellular interlocking.
4. Observability: Cameras + CAXTON-style monitoring from day one.

These materials give concrete code, papers, and hardware you can fork or cite while building the open collaborative manufacturing stack.

## Later Phases Reference: Modular Multi-Arm Self-Replication

- **Assembler 0** (jackvial/assembler0, MIT) — Low-cost modular three-arm cell from SO101 / Koch-style printable limbs, aimed at progressive partial self-replication.
  Arms: SO101 Gripper Arm (pick-and-place/assembly), SO101 Screwdriver Arm (fastening), SO101 3D Printer Arm (in development; to extrude its own structural parts).
  Ideas: partial material closure (re-print own plastic parts; external motors/electronics/power), leader/follower teleop + LeRobot imitation learning, MuJoCo sim, kinematics/fasteners/cable routes designed so parts can be unscrewed and re-printed by the cell.
  Relevance: open example of a print + assemble hobbyist cell; reference for later CoopFab phases (our focus is multi-arm printing + electronics assembly, not full self-replication).
  GitHub: https://github.com/jackvial/assembler0
  Overview / BOM / STLs: https://orobot.io/o/program/BROKER-2/assembler-0
  Hardware: https://github.com/jackvial/assembler0/tree/main/packages/assembler0-hardware

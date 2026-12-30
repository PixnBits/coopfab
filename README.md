# CoopFab

CoopFab is an open-source multi-arm cooperative 3D printing and hobbyist manufacturing cell: two or more robot arms share a work volume, keep out of each other's way, and print a single part with a strong seam at the boundary.

**Licenses:** program code is licensed under the Apache License 2.0 (`LICENSE`). Hardware designs under `hardware/` are licensed under the CERN Open Hardware Licence Version 2 - Strongly Reciprocal (`LICENSE-HARDWARE`).

The Phase 0 architecture, including the simulation-first plan and Build task 1 scope, is in [docs/phase0-architecture.md](docs/phase0-architecture.md).

## Simulation image

`docker/Dockerfile` installs ROS packages from the Jazzy snapshot `http://snapshots.ros.org/jazzy/2026-11-16/ubuntu` (suite `noble`, component `main`). The live ROS apt repository is not used. The snapshot is signed by its own key, fingerprint `4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA`, which expires 2027-06-01. Snapshots receive no security updates and are retained for at least six months. This image is for simulation. Re-evaluate the snapshot before any real-hardware use.

The image also carries a temporary patch to `rmw_fastrtps_shared_cpp` 8.4.5 (upstream commit `6bba0a746ba362ead10585bf4f4bbc49d62e0955`). A failed service-reply write is logged and dropped instead of aborting `ros2_control_node` or the Gazebo `gz_ros2_control` plugin. Details, upstream links, and how to remove the patch are in [docker/patches/README.md](docker/patches/README.md). Re-evaluate that patch before any real-hardware use.

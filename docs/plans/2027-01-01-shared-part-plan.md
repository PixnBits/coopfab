# Shared-part checks AD–AH

Decision source: `handoff-build-task-11.md`. Every "Decisions for Nick" item is the recommended default.

## Guardrails

- Image stays `coopfab-sim:bt10`. No `docker/` edits and no new packages.
- Checks A–AC and their budgets stay as they are, including check R at 0.0017 m.
- Shared-file edits are additive and default-preserving. `build_fleet_layout()` and `config/floor_map.pgm` stay.
- No blind sleeps and no retry-until-pass. Faults fire on observed events.
- Freeze new budgets before acceptance. Stop if a full A–AH run would pass about 1600 s.

## Units

### U1. Alignment and part geometry

`shared_align.py` and `shared_part.py`. SE(2) datum and pairwise readings, disagreement metric, seam cells for one executed layer, station-frame park window, checkpoint load/save, lock and dropout decisions. The alignment gate reads only the synthetic readings.

### U2. One Gazebo job

`shared_part_node.py` subclasses the fleet coordinator. `launch/headless_shared_part.launch.py` reuses the mobile URDF, Nav2, and Open-RMF. Defaults of the fleet node stay on the fleet launch. AD drives once. AE, AF, and AG are new jobs at the parked poses.

Dev-5 reached `shared ready` and then AD timed out. The shared fleet vicinity is 0.32 m, because the fleet default 0.50 m makes the 0.74 m side goals a permanent Open-RMF conflict. Dev-6 confirmed that negotiation then succeeds. The arm seed is the ros2_control position state-interface `initial_value`, which `gz_ros2_control` applies as a joint reset. The SDF axis `initial_position` tag is unimplemented, and spawning the converted SDF also left the bases unable to make progress.

### U3. Checks

`test/test_shared_part_unit.py` (AH) and `test/test_shared_part_gz.py` (AD–AG in one bring-up). Reports under `artifacts/shared_part/<check>/`.

## Frozen after dev-11

Budgets stay at the handoff values. Measured on the passing targeted run, not loosened:

- Alignment disagreement 0.000488 m, budget 0.0005 m.
- Seam gaps 0.000578 m and 0.000486 m, budget 0.001 m.
- Largest joint-to-nominal 0.000501 m, budget 0.002 m.
- Largest tracking peak 0.000834 m and RMS 0.000591 m, budgets 0.002 m and 0.001 m.
- Simultaneous extrusion 1.648 s, floor 0.5 s.
- AF stopped on the command tick. Nozzle travel under 0.1 mm.
- AG heartbeat loss 1.002 s after the last beat, checkpoint 0.032 s after both arms stopped.
- Targeted AD–AH wall 101.63 s. A full A–AH run should stay under 1600 s.

## Out of scope

Hardware, real localization, automatic resume, extra packages, suite split, merge.

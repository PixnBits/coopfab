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

## Follow-up after accept-1

Accept-1 failed AD with `seam_lock`: grants 2, releases 1, violations empty. base_b's nozzle was at part x 0.072 m when the retreat was declared done. The band is `|x| <= 0.130` m. The last retreat target is x 0.140 m. The trajectory result arrived short of that target, and the 1.5 s tip hold counted as segment completion. That timer is not a band exit.

Decisions:

- Release the seam lock only when the holder's measured part-x is outside the band. A checkpoint, a command, and a timer do not release it. `clear_lock_after_stop` records the holder and leaves the lock held.
- The next grant waits while the lock is held. The holder clears only on that measured exit.
- A retreat that is still inside after 20 s of sim time fails with `seam_lock_no_exit`. The arm is stopped. The lock is not released. An action that ends inside the band continues from the measured joints toward the same target until that bound.
- A dropout while the lock is held records the holder, does not release, and stops the survivor with no reassignment and no base motion.
- AH covers four orderings: checkpoint while the holder is in the band, the accept-1 short retreat before the next grant, the no-exit bound, and dropout while holding.
- `ALIGN_DISAGREEMENT_M` stays 0.0005 m. The nominal AD gap of about 0.000486 m is the injected base_b yaw of 0.001 rad evaluated at the seam points. That was not an edge test. Nominal AD/AF/AG yaw is 0.00025 rad, which is about 0.000197 m at the park poses, under half the budget. The old injection stays as a labelled unit case.
- Dev-13 proved both band exits and then failed `reason=seam` on the second joint, gap 0.001112 m. The last 0.05 s sample of `base_a-inner-0` sat at x −0.006770, 0.770 mm short of the joint, and the 0.5 mm dedupe dropped the tip-hold arrival that fell between that sample and the cell end. `SEAM_TOLERANCE_M` stays 0.001 m. The cell finish pose is the scored endpoint.

## Follow-up after accept-fix-1

accept-fix-1 failed before the seam lock. base_b's Nav2 stack became active. base_a's `lifecycle_manager` logged `Configuring planner_server`, the planner finished configuring, and the RMW logged `failed to send response to /base_a/planner_server/change_state (timeout): client will not receive response`. Nav2 then waits on that reply with no timeout, so the rest of base_a never activated. The same hang happened on the shared-part launch. The 180 s cap stays. Floor, fleet, and shared bring-up send each transition once and treat get_state as the result. A discarded reply is not a second request. A node that never reaches the state fails as `lifecycle_transition` inside the same 180 s cap.

## Out of scope

Hardware, real localization, automatic resume, extra packages, suite split, merge. A–AC budgets, including check R at 0.0017 m, stay unchanged.

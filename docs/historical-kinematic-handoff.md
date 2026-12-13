> Historical checkpoint, superseded by [HANDOFF](HANDOFF.md) on 2026-12-13.
> Preserve the recordings; these are not instructions to resume sensing work.

# Handoff — autonomous warehouse delivery with kinematic flight

## Current checkpoint

**2026-12-13. Paused for chat switching. The user will provide the next task.**
The active [plan](PLAN.md) is partway through stages 3–4. Eight-camera
directional flight passed the stop and post-expiry continuation trials.
The longer approach flew 2.30 m of 5 m. A shorter-step change is tested
offline only. The user requested Unity plugins and skills. Use the installed
`unity-pipeline` skill and project-targeted CLI for editor work. ROS-TCP
Connector handles mission traffic. Unity MCP tools were unavailable here.

The goal is repeatable autonomous delivery in `TwoWarehouseDelivery` from
ROS (34, 50, 3) m with the package resting in A. Use onboard RGB-D and YOLO,
actual gripper pickup, safe loaded travel, stable placement in B and withdrawal.
ROS decides and commands. Unity senses, executes, checks contacts and handles
the package. Keep scene geometry and diagnostic routes out of planning.
Preserve the existing demos, passive study and separate force-driven bench.
Force-driven integration comes later. Three consecutive successful starts
per finalist remain a proposal.

## Decisions to preserve

- Keep the aircraft level at the saved heading. Allow one axis per leg,
  ±X, ±Y or ±Z in ROS world coordinates, with Z up. Stop and confirm before
  turning or reversing. Enforce this on connectors and precise positioning
  as well as search edges. The saved pickup approach is +Y.
- Keep [rectangular boxes](verification.md#aircraft-cylinder-results) for
  the aircraft, open gripper and attached package. Map continuously.
  Require fresh free evidence for the swept stopping volume outside
  continuously validated current clearance. Subtract volumes before
  selecting voxels. A short move can enter a new portion of the same cell.
  Known obstacles anywhere in the sweep still block.
- The [validation rules](PLAN.md#how-clearance-becomes-valid) assume a
  static warehouse. Physical overlap checks alone cannot establish the
  margin. Track valid clearance separately from map evidence, advance it
  only on confirmed motion and invalidate it on uncertainty or load changes.

## Continuation point

Read [trial results](verification.md#directional-clearance-results),
[commands](operations.md#kinematic-surround-trials) and
[contracts](architecture.md#kinematic-surround-trial). The opt-in launch
and Unity rig now agree on v10. Keep v12 as historical evidence.
The first-stop profile captures two heads per frame, reduces rendering
effects on depth-only views and uses the spectator follow view. Pipeline
helped isolate the expensive yard overview. Do not relax freshness limits.

The last integrated trial, `axis11`, used `first_stop:=true observation_access:=true`,
`DRONE_FLIGHT_PROFILE=kinematic_first_stop`, `DRONE_OBSERVATION_ACCESS=1`
and `CourseDeliveryVerification.BeginBounded`. Leave the second-stop
extension off for this test. ROS STOP 588 was confirmed at Y 52.302418 m.
The stationary blocker (131,216,9) is genuinely in the next +Y sweep.
Its missing observation is unexplained. The map cannot treat it as free.

The continuation point, if requested, is a fresh access trial with the
current code. In `ROS1/package/python/drone_sorting/mapping/kinematic_clearance.py`,
`FirstStopClearance.screen` uses confirmed Unity feedback.
`DirectionalClearance.access_step` now shortens a blocked unknown prefix.
Replay permits about 8.91 cm more. Check whether fresh rays then open the
corridor or whether another hold occurs. Use a new snapshot directory and
retain the physical trace. Compare first blocked cells and applied motion.
No camera addition or hard-coded detour was agreed.

## Evidence and verification

The earlier rear-cell issue was reproduced and resolved for the tested
line. Three first stops and a second leg after seven seconds succeeded.
These runs preceded the final braking calculation. The live access profile
still accepts a single straight mission target. The optional axial planner
and its connector tests are separate. No live detour, precise positioning,
pickup, loaded motion, placement or withdrawal is verified. Six individual
grasp estimates were ready in transit. No stable observation-point grasp
was demonstrated.

[Verification](verification.md#directional-clearance-results) records
checks and their limits. After the flight, the queue saturation handler
got its missing `InsufficientTrajectoryTime` import and a regression test.
The mapper now shortens steps and stops writing grids when all camera
observations are older than 0.5 seconds. Pyright passed,
as did 84 affected Noetic tests. The recorder guard was type-checked only.
Unity Pipeline compiled and ran the access trial. The editor had exited
before the last console query. The earlier console check showed zero errors.

## Workspace

Branch `experiment/front-side-sensors`, HEAD
`e5df72f13aff64994e8fe34e2c256fa9a74f18b6`. Substantial local changes,
including untracked ROS launch/config files, tests, Unity scripts and
`.meta` files, are required. Preserve them. No commit or push was requested.
Trial ROS, Unity and detector sessions have ended. Recheck the
environment before a new run.

Keep ignored evidence under `ROS1/build/warehouse-mission/`, especially
`axis1/` through `axis11/`, `kinematic-*`, `first-stop/`, `stop2/`, `stop3/`, `stop4/`, `hitbox-small/`,
`hitbox-repeat/` and the cylinder reports. Earlier sensor work is in the
[archived handoff](historical-sensor-handoff.md).

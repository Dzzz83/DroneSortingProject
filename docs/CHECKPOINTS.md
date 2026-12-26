> Archived checkpoint criteria from the 2026-12-19 12-checkpoint plan
> (**0 of 12 checkpoints accepted**; implementation completed on `feat/milestone2`
> through `215e0e5`). See [verification](verification.md#checkpoints-10-to-12-dashboard-integration)
> for recorded outcomes and [PLAN](PLAN.md) for current work.

# Retained acceptance criteria and scope

## Scope and shared boundaries

- **Course and coordinates:** Use `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`,
  fixture-attached load, and ROS `(X, Y, Z) = Unity (X, Z, Y)` metres (Z up).
  Horizontal travel turns freely while keeping the loaded box world-aligned;
  vertical movement remains separate.
- **Sensing isolation:** Unity publishes the same local collider occupancy for
  all planners. Planners never receive dashboard maps, evaluator ground truth,
  full-scene routes, or training reward fields at runtime.
- **Authority split:** ROS owns route proposals, loaded clearance approval, and
  the sole movement publisher (`control/motion_controller.py`); Unity owns
  physical execution, collision observations, and package acknowledgements.
- **Speed and exclusions:** Compare planners at constant speed (`0.6 m/s` shared
  baseline; higher targets up to `2.0 m/s` only where validated). Hold on queue
  drain and resume when safe without slowing down for planner compute time.
  Round 6 PPO trained at `0.3–0.6 m/s`; higher speeds are experimental unless
  separately verified. Autonomous pickup/place, force-based flight, cloud
  storage, and simulation playback remain outside this workflow; preserve the
  retained camera, gripper, and package interfaces.

## Physical, motion, and planner acceptance

- **Physical pass:** Requires same-run fixture attachment throughout travel, zero
  obstacle contact, zero unauthorized multi-axis or corner-interpolated motion,
  confirmed STOP between horizontal and vertical legs, goal arrival within
  `5 cm`, and confirmed stationary dwell with an empty queue. A ROS status
  message, synthetic acknowledgement, or dashboard trail alone never establishes
  a physical pass.
- **Clearance and safety:** Authorize the complete loaded swept envelope from
  confirmed physical feedback through all queued segments using fresh local
  evidence. Reject unknown space, stale evidence, and corner clipping; retain
  session/reset identity, command expiry, STOP handshakes, and starvation holds.
- **Planners:** A* and D* Lite share eight horizontal neighbours, octile distance
  (`1`, `√2`), full swept-volume edge/shortcut validation without lengthening
  raw routes, and revalidation from confirmed pose after stops or rounding.
  Heuristic mode stays rule-based without graph search or fallback and fails
  safely upon bounded recovery exhaustion.

## Measurement, benchmark, and dashboard criteria

- **Run records ([version 1](operations.md#run-record-version-1)):** Separate
  attempts, accepted arrivals, failures, timeouts, and incomplete runs; record
  contacts, detachment, goal error, and failure reasons. Measure flight time in
  Unity simulation seconds from first loaded movement to confirmed stationary
  empty-queue STOP, monotonic planner durations without double counting,
  mutually exclusive wait causes, path efficiency, and explicit null clearance
  when scalar obstacle separation is unavailable.
- **Benchmarks ([repeatable runner](operations.md#repeatable-benchmarks)):**
  Use a fresh ROS graph and Unity Play session per attempt with frozen course,
  load, goal, settings, and hardware. Rotate planner order across repetitions,
  separate `0.6 m/s` baselines from higher targets, and never pool CPU timings
  across machines.
- **Dashboard and local history:** Live Monitor (`http://localhost:10002`) has
  zero movement authority and works without PostgreSQL. Separate live
  connection state from the last completed summary, dim/clear stale live values,
  and never imply delivery from loaded arrival. Optional PostgreSQL recording
  uses asynchronous bounded buffering so DB outages never block ROS. Selective
  UUID JSON exchange rejects malformed versions and flags conflicting
  same-UUID records without overwriting either copy. Live Diagnostics remain
  opt-in, read-only, and rate-limited.

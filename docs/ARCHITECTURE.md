# Project architecture

ROS and Unity cooperate to navigate a loaded drone through a warehouse. Unity
provides local collider observations, physical execution and package state; ROS
owns mapping, route proposals and movement authorization. The supported loaded
navigation scene is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.

This is the orientation map. Read only the source and reference sections needed
for the task. Current work belongs in [HANDOFF](HANDOFF.md) and [PLAN](PLAN.md). The separate recovery
work remains in [PLAN_A](PLAN_A.md).

## Entry points and ownership

ROS modules below are relative to `ROS1/package/python/drone_sorting/`.
Unity runtime scripts are under `Unity/Assets/Scripts/`.

| Area | Ownership and starting points |
| --- | --- |
| Launch and transport | `setup.sh` / `setup.ps1` prepare the shared `compose.yaml` runtime using `ROS1/docker/Dockerfile` and `ROS1/requirements/runtime.txt`. Native Linux retains `ROS1/scripts/run_warehouse.sh`. Both launch `ROS1/package/launch/warehouse.launch`; `ROS1/package/nodes/unity_endpoint.py` connects ROS and host Unity. |
| Local sensing and mapping | Unity `Sensors/LocalOccupancyPublisher.cs` and `LocalVoxelCapture.cs` capture occupancy and instantaneous obstacle velocity. ROS `mapping/occupancy.py` validates input and retains map evidence; `mapping/occupancy_projection.py` supplies shared policy channels. |
| Route proposals | `mapping/local_planner.py`, `dstar_lite.py`, `heuristic_planner.py`, `ppo_planner.py`, `ppo_traffic.py` (default PPO), `transformer.py` (imitation learning) and `ppo_move_wait.py` implement planner modes. `control/planning_worker.py` owns planner state and bounded background requests; it cannot publish movement. |
| Movement authority | `control/motion_controller.py` alone publishes approved trajectories. `trajectory_execution.py`, `approved_trajectory.py` and `path_approval.py` manage execution state and approval checks. |
| Physical execution | Unity `ROS/DroneCommandSubscriber.cs` executes approved pieces; `DroneStatePublisher.cs` and `Warehouse/WarehouseCourse.cs` provide feedback and independent course observations. |
| Package handling | Unity `Packages/PackageHandling.cs`, `DeliveryPackage.cs` and `ROS/PackageActionBridge.cs` own attachment/release acknowledgements. ROS `perception/` and `mission/` support visual pickup work; loaded navigation does not establish a complete pickup mission. |
| PPO training and evaluation | `Unity/Assets/PPO/` owns training arenas, observations and rewards. `Training/ppo_avoidance/` owns trainer launch, curriculum gates, evaluation and export. `diagnostics/trace_ppo.py` records learning traces; `diagnostics/control.py` prepares isolated controls. Training and warehouse inference are distinct workflows. |
| Optional observers and analysis | ROS `dashboard/`, `ROS1/package/web/dashboard/` and `ROS1/tools/dashboard_history.py` provide live and saved views; `control/motion_controller.py` optionally publishes display-only `/drone/ppo/visual` steering-distribution telemetry when `ppo_visual:=true` (observed by `dashboard/` and rendered on live `/ppo`; not rendered in Unity). `ROS1/tools/run_speed_trial.py`, `run_benchmark.py` and `verify_warehouse.py` support trials and independent outcome checks. |

## Data flow and essential contracts

Unity occupancy → ROS validated map → selected planner → loaded clearance →
sole motion controller → expiring trajectory → Unity execution and feedback.

- ROS coordinates are `(Unity X, Unity Z, Unity Y)` metres; ROS Z is up.
- Map memory supports search; only fresh local evidence authorizes immediate
  movement through the full loaded envelope. Velocity samples are not predictions.
- Planner proposals have no movement authority. Preserve session/reset identity,
  ordering, freshness, expiry, queue limits and the matching STOP acknowledgement.
  Restart from confirmed physical feedback, not a cached intended position.
- Unity independently checks actual movement and package/contact state. Fixture
  attachment and a ROS completion message do not prove autonomous pickup or delivery.
- Dashboard geometry and `/drone/ppo/visual` telemetry are presentation-only and must not enter navigation, collision geometry, or movement authority.
- PPO contracts and models must match. Training-only route fields, seeds and
  future traffic must not enter live policy inputs.

## Contract implementation references

- Occupancy: `mapping/occupancy.py`, `occupancy_projection.py`, Unity
  `Sensors/LocalOccupancyPublisher.cs`, `LocalVoxelCapture.cs`, `VoxelVisibility.cs` and
  `LocalGridProjection.cs`. Validate identity, acquisition age, dimensions and
  ordering before replacing evidence. Invalid input revokes authorization.
  Capture follows scripted mover updates; velocity is instantaneous world m/s.
  Version 2 keeps the existing X/Y/Z order (Z fastest). States are unknown
  (0), free (1) and occupied (2). Only occupied voxels can reference motion.
  Visibility follows grid planes to cell centres, blocking corner grazes.
  Hidden cells carry zero velocity index. Unity rebuilds the sample table
  from visible cells. Both projections restrict unknown loaded footprints
  and invalidate unknown vertical columns.
  All planners receive the same current grid. PPO and Transformer skip dense
  search memory. A* and D* Lite search remembered cells. The heuristic uses
  the current grid even though the controller retains its map. Search memory
  merges observed cells only and expires unseen movers by observation time.
  A moving cell stays transient through a visible pause until free or expired.
  [Shared visibility](../README.md#shared-visibility) describes configuration.
  Load, geometry or reset changes invalidate retained knowledge and queued motion.
- Loaded movement: `control/motion_controller.py`, `trajectory_execution.py`
  and Unity `ROS/DroneCommandSubscriber.cs`. Full swept-volume clearance includes
  queued bends and the load's exposed-face margin. Unknown space blocks travel.
  `control/movement_safety.py` selects normal speed and predicts threats to
  queued motion and waits from current voxel velocities. Unity advertises
  `shared_motion_v1` for variable speed and a separate emergency 3D chain.
  Normal steering stays horizontal. Preserve expiry, per-piece timing,
  bounded lead and matching empty-queue STOP before restarting from measured
  pose or switching chain type. Dynamic refills reserve time for recent
  feedback gaps within the existing 200 ms lifetime. A matching STOP may
  replace the current status but cannot clear the first rejection or count.
- Benchmark evidence follows the Unity session and reset. The Editor
  [recorder](../Unity/Assets/Editor/WarehouseVerification.cs) saves individual
  rejection events. The [analyzer](../ROS1/tools/analyze_speed_trial.py)
  checks them against cumulative physical feedback. Only a trial reset clears
  executor history. See [benchmark checks](../README.md#benchmark-checks).
- Package/camera: `Packages/PackageHandling.cs`, `DeliveryPackage.cs`,
  `ROS/PackageActionBridge.cs` and ROS `perception/`. RGB, optical-axis metric
  depth, calibration and capture pose must match; invalid depth remains NaN.
  Only physical attachment/release produces `PICKUP_DONE` / `DROP_DONE`.
- Round 7 (`traffic_v1`) pairs `mapping/ppo_traffic.py` and `ppo_policy.py`
  with Unity's `TrafficSensing.cs` and `TrafficAvoidanceAgent.cs`. The
  `ppo_traffic.onnx` model consumes 61 values and selects a steering turn.
  Traffic predictions use observed obstacle velocities. Round 7 has no
  explicit Wait action.
- `algorithm:=transformer` selects `mapping/transformer.py` with its own
  `~transformer` settings. The `transformer_model` prefix resolves to
  `ppo_history_step.onnx` and `ppo_history_head.onnx`. It shares the
  Move/Wait timing and clearance code and uses its own 64-step observation
  history. The offline recorder in `Training/ppo_avoidance/student.py`
  extends the same planner. Only PPO publishes direction telemetry.
- Shared Move/Wait policies use `mapping/ppo_pilot_policy.py`, `ppo_move_wait.py`
  and `ppo_recovery.py`, paired with `Unity/Assets/PPO/`. Shared grids use five
  float32 CHW channels (occupancy, loaded restriction, ROS X/Y velocity, validity),
  spatial axes Y then X. v1 has 28 vector values; v2 has 32, with the same
  5×48×48 grid. Unity clockwise steering has the opposite sign to ROS heading.
  Wait uses the existing STOP handshake; history survives ordinary waits and
  same-trip restart, and clears on reset/destination change. Frozen v2 formulas
  and training review gates remain in [PLAN_A](PLAN_A.md#frozen-v2-reference).
- Observation: `dashboard/observer.py`, `metrics.py`, `server.py` and web assets
  own identity-scoped display state. `/drone/ppo/visual` is optional String JSON;
  `reason == "ppo_wait"` identifies intentional Wait. Five left-to-right sector
  probabilities aggregate into LEFT (0+1), STRAIGHT (2), RIGHT (3+4).
  Active display data expires after 0.5 seconds by monotonic receipt time.
  Policy probabilities do not describe measured execution odds.

## Task references

The native dashboard binds to loopback. Compose explicitly sets
`DRONE_DASHBOARD_HOST=0.0.0.0` inside the container and publishes endpoint
10000 and dashboard 10002 only on host loopback. `ROS1/docker/check_runtime.sh`
validates dependencies, the PPO model and configuration without starting a mission.

- [README](../README.md): setup and interactive flight commands.
- [PLAN](PLAN.md): movement reliability verification; [PLAN_A](PLAN_A.md): recovery work and gates.
- `ROS1/tests/`, `Unity/Assets/Editor/` and `Training/ppo_avoidance/`: protocol,
  mapping, planner, physical verification and training checks.
- [Published i9 evidence](../artifacts/ppo/i9-control-0-20261223/README.md):
  completed diagnostic control records. These are separate from live flight proof.

Edit source packages, not generated workspace copies. Build outputs and local
experiment evidence live under ignored `ROS1/build/` and Unity `Library`/`Temp`.

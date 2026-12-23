# Project context

Start with [HANDOFF](HANDOFF.md) and [PLAN](PLAN.md). The supported scene
is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`. The drone starts with a
fixture-attached package and navigates the extended staggered yard with two
approach-triggered forklifts from A to B.
The dashboard is optional. See [operations](operations.md) for launch commands.
The extended yard from `064ef12` adds a second forklift and moves the ROS goal to
`(34,143.5,2.8)`. The [Round 6 demo repair](round6-highspeed-diagnosis.md) passed
three fresh 1.2 m/s trials; 1.6 and 2.0 m/s failed on moving-forklift contact.
Published on `feat/milestone2`: scene `064ef12`, curriculum/reward experiment
`5fffe71`, refill/reporting repair `aa831fe`. Use 1.2 m/s for demo rehearsal;
it is a tested configuration, not a proven safety threshold.

The [PPO tracker](PLAN.md#ppo-checkpoint-tracker) has **4 of 6 verified**.
The [revised reward run](verification.md#cp5-reward-results) stopped at
500,067 with Stage 1 retained and Stage 2 below target. The original run
remains paused at 500,085. Preserve both. Start with the [handoff](HANDOFF.md)
and [diagnosis](DEBUG.md) for the [Checkpoint 5 preflight](PLAN.md#preflight).
The opt-in 32-value contract, loop penalty and two review stops are implemented.
[Preflight checks](verification.md#cp5-recovery-preflight), including configured
Noetic verification, passed. The new `-02` run stopped at 400,069 for review: Stage 1 retained 100/100
on both seeds; Stage 2 scored 95/93 and failed. The [replay study](DEBUG.md#closed-loop-follow-up)
isolated slow steering and persistent circling. The [offline investigation](PLAN.md#training-cause-investigation) is complete.
Start the next recovery experiment with the [handoff](HANDOFF.md) and
[preflight](PLAN.md#preflight). No Stage 3 is authorized. The minimal i9 benchmark completed (user-reported 53.5% gain for two arenas).
The one-arena i9 diagnostic control completed at 400,030: Stage 1 retained
100/100 on both seeds; Stage 2 scored 95/93 and remains below gate. See
[results](verification.md#i9-control-results) and the
[i9 import/launch guide](i9-recovery-control.md). Review is required before
any further treatment; no Stage 3 or deployment occurred.

Round 6 remains deployed. Version 2 shares instantaneous collider velocity and
full 3D occupancy; 36 tensor fixtures, a real-grid GPU pilot and all four final
loaded trials passed. The 16 m attempts include two starvation failures and
remain recorded. Start with the [handoff](HANDOFF.md) for source/evidence state
and the unresolved Unity allocation warning. The original pilot retains its
AABB/signed fixture unless real shared sensing is enabled.
The numbered checkpoints below describe the earlier navigation sequence.

The starvation repair is complete and pushed as [`03e0049`](https://github.com/Dzzz83/DroneSortingProject/commit/03e0049dfc9c80161a169287f28c7c10e5ab664e).
One worker owns planning; feedback wakes the movement owner without changing safety
budgets. All seven final-source loaded trials passed. See
[repair verification](verification.md#command-starvation-repair) for evidence and
limits, and [handoff](HANDOFF.md) for the workspace state.

[Checkpoint 1](verification.md#checkpoint-1-local-baselines) added PPO as a
fourth startup mode. All four passed loaded baseline trials at 0.4 m/s.
[Checkpoint 2](CHECKPOINTS.md#2-share-constant-speed-movement-and-loaded-clearance)
shares constant-speed steering across all modes. [Checkpoint 3](CHECKPOINTS.md#3-upgrade-a-and-d-lite)
adds diagonal search and level shortcuts to A* and D* Lite. PPO also steers
diagonally. [Checkpoint 4](CHECKPOINTS.md#4-upgrade-rule-based-avoidance) adds
goal-relative steering to the heuristic. See [grid verification](verification.md#checkpoint-3-grid-planners).
[Checkpoint 5](verification.md#checkpoint-5-ppo-and-speed-limits) checks
PPO timing and the common speed settings. See [trial commands](operations.md#automated-speed-trials).

[Run records](operations.md#run-record-version-1), [PostgreSQL history](operations.md#local-experiment-history)
and [benchmark reports](operations.md#repeatable-benchmarks) are available
through host tools. The [live dashboard](operations.md#live-analysis-and-diagnostics)
runs independently of the [offline dashboard](operations.md#offline-dashboard).
See [integration evidence](verification.md#checkpoints-10-to-12-dashboard-integration)
for the five earlier loaded trials and [handoff](HANDOFF.md) for the starvation
repair and remaining timing uncertainty. The local evidence directories below are ignored by Git.

| Review task | Local evidence |
| --- | --- |
| Compare the dashboard with the frozen pilot | `ROS1/build/benchmark-check/pilot/report.json`, `attempts.csv` and `summary.csv` |
| Inspect live and saved views | `ROS1/build/integration-check/*.png` and the per-planner trial folders |
| Try a version 1 import | `ROS1/build/history-check/export/` |

See [verification](verification.md) for course revisions and earlier results,
[planning comparison](planning-comparison.md) for timing limits and
[cleanup history](CLEANUP_PLAN.md) for retired sensing and force-flight workflows.

## Entry points and ownership

| Responsibility | Source |
| --- | --- |
| Launch/build | `ROS1/scripts/run_warehouse.sh`, `scripts/internal/build_workspace.sh`, `package/launch/warehouse.launch` |
| TCP endpoint | `ROS1/package/nodes/unity_endpoint.py`, `python/drone_sorting/interfaces/endpoint.py` |
| Occupancy decode/memory | `ROS1/package/python/drone_sorting/mapping/occupancy.py` |
| Clearance/search/goals | `mapping/clearance.py`, `local_planner.py`, `local_goals.py` |
| Incremental grid route search | `mapping/dstar_lite.py`; shared neighbors, octile costs, connectors and shortcuts in `mapping/grid_geometry.py`, same local-goal wrapper as A* |
| Occupancy heuristic | `mapping/heuristic_planner.py`; goal bearing and latched bypass decisions without graph search |
| Experimental PPO | `mapping/ppo_planner.py` owns trip/navigation state; `mapping/ppo_policy.py` owns Round 6 sensing, encoding and ONNX inference. Model: `ROS1/package/models/ppo_avoidance.onnx`, [setup](../README.md#setup-and-commands) |
| PPO training and evaluation | `Unity/Assets/PPO/`: `AvoidanceArena` owns episode setup, `AvoidanceLayout` generates obstacles, `AvoidanceRouteField` supplies training reward distance. Evaluation in `Training/ppo_avoidance/`; optional Windows ROS container in `ROS1/docker/` |
| Shared Move/Wait candidate | `mapping/ppo_move_wait.py`; explicit `ppo_contract:=shared_move_wait_v1|shared_move_wait_v2` + matching 28/32-input model. Worker proposes `ppo_wait`; controller owns STOP/acknowledged restart. Default stays Round 6. |
| Seeded traffic, episode rewards and controls | Unity `DynamicAvoidanceScenario`, `PilotObstacleMotion`, `MoveWaitEpisode`, `LoadedTrainingContact`; Editor `DynamicScenarioVerification`, `MoveWaitWarehouseVerification`; `Training/ppo_avoidance/check_scenarios.py`, `ROS1/tools/run_move_wait_trial.py`, `verify_move_wait.py`, `ROS1/tests/test_ppo_move_wait.py`. [Commands](operations.md#dynamic-training-and-live-movewait). |
| Recovery preflight | `mapping/ppo_recovery.py`, Unity `RecoveryMemory`, Editor `RecoveryVerification`; `Training/ppo_avoidance/check_recovery.py` compares measured-history fixtures and loop controls; `preflight_model.py` creates step-zero export fixtures without learning. [Results](verification.md#cp5-recovery-preflight). |
| Curriculum training and gates | `Training/ppo_avoidance/run_curriculum.py`, `curriculum.py`, `evaluate_curriculum.py`, `memory_pressure.py`, `ppo_curriculum.yaml`; Unity `CurriculumScenario`, Editor `CurriculumVerification`; gate tests `ROS1/tests/test_ppo_curriculum.py`, runner/monitor tests `Training/ppo_avoidance/test_curriculum_runner.py`, `test_memory_pressure.py`. [Commands and records](operations.md#curriculum-training). |
| Independent CPU machine benchmark | `Training/ppo_avoidance/benchmark/run_cpu.py`; minimal v2 one/two-arena comparison: `run_arena_scaling.py`. [Setup, commands and interpretation](cpu-benchmark.md). Fresh CPU training, resume and short seeded evaluations; never joins the active experiment. |
| PPO learning traces | `Training/ppo_avoidance/diagnostics/stage.py` builds a fresh one-arena v2 copy with `DecisionTrace.cs` and `trace_ppo.py`; `control.py` imports the verified parent into a fresh CPU control or isolated critic variant, `transfer.py` verifies portable evidence. [i9 workflow](i9-recovery-control.md). [Preparation and trace format](operations.md#ppo-learning-traces). |
| PPO encoder/trainer pilot | `Training/ppo_avoidance/headless.py`, `ppo_pilot.yaml`, `ppo_shared_sensing.yaml`, `probe.py`, `verify_export.py`, `verify_cpu.py`, `stress_fixtures.py`; Unity `DronePolicyPilotAgent`, `PilotGridSensorComponent`, Editor `PilotParity`; ROS `mapping/ppo_pilot_policy.py`. [Commands and provisional contract](operations.md#experimental-ppo-training-pilot). Never selected by warehouse launch. |
| Sole command owner | `control/motion_controller.py`; entry `ROS1/package/nodes/motion_controller.py`. Feedback wakes bounded refill; periodic deadlines/status remain 50 Hz. |
| Route proposal worker | `control/planning_worker.py`; owns mutable planner state and immutable map snapshots, with no command authority. See [architecture](architecture.md#planning-and-movement). |
| Legacy ramps | `control/speed_profile.py` and Unity profile decoding, unused by warehouse.launch |
| Trajectory protocol | `control/approved_trajectory.py`, `trajectory_execution.py`, `path_approval.py`, `axial_motion.py` |
| Unity occupancy/fixture | `Unity/Assets/Scripts/Sensors/LocalOccupancyPublisher.cs`; shared `LocalVoxelCapture.cs` and `LocalGridProjection.cs`, ROS `mapping/occupancy_projection.py` |
| Scene obstacle motion | `Unity/Assets/Scripts/Warehouse/WaypointObstacleMover.cs`; implements the `IObstacleVelocity` contract in `LocalVoxelCapture.cs` |
| Saved warehouse traffic | `Unity/Assets/Scripts/Warehouse/DynamicForklift.cs` on the forklift collider; setup in `Unity/Assets/Editor/DynamicForkliftSetup.cs`, focused controls in `DynamicForkliftVerification.cs`. [Behavior and setup](operations.md#warehouse-forklift). |
| Shared sensing checks | `Unity/Assets/Editor/SharedSensingVerification.cs`, `Training/ppo_avoidance/verify_shared_sensing.py`, `ROS1/tests/test_occupancy_projection.py`, `ROS1/tools/analyze_sensing_trial.py` |
| Unity startup/geometry | `Warehouse/WarehouseSetup.cs`, `VehicleGeometry.cs` |
| Execution/feedback | `ROS/DroneCommandSubscriber.cs`, `DroneStatePublisher.cs`, `DroneTelemetryPublisher.cs`, `Warehouse/WarehouseCourse.cs` |
| Package RGB-D | `Sensors/DroneRgbCamera.cs`, `RgbDepthCapture.cs`, `RenderedCaptureScheduler.cs`, `ROS/DroneCameraPublisher.cs`, `DroneCameraMessages.cs` |
| Actual package operations | `Packages/PackageHandling.cs`, `DeliveryPackage.cs`, `GripperController.cs`, `ROS/PackageActionBridge.cs` |
| Later visual pickup | ROS `perception/`, `mission/`, `ROS1/tools/detector.py`; retained, not started in loaded navigation |
| [Live Monitor](operations.md#manual-dashboard-comparison) at `/` and `/live` | `ROS1/package/nodes/dashboard.py` starts the ROS observer. `dashboard/server.py` serves HTTP and WebSockets. `observer.py`, `metrics.py` and `telemetry.py` collect and validate data. |
| Run Analysis and live inspection | `ROS1/package/web/dashboard/analysis.js`, `diagnostics.js`. Optional `control/diagnostics.py` publishes bounded slices to the observer. See [architecture](architecture.md#planning-and-movement). |
| Offline History and Comparison | `ROS1/tools/dashboard_history.py` serves the shared UI, selected exchange files and benchmark aggregation. See `ROS1/package/web/dashboard/history.js`, `comparison.js` and `ROS1/history/test_dashboard_history.py`. |
| Dashboard UI and display map | `ROS1/package/web/dashboard/`, Unity `Assets/Editor/CourseMapExporter.cs`. See [product context](PRODUCT.md) and [design guide](DESIGN.md). |
| Dashboard checks | `ROS1/tests/test_dashboard_{metrics,observer,server}.py` and `ROS1/tests/test_dashboard_{render,analysis}.mjs`. See [commands](verification.md#checkpoints-10-to-12-dashboard-integration). |
| Speed acceptance tooling | `ROS1/tools/run_speed_trial.py`, `observe_speed_trial.py`, `analyze_speed_trial.py` |
| [Repeatable benchmarks](operations.md#repeatable-benchmarks) | `ROS1/tools/run_benchmark.py` freezes inputs and launches trials. `analyze_benchmark.py` summarizes one experiment. Synthetic tests in `ROS1/tests/test_benchmark.py`. |
| Run record | `ROS1/tools/analyze_run.py` reduces closed observer and verifier traces to [version 1 metrics](operations.md#run-record-version-1) |
| Local history | `ROS1/tools/history_queue.py` queues closed trials, `history.py` writes PostgreSQL and manages retention, `history_format.py` validates exchange. Compose, migrations and tests in `ROS1/history/`. See [commands](operations.md#local-experiment-history). |
| Planning-time summary | `ROS1/tools/analyze_planning_trial.py`; checks per-call ROS logs against cumulative controller totals |
| Independent physical recorder | `Unity/Assets/Editor/WarehouseVerification.cs`, `ROS1/tools/verify_warehouse.py` |

ROS module paths above use `ROS1/package/python/drone_sorting/`. Unity abbreviated
paths use `Unity/Assets/Scripts/`. Scene: `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.

## Data flow and essential contracts

- ROS owns mapping, planning, mission requests and the sole movement publisher.
  Unity owns ideal local collider observations, physical execution and packages.
- ROS `(X,Y,Z) = Unity (X,Z,Y)` metres; ROS Z is up. Vehicle orientation stays
  fixed. All modes share level constant-speed steering, including reversals.
  Vertical movement, queue starvation and invalidation require confirmed STOP
  and restart from feedback. Unity advertises `constant_chain_v1`.
- Ideal grid: default 48 × 48 × 24 at .25 m, snapped world origin, requested 10 Hz.
  Version 2 adds instantaneous ROS world velocity; 64/32-cell horizontal ranges
  remain selectable for comparison; 64 failed the timing gate.
  Explicit occupancy includes behind walls. Memory aids search; only fresh local
  free evidence authorizes the entire loaded stopping sweep. See [architecture](architecture.md).
- Preserve session/reset/order/expiry/STOP handshakes, physical collision checking,
  rectangular loaded geometry and movement margin. Camera availability does not
  gate obstacle navigation. Retired ray reserves/clearance exemptions are absent.
- Real package acknowledgements and same-run attachment/delivery observations are
  distinct from ROS decisions. Fixture attachment is not autonomous pickup.
- Dashboard geometry remains presentation-only. No static full-scene route or
  diagnostic waypoint enters the planner.

## Checks and environment

Use sourced Noetic and its `/usr/bin/python3` with NumPy for buffered tests.
`ROS1/tests/test_occupancy.py` and `test_occupancy_controller.py` cover the new input
and command boundary; retained clearance/planner/trajectory/mission/camera tests
protect reusable behavior. `test_planning_worker.py` covers bounded requests,
errors and shutdown; controller fixtures cover blocked planning, fresh refill
and late results. See [repair verification](verification.md#command-starvation-repair).
Required Python typecheck is
`bash ROS1/scripts/run_typecheck.sh`. Compile C# in Unity 6000.6.0f1 and validate
scene references. Physical acceptance requires ROS/Unity together.

Generated output belongs under ignored `ROS1/build/` and Unity Library/Temp.
Never edit generated workspace sources instead of the source package. See
[operations](operations.md) and [setup](setup-and-troubleshooting.md).

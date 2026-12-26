# Project architecture

ROS and Unity cooperate to navigate a loaded drone through a warehouse. Unity
provides local collider observations, physical execution and package state; ROS
owns mapping, route proposals and movement authorization. The supported loaded
navigation scene is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.

This is the orientation map. Read only the source and reference sections needed
for the task. Current work belongs in [HANDOFF](HANDOFF.md) and [PLAN](PLAN.md);
unresolved investigations belong in [DEBUG](DEBUG.md).

## Entry points and ownership

ROS modules below are relative to `ROS1/package/python/drone_sorting/`.
Unity runtime scripts are under `Unity/Assets/Scripts/`.

| Area | Ownership and starting points |
| --- | --- |
| Launch and transport | `ROS1/scripts/run_warehouse.sh`, `ROS1/package/launch/warehouse.launch`; `ROS1/package/nodes/unity_endpoint.py` connects ROS and Unity. |
| Local sensing and mapping | Unity `Sensors/LocalOccupancyPublisher.cs` and `LocalVoxelCapture.cs` capture occupancy and instantaneous obstacle velocity. ROS `mapping/occupancy.py` validates input and retains map evidence; `mapping/occupancy_projection.py` supplies shared policy channels. |
| Route proposals | `mapping/local_planner.py`, `dstar_lite.py`, `heuristic_planner.py`, `ppo_planner.py` and `ppo_move_wait.py` implement planner modes. `control/planning_worker.py` owns planner state and bounded background requests; it cannot publish movement. |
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

## Find task-specific detail

- [Data contracts](data-contracts.md): occupancy schema, movement/STOP protocol,
  sensor and policy conventions, planner state and curriculum ownership. Read
  the relevant section before changing a cross-component contract.
- [Operations](operations.md) and [setup](setup-and-troubleshooting.md): environments,
  launch procedures, traces and trial commands.
- `ROS1/tests/`: mapping, planning, controller and protocol tests.
  `Unity/Assets/Editor/`: Unity verification entry points.
  `Training/ppo_avoidance/`: training and runner checks.
- [Verification records](verification.md): measured outcomes and their limitations;
  source inspection alone does not establish runtime success.

Edit source packages, not generated workspace copies. Build outputs and local
experiment evidence live under ignored `ROS1/build/` and Unity `Library`/`Temp`.

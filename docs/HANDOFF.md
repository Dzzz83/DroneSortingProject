# Handoff — PPO 3D direction probability fan (`feat/arrows`)

## Task

Implement an opt-in (`ppo_visual:=true`, default `false`), presentation-only 3D
steering probability fan with crisp percentage labels on the drone in
`Unity/Assets/Scenes/TwoWarehouseDelivery.unity` for coupled ROS–Unity
`algorithm:=ppo` flights (`round6`, `traffic_v1`, and `shared_move_wait_v1/v2`).
See [the 3D fan plan](PLAN.md#ppo-3d-fan-plan) for full requirements,
[ARCHITECTURE](ARCHITECTURE.md) for component ownership, and
[data contracts](data-contracts.md) for ROS–Unity interfaces.

## Current state

- Created branch `feat/arrows` from `feat/milestone2` (`7e608e5`); `feat/milestone2`
  retains its untouched i9 learning-trace handoff.
- Added the agreed feature plan to [PLAN](PLAN.md#ppo-3d-fan-plan); no ROS or
  Unity code/scene edits have been made yet.
- Settled user design choices: `ppo_visual` launch arg (default `false`);
  display-only `/drone/ppo/visual` topic; 5 equal `4.8°` slices across
  `[-12°, +12°]` from the actor's unclipped Gaussian mean `μ` and `log_sigma`
  (clipped tails folded into edge slices, plus Move/Wait `Softmax` probabilities);
  floating collider-free 5-wedge mesh (`1.7–3.7 m` ahead of drone), `LineRenderer`
  needle at `chosen_turn_deg`, and `WorldToScreenPoint` + `OnGUI` `%` labels
  (hiding `< 2%`).

## Next action

Execute Steps 1–5 of [the 3D fan plan](PLAN.md#ppo-3d-fan-plan) on `feat/arrows`:

1. Add `ppo_visual` in `ROS1/package/launch/warehouse.launch` and
   `/drone/ppo/visual` constants in
   `ROS1/package/python/drone_sorting/interfaces/ros_topics.py` and
   `Unity/Assets/Scripts/ROS/DroneRosTopics.cs`.
2. Add optional distribution extraction (`μ`, `log_sigma`, Move/Wait `Softmax`)
   and 5-slice probability calculation in
   `ROS1/package/python/drone_sorting/mapping/` (`ppo_policy.py`,
   `ppo_pilot_policy.py`, `ppo_planner.py`, `ppo_traffic.py`, `ppo_move_wait.py`).
3. Pass visual payloads through `PlanningWorker` and publish
   `/drone/ppo/visual` from `MotionController` only when `ppo_visual` is true
   and `algorithm == 'ppo'`, gating `active` across vertical legs, holds, and
   resets.
4. Create `Unity/Assets/Scripts/Warehouse/PpoFanVisualizer.cs` (with `.meta`),
   wire it onto `Drone` in `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`, and
   run all [planned checks](PLAN.md#planned-verification) plus a coupled flight
   using [README](../README.md) and [operations](operations.md).

## Preserve

- Stay on `feat/arrows`; leave `feat/milestone2`, frozen ONNX models, and
  existing training runs untouched.
- Keep `/drone/ppo/visual` display-only: zero changes to movement authority,
  loaded sweeps, STOP/queue rules, or `/drone/navigation/diagnostics`.
- Use only existing ROS runtime packages (`onnxruntime`, `numpy`,
  `google.protobuf`, stdlib `math.erf`)—`onnx` and `scipy` are not installed in
  `ROS1/build/ppo-deps`.
- Keep the Unity visualizer free of `Collider` / `BoxCollider` components so
  `LocalVoxelCapture.cs` and `LocalOccupancyPublisher.cs` ignore it.

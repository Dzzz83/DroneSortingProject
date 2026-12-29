# Warehouse navigation

## Current state

The user will provide the next task. Stay on `feat/dynamic_speed`. The
[dynamic speed benchmark](PLAN.md) is complete. No rerun, PPO refactor
or training is assigned. The working tree has uncommitted documentation edits.

Use the tracked `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`. The user
wants the original obstacle set with the worker and two forklifts first,
then static cargo. Keep the Warehouse B entrance clear. The extra staggered
container rows were removed. The [original PPO entrance detour](DEBUG.md#ppo-entrance-miss)
remains unexplained.

Use the [README](../README.md) for setup and flight commands. The ROS
image includes the dashboard map. After a layout change, export both maps
with `Drone Delivery → Export Course Dashboard Map` in Unity and rebuild
the image. Keep manual Unity Play mode off during coupled benchmarks.
Two Unity sessions on the same ROS endpoint invalidate a trial.

## Preserve

The local benchmark and presentation files under
`ROS1/build/customer-dynamic-01/` are ignored by Git. The customer deck is
`report/output/09_WeeklyReport_29122026_Final.pptx`. The same folder holds
the five-slide and benchmark-only versions. Use the final deck for results.

Keep the local flight records, frozen models, experimental
`ROS1/build/yard-split-20261228/Unity` copy and detached
`two-warehouse-ros-fixes` worktree. Keep [Move/Wait v2](PLAN_A.md)
training stages 3–6 paused and holdouts sealed.

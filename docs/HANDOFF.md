# Handoff — exp/PPO

## Task

The goal is safe, efficient loaded flight around static
obstacles, forklifts and pedestrians in Unity’s `TwoWarehouseDelivery`.
Good performance in this warehouse is sufficient. Generalization to other
warehouses is optional.

## Current state

Stay on `exp/PPO` at `094cca4`. Preserve all uncommitted code and documentation.
[Shared sensing](PLAN.md#shared-sensing-with-occlusion) now defaults to
occluded grids. The bounded A* smoke test did not cover a full trip.
Noetic checks used Docker because Distrobox could not start. Rebuild
the runtime from current sources before running. Models are unchanged. Round 7 remains the default PPO at 1.6 m/s.
The experimental checkpoint is shared Move/Wait v2 at 400,030 steps.

Read [PLAN_A](PLAN_A.md) for the paused PPO review criteria. The [efficiency review](DEBUG.md#navigation-efficiency-review)
identifies sustained progress after blockage as the main weakness. The
drone often resumes movement quickly but circles before making progress.

The [frozen local-goal experiment](DEBUG.md#frozen-ppo-with-local-goals)
tested a diagnostic adapter in an isolated Unity arena. The 1 m handoff
rescued one timeout and lost one arrival on six selected trips. The 0.15 m
handoff was unreliable. Even reaching the right corner with clearance did
not ensure PPO followed the next leg. These static trials cannot rank
retrained approaches or establish live warehouse performance.

## Next action

Wait for the user before resuming discussion of a PPO-specific local goal selector
using visible targets. All algorithms share sensing, but can use different
navigation strategies.
If discussing a comparison, keep the same parent, budget and evaluation
starts. Separate the effect of target guidance from the opt-in critic
correction. The correction exists but was disabled in Experiment 0.

## Preserve

- No training, deployment or holdout evaluation is authorized. Stages 3–6
  remain paused. Do not resume preserved runs or repeat Experiment 0.
- Keep the [ROS–Unity contracts](ARCHITECTURE.md#data-flow-and-essential-contracts)
  and [run instructions](../README.md#run). The motion controller alone
  authorizes movement. The candidate still needs coupled warehouse validation.
- Preserve the original documentation stash `a945a7f`, frozen models, source
  snapshots and ignored evidence under `ROS1/build/`. [DEBUG](DEBUG.md)
  records paths and replay limits. Local probes depend on machine-specific
  paths and may be absent elsewhere.

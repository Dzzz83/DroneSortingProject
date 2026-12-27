# Dynamic speed comparison

## Task

Use [the active plan](PLAN.md) to evaluate constant and dynamic profiles
on the same integrated ROS and Unity revision. The target branch is
`feat/dynamic_speed`. Keep promotion to `milestone3` separate.

## Next action

Confirm the integration PR is merged before running checks or flights.
Use the [paired benchmark](../README.md#paired-speed-benchmark) and
[shared movement contract](../README.md#shared-movement). Before launching,
look for an existing batch under `ROS1/build/dynamic-speed-*/` and check
its service and manifest. Never start a duplicate. Review completed runs
from the saved evidence, including actual crossing encounters, contact,
load retention and stopped arrival.

The experimental recovery batch and the separate post-fix Transformer
rerun used older traffic. The [investigations](DEBUG.md) explain the turn
failure and Wait crossing. Check actual avoidance and restart behavior
under the updated forklift timing. Do not count old runs in the comparison.

## Preserve

Leave the detached two-warehouse-ros-fixes worktree, ignored flight
evidence, frozen sources and models intact. Keep [PPO training](PLAN_A.md)
stages 3–6 paused. No training, deployment or holdout evaluation.

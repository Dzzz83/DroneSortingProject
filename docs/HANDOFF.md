# Handoff — milestone3

## Current state

Stay on `milestone3`. The code baseline is `d37b80f`, also at
`origin/milestone3` when this handoff was written. [PR #22](https://github.com/Dzzz83/DroneSortingProject/pull/22)
is merged. Only `main` and `milestone3` remain locally and on GitHub.
The user will provide the next task. No merge, training run or deployment
is pending.

**Preserve the detached worktree** at
`/home/dzzz83/.codex/worktrees/two-warehouse-ros-fixes/DroneSortingProject`.
It remains at `f52945c` after deletion of the merged `fix/unity_scene` branch.
It contains modified and untracked files. Do not remove it or mix its
changes into the active checkout.

## Navigation

Use the [README commands](../README.md#run) and preserve the
[ROS–Unity contracts](ARCHITECTURE.md#data-flow-and-essential-contracts).
Round 7 remains the default for `algorithm:=ppo` at 1.6 m/s. The
imitation-trained [transformer](../ROS1/package/python/drone_sorting/mapping/transformer.py)
uses `algorithm:=transformer` at 1.4 m/s by default. Its model files retain
the `ppo_history` prefix. The old `ppo_contract:=history_v1` selector is
rejected. [PPO Directions](PLAN.md) is display-only and unavailable for
the transformer.

The [PPO recovery plan](PLAN_A.md) is separate. Preserve shared Move/Wait,
existing training runs and source snapshots. Stages 3–6 remain blocked
pending recovery review.

## Evidence and limits

The transformer reproduced the pre-split offline flight at 1.4 m/s
(86 simulated seconds, 120.6 m). The current integration has no verified
coupled ROS–Unity flight. The [exporter](../Unity/Assets/PPO/Editor/CourseVoxelDump.cs)
uses per-obstacle lead times, but the [offline simulator](../Training/ppo_avoidance/fly_course.py)
omits some Unity early-start and fallback triggers. Live claims require
checking actual forklift and pedestrian behavior, contact, package
attachment and final pose.

The [transformer study](superpowers/specs/2026-12-26-student-design.md)
used the same warehouse layout for training and evaluation. Held-out
trips support claims about that course. Generalization to unseen layouts
remains unverified.

# Handoff — exp/PPO

## Current state

Stay on `exp/PPO`, fast-forwarded to `origin/milestone3` at `512982f`.
Use [ARCHITECTURE](ARCHITECTURE.md) for the project map. The original
seven local documentation edits are backed up in stash `a945a7f`.
Preserve the reconciled notes. The user will provide the next task.
If the detached `two-warehouse-ros-fixes` worktree is present on another
installation, preserve its local changes separately.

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
existing training runs and source snapshots. The [control review](DEBUG.md)
supports testing the critic correction next. Experiment A has not started
and requires explicit training authorization. Do not repeat Experiment 0,
resume preserved runs or open holdouts. Follow the
[comparison instructions](PLAN_A.md#recovery-control-entry-points)
if authorized. Stages 3–6 remain blocked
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

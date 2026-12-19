# Handoff — four-planner warehouse navigation

## Resume here — 2026-12-19

Checkpoint 2 is implemented and verified locally. Stop for user evaluation.
Review [movement evidence and commands](verification.md#checkpoint-2-shared-motion)
and the [protocol](architecture.md#planning-and-movement). On request, proceed
with [checkpoint 3 only](PLAN.md#3-upgrade-a-and-d-lite). The acceptance
checkboxes are reserved for explicit user review.

## Workspace

- Stay on `feat/milestone2`. Start with `git status -sb`. The checkpoint 2
  commit includes the plan and both checkpoints on top of `aa31012`.
  PR [#13](https://github.com/Dzzz83/DroneSortingProject/pull/13) at `a5af1d0`
  was applied with integration fixes. Do not reapply it. The pretrained model
  is unchanged.
- Noetic runs in Distrobox here. The [PPO launch instructions](../README.md#setup-and-commands)
  use the ignored `ROS1/build/ppo-deps` already installed on this machine.
  Other modes work without ONNX Runtime. Unity 6000.6.0f1 was tested in an
  isolated copy because the original Editor was open. The copy and temporary
  runner were removed. Recheck live state before running anything and leave
  user-owned sessions alone.

## What passed

The [local baseline record](verification.md#checkpoint-1-local-baselines)
contains the model hash, tests, physical measurements and verification limits.
All four modes passed one loaded ROS/Unity run each at 0.4 m/s on matching
runtime sources. No contact or detachment was observed. All stopped with
empty queues. Their different movement profiles prevent a fair speed ranking.

Retain ignored evidence in `ROS1/build/ppo-check/`. Use `astar01`, `heuristic01`,
`dstar_lite01` and **`ppo02`**. The earlier `ppo01` predates the queued-corner
fix. Prior layout and speed experiments are documented in [verification](verification.md)
and [planning comparison](planning-comparison.md). The older handoff is available
with `git show aa31012:docs/HANDOFF.md`.

## Shared motion and next work

- All four launch modes now use constant-speed execution. Horizontal pieces
  use `steering`, vertical travel requires a separate chain. Unity advertises
  `constant_chain_v1`. A final `finish` distinguishes intended arrival from
  starvation. Both require STOP and measured reanchor. Preserve full fresh
  loaded sweeps through every outstanding bend and the 0.25 m margin.
- The old PPO trace had one altitude drain and 30 drains following refill
  waits. The new 50 Hz controller budgets 40 ms pieces, 120 ms queued travel
  and 80 ms delivery reserve. New evidence in `ROS1/build/shared-motion/`
  includes `fixture01.log` and `astar01`. The loaded A* smoke at 2 m/s
  passed with 21 turns, 86.200 m applied, zero starvation/contact/detachment.
  The other three modes have no post-change full-course evidence yet.
- Use `verify_warehouse.py` without flags for all modes. Sample chords
  undercount bends. Compare `applied_distance_m` against commands. The old
  speed analyzer requires ramps. See the verification record for exact checks.
- A*, D* Lite and heuristic still produce axial routes. Next upgrade the
  two grid searches, connectors and local goals together, validate smoothing
  and incremental repair, then compare both loaded runs at 0.6 m/s. Leave
  heuristic, PPO training, benchmarks, storage and dashboard work for later.

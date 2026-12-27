# Handoff — exp/PPO

## Current state

Stay on `exp/PPO` at `5b8f729`. The working tree contains the shared movement
repairs and the [Transformer stationary turn fix](DEBUG.md#transformer-stationary-turn--2026-12-27).
The planner now retains only the sign of moving steering for stationary
turns. The mirrored regression in `ROS1/tests/test_transformer.py` reproduced
both invalid lookups before the fix. The 193 focused tests and Pyright passed.

The seven-flight batch in `ROS1/build/recovery-20261227/` recorded six
arrivals and one planner error in `transformer-constant-pair2`. The separate
post-fix rerun in `ROS1/build/steering-20261227/` finished on 2026-12-27
at 22:03 UTC+7. No flight is pending. Keep the two results separate.

The rerun reached the goal with the load attached, stopped and queue empty.
No contact, load gap, starvation or planner error was recorded. Travel
took 117.02 simulation seconds over 169.78 m, including 32.05 s stationary.
ROS logged a disconnect error after arrival. Planning calls 316 and 318
continued turning and 320 selected a move. The trace does not establish
whether the original half-steering input recurred.

## Continuation

The requested bug fix and isolated rerun are complete. Await the user's
next task. No duplicate launch is needed. For further recovery work, use
[PLAN](PLAN.md) and [ARCHITECTURE](ARCHITECTURE.md). The Wait crossing
arrived without the previous repeated unsafe-queue stops in the seven-flight
batch. Detailed clearance and restart timing remain separate review items.
Preserve intentional Wait and the [movement contract](../README.md#shared-movement).

For Noetic checks use the local `drone-sensing-types` Docker image. Mount
current ROS1/package, ROS1/tests, ROS1/tools and ROS1/scripts read-only under
/repo/ROS1/ and pyrightconfig.json at /repo/pyrightconfig.json. Keep the
image's checker and virtual environment.

## Preserve

Keep uncommitted changes, including untracked
`ROS1/package/python/drone_sorting/control/movement_safety.py` and
`ROS1/tests/test_movement_safety.py`. Preserve ignored flight evidence,
isolated Unity fixtures, frozen sources and models, and documentation
stash `a945a7f`. Keep [PLAN_A](PLAN_A.md) stages 3–6 paused. Training,
deployment and holdout evaluation remain outside scope.

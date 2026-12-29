# Command starvation during loaded flight

## Task

Verify the PPO command refill change before restarting any scored work.
See the [investigation](DEBUG.md#loaded-command-starvation) for the scope
of the repair, evidence and remaining uncertainty.

## Next action

Check the host user service `refill-verify-01` and
`ROS1/build/refill-verify-01/job.log` before considering any new flights.
The validation schedule includes three PPO flights per profile and one
dynamic A* control. Check each trial against [the gates](PLAN.md#3-fix-and-verify).
Compare peak feedback lock waits and refill delays in navigation observations
with `refill-probe-01/dynamic-*`. Investigate any rejection before retrying.

Keep the interrupted scored batch paused. Preserve its six accepted attempts
and both [rejected traces](PLAN.md#current-progress). A future scored comparison
requires a fresh matrix because the source changed.

Use the isolated `ROS1/build/yard-split-20261228/Unity` project for fresh
diagnostic runs. The reorganized course exists only in ignored build output.
The original scene remains unchanged. The earlier doorway experiment is
closed. Do not rerun either batch launcher. Host execution is needed for Unity
licensing and Noetic Distrobox IPC.

## Preserve

Stay on `feat/dynamic_speed` at `ae57832`. Preserve uncommitted work, especially
existing edits to `motion_controller.py`, untracked `docs/GEMINI_PROMPT.md`,
the detached `two-warehouse-ros-fixes` worktree at `f52945c`, frozen models and
trial evidence. Keep training stages 3–6 paused and holdouts sealed.

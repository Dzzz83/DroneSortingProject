# Movement timing verification

Work on `fix/movement-timing` from `milestone3` in the isolated
`ROS1/build/movement-fix` worktree. The main checkout is on `exp/PPO`.
Leave the PPO experiment, other worktrees and earlier evidence intact.

## Next action

Inspect the existing user service `drone-timing-40` and its log
`ROS1/build/timing-40.log` before launching anything. Paths here are
relative to this worktree. The frozen [benchmark](PLAN.md) under
`ROS1/build/timing-40/` schedules ten dynamic flights per planner.
The launcher writes the report after the matrix finishes. Startup does
not establish a passing result. Review all attempts, session identities,
contact and attachment evidence, command rejections and queue starvation.

For a stopped run inspect the first incomplete attempt, runner exit,
observer issues and source hashes. The runner skips reserved directories
even after interruption. Never overwrite them. Preserve the frozen commit
and project path for resume. Use the existing local launch script
`ROS1/build/run-timing.sh --resume` only after resolving the interruption.
Compare against the original laptop's `customer-dynamic-01` audit including
both replacements. Keep results from diagnostic stress tests separate.

## Constraints

This laptop uses the existing ros-noetic container through a local Podman
adapter, an isolated catkin workspace and the verified Editor copy in
`ROS1/build/Unity`. These ignored files do not transfer through Git.
Keep other Unity Editors closed. Do not switch branches, change tracked
inputs or train while the matrix is active.

See [DEBUG](DEBUG.md#benchmark-motion-failures) for the remaining limits
on attributing host stalls. Record any unresolved failures and update
the draft PR after validation. Keep deployment and merging pending review.

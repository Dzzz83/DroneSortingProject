# PPO experiment on the second laptop

Continue on `exp/PPO`. Start with [PLAN_A](PLAN_A.md) sections 1–2.
The first deliverable is a reproducible baseline comparison and a recommendation
on which policy or failure to investigate next. The warehouse recovery work
in PLAN.md is separate.

## Next action

At preparation, `exp/PPO` was at `ff9cdff`, 12 commits behind `milestone3`
at `bf20779`, with no unique commits. These two documents were edited locally.
A fresh clone alone may contain the previous handoff.

1. Open a checkout of `exp/PPO` on the second laptop. If these documents
   are missing or stale, compare the transferred copies with the checkout
   and preserve any newer changes. Run `python3 scripts/check_handoff.py`.
2. Run `git status -sb`, `git fetch origin` and
   `git log --left-right --oneline HEAD...origin/milestone3`. Review the
   movement, scene and policy differences. Use `bf20779` as the comparison
   reference. Stay on `exp/PPO` and leave both histories intact. Record
   which revision supplied each result. The current checkout predates
   the dynamic speed benchmark.
3. Follow [README setup](../README.md#setup-and-commands) for dependencies,
   using `exp/PPO` for branch examples. Rebuild ROS for this laptop and
   confirm Unity 6000.6.0f1, Git LFS assets and the tracked
   `ROS1/package/models/ppo_traffic.onnx` are available.
4. Review [PR #24](https://github.com/Dzzz83/DroneSortingProject/pull/24)
   against `bf20779` to isolate its PPO changes. Verify access to candidate
   models and matching evaluator code before scheduling comparisons.
   Round 10 has no confirmed live result.

## Evidence and limits

The source laptop has these ignored directories under `ROS1/build/`.

- `dynamic-speed-20261227-2244/batch/` contains original approaches.
- `refill-verify-01/` contains revised approaches.
- `ppo-clear-doorway-20261228-v2/diagnosis/` contains replay comparisons.

Transfer relevant traces separately for exact replay. Without them, use
the [entrance analysis](https://github.com/Dzzz83/DroneSortingProject/blob/bf207798f3975ed7d649bdbb2d2d898a7d7c067b/docs/DEBUG.md#ppo-entrance-miss) at milestone3 and
label new trials separately. Keep local runs, frozen models, experimental
Unity copies and detached worktrees intact.

Keep training, deployment, holdout evaluation and PR integration paused.
Do not run two Unity sessions against one ROS endpoint.

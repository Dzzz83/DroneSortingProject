# Handoff — Analyze PPO learning traces on the i9

## Task and boundaries

Analyze the existing raw experiment-0 learning traces to determine which actions
PPO reinforced during blockage, why persistent right turns survived, and whether
the critic buffer issue affected actual updates. Report findings and uncertainty
before proposing another experiment. This is diagnosis only: do not launch or
resume training, apply model/trainer fixes, evaluate held-out seeds, deploy, or
upload raw data. Keep Round 6 deployed.

The project uses ROS obstacle avoidance with Unity kinematic loaded navigation.
Use [architecture](ARCHITECTURE.md#entry-points-and-ownership) to locate
components; read only references needed for this investigation.

## Current state

The i9 control is stopped at `review_required`, step 400,030. Stage 2 did not pass
its two-seed gate. No Stage 3 or corrected-critic treatment is authorized.
Published reports and validation limits are in
[experiment evidence](../artifacts/ppo/i9-control-0-20261223/README.md) and
[verification](verification.md#i9-control-results). These reports and the pre-run
LFS archive do not contain the new raw learning traces.

Inspect Git status and worktrees before proceeding. Published experiment source
is on `feat/milestone2` at `dfda161`; this checkout may include newer local
handoff-policy/checker changes. Do not switch branches or overwrite local work.

## Locate evidence and continue

On the i9, locate `ROS1/build/recovery-campaign/control-0-cpu-load-02/`.
If absent from the active checkout, inspect `git worktree list`; the recorded
checkout is `~/.codex/worktrees/cpu-benchmark/DroneSortingProject`.
Read `state.json` and each completed launch's `learning/complete.json` first.
If evidence is unavailable, report the missing files rather than reconstructing
learning from summary reports.

Use [trace format](operations.md#ppo-learning-traces) and
`Training/ppo_avoidance/diagnostics/trace_ppo.py`. Join rollout/update NPZ records
to `decisions.csv` by zero-based data row within each launch; update rows repeat
across epochs. Reconcile counts, check gaps, and exclude unscored shutdown tails.
Keep sampled training/rehearsal separate from deterministic evaluation.

Compare blockage, circling, successful escape and Wait, including direction
coverage, rewards, bootstrap, advantages and action-probability changes.
For critic analysis, compare saved original rollout values against actual
old-value/target inputs and clipping; local loss differences do not establish
retrained behavior. Check matched starts and speeds before paired comparisons.
Record reproducible findings and limitations in [DEBUG](DEBUG.md), updating
its relevant section rather than appending another history.

## Preserve

Keep frozen runs, model weights, source snapshots, manifests, comparison evidence
and the shared campaign ledger intact. Write analysis outside frozen runs.
Do not edit frozen trainer/sensing sources, reset budgets, remove Unity locks,
or stop processes as incidental cleanup. Recorded PIDs do not establish live state.
Static holdouts 6101/6102 and final holdouts 7101/7102 remain reserved.

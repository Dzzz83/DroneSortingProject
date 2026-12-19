# Handoff — four-planner warehouse navigation

## Resume here — 2026-12-20

Work paused after checkpoint 6 for a chat switch. The user will provide the
next task. Work one checkpoint at a time and leave acceptance boxes for
explicit user review. Do not commit, push or train unless asked.

The commit `checkpoint 5 and 6 implemented` follows checkpoint 4 (`baa8fbf`)
on `feat/milestone2`. It includes the run analyzer and regression tests.
Trial evidence under `ROS1/build/` remains local to this checkout.

If asked to continue the plan, review the [metric definitions](operations.md#run-record-version-1)
and [run evidence](verification.md#checkpoint-6-run-metrics) before
[checkpoint 7](PLAN.md#7-local-postgresql-and-selective-team-exchange).
The team chose local PostgreSQL per machine with selected immutable JSON
exchange by UUID. Keep database files out of Git. The current reducer needs
closed traces. Browser-independent asynchronous recording, retry during
outages, migrations, retention and import/export are still pending.
Preserve the [movement contracts](architecture.md#planning-and-movement).
Dynamic obstacles and simulation replay are outside the current plan.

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

## Historical baseline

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

## Shared motion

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
  See the newer grid results below. See checkpoint 5 for PPO.
- Use `verify_warehouse.py` without flags for all modes. Sample chords
  undercount bends. Compare `applied_distance_m` against commands. The speed
  analyzer now supports both constant and historical ramped traces. See the verification record for exact checks.

## Grid planners

- The two grid modes now use eight neighbors, octile costs, the same 4 m
  selector and farthest-clear shortcuts. The controller drops the active
  route on confirmed STOP. Both rebuild exact connectors. D* Lite retains
  costs for an unchanged local goal and repairs affected diagonal edges.
- Inspect `planner_stats` on `/drone/navigation/status` by call number.
  It contains raw and smoothed ROS paths plus smoothing time included in
  overall planner time. Dashboard diagnostics accept both grid modes.
  No layout changes. See [operations](operations.md#runtime-output).
- See [commands and results](verification.md#checkpoint-3-grid-planners).
  Keep ignored `ROS1/build/grid-check/{astar01,dstar_lite01}`. Both loaded
  runs passed at 0.6 m/s, with 82.466 and 82.493 m applied respectively,
  no contact, detachment or starvation. All 36 D* Lite calls initialized a
  new goal. Same-goal repairs were exercised in tests. The A* dashboard
  used the old statistics reader. Its saved messages passed the fixed
  reader offline. D* Lite exercised the fixed reader live.

## Rule-based avoidance

- The heuristic uses the horizontal goal bearing, latched side steps and
  swept wall slides. It checks openings against physical displacement.
  Tuning values are unchanged. All four modes can now travel diagonally.
- See [commands and evidence](verification.md#checkpoint-4-rule-based-avoidance).
  Keep `ROS1/build/heuristic-check/heuristic01` and `heuristic02`. Both
  passed at 0.6 m/s. The final source run (`heuristic02`) traveled 101.515 m
  with some retracing, one queue drain and successful STOP/restart.
  No collision or detachment. 53 focused tests passed and Pyright was clean.

## Speed validation

- Use [these commands and results](verification.md#checkpoint-5-ppo-and-speed-limits).
  Keep ignored evidence under `ROS1/build/speed-check/`. All four completed
  at 0.6 and 1.2 m/s. Only A*, D* Lite and heuristic passed at 2 m/s.
  Use 0.6 for the shared comparison. Treat PPO above 0.6 as experimental.
- PPO uses Unity simulation seconds and measured trail and stall progress.
  Refill cannot postpone a policy decision. Commands still require current
  ROS safety evidence and revalidated queue deadlines after planning.
  The headless trial runner now requires `--speed`. Keep dashboard and
  training data out of live planning.
- At 2 m/s the policy repeatedly missed the loading entrance. Compare
  `ppo20` with `ppo20c` after the timing fix. Movement in a loop avoids the
  local stall rule. Consider a separate progress watchdog or retraining
  for higher speeds only by agreement. No training or model changes.

## Run metrics

- Review the [version 1 definitions](operations.md#run-record-version-1)
  before persistence. Keep `ROS1/build/metrics-check/astar01` as evidence.
  A* passed at 0.6 m/s. Flight time (137.640 s) and sampled distance
  (82.481 m) matched independent Unity evidence. The 81 controller and six
  metric tests passed and Pyright reported zero diagnostics. See the
  [checks and commands](verification.md#checkpoint-6-run-metrics).
- `run_speed_trial.py` assigns a UUID. `analyze_run.py` builds the scalar
  record after shutdown. Earlier trials lack the UUID and course stream.
  Keep raw trial traces and source snapshots local and separate from any
  future team exchange. No database yet. Exact obstacle separation and
  actual time blocked by planning are unknown.

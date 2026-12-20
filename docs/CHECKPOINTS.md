> Archived checkpoint plan. See [PLAN.md](PLAN.md) for current work.

# Four warehouse avoidance algorithms and experiment evaluation

**Planned 2026-12-19 · 0 of 12 checkpoints accepted.** All 12 checkpoints
are implemented on `feat/milestone2` through `215e0e5`. The remaining
review covers acceptance and the D* Lite speed failure at 0.6 m/s.
See [dashboard integration](verification.md#checkpoints-10-to-12-dashboard-integration)
for tested outcomes, remaining limitations and evaluation evidence.
See the [handoff](HANDOFF.md) for workspace state and [historical evidence](#historical-baseline)
for the earlier three-planner plan.

## Goal and working agreement

Compare A*, D* Lite, heuristic avoidance and a pretrained PPO steering policy on
the same loaded A-to-B course. Give them the same observations, movement
capabilities and safety limits. Explain results through measured planning cost,
route quality, waiting and physical outcomes. Keep the live demonstration simple
and give developers separate tools to investigate and compare runs.

**Continue through the plan unless the user requests a pause.** Each checkbox
records user acceptance. A checkpoint depends on the preceding checkpoint unless a narrower
independent task is explicitly agreed.

1. Read [project context](project_context.md), [handoff](HANDOFF.md), this
   checkpoint and its dependencies. Check Git status, current sources and the
   latest recorded evidence. Stay on the current branch and preserve local work.
2. Implement only the requested scope, including its tests and relevant documentation.
   Follow AGENTS.md. Update README and the existing detailed docs as behavior
   changes, and update the context map when ownership or entry points change.
3. Run the applicable [verification procedures](#verification-procedures) and
   checkpoint checks. Record the exact commands, revisions, results, evidence
   locations and gaps in the handoff and [verification record](verification.md).
   If a required check is blocked, leave the box open and identify what remains.
4. Report the observable result, limitations and what the user should assess.
   Mark a checkpoint accepted only after its criteria are met and the user
   accepts it. Implementation can continue during review. No automatic PR
   merge, branch switch, publication, training or follow-on experiment campaign.

## Shared decisions

- Use Unity's saved `TwoWarehouseDelivery` scene, static obstacles and actual
  fixture-attached package. ROS (X, Y, Z) = Unity (X, Z, Y) in metres. ROS Z is up.
  Arbitrary horizontal **travel direction** leaves the loaded box world-aligned.
  Vertical movement stays separate.
- Unity publishes the same ideal local occupancy for everyone. The baseline
  window is 32 × 32 × 24 cells at 0.25 m, requested at 10 Hz. Planners choose
  their own processing and memory. No planner receives the dashboard map,
  evaluator ground truth, full-scene routes or training reward data at runtime.
- ROS owns approval and the sole movement publisher. Unity owns execution,
  physical collision observations and packages. Preserve the loaded rectangular
  envelope plus 0.25 m margin, fresh evidence, command ordering and reset/STOP
  contracts in [architecture](architecture.md). Replace the axial-only horizontal
  rule and ramped default deliberately in checkpoint 2 on **both** sides.
- One constant-speed controller serves two experiments. Compare at 0.6 m/s,
  then request up to 2.0 m/s where validated. Stop when approved movement runs
  out and resume when safe. No automatic speed reduction based on planner time.
  A shared target does not guarantee equal achieved speeds.
- Local dashboards and local PostgreSQL per teammate. Exchange selected
  experiments as immutable JSON. Retain historical graphs and summaries.
  Live diagnostics can show routes and occupancy without persisting them.
- **Outside this plan** are dynamic obstacles, physics-based flight, autonomous
  pickup/place, routine PPO retraining, remote hosting, cloud storage, raw
  occupancy archives, complete trajectory or decision histories and simulation
  playback. Preserve the retained camera, gripper and package interfaces.

## Phase 1 — Navigation foundation

### 1. Integrate the pretrained PPO planner

- [ ] Accepted after review of the four startup modes.

**2026-12-19 review gate.** All four loaded baselines passed on the integrated
source. Review [checkpoint 1 evidence](verification.md#checkpoint-1-local-baselines)
and the 31 PPO queue underruns before accepting. The user authorized checkpoint 2 after this baseline.

**Baseline.** The planning checkout is `feat/milestone2` at `aa31012`.
[PR #13](https://github.com/Dzzz83/DroneSortingProject/pull/13) was inspected
locally at `a5af1d0` on `origin/claude/milestone2-ppo-demo`. Recheck the PR
head, base, checks and diff before integration. Resolve conflicts against the
current checkout, including the newer CI dependency fixes. Preserve user edits.
Record the imported revision and model checksum. Review changes to Unity packages,
settings, scene assets and their metadata before opening the project.

**Build.** Integrate the PR's `mapping/ppo_planner.py`, ONNX model, launch/YAML
selection, ROS controller, Unity subscriber and steering-aware verifier together.
Keep A* as default and selection fixed at startup. Retain `Unity/Assets/PPO/`,
`Training/ppo_avoidance/` and the PR's Docker helpers after inspection. Make
ONNX Runtime optional for other modes. Verify the Noetic Python version, model
input/output names and dimensions, CI imports and Unity ML-Agents compatibility.
Fail clearly on absent/incompatible model, runtime or unsafe geometry. No fallback.

Preserve the initial PR distinction between constant PPO steering and existing
ramped modes for this baseline only. Check the 16 local clearance inputs, goal,
speed, previous turn, trail memory, turn sign conversion and trip reset. Document
training-only physics queries and route-based rewards. The shipped policy used
a smaller safety box. Always evaluate with the real current loaded envelope.

**Verify.** Run PPO, controller, launch and warehouse trace tests,
including missing dependencies, invalid inputs, stale observations and forbidden
mixed movement. Compile Unity. Start each mode separately at 0.4 m/s using the
manual procedure below, including `algorithm:=ppo` after integration. Inspect
the physical trace with the matching verifier (PR's `--steering` for PPO only).
Require successful loaded arrival for each baseline or record the blocker.
Review PPO's route and any holds before changing movement.

### 2. Share constant-speed movement and loaded clearance

- [ ] Accepted after movement and fault checks in ROS and Unity.

**Starting evidence.** Use the [checkpoint 1 traces](verification.md#checkpoint-1-local-baselines).
The PPO executor recorded 31 empty-queue events at 0.4 m/s. Correlate the
counter increments with command and feedback timestamps before attributing them
to planning, transport or scheduling. Include the observed count and cause, if
established, in the checkpoint report.

**Build.** Trace `control/motion_controller.py`, `approved_trajectory.py`,
`trajectory_execution.py`, `path_approval.py`, `axial_motion.py`, `speed_profile.py`,
`warehouse.launch`, Unity `ROS/DroneCommandSubscriber.cs`, feedback and trace
verification. Remove ramping from the active warehouse workflow. Inspect other
callers before retiring shared helpers. Preserve protocol compatibility or
reject incompatible peers explicitly. Update the verifier to enforce the new
contract rather than ignoring multi-axis failures.

- Allow finite level segments at any angle for all four planners. Normalize by
  Euclidean length so diagonals have the same speed. Follow connected segments
  in order, including sharp turns without mandatory horizontal stops. Never
  interpolate across an unapproved corner. Require confirmed STOP between
  horizontal and vertical movement and on invalidation or loss of synchronization.
- Reuse `mapping/clearance.py` and its voxel-plane crossing checks. Authorize
  the complete loaded sweep from physical feedback through all outstanding
  segments and the new piece using fresh local evidence. Reject unknown space,
  stale data and corner clipping. Keep Unity's independent collision sweep.
- Recalculate segment length, queue refill cadence and delivery reserve together.
  The old 0.024 m piece at 25 Hz yields only 0.6 m/s with one piece per tick.
  Demonstrate sustainable throughput without increasing the 0.25 m lead or
  200 ms command lifetime. Keep plan/observation age checks, sequence, expiry,
  session/reset, emergency STOP and acknowledged restart. On starvation hold
  position, discard stale work and reanchor before resuming as required.

**Verify.** Exercise clearance, approved trajectory, execution, controller,
launch and trace tests. Include narrow gaps, brief diagonal corner overlap,
obstacles inside the enclosing box but outside the sweep, reversals, duplicate
packets, queue loss, expiry and reset. Compile Unity and exercise controlled
straight, diagonal, oblique, turning and blocked paths in an isolated fixture.
Check measured speed, endpoints, no drift during holds and safe restart. Run a
loaded smoke with the shared protocol. Review the actual trace before planner edits.

## Phase 2 — Algorithm improvements

### 3. Upgrade A* and D* Lite

- [ ] Accepted after comparing raw and shortened routes for both planners.

**Build.** In `mapping/local_planner.py`, `dstar_lite.py`, `grid_geometry.py`
and `local_goals.py`, share eight horizontal neighbours, cardinal cost 1,
diagonal cost √2 in cell units and consistent octile distance. Update D* Lite
keys, predecessor/successor updates and invalidation for all edges affected by
a changed voxel under the loaded envelope. Preserve incremental reuse for a
stable goal and reset on goal changes. Keep the existing local-goal radius.

Validate full sweeps for edges and exact start/goal connectors. Apply the same
post-search shortcutting to both routes. From each retained waypoint select
the farthest later waypoint reachable by a clear straight sweep, falling back
to the next valid edge. Preserve endpoints and height transitions. Revalidate
cached routes from the confirmed pose after rounding or stops. Keep raw and
smoothed paths available for live inspection. Time smoothing separately.
Memory may support search, but execution still requires fresh evidence.

**Verify.** Use local planner, D* Lite, local goal, clearance and
controller tests. Compare raw costs against a small shortest-path reference
on the same graph. Cover blocked diagonals, unreachable goals, changed costs,
reused searches and rounded STOP feedback. Check every shortcut and require
no path length increase. Inspect both loaded runs at 0.6 m/s and compare
waypoints, distances and contacts. No assumed speedup or guaranteed continuous optimum.

### 4. Upgrade rule-based avoidance

- [ ] Accepted after direct travel, bypass and recovery evaluation.

**Build.** Adapt `mapping/heuristic_planner.py` and its YAML tuning. Aim at the
destination along the actual horizontal bearing. Bound clear advances by the
destination, current loaded clearance and existing 4 m limit. When blocked,
evaluate deterministic alternatives relative to the goal bearing. Preserve
side latching, short opening probes, cross-track preference, tie handling and
bounded recovery. Credit only genuine new physical progress. Keep the method
rule-based without graph search or a hidden fallback.

**Verify.** Extend heuristic and controller tests for off-axis goals,
one-sided openings, symmetric choices, dead ends, overshoot and repeated
retracing. Require a safe bounded hold/failure in a trap and no corner clipping.
Observe a loaded 0.6 m/s run through the staggered yard and inspect bypass
choices, oscillation, recovery and arrival.

### 5. Validate PPO and speed limits across all four modes

- [ ] Accepted with a recorded supported speed range and PPO decision.

**Build.** Check PPO decision timing against simulation time and actual movement.
Keep its learned turn-rate behavior even though the executor allows immediate
direction changes. Verify the final approach, stalls and trip resets. Use one
speed setting and record requested versus achieved speed. Distinguish waiting
for plans, fresh sensing, authorization and execution. Never extrapolate policy
capability from controller throughput.

**Verify.** Test invalid speeds and delayed planners. Confirm that
approved work drains safely, the drone holds and resumes without skipping
checks. Start with all four at 0.6 m/s. In controlled trials increase toward
2.0 m/s only after lower speeds pass. Check commanded and measured speeds,
turns, waits, goal error, attachment and collisions. PPO trained at 0.3–0.6 m/s
and its speed input saturates above that range. Label higher speeds experimental.
Record failures and the highest verified common target. Limit comparisons to
supported settings if necessary. Recommend retraining only if results justify
it, with a separate decision before training. These trials establish readiness,
not a statistical ranking.

## Phase 3 — Evaluation infrastructure

### 6. Define and collect comparable metrics

- [ ] Accepted after checking one run summary against independent observations.

**Build.** Reuse controller planning totals, `dashboard/metrics.py`, `observer.py`,
`telemetry.py`, `ROS1/tools/analyze_planning_trial.py` and the physical verifier.
Define a versioned run record with UUID, session/reset, units, clock sources,
coverage and terminal outcome. Keep collection outside the command path.
Record scalar graph samples, aggregate metrics and important events. Keep
detailed decisions and geometry transient for live diagnostics.

| Question | Measurement rule |
| --- | --- |
| Did it succeed? | Count attempts, accepted arrivals, failures, timeouts and incomplete runs separately. Record contacts, detachment, goal error and failure reason. |
| How far and fast? | Use physical positions and simulation timestamps from first loaded movement to confirmed stopped arrival. Report startup and verification dwell separately. Sum segment lengths, divide by elapsed time including waits, and report peak executor speed. |
| What did planning cost? | Measure every completed planner call including preprocessing, search or inference and smoothing with a monotonic clock. Record count, total, mean, maximum and nested smoothing time without double counting. Separate model startup and shared validation. |
| Why did it stop? | Record stationary intervals, stop count and mutually exclusive primary wait reasons. Include unknown causes. Keep planner computation time distinct from time actually blocked on planning. |
| How direct was the path? | Divide start-to-goal distance by travelled length on successful nonzero trips. Sum absolute wrapped heading changes from movement vectors. Document sampling, noise cutoff and significant-turn threshold consistently. |
| How close were obstacles? | Define the distance from the loaded physical box to obstacles, separate from the margin. Validate on known gaps. Label sampled estimates with their resolution. Report unavailable if unsupported, never infer clearance from zero contacts. |

**Verify.** Test known distances, turns across ±180°, zero duration,
missing samples, duplicate events, resets, failures and partial observations.
Cross-check a loaded run against controller totals, simulated time and independent
Unity evidence. Inspect discrepancies and recording overhead. Agree on metric
definitions before persisting them.

### 7. Local PostgreSQL and selective team exchange

- [ ] Accepted after local setup, outage recovery and cross-machine exchange.

**Build.** Add a local Docker Compose PostgreSQL service with a named volume,
local-only access, example configuration and versioned migrations. Keep credentials,
database files, generated logs and bulk exports out of Git. Document clean setup,
upgrade, backup, restore and shutdown without volume deletion. Use a separate
test database for migration and destructive tests.

Store runs, configuration, summaries, sampled scalar series, events and experiment
groups linked by UUID. Include algorithm settings, scenario, scene/map hash,
start/goal, load, speed, developer label, hardware, OS, ROS/Unity versions,
source revision and dirty state, model checksum and metric schema version.
Use an asynchronous observer with bounded buffering and local retry storage.
A slow or absent database must never block ROS. Signal gaps, disk limits and
failed writes. Retry idempotently after restart. Recording must work without
a dashboard browser open.

Export only selected experiments to versioned JSON, one file per UUID. Import
transactionally, skip identical duplicates, reject malformed versions and flag
same-ID/different-content conflicts without overwriting either record. Keep local
notes and pins separate from immutable measurements. Never auto-publish exports.

Proposed configurable retention defaults are 90 days for graph samples, 30 days
for detailed diagnostic events and 3 days for abandoned startups. Preserve
summaries, failure reasons, referenced metadata and pinned runs. Preview eligible
records before enabling cleanup. Protect active runs and distinguish expired
detail from missing measurements.

**Verify.** Test clean and repeat setup, rollback or restore after an
interrupted migration, database loss mid-run, reconnect, duplicate imports and
retention boundaries using disposable data. Export one run and import into a
second independent installation. Compare all metrics and verify that navigation
still completes with PostgreSQL offline. Document actual commands and disk usage.

### 8. Automate repeatable benchmarks

- [ ] Accepted after reviewing a small matched experiment and its reports.

**Build.** Inspect `ROS1/tools/run_speed_trial.py`, `observe_speed_trial.py`,
`analyze_speed_trial.py`, `verify_warehouse.py` and Unity's
`Assets/Editor/WarehouseVerification.cs` before reuse. Replace ramp-specific
assumptions for new trials while preserving historical interpretation.
Provide a configurable runner with a dry run, explicit algorithm list, speed,
repetitions, timeouts, experiment ID and fresh output per attempt. Use a fresh
graph and Play session for each trial. Isolate owned processes, refuse conflicting
sessions and preserve failures. Resume interrupted groups without duplicate runs.

Freeze course, load, goal, settings, timing and recording conditions. Rotate
algorithm order across repetitions. Separate 0.6 m/s results from higher target
groups. Compare highest common targets separately from per-algorithm limits.
Identify hardware differences and avoid pooled CPU rankings across machines.
Report attempts, success denominators, failure reasons and sample sizes alongside
successful-run means, medians and spread. Export JSON and CSV using checkpoint 6
definitions. Distinguish synthetic checks from coupled ROS/Unity runs.

**Verify.** Exercise aggregation with known values, timeout, crash,
missing evidence and zero successes. Dry-run the matrix, then run a bounded
pilot of two attempts per planner at 0.6 m/s and a higher common target if
validated. Compare the reports with individual records. Review exclusions,
variance and bottlenecks before scheduling any larger campaign.

## Phase 4 — Local dashboard

### 9. Navigation and customer-facing Live Monitor

- [ ] Accepted after live demonstration and connection-state review.

**Build.** Extend the existing local `dashboard/server.py` and
`ROS1/package/web/dashboard/` HTML, CSS and JavaScript. Keep the map, zoom,
follow controls and observed trail. Give the map roughly three quarters of
desktop width. Stack panels on small screens. Make Live Monitor the default.
Add navigation for completed pages as they become usable.

Show plain status, algorithm, elapsed time, speed, travelled distance, clearly
labelled straight-line distance to goal, altitude and confirmed package state.
Move raw coordinates, telemetry age and internal reasons to Diagnostics.
Separate connection state from the last result. Preserve a clearly labelled
completed summary on disconnect, clear stale live values and reset on a new run.
Never imply package delivery from loaded arrival. The dashboard has no movement
authority and works live without PostgreSQL.

**Verify.** Run affected dashboard server, observer and renderer checks.
Inspect desktop, narrow screen and full screen at `http://localhost:10002`.
Exercise waiting, moving, paused, stale, failed, arrived, disconnected and
reconnected states. Confirm the map remains usable and the customer view has
no contradictory current status.

### 10. Run Analysis and History

- [ ] Accepted after inspecting live and saved results without simulation replay.

**Build.** Add local data access through the dashboard backend, with an offline
history startup path independent of ROS and Unity. Keep database credentials
out of browser code. Provide live and historical scalar graphs for speed,
planning time, distance to goal, waits, turns and available clearance. Show
units, missing intervals, event markers, configuration and data coverage.

Provide searchable History with filters for planner, date, outcome, speed,
course and software version. Open a run, annotate, pin, export or import selected
results and confirm scoped deletions. Protect pinned runs. Show summary-only
records when detail expires. Keep live monitoring usable during database outages.

**Verify.** Check filters, pagination, invalid imports, permission and
deletion boundaries, empty results and partial series. Compare live graphs
against the stored run. Stop ROS and Unity and inspect the same historical
summary and graphs. Confirm a database outage has a clear recovery message.

### 11. Algorithm Comparison

- [ ] Accepted after reproducing a benchmark report in the dashboard.

**Build.** Reuse checkpoint 8 aggregation for selected runs and experiment
groups. Show side-by-side metrics, success counts, cost and distance charts,
speed versus completion time and distributions when enough repeats exist.
Include sample sizes, incomplete data and failure counts. Warn on mismatched
course, start/goal, speed, load, versions or hardware. Keep incompatible groups
separate by default. Permit deliberate labelled version comparisons. Do not
offer historical trajectory overlays without stored trajectories.

**Verify.** Compare displayed values and exports with the pilot report.
Check single runs, missing planners, different hardware, mixed speed targets,
all failures and expired samples. Confirm filtering updates denominators and
no unsupported ranking appears. Review readability for academic presentations.

### 12. Live Diagnostics and final integration

- [ ] Accepted after live diagnosis and end-to-end team workflow review.

**Build.** Add optional read-only, rate-limited live diagnostics. Show current
occupancy, remembered cells where applicable, loaded box, proposed and approved
movement, rejection reasons, queue state, timing and data age. Separate observed
facts from planner intentions. Do not feed display data back into planning.

| Planner | Live inspection |
| --- | --- |
| A* | Expanded nodes, route cost, raw and shortened paths |
| D* Lite | Changed edges, search reuse/reset, repair timing and both paths |
| Heuristic | Goal bearing, chosen side, opening probes and recovery state |
| PPO | 16 clearance inputs, policy output, turn direction and trail features |

**Verify.** Trigger a controlled rejection and check the displayed
reason against ROS. Confirm live data resets between runs. Compare timing
and dropped samples with diagnostics enabled and disabled. Exercise a complete
loaded run per planner, summary persistence, team JSON exchange, history and
comparison. Reuse valid prior checks where conditions match. Document setup,
supported speed ranges, benchmark limitations, troubleshooting and remaining
gaps. Review all five pages and the evidence with the user. End here.

## Verification procedures

These are instructions for future checkpoints. No new verification results
are claimed by this plan. Use the smallest affected checks and follow
[setup](setup-and-troubleshooting.md), [operations](operations.md) and AGENTS.md.

- Paths such as `mapping/`, `control/` and `dashboard/` are relative to
  `ROS1/package/python/drone_sorting/`. Unity runtime paths are relative to
  `Unity/Assets/Scripts/`. Use source files rather than generated Catkin copies.
- Run from the repository root. In the configured Noetic shell, use the
  following example, substituting the affected test pattern for each checkpoint.
  Require actual test discovery, expected cases and no failures.

```bash
source /opt/ros/noetic/setup.bash
source ROS1/build/linux-camera-workspace/devel/setup.bash
export PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/build/ROS-TCP-Endpoint/src:$PYTHONPATH"
/usr/bin/python3 -c 'import numpy'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_clearance.py'
```

- Parse changed Python and run `bash ROS1/scripts/run_typecheck.sh` from the
  host root after Python changes. Require no new diagnostics. Use
  `bash ROS1/scripts/setup_typecheck.sh` if needed. Run `bash -n` on changed
  shell scripts and `node ROS1/tests/test_dashboard_render.mjs` for renderer
  changes. Inspect scripts before running. Document new commands when added.
- Compile changed C# in Unity 6000.6.0f1. Inspect compiler logs, serialized
  references and the saved scene. Check both ends of changed ROS interfaces,
  axes, clocks, package identity and sensor ordering.
- For a coupled manual run use the configured Catkin workspace and one launcher
  at a time, for example from the host root:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=0.6 dashboard:=true
```

  Substitute the checkpoint's algorithm and speed. Open
  `Unity/Assets/Scenes/TwoWarehouseDelivery.unity` and press Play. Capture
  independent physical evidence using the applicable recorder and verifier.
  Stop Play and the task-owned launcher between attempts. Never interrupt a
  teammate's session. Keep evidence in unique ignored run directories.
- A physical pass requires same-run attachment throughout travel, no obstacle
  contact, no unauthorized movement, arrival within the configured tolerance
  and confirmed stationary dwell with an empty queue. Inspect course and
  executor observations. A status message, synthetic acknowledgment or
  dashboard trail alone cannot prove a pass. Keep failed attempts visible.

## Historical baseline

The previous plan is available with `git show aa31012:docs/PLAN.md`. The
[manual comparison](planning-comparison.md) and [verification record](verification.md)
distinguish earlier layouts, the longer heuristic legs and physical acceptance.
Do not pool those results with the new controller or revive deferred campaigns.

<a id="next-implementation--d-lite-planned-2026-12-13"></a>
### Earlier D* Lite integration

The axial implementation and STOP reanchoring repair received a physical pass.
Preserve the reanchoring regression when generalizing connectors in checkpoint 3.

<a id="next-implementation--smooth-movement-up-to-2-ms-planned-2026-12-14"></a>
### Earlier ramped movement

The three earlier planners passed separate ramped trials with a 2 m/s ceiling.
Those results establish the old baseline only. Checkpoint 2 changes the active
movement contract and checkpoint 5 establishes the new measured speed range.

# A* and D* Lite planning-time comparison

## Latest manual comparison — 2026-12-14

The user's latest manual runs logged ARRIVED for A*, D* Lite and heuristic.
A* and D* Lite launch logs confirm `speed:=2.0 dashboard:=true` in both runs.

| Measurement | A* | D* Lite |
| --- | ---: | ---: |
| Complete planning calls | 65 | 58 |
| Total planning time | 773.943 ms | 715.588 ms |
| Average per call | 11.907 ms | 12.338 ms |
| Maximum call time | 30.282 ms | 30.802 ms |
| READY / HOLD / FAILED | 65 / 0 / 0 | 58 / 0 / 0 |
| First MOVING log → ARRIVED log | 131.916 s | 127.235 s |

D* Lite used **58.355 ms (7.54%) less total planning time**, with seven fewer
calls. Its average call was **3.62% slower**, so this pair does not show faster
individual planning calls. The logged movement interval was 4.681 s shorter;
that difference cannot be attributed solely to the 58 ms planning-time saving.
Different routes, local goals and update timing can affect both quantities.

The measurements were computed from `Planning call:` records in each run's
`motion_controller-4.log`. Call numbers were consecutive from 1 through the
reported count, algorithms were consistent, and all records matched `rosout.log`.
The raw logs are local under `~/.ros/log/`:

- A*: `1f55b78a-f7d6-11f1-8104-c03c5952f70b/` (launch 22:50 local time).
- D* Lite: `9eb1ea76-f7d6-11f1-a8ae-c03c5952f70b/` (launch 22:54 local time).
- Heuristic: `f78c7684-f7d6-11f1-99f2-c03c5952f70b/` (launch 22:56 local time).

For context, heuristic made 135 calls, using 86.113 ms total, 0.638 ms average
and 1.192 ms maximum; all calls were READY. Its first-MOVING-to-ARRIVED interval
was 185.854 s. Low planning cost does not imply short travel time.

These are manual-run log measurements, not independent physical acceptance.
No saved final `planning_metrics` status was used to cross-check cumulative
totals, and the full summary analyzer was not run for these manual sessions.
No same-run source/scene hashes or independent physical traces were inspected.
The intervals above exclude startup and do not include a verified stopped dwell;
they must not be called loaded physical durations. One run per algorithm does
not establish repeatability or a reliable performance ranking. No new runs or
runtime changes were made while analyzing these logs.

## Initial accepted results — 2026-12-14

These runs used the obstacle arrangement before the later
[staggered-yard edit](verification.md#staggered-yard-layout--2026-12-14). The
timings below do not evaluate the rearranged scene's difficulty. The latest
manual comparison above is separate from this original-layout acceptance pair.

Both algorithms completed the original Unity warehouse course safely. Their total
planning times were nearly equal: D* Lite used **735.3 ms**, compared with
**742.1 ms** for A*. D* Lite used 6.85 ms (0.92%) less planning time in these runs.
One run per algorithm does not establish a reliable speed advantage.

| Measurement | A* | D* Lite |
| --- | ---: | ---: |
| Complete planning calls | 53 | 53 |
| Total planning time | 742.103 ms | 735.257 ms |
| Average per call | 14.002 ms | 13.873 ms |
| Maximum call time | 59.627 ms | 26.473 ms |
| READY / HOLD / FAILED planning results | 53 / 0 / 0 | 53 / 0 / 0 |
| Loaded run duration, including final stopped observation | 122.373 s | 122.308 s |
| Sampled travel distance | 83.700 m | 83.700 m |
| Physical acceptance | Passed | Passed |

D* Lite's slowest call was shorter in this pair of runs, but the maximum is one
observation per run. These measurements do not isolate search-state reuse as the
cause of the difference or establish performance under other map changes.

## What was measured

The controller uses `time.perf_counter()` around each complete route-planner call.
This includes local-goal selection when needed, clearance queries inside planning,
and A* search or D* Lite map synchronization and repair. Calls that return HOLD
or FAILED count too. Calls may reuse cached routes; they are not necessarily
fresh searches.

Occupancy ingestion, retrieving the remembered map, command approval, movement,
metric aggregation and logging are outside the timer. Direct vertical alignment
does not call the route planner and is not counted. This measures elapsed planning
time, not isolated CPU time or total journey time.

Each completed call produces one `Planning call:` JSON log record. Cumulative
`planning_metrics` on `/drone/navigation/status` report call count, total, average,
maximum and result counts. The summary analyzer checks consecutive call numbers
and matches the log-derived results to the final controller totals. Repeated
status messages are not counted as extra planning calls.

## Run conditions and physical outcome

The runs used fresh ROS graphs and Unity Play sessions, A* first, then D* Lite:

- Unity 6000.6.0f1 and the saved `TwoWarehouseDelivery` scene, with its existing boxes.
- The real fixture-attached load, ROS start `(34,50,3)` and goal `(34,119.5,2.8)` m.
- `speed:=2.0 dashboard:=true`, the same ramped profile, tuning and safety limits.
- Matching runtime-source, scene and navigation-configuration hashes between runs
  and the checkout at completion of this comparison, before the later scene edit.

Both recorders reported ARRIVED. Unity, physical and speed analyzers all exited
zero. Both traces had zero contact, detachment or multi-axis samples, zero buffer
underruns, no executor rejection/profile violation, and stopped arrival with an
empty queue for the required dwell. Unity console checks reported zero errors
and no compilation failure during both runs. This remains fixture-loaded
navigation, not autonomous pickup/place.

## Evidence and checks

Raw evidence is local/ignored under `ROS1/build/milestone2/planning-comparison/`:
`astar01/`, `dstar01/` and `comparison.json`. Each run retains source snapshots,
hashes, configuration, ROS/Unity logs, observations, physical trace, acceptance
results and `planning-summary.json`.

Summaries can be reproduced with:

```bash
python3 ROS1/tools/analyze_planning_trial.py ROS1/build/milestone2/planning-comparison/astar01
python3 ROS1/tools/analyze_planning_trial.py ROS1/build/milestone2/planning-comparison/dstar01
```

The 49 affected Noetic controller, planning-summary and launch tests passed with
buffering and ROS `/usr/bin/python3`; NumPy 1.17.4 was verified. Required Pyright
reported zero errors/warnings. All four changed/new Python files parsed. The
focused self-review inspected the timing boundary, one-time counting, result
accounting, summary completeness and documentation; whitespace and local link
checks passed. No C# or scene changes, full-suite rerun, player build, commit or
push were performed for this task. Task-owned processes exited and ports 11311,
10000 and 10002 were checked closed.

This is an initial comparison of two separate live runs, not identical-input
replay or repeated benchmarking. Machine scheduling and observations can differ
between runs. The measured difference is too small to claim a clear overall
planning-speed advantage from this pair alone.

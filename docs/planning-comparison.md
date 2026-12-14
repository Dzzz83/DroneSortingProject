# A* and D* Lite planning-time comparison

## Results — 2026-12-14

These runs used the obstacle arrangement before the later
[staggered-yard edit](verification.md#staggered-yard-layout--2026-12-14). The
rearranged scene has not been run; these timings do not evaluate its difficulty.

Both algorithms completed the current Unity warehouse course safely. Their total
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

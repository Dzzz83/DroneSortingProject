# Verification and recorded results

## PPO steering live runs — 2026-12-19

Windows 11 host, ROS Noetic in Docker (`ROS1/docker`), Unity 6000.6.0f1 in batch mode, loaded
fixture, default start and goal. One row per run; the last used the final code and image:

| Run | Speed | Result | Time | Distance | Contacts | Goal error |
|---|---|---|---|---|---|---|
| A* (`ramped`) | 0.4 m/s | ARRIVED | 239.3 s | 86.2 m | 0 | 0.000 m |
| PPO | 0.4 m/s | ARRIVED | 239.7 s | 94.2 m | 0 | 0.012 m |
| PPO | 0.4 m/s | ARRIVED | 239.8 s | 94.2 m | 0 | 0.018 m |
| PPO | 0.6 m/s | ARRIVED | 173.7 s | 94.5 m | 0 | 0.000 m |
| PPO | 0.4 m/s | ARRIVED | 239.7 s | 94.2 m | 0 | 0.012 m |

PPO traces were checked with `verify_warehouse.py --steering`. They fail the default
one-axis rule by design. At 0.6 m/s Unity counted 343 moments with an empty movement
queue (21 and 26 at 0.4 m/s, 0 for A*), so 0.4 m/s is the smoother setting.

A first PPO attempt never moved. The policy had been trained for a 1.55 x 1.40 m
box with 0.47 m above, measured in Edit mode without the rotor and fitting colliders added at
Play. The live box is 1.58 x 1.58 m with 0.772 m above, so the planner refused it. The same
policy was rechecked with the live box rather than retrained. The controller now keeps
reporting the refusal instead of `geometry_unavailable`.

Offline (`fly_course.py`, live box, 120 random trips from Warehouse A to B, seed 4,
0.4 m/s, constant profile for all planners): PPO, A* and D* Lite arrived on 120, the
heuristic on 97. On the 97 shared trips PPO averaged 248 s / 99.2 m, A* and D* Lite
223 s / 86.8 m, the heuristic 239 s / 91.4 m. PPO also arrived on 120 of 120 at 0.3 and
0.6 m/s. These trips use the one building layout the checkpoint was selected on; other
layouts, moving obstacles and live repeatability beyond these runs are untested.

341 Noetic tests passed in the container, and Pyright 1.1.414 reported 0 errors. `WarehouseVerification.Smoke` cannot pass
on its own: the code that wrote its `camera.json` was removed in `fdbd21f`. With a placeholder file its
protocol, attachment, release and reset checks passed, including the steering rules; no
camera was checked.

## Latest manual planning comparison — 2026-12-14

The user's manual A*, D* Lite and heuristic runs all logged ARRIVED. The
[comparison report](planning-comparison.md#latest-manual-comparison--2026-12-14)
owns full results and raw log locations. A* used 773.943 ms across 65 planning
calls; D* Lite used 715.588 ms across 58 calls, 7.54% less total time. D* Lite's
average call was 3.62% slower. All calls were READY, consecutive call numbers
were checked, and controller records matched `rosout.log` for each run.

A*/D* Lite launch logs both used `speed:=2.0 dashboard:=true`. Their intervals
from first MOVING to ARRIVED log were 131.916/127.235 s. These are controller-log
intervals, not independently verified loaded durations or stopped-arrival dwell.
No physical acceptance, cumulative-status cross-check or same-run hash validation
was performed for these manual sessions. The earlier accepted trials below
remain separate. No new runtime checks or navigation sessions ran for this
documentation update; a single pair does not establish a reliable ranking.

## Longer safe heuristic legs — 2026-12-14

The heuristic now extends forward legs up to 4 m within current observed loaded
clearance and the destination. The 0.25 m increment remains the short forward
probe and lateral bypass step. Opening/divergence exits can extend forward;
lateral decisions remain short. Shared controller/STOP/speed safeguards, A*/D*
Lite sources and the saved scene are unchanged.

107 focused Noetic tests passed: 88 heuristic/planner-clearance/controller/speed/
trajectory/launch checks, followed by 19 heuristic controller checks. New cases
cover destination limits, both horizontal axes/signs, observation bounds, loaded
geometry, occupied/unknown cells between clear endpoints, opening/divergence
exits, and short ramped commands with stale-input stopping. ROS system Python
NumPy was 1.17.4; required Pyright reported zero errors/warnings. Three affected
Python files parsed. The focused same-agent code review found no further issues.

One physical attempt ran on the **current staggered/right-side cargo layout**
with real fixture-attached load, `algorithm:=heuristic speed:=2.0 dashboard:=true`.
Evidence: `ROS1/build/milestone2/heuristic-long-legs/heuristic02/`.

| Measurement | Result |
| --- | --- |
| Recorder / Unity / physical analyzer / speed analyzer | ARRIVED / exit 0 / exit 0 / exit 0 |
| Loaded duration, including stopped arrival dwell | 167.494 s |
| Sampled travel distance | 88.700 m |
| Peak executor / sampled simulation speed | 1.643 / 1.638 m/s |
| Contacts / detachment / multi-axis samples | 0 / 0 / 0 |
| Buffer underruns / executor rejections / profile violations | 0 / 0 / 0 |
| Final queue / motion | Empty / stopped |

Recorded commands included 2.25 m straight travel between STOPs, demonstrating
that forward motion is no longer forced to stop every 0.25 m. Runtime/config/scene
hashes matched the checkout after the run; the saved scene matched its pretrial
copy. Unity reported zero console errors and no compilation failure during Play.
Irregular Editor wall-clock sampling produced an apparent 4.745 m/s peak; the
executor and simulation-clock speeds above are the relevant movement measures.

`heuristic01/` in the same root preserves a startup-only failure: Unity exited
before creating a physical trace, and both analyzers failed on that missing file.
It is not a navigation attempt or pass. The retry began after all first-attempt
processes had exited. No startup cause was established.

This is one accepted run, not repeatability or a matched timing comparison with
the earlier 310.600 s / 0.548 m/s heuristic result on the original layout. Short
bypasses still limit speed. No new A*/D* Lite trials or pickup/place ran.
Task-owned ROS/observer processes exited; ports 11311, 10000 and 10002 were closed.
The saved warehouse Editor was reopened for the user after the recorded trial.

## Right-side cargo relocation — 2026-12-14

After the first staggered arrangement, the user's manual screenshot showed the
heuristic following the open right corridor. No independent trace or timing
summary was supplied for that manual run. The user requested moving unused
obstacles to the right, with no tests or demos, followed by a dashboard-map update.

The existing parked forklift visual root moved from Unity `(14,0,77)` to
`(43,0,87)`; its collision proxy received the same `(29,0,10)` translation.
The palletised cargo and supporting pallet objects around Unity `(15,0,99)` moved
`(30,0,0)`, ending around `(45,0,99)`. Coordinates are metres, Y up. All 20 visual
and collision transforms moved together. The focused scene-diff review found
21 changed serialized lines, all existing transform positions/position overrides.
No objects, collider dimensions, planner settings or start/goal markers changed.

The intended spaces beside neighboring groups are approximately 4.4 and 5.2 m
wide, based on collider footprints. **At relocation, no loaded-clearance or
navigation test ran**, as requested. The earlier eight-leg check below covers only
the first staggered arrangement and must not be reused for the right-side layout.

Both dashboard exports were then regenerated from the saved scene and confirmed
byte-identical valid JSON. Revision:
`6c245f8733cf1829b7eb3552be6f8a765aaadb7de97cf3dd78ae25b4d1169b12`.
The temporary relocation script was removed. The scene restore point is ignored
at `ROS1/build/milestone2/course-layout/TwoWarehouseDelivery.before-right-cargo.unity`.
The later longer-leg heuristic trial above passed on this layout. Historical
accepted runs below refer to the original arrangement, before both scene edits.

## Staggered yard layout — 2026-12-14

The existing yard cargo was rearranged to make the middle course more demanding.
No obstacles were added. The three group positions below are **Unity (X,Y,Z)
metres, Y up**, not ROS coordinates:

| Existing group | Previous position | New position |
| --- | --- | --- |
| Cargo group A | (32, 0, 80) | (35, 0, 76) |
| Cargo group B | (40, 0, 94) | (31, 0, 87) |
| Tall box stack | (19.5, 1.8, 99) | (36, 1.8, 98) |

The tall stack's twelve decorative seams moved with it. The scene diff contains
only these 15 position changes; object identities, dimensions, collider settings,
materials, start/goal, drone and navigation settings are unchanged. Both existing
dashboard-map exports were regenerated and match byte-for-byte. Their structured
diff changes only the five moved collider footprints and layout revision.

Checks ran in Unity 6000.6.0f1 **Edit mode only**. Saved scene references passed
`WarehouseVerification.ValidateScene()`. Nine loaded-envelope positions and eight
axial BoxCast legs through a zigzag corridor were clear against actual colliders.
The conservative box is 3.16 m wide and 2.272 m high, including the unchanged
0.25 m margin, derived from the previous run's loaded geometry at 2.8 m root
altitude. This checks available physical space; it does not establish that either
planner will select that corridor or successfully complete the revised course.

The scene is saved and clean; Unity reported zero console errors and no
compilation failure. The focused self-review checked placement, decorative seams,
unchanged collider/reference data, dashboard exports and documentation. Final
whitespace checks passed. No persistent C# or Python source changed for this task;
temporary edit/inspection scripts were removed. The scene restore point, Editor
log and clearance result remain local/ignored in
`ROS1/build/milestone2/course-layout/`.

**No Play session, ROS launch, navigation demo or comparison trial ran.** All
physical results below and in [planning comparison](planning-comparison.md) refer
to the previous obstacle arrangement. The new layout awaits an authorized run.

## Planning-time comparison — 2026-12-14

The [planning comparison](planning-comparison.md) records the authorized pair of
fresh ROS/Unity warehouse runs with `speed:=2.0 dashboard:=true`. Both passed
physical and speed-profile acceptance on matching runtime sources. Each made 53
planning calls, all READY: A* used 742.103 ms total (14.002 ms average, 59.627 ms
maximum); D* Lite used 735.257 ms (13.873 ms average, 26.473 ms maximum). D* Lite's
total was 0.92% lower, too small a difference in one pair to establish a reliable
speed advantage. The timing includes complete local-goal planner calls, including
D* Lite synchronization and repair; it is not isolated search CPU time.

Evidence is under `ROS1/build/milestone2/planning-comparison/astar01/` and
`dstar01/`, with `planning-summary.json` per run and a shared `comparison.json`.
Per-call ROS logs matched final cumulative controller totals. Both had no
contact/detachment/multi-axis samples, stopped/empty arrival, zero underruns and
no executor/profile violations. All analyzers and Unity exited zero. Loaded
durations were 122.373 / 122.308 s; sampled distance was 83.700 m each.

All 49 affected Noetic controller/summary/launch tests passed; required Pyright
had zero errors/warnings; all four changed/new Python files parsed. Same-agent
focused self-review, whitespace and local-link checks passed. No C#/scene change
or full-suite rerun was needed for this measurement-only task. Task-owned
processes exited; ports 11311, 10000 and 10002 were checked closed. See the linked
report for the measurement boundary, commands and comparison limits.

## Smooth speed ceiling — implemented and accepted, 2026-12-14

The user requested smooth movement up to 2 m/s and one successful loaded run for
A*, heuristic and D* Lite, with the dashboard. **All three final runs passed both
physical and speed-profile acceptance on the same runtime source and tuning.**
Each used `speed:=2.0 dashboard:=true`, a fresh graph/Play session, real fixture
attachment, the saved scene and existing start/goal/tolerances. No pickup/place
was attempted. The default remains 0.4 m/s; 2 m/s is a ceiling, not a required
cruise speed. The older repeated comparison campaign remains deferred.

Evidence is local/ignored under `ROS1/build/milestone2/speed-profile/`:

| Algorithm / final run | Loaded duration | Sampled distance | Peak executor speed | Peak sampled simulation speed |
| --- | --- | --- | --- | --- |
| A* / astar13 | 122.358 s | 83.700 m | 1.731 m/s | 1.723 m/s |
| Heuristic / heuristic02 | 310.600 s | 77.700 m | 0.548 m/s | 0.544 m/s |
| D* Lite / dstar01 | 122.187 s | 83.700 m | 1.727 m/s | 1.725 m/s |

All had recorder ARRIVED, Unity exit 0, physical analyzer exit 0, speed analyzer
exit 0, zero contact/detachment/multi-axis samples, zero buffer underruns, no
executor rejections, and no recorded profile continuity/axis/sequence violations.
Each ended at ROS `(34,119.5,2.7999999523)`, stopped with an empty queue for the
required dwell; goal error was about 0.000000048 m from float32 altitude. Physical
sample counts were 8,948 / 23,455 / 9,174 respectively. Source hashes matched the
checkout and each other after all runs; `completion.json` records this check.

These runs predate the longer-leg heuristic improvement recorded above.
Short legs limit attainable speed. The heuristic then deliberately chose 0.25 m
steps and must normally accelerate/brake within each one, giving a roughly
0.548 m/s peak. Its new run took longer than the older 234.562 s constant-speed
example below. Increasing a ceiling does not remove this planner limitation.
The current controller accepts a step up to 0.5 m, but no new physical trial with
that setting has run. A larger step could reduce repeated stops; continuous
movement between safe aligned steps is another possible improvement. See
[operations](operations.md#runtime-output) for the current tuning limits. Under
the configured acceleration/braking, reaching 2 m/s from rest and returning to
rest needs about 3.33 m of straight travel, before timing/clearance allowances.
That is a calculated profile requirement, not an observed 2 m/s run; even a
0.5 m step would remain too short to reach that ceiling from rest.
These are single accepted runs, not a repeated performance ranking, a guarantee
of continuous 2 m/s, or a CPU-planning benchmark.

### Implementation and measured timing

ROS chooses bounded acceleration/cruise/braking pieces; Unity integrates the
explicit `linear_speed_v1` profile and checks every applied collider sweep. Normal
acceleration is at most +1 m/s² and braking at most -1.5 m/s². Turns and reversals
still need matching STOP/empty confirmation. Missing continuation, expiry, invalid
input, stale observations or attachment loss still cancel immediately. Profile
support is explicit; older constant-speed callers retain their behavior.

Movement supply now uses pieces up to 20 ms at a 50 Hz refill cadence, with a
24 cm frontier and at most 120 ms queued execution. An 80 ms delivery/frame reserve
fits inside the unchanged 200 ms lifetime; plan/observation ages and the loaded
clearance margin remain unchanged. Fresh evidence covers the normal slowing sweep.
Routes retain their braking endpoints instead of being replaced mid-ramp. Tiny
phase transitions that collapse in float32 are skipped by cruising or braking
slightly more gently while preserving real start speed and the exact endpoint.

A focused course-sized map reproduction initially cost about 95 ms per remembered
map read. An immutable dense memory cache reduced that read to under 1 microsecond;
removing per-capture Python cell allocations eliminated another command-loop cost.
The owned TCP adapter disables small-packet batching and re-arms prompt Linux
feedback acknowledgements. In the astar09 diagnosis, recorded feedback receive
age had median 0.95 ms, p95 1.55 ms and maximum 6.39 ms. Those figures are that
trace's observations, not whole-run timing guarantees. Planning remains synchronous;
no separate planner worker was needed for the final accepted runs.

Speed is checked against the Unity simulation clock as well as reported executor
speed. The Editor recorder's irregular wall-clock sampling produces short apparent
speed spikes (roughly 4 m/s in the final A*/D* traces) despite simulation-speed
peaks below 1.73 m/s. The analyzer reports both quantities rather than smoothing
away that measurement limitation. Maximum physical sample gaps were about
0.99 / 1.05 / 1.08 s, including startup; no continuous independent acceleration
or clearance measurement is claimed. The recording spectator retains its 25 m
far clip to reduce rendering load; this affects the view, not occupancy or physics.
Longer render distances have not been measured in these acceptance runs.

### Checks and retained attempts

- Complete final Noetic suite: **290 tests passed**, buffered unittest with ROS
  `/usr/bin/python3`, prepared workspace paths and NumPy 1.17.4.
- Required Pyright after the final runtime Python repair: **0 errors, 0 warnings**.
- Catkin rebuilt successfully for launch/endpoint integration. Unity 6000.6.0f1
  compiled the executor/recorder; the focused final smoke passed ramp integration,
  exact endpoints, physical sweeps, STOP, expiry and missing-continuation recovery.
- The focused self-review checked shared ROS/Unity profile assumptions, queue
  execution time, stream mutation ordering, immutable map replacement/reset,
  float32 phase boundaries, safe recovery and evidence interpretation. Concrete
  fixes were inspected and the affected checks rerun; no separate reviewer ran.
- All 13 changed/new Python files parsed; all 50 local documentation links/anchors
  and final whitespace checks passed. No shell source changed. No player build, CI run or
  autonomous pickup/place acceptance is claimed.

astar01–05 were stopped as unsuccessful development attempts. astar06 and astar07
arrived but failed smoothness; astar08 arrived with underruns; astar09 arrived but
failed combined analysis (an underrun and a coarse sample spanning a turn). astar10
and astar11 passed their then-current physical/smoothness checks but were superseded
by shared changes. heuristic01 arrived collision-free but had a late expiry stop;
astar12 arrived but had expiry and a float32-collapsed axial transition. These
remain separate evidence folders and are not counted as final accepted samples.
Physical recording was refined to each available frame rather than relaxing the
axial requirement. The final same-source set is astar13/heuristic02/dstar01.

Unity logs retain existing asset/rendering warnings and shutdown native
JobTempAlloc allocation warnings. No engine/cache repair was attempted or claimed.
Task-owned ROS, observer and Editor processes exited after the final run; ports
11311, 10000 and 10002 were checked closed. All raw evidence remains local/ignored.


## Recorded runtime comparison — 2026-12-14

These are three separate successful loaded A-to-B runs in the saved scene at the
configured 0.4 m/s speed. Durations use the independent physical analyzer's window
from first observed attachment through the final stopped observation. They include
travel, holds and STOP handshakes; they are not measurements of planner CPU time.

| Algorithm | Evidence under ROS1/build/milestone2/ | Loaded duration | Sampled distance |
| --- | --- | --- | --- |
| Heuristic | comparison-v2/heuristic01/ | 234.562 s | 77.589 m |
| A* | run04/ | 308.981 s | 83.692 m |
| D* Lite, repaired | dstar02/ | 311.055 s | 83.693 m |

All three traces were accepted, with zero contact/detachment/multi-axis samples
and a stopped, empty queue at arrival. Heuristic took 74.419 s (24.1%) less time
than A* and 76.493 s (24.6%) less than D* Lite in these examples. It also travelled
about 6.10 m less; route length explains part, not necessarily all, of the time
difference. D* Lite took 2.074 s (0.7%) longer than A*, with nearly identical
sampled distance.

This establishes the observed durations, not a reliable algorithm ranking. There
is only one accepted example per algorithm here, collected separately and at
different development checkpoints. Failed/interrupted attempts remain recorded
below and are not represented as successful samples. No matched repeated trial
set, variance estimate or comparable CPU-planning benchmark was completed. D*
Lite's intended search-reuse benefit has not established a whole-run speedup.
This comparison reuses existing traces; no extra simulation runs were started.

## D* Lite route-reanchor repair — accepted rerun

The rounded-feedback regression was reproduced before the repair: both positive
and negative 1 micrometre cross-track offsets returned a two-axis cached leg.
`DStarLite._remaining_route` now reuses a route only if every leg from the actual
confirmed position is exactly axial and swept-clear. Otherwise existing connector
construction rebuilds and clearance-checks the route from that position. It keeps
incremental search costs; controller one-axis validation and tolerances are unchanged.

Verification of the repair:

- All **67 affected Noetic tests passed** (D* Lite, controller, A*, local goals and
  launch), including the new positive/negative rounding regression. The complete
  265-test suite below is earlier evidence, not a full rerun of the repair.
- Required Pyright: **0 errors, 0 warnings**. Both changed Python files parsed.
- Replaying dstar01's original poses/occupancy produced valid axial routes after
  the fix; saved separately in `ROS1/build/milestone2/dstar-repair-replay.json`.
- The focused self-review checked the fallback's clearance and exact-axis checks,
  preserved search state and unchanged controller safeguards; document/link and
  whitespace checks passed. No Unity/scene/configuration change or new build was
  needed for this Python-only repair in the existing source-linked workspace.

**Fresh ROS/Unity rerun dstar02 passed.** Evidence under
`ROS1/build/milestone2/dstar02/` contains source snapshot/hashes, frozen tuning,
physical/navigation/occupancy records, logs, `summary.json`, `results.json` and
`repair-verification.json`. Source hashes matched after the run. The failed
dstar01 folder remains unchanged.

| Independent physical observation | Result |
| --- | --- |
| Unity recorder / analyzer | ARRIVED / accepted=true; both exit 0 |
| Physical samples | 3,105 |
| Loaded recording duration, including final stopped observation | 311.055 s |
| Sampled travel distance | 83.693 m |
| Final ROS position | (34, 119.493362, 2.79999995) m |
| Goal error | 0.006638 m |
| Contact / detachment / multi-axis samples | 0 / 0 / 0 |
| Final executor state | stopped, empty queue |
| Recorded non_axial_route holds | 0 |

Unity console/compiler checks reported zero errors during the run. The recorder
confirmed arrival with attachment and stopped/empty queue for its required dwell.
Task-owned Editor/observer/ROS exited; ports 11311 and 10000 were confirmed closed.
This establishes one loaded A-to-B pass after the repair. It does not establish
repeatability, comparative efficiency, continuous minimum clearance or autonomous
pickup/place. No further comparison campaign was started.

## First D* Lite physical attempt — failed, 2026-12-13

The user authorized one ROS/Unity run after the implementation checks. Evidence:
`ROS1/build/milestone2/dstar01/`, including source snapshot/hashes, configuration,
physical trace, navigation/occupancy records, Unity/ROS logs, `summary.json`,
`results.json`, `diagnosis.json` and `reanchor-probe.json`. Source hashes still
matched after the run. The saved course and tuning were not changed.

| Independent physical observation | Result |
| --- | --- |
| Analyzer accepted | false; exit 1 |
| Recorded physical samples | 2,138 |
| Loaded recording duration | 213.692 s, including the stalled observation period |
| Sampled travel distance | 25.837 m |
| Final ROS position | (34.125, 75.512001, 2.79999995) m |
| Remaining goal error | 43.988 m |
| Contact / detachment / multi-axis samples | 0 / 0 / 0 |
| Final executor state | stopped, empty queue |

The first persistent `non_axial_route` hold occurred at 78.375 s on the navigation
run clock, immediately after a turn STOP/reanchor. The pre-STOP command Y was
75.51200000000097; feedback Y was 75.51200103759766, a difference of about 1.04
micrometres. The drone remained safely stopped. The agent ended this stalled
attempt before the configured timeout; this is not an arrival or timeout pass.
Unity exited 1 by explicit request. The independent analyzer rejected the trace.

A focused replay using these poses, captured local occupancy and the normal
local-goal selector reproduced a READY path whose first leg changed X and Y.
`DStarLite._remaining_route` accepts the tiny cross-track discrepancy within its
1e-5 m proximity tolerance but inserts the actual start ahead of cached vertices
on the old line. `axial_direction` requires exactly one changing coordinate and
correctly rejects that leg. The live cached route was not itself logged, so the
replay establishes this defect and its consistency with the observed transition,
rather than a byte-for-byte reconstruction of all live planner state.

No production code or tuning was changed during the first run/report task. The
defect was unfixed at that checkpoint; the subsequent repair and regression are
recorded above. Do not count this failed run toward successful or comparative trials. Unity reported zero console
errors/compilation failure. Task-owned Editor, observer and ROS graph stopped;
ports 11311 and 10000 were confirmed closed.

## D* Lite integration — 2026-12-13

The third startup value `algorithm:=dstar_lite` is implemented. A* stays the
default; the existing launcher forwards selection, speed and optional dashboard.
D* Lite performs incremental fixed-height graph repair under full loaded clearance,
with the same local-goal scoring as A*. It does not invoke A* or fall back to it.

Executed checks:

- Final complete Noetic suite: **265 tests passed**, using buffered unittest and
  ROS `/usr/bin/python3`; NumPy 1.17.4 was verified in that interpreter. After the
  final controller type-narrowing guard, all **33 affected controller/launch tests
  passed**. The complete suite was not repeated after that guard.
- Final required Pyright: **0 errors, 0 warnings**.
- Catkin rebuilt successfully in the existing prepared workspace. New Python
  modules are included by the existing mapping package; no new node is installed.
- Changed Python parsed, and documentation link/anchor and whitespace checks
  passed. No shell, Unity C# or serialized scene changes were made.

New tests compare route reachability/cost on centered grid endpoints with an
independent BFS using the same loaded-edge geometry, including deterministic
random obstacle changes, moving starts, blocked/reopened edges, unknown cells,
changed bounds and off-root loaded clearance. Other cases cover off-grid axial
connectors, unchanged-map search reuse without a cached route, exact-goal/altitude
resets, shared budget exhaustion/resumption, intermediate-goal retention and
controller STOP, stale data, load/geometry, attachment and arrival boundaries.
Observer checks retain optional statistics and accept legacy status without them.

Initial runs exposed controller-fixture setup assumptions and introduced typing
diagnostics; these were corrected before the successful results above. The focused
self-review added explicit reset reasons and reduced temporary map-diff memory;
relevant checks were rerun after those fixes. Existing physical evidence below
belongs to A*/heuristic and cannot establish a D* Lite pass.

At this integration checkpoint physical acceptance had not been established.
The subsequent failed attempt and repaired dstar02 pass are recorded above; no
matched performance trial is established. Queue repairs are bounded, but full
snapshot comparison, clearance,
local-goal selection and route extraction still cost work. No speedup, shorter
travel, whole-cycle latency bound or repeatability is claimed.

## Selectable algorithm integration — implementation complete, evaluation deferred

A* and heuristic are selectable at startup; the default remains A*. The heuristic
uses fresh loaded corridors, latched axial bypasses, goal-directed lateral
preference and bounded physical-progress recovery without A* fallback.

**comparison-v2/heuristic01 passed in ROS/Unity:** ARRIVED and analyzer accepted=true.
2,341 physical samples, 77.589 m travel, 234.562 s including stopped observation,
8.53 mm goal error, zero contact/detachment/multi-axis samples, stopped with empty
queue. This is one heuristic pass, not the completed three-per-algorithm comparison.
heuristic02 was interrupted at the user's request. No new paired A* trial ran.
Historical run04 does not establish comparative performance against this run.

Checks: complete suite passed 230 Noetic tests before the last two refinements;
25 affected heuristic/controller/launch tests passed afterward. Final Pyright
reported zero errors/warnings. Catkin rebuilt; earlier parse/whitespace checks
passed. No Unity C#/scene changes were made for this integration.

Exploratory root heuristic01 safely failed no-progress. Its recovery counter
accumulated across successful earlier progress; recovery attempts now reset only
on new best physical goal-distance credit. diagnostic/heuristic01 was superseded.
comparison/heuristic01 was superseded after the trace showed long bypass detours
away from the goal: when both lateral corridors are safe, the new preference
reduces cross-track error; aligned ties retain RIGHT. Regression tests cover these
adaptations. Superseded/interrupted attempts are not passes.

All new evidence is local/ignored under ROS1/build/milestone2/. comparison-v2 has
source hashes, scene/environment identity, per-run tuning, independent physical
traces, navigation/occupancy timing records and logs. Reproduction drivers have
fixed output roots; preserve existing directories when continuing. Remaining
matched trials and metric aggregation are deferred by the user (2026-12-13).
No further tests or runs are requested now; do not resume automatically. This
deferral does not establish repeatability or comparative performance. Task-owned
services stopped.

## Earlier cleanup checkpoint — 2026-12-13

Cleanup and occupancy migration are implemented locally on `feat/milestone2`.
The loaded A-to-B milestone passed once in ROS Noetic + Unity 6000.6.0f1 in the
actual saved `TwoWarehouseDelivery` scene. Cleanup wrap-up checks and the focused self-review are complete. No autonomous pickup/drop-off, force-flight,
dynamic-obstacle or repeatability acceptance is claimed.

## Loaded navigation — run04

Evidence is local/ignored under `ROS1/build/milestone2/run04/`, with the Unity log
under `ROS1/build/milestone2/verification/run04-unity.log`. The verifier starts at
the saved root with a real package attached by premeasurement fixture setup.
ROS receives local collider occupancy and chooses the route; no diagnostic route
or manual intervention supplies navigation.

| Independent physical result | Measured value |
| --- | --- |
| Physical samples | 3,081 |
| Attached measurement duration, including final stopped observation | 308.981 s |
| Travel distance from sampled physical positions | 83.692 m |
| Start, ROS metres | (34, 50, 3) |
| Final, ROS metres | (34, 119.492302, 2.79999995) |
| Error from goal (34, 119.5, 2.8) | 0.007698 m |
| Reported contact samples | 0 |
| Detachment samples after attachment | 0 |
| Multi-axis sampled displacements above 1e-5 m | 0 |
| Final executor state | stopped, empty queue |
| Independent result / analyzer | ARRIVED / accepted=true |

`summary.json` was generated with `ROS1/tools/verify_warehouse.py`. Its exit code
is zero only when the physical trace passes its acceptance conditions. This is
one loaded-navigation run, not autonomous discovery/grasp/placement. Minimum
continuous clearance was not independently reduced to a scalar; the controller
checks its margin-expanded loaded envelope against fresh occupancy and Unity
independently checks physical collider sweeps/contact.

A separate 15-second transport sample during run04 recorded 138 captures, median
receive age 0.01064 s, maximum 0.05322 s and maximum receive gap 0.15752 s.
This sample is not a whole-run timing guarantee. Raw sample, observer output and
physical trace remain in the run directory.

## Preserved camera, package and protocol smoke — smoke03

`ROS1/build/milestone2/smoke03/` records a passing rendered-Editor smoke with an
endpoint-only ROS graph and no movement controller. `result.txt` reports:

- Saved scene references valid and real fixture attachment established.
- Synchronized 800 × 600 RGB8, metric depth, intrinsics and camera pose passed
  production frame validation. Recorded payloads were 1,440,000 RGB bytes and
  1,920,000 depth bytes; observed age was 0.2145 s.
- Unity rejected wrong-session and diagonal motion. A valid axial restart queued
  one segment; expiration prevented that segment from moving the drone.
- Real release restored package gravity/nonkinematic state; physical reset
  retired ownership and incremented reset identity.
- A real Unity snapshot decoded in ROS as 24,576 cells and 23 assembly boxes.

This does not establish YOLO inference, stable grasp localization or physical
placement in B. Normal HDRP camera acquisition requires a rendered Game view.

## Failed attempts and fixes

Keep these attempts under the new milestone root; do not count them as passes.

- `run01`: fixture positioned the package before jaw closure and gravity let it
  fall during the wait. Corrected order closes jaws, then positions/attaches the
  package before measurement.
- Initial scene validation detected a saved reference to the retired obstacle
  sensor. Removed its MonoBehaviour and prefab-added-component reference, along
  with the disabled hard-coded flight component.
- `run02`: timestamp sampling before lock acquisition caused repeated feedback
  holds. Clock sampling moved inside the lock. Snapshot ingestion was reduced
  from per-cell NumPy/Python conversion to bulk index/state replacement.
- `run03`: reached B without reported contact but failed exact arrival and timed
  out. A recorded grid showed the B goal free. Reproduction exposed the tiny
  difference between applied float32 height 2.79999995 and goal 2.8: an axial
  connector treated it as a vertical change. Fixed-height goals now retain the
  applied altitude within 1e-5 m; a regression test protects that case.
- `smoke01`: batch mode lacked a normal Game-camera render opportunity, so camera
  acquisition timed out. `smoke02` reused the endpoint graph and did not produce
  frames. Fresh graph plus rendered Editor/Game view passed as `smoke03`.

## Checks

The following checks actually ran:

- Complete surviving suite: **217 Noetic tests passed without skips** at the
  start of wrap-up. A later **71-test affected selection passed** after splitting
  geometry/load STOP regressions and removing unused legacy mission publications.
  The full suite was not rerun after those final changes.
- Required final Pyright: **0 errors, 0 warnings**.
- Catkin rebuilt successfully with the retired nodes, native ray extension and
  unused nav_msgs dependency removed.
- Unity 6000.6.0f1 final compilation completed with `failed=false`, no compiler
  errors, and console ground truth reported zero errors. Saved scene validation
  passed, the scene remained clean, and the sole enabled build scene is
  `TwoWarehouseDelivery`. The stale template default scene was corrected too.
- New `WarehouseVerification.ValidateOccupancy()` ran the production cell query
  in an isolated unsaved scene. Empty space, self exclusion, trigger exclusion,
  external package interior, a 1 cm wall crossing a cell edge, an outside-boundary
  control, convex closed-mesh interior and nonconvex mesh surface controls passed.
  A wholly enclosed cell inside a nonconvex cube mesh was **free**: nonconvex
  triangle meshes are surfaces in this interface, not filled solid volumes.
- Dashboard JavaScript render check passed (`node --test
  ROS1/tests/test_dashboard_render.mjs`).
- All 23 changed/new Python files parsed; all four affected shell scripts passed
  `bash -n`. Deleted Unity GUIDs have no surviving serialized/source references.
  All 40 local Markdown links/heading anchors across 13 current documents and
  final whitespace checks passed.

The first wrap-up test invocation incorrectly replaced ROS's PYTHONPATH and
selected a nonexistent HTTP module; it failed import discovery. The corrected
Noetic environment preserved ROS paths and produced the successful results above.

The Editor log `verification/final-unity.log` also contains one non-fatal native
asset-cache allocator error during `AssetDatabase.GetDependencies`, with a stack
through UDS/artifact dependency loading. The query returned 335 dependencies;
subsequent scene/occupancy controls and console checks passed. No engine/cache
repair was attempted or claimed. Existing obsolete-API warnings remain.

The physical run04 and rendered smoke03 results above are **reused evidence**.
Final changes add assembly-transition stopping and remove unused publications;
fixed-assembly route calculations and collider-query semantics are preserved.
No new full flight, rendered camera run, GitHub Actions job or player build was
performed at wrap-up.

From the root in sourced Noetic, keep the package, tools, tests and existing
endpoint source on PYTHONPATH; use ROS `/usr/bin/python3` with NumPy:

```bash
/usr/bin/python3 -m unittest discover -s ROS1/tests -b
```

From the host root, `bash ROS1/scripts/run_typecheck.sh` enters the configured
Noetic environment. Build/physical recording commands are in [README](../README.md)
and [operations](operations.md). No GitHub Actions result or player build was
observed during this task.

## Supported boundaries and later verification

The cleanup self-review is complete. Load or geometry changes now clear the route,
issue STOP, wait for matching stopped feedback, reanchor at the confirmed position
and then replan. Independent regressions cover changed boxes and changed load
with identical boxes. This does not establish the later pickup/place workflow.

Occupancy follows physical collider semantics. Box and convex mesh interiors are
occupied; arbitrary nonconvex mesh interiors are not filled. Use box/convex solid
colliders when an object must exclude its entire interior. Filling every mesh's
bounds would incorrectly block usable warehouse interiors. The current controls
establish this boundary rather than guaranteeing arbitrary volumetric meshes.

Shared warehouse assets and the referenced Player prefab remain. The scene's
335 dependencies, runtime Resources loads, remaining scripts, serialized deleted
GUID references and render-pipeline settings were inspected. URP global settings
still have a GraphicsSettings reference, so that dependency was retained. This
was a focused retirement audit, not removal of every unused art-library asset.

Minimum continuous scalar clearance, whole-run timing, repeated fresh-start
success, dynamic obstacles and autonomous visual pickup/place remain unverified.

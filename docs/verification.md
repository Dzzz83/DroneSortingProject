# Verification and recorded results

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

# Verification and recorded results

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

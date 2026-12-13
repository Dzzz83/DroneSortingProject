# Handoff — selectable occupancy navigation

## Current instruction and scope — 2026-12-14

**Further physical simulation runs and algorithm comparison remain deferred by
the user. Do not resume them automatically.** Cleanup and selectable A*/heuristic
implementation are complete for the current scope, with one recorded physical
pass for each algorithm. Repeatability and comparative performance are unproven.
Do not automatically start pickup integration or deferred physical trials.

Latest request: update documentation/handoff with the recorded three-algorithm
runtime comparison and publish the accumulated work to GitHub. D* Lite and its
route-reanchor repair are implemented: cached routes require exact axial legs
from the confirmed position; otherwise connectors are rebuilt and clearance-checked
without clearing search costs or relaxing controller safeguards. All 67 affected
Noetic tests passed after the repair, required Pyright had zero errors/warnings,
and the original recorded-input replay passed. No runtime code changed during
this documentation/publication task; valid checks and physical evidence are reused.

Fresh `ROS1/build/milestone2/dstar02/` **passed**: recorder ARRIVED, independent
analyzer accepted=true, Unity/analyzer exit 0. Travel 83.693 m, loaded duration
311.055 s including stopped observation, 6.64 mm goal error, zero contact,
detachment, multi-axis samples or non_axial_route holds; stopped with empty queue.
Source hashes matched. See [verification](verification.md) for exact evidence.
The failed dstar01 trace is preserved unchanged. One repaired pass is not
repeatability or a controlled efficiency comparison. No pickup/place was attempted.
Task-owned Editor/observer/ROS stopped; ports 11311 and 10000 were checked closed.
Further trials and the original matched comparison are not automatic next steps.

## Read first

- [Project context](project_context.md): current source and ownership map.
- [PLAN](PLAN.md): implemented algorithm work and explicitly deferred evaluation.
- [Verification](verification.md): measured results, failures, checks and gaps.
- [Architecture](architecture.md) and [operations](operations.md): contracts and commands.
- [CLEANUP_PLAN](CLEANUP_PLAN.md): completed retirement scope.

## Implemented system

Unity supplies ideal local collider occupancy; ROS owns mapping, planning, loaded
clearance and the sole movement publisher. Grid: 8 × 8 × 6 m, .25 m cells,
32 × 32 × 24, requested 10 Hz. ROS `(X,Y,Z) = Unity (X,Z,Y)` metres, Z up.
Static map memory supports A* and D* Lite search; fresh local free evidence must cover the
complete loaded stopping sweep. Fixed heading and axial legs remain mandatory.

The supported scene is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.
From the repository root:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar
# Alternative for a separately started run:
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic
# Third selection; one physical pass after the route-reanchor repair:
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite
```

These are supported operations, not instructions to launch now. Selection is
read once at startup; A* is the default. YAML tuning is in
`ROS1/package/config/navigation.yaml`; speed stays a launch argument. Optional
`dashboard:=true` is an observer. No in-flight switching or A* fallback in heuristic
mode. `MotionController` owns the shared envelope and authorization/execution;
`mapping/heuristic_planner.py` supplies axial corridor/bypass decisions without
search. Navigation status records algorithm, tuning and planning duration.

Heuristic integration retained bypass latching, opening detection and recovery.
Two concrete fixes followed physical investigation: recovery attempts now reset
on genuine new best physical progress, while retracing earns no credit; when
safe, lateral preference reduces cross-track error toward the goal rather than
always taking a long preferred-side detour. Aligned ties retain RIGHT. Focused
regressions cover both changes. Rule-based avoidance can still trap or oscillate
in other layouts; the passing run is not a completeness guarantee.

## Recorded evidence and checks

- **Heuristic:** `ROS1/build/milestone2/comparison-v2/heuristic01/`: ARRIVED,
  independent analyzer accepted=true, 2,341 samples, 77.589 m, 234.562 s including
  final stopped observation, 8.53 mm goal error, zero contact/detachment/multi-axis
  samples, stopped with empty queue. `results.json` records Unity exit 0.
- **A* baseline:** `ROS1/build/milestone2/run04/`: 83.692 m, 308.981 s, 7.7 mm goal
  error, zero reported contacts/detachment, stopped/empty. This older run and the
  heuristic pass are not a controlled comparative performance result.
- **Preserved camera/package/protocol:** rendered smoke03 passed RGB-D matching,
  actual attachment/release/reset, wrong-session/non-axial rejection and expiry.
  No YOLO inference or autonomous pickup/place was established.
- **D* Lite:** dstar02 passed as described above; dstar01 is a preserved failed
  attempt, not part of the accepted-run runtime table.
- **ROS checks:** 265 tests passed before the final controller type-narrowing guard;
  afterward all 33 affected controller/launch tests passed. After the reanchor
  repair all 67 affected planner/controller/local-goal/launch tests passed.
  Final Pyright: zero errors/warnings. Catkin rebuilt at integration; Python-only
  repair needed no new build. No full-suite rerun on the repaired source is claimed.

Recorded loaded durations: heuristic **234.562 s**, A* **308.981 s**, repaired
D* Lite **311.055 s**. Heuristic took about 24% less time and travelled about
6.10 m less. D* Lite took 2.074 s (0.7%) longer than A*. These are separate runs,
not a matched repeated comparison or a CPU-planning benchmark; neither a reliable
ranking nor a D* Lite efficiency advantage is established. The
[verification comparison](verification.md#recorded-runtime-comparison--2026-12-14)
owns the table, calculation scope and qualifications.

Root heuristic01 failed no-progress. diagnostic/heuristic01 and
comparison/heuristic01 were superseded; comparison-v2/heuristic02 was interrupted
at the user's pause before producing a physical trace. None counts as a pass.
The originally proposed two additional heuristic passes, three fresh A* runs and
full matched-trial metric aggregation remain **deferred**, not automatic wrap-up.

Evidence is local/ignored under `ROS1/build/milestone2/`. comparison-v2 contains
source/environment/scene hashes, tuning, physical/navigation/occupancy records and
logs. One-off drivers under `reproduction/` have fixed roots and refuse existing
output; preserve them as evidence and never overwrite run folders.

## Preserved boundaries and later work

Force-flight, surround cameras, LiDAR/front sensing, depth-ray mapping, native
ray extension, legacy demos and study tools were removed. Retain one package
RGB-D camera, YOLO/localization code, package/gripper mechanics, optional dashboard
and all command safeguards. The package is attached by fixture before measurement;
this is loaded navigation, not autonomous pickup or delivery.

Future pickup/place work needs visual discovery from a known pickup-area hover
point, alignment/grasp/lift, scoped intended package/support contacts, changed-load
revalidation, release/settling and withdrawal. It awaits a new user instruction.

Box/convex collider interiors are occupied; nonconvex meshes contribute surfaces,
not filled interiors. Shared art assets, the referenced Player prefab and URP
settings were deliberately retained. Minimum continuous scalar clearance,
whole-run timing guarantees, repeatability, dynamic obstacles and full delivery
remain unverified. Verification.md records a non-fatal native Unity asset-cache
error during earlier dependency inspection; no engine repair is claimed.

## Workspace and external state

Publication branch: `feat/milestone2`; previous pushed checkpoint
`fdbd21f1f772620068f02788b5be21fa84b14dfb` contains cleanup and the original two
algorithms. This handoff accompanies the D* Lite implementation, repair, regression
tests, research, planning and runtime comparison in one publication commit. Use
`git log -1` and `git status --short --branch` to identify the checkout's exact
publication commit and any later local changes. The pre-cleanup backup remains
`experiment/front-side-sensors`. Stay on the current branch and preserve changes.

Raw traces, source snapshots and one-off reproduction drivers remain local/ignored
under `ROS1/build/milestone2/`; they are not part of the GitHub source publication.
Their measured outcomes and limitations are preserved in verification.md. A fresh
clone can read these records but will not contain the raw evidence directories.
The user will supply the next task. Do not start new trials, pickup/place work,
comparisons or another publication without a new instruction.

The task-owned driver, graph, observer and Editor were stopped at the pause;
ports 11311 and 10000 were checked closed then. No task sessions remain open.
Recheck mutable state only if needed for a newly authorized task. No detector
service was started. Active Catkin workspace, endpoint, environments and weights
remain. Obsolete ignored evidence roots were deleted with authorization without
upload; see CLEANUP_PLAN.md for the inventory. Current milestone evidence remains.

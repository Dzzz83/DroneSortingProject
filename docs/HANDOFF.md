# Handoff — selectable occupancy navigation

## Current instruction and scope — 2026-12-13

**Further testing, simulation runs and algorithm comparison are deferred by the
user. Do not resume them automatically.** Cleanup and selectable A*/heuristic
implementation are complete for the current scope, with one recorded physical
pass for each algorithm. Repeatability and comparative performance are unproven.
The user will provide the next task; do not automatically start pickup integration.

Latest request: update documentation and handoff with that deferral. No runtime
code changes or new tests/runs were needed for this documentation update.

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
Static map memory supports A* search; fresh local free evidence must cover the
complete loaded stopping sweep. Fixed heading and axial legs remain mandatory.

The supported scene is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.
From the repository root:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar
# Alternative for a separately started run:
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic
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
- Complete suite: 230 Noetic tests passed before the final heuristic refinements;
  afterward all 25 affected heuristic/controller/launch tests passed. Final
  Pyright: zero errors/warnings. Catkin rebuilt. Earlier Python parse/whitespace
  checks passed. No Unity C#/scene changes were needed for algorithm integration.
  Do not describe the complete suite as rerun on the final refinements.

Root heuristic01 failed no-progress. diagnostic/heuristic01 and
comparison/heuristic01 were superseded; comparison-v2/heuristic02 was interrupted
at the user's pause before producing a physical trace. None counts as a pass.
The originally proposed two additional heuristic passes, three fresh A* runs and
metric aggregation are now **deferred**, not required automatic wrap-up.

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

Branch `feat/milestone2`, HEAD `2de6c7267e0f9106ddd54b8d26e5643915e2e77d`.
All cleanup, algorithm, config, tests, docs and Unity metadata changes remain
uncommitted. The pushed pre-cleanup backup is `experiment/front-side-sensors`.
Do not discard the dirty tree, switch branches or commit/push without instruction.

The task-owned driver, graph, observer and Editor were stopped at the pause;
ports 11311 and 10000 were checked closed then. No task sessions remain open.
Recheck mutable state only if needed for a newly authorized task. No detector
service was started. Active Catkin workspace, endpoint, environments and weights
remain. Obsolete ignored evidence roots were deleted with authorization without
upload; see CLEANUP_PLAN.md for the inventory. Current milestone evidence remains.

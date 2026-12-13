# Selectable A* and occupancy-based heuristic avoidance

## Agreed direction — 2026-12-13

This task recovered the historical rule-based heuristic, adapted it to ideal
occupancy, and supports selecting either `astar` or `heuristic` **at the start of each run**.
Keep the current mapping, loaded-clearance and execution architecture. Selection
stays fixed until the ROS process exits; there is no in-flight switch or automatic
fallback to the other algorithm.

**Status: algorithm implementation complete for the current scope; further
running, testing and comparison deferred by user on 2026-12-13.** Both startup
selections work. One final-source heuristic run passed under
`comparison-v2/heuristic01`; historical run04 is the A* baseline pass. These are
separate runs, not a controlled performance comparison. The remaining matched
trials and metric aggregation are optional deferred work, not a prerequisite for
moving on. Do not resume them automatically. See [verification](verification.md)
for executed checks and limitations.

Cleanup and one loaded A-to-B A* run are complete locally. See
[verification](verification.md) for measured results and limitations,
[CLEANUP_PLAN](CLEANUP_PLAN.md) for the completed retirement scope, and
[architecture](architecture.md) for implemented contracts. This task supersedes
retirement of the heuristic decision logic only; old sensors, force flight,
launchers and command publishers remain retired.

## Goal and acceptance criteria

Both algorithms must run in the actual `TwoWarehouseDelivery` scene using the
same occupancy input, physically attached package, destination, geometry, speed
and execution limits. ROS remains the sole planning/movement authority; Unity
supplies observations and performs physical execution without selecting routes.

The supported commands, from the repository root, are:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic
```

Omitting `algorithm` preserves A* as the default. Accept only these two exact
values; reject unsupported values before publishing movement. Read selection
once at startup, log it, and include it with effective tuning in run records.
Editing a ROS parameter or YAML during a run must not change its algorithm.
`dashboard:=true` and `speed:=0.4` remain independent options.

Implementation requirements (implemented, with verification limits below):

- Both selections instantiate the intended planner through one launcher and one
  movement controller. Heuristic execution neither invokes A* nor silently falls
  back to it. Invalid selection/configuration fails clearly before motion.
- The heuristic handles direct progress, a blocked forward leg, persistent lateral
  bypass, a usable opening, blocked sides and bounded recovery using occupancy.
  Unknown, stale or malformed observations never imply free space.
- Both algorithms preserve fixed heading, axial movement, matching STOP before
  turns/reversals, session/reset/order/expiry safeguards, and full loaded sweeps.
- Each algorithm reaches B with actual attachment, no reported contact, and a
  confirmed empty stopped queue in recorded ROS/Unity trials. A terminal status
  alone is insufficient. Preserve unsuccessful trials and report their causes.

Repeatability and performance evaluation are deferred. The original proposal
was three fresh-start trials per algorithm under the conditions in step 4.
That set is incomplete and establishes no comparative performance conclusion;
the user explicitly set it aside without requesting further runs.

## Existing components and recovery source

| Responsibility | Existing source / proposed change |
| --- | --- |
| Launch and forwarding | `ROS1/package/launch/warehouse.launch`, `ROS1/scripts/run_warehouse.sh`; add one launch argument, preserve forwarding |
| Occupancy input and static memory | `mapping/occupancy.py`; reuse validated snapshots and memory policy |
| A* route and local goals | `mapping/local_planner.py`, `mapping/local_goals.py`; preserve existing behavior behind a small adapter |
| Rule-based avoidance | Recover rules from Git; propose `mapping/heuristic_planner.py` using occupancy directly |
| Sole movement owner | `control/motion_controller.py`; select planner once, retain shared authorization/execution |
| Clearance and protocol | `mapping/clearance.py`, `control/trajectory_execution.py`, `approved_trajectory.py`; shared by both algorithms |
| Tuning | Proposed `ROS1/package/config/navigation.yaml`; separate `astar` and `heuristic` namespaces |
| Run observation | `interfaces/run_observation.py`, `dashboard/observer.py`, `dashboard/metrics.py`; report algorithm separately from occupancy source |
| Physical acceptance | `Unity/Assets/Editor/WarehouseVerification.cs`, `ROS1/tools/verify_warehouse.py`; retain independent observations |

ROS abbreviated module paths use `ROS1/package/python/drone_sorting/`.

Recover selectively from commit `2de6c7267e0f9106ddd54b8d26e5643915e2e77d`
on the backed-up `experiment/front-side-sensors` branch. Read its
`control/heuristic_avoidance.py` and `ROS1/tests/test_heuristic_avoidance.py`
with `git show`; do not switch branches or restore the old controller wholesale.

The inspected heuristic uses FORWARD/LEFT/RIGHT/HOLD, a latched bypass direction,
minimum opening width, divergence detection and a preference flip after insufficient
measured progress. Its historical defaults include 2.5 m safe distance, 4 m opening
width, 2.5 m divergence, 0.5 m progress credit and 30 s no-progress intervals.
Those values are historical reference, not validated occupancy defaults. Its
seven-distance input, `-1` clear convention, target-relative diagonal repulsion
and command-position progress are unsuitable for direct restoration.

## Shared architecture and algorithm boundary

Flow: Unity occupancy → `OccupancyMap` → selected planner → shared fresh-sweep
approval → `TrajectoryExecution` → Unity executor/physical feedback.

Use a small common planner contract, such as `plan(start, destination, now,
evidence) -> PlanResult` plus `reset()`. READY returns an axial path beginning at
the supplied command frontier; HOLD/FAILED returns a reason without motion.
Provide actual physical feedback and monotonic active-travel timing separately
for stateful progress tracking. Queued endpoints must not count as measured progress.
Both planners receive the same destination and observation access. A* may continue
using remembered cells for search; heuristic history records its own decisions.
Only fresh local evidence authorizes movement for either algorithm.

`MotionController` currently constructs `LocalGoalPlanner(LocalPlanner(...))`
and accesses `self.planner.planner.envelope`. Move envelope ownership to the shared
controller/clearance boundary so either planner can be selected without imitating
the A* object's nested structure. Keep arrival checks, float32 height normalization,
vertical altitude-alignment leg, short segment generation and STOP reanchoring
shared. Do not introduce a second ROS movement publisher or a plugin framework.

Do not pass heuristic decisions through `LocalGoalPlanner`: it performs reachability
search and invokes A*. The heuristic should choose its own bounded local axial
leg toward the same final destination using its rules. Shared geometry/clearance
queries are permitted; shared A* route selection is not a heuristic implementation.

### Occupancy-based heuristic decisions

- Use explicitly free **swept loaded corridors**, not rays or cell-centre distances,
  to evaluate candidate forward and lateral movement. Derive usable lookahead from
  current bounds minus actual envelope and margin. Treat space beyond that bound
  as unknown, never as an unlimited clear reading.
- Resolve horizontal progress onto one world axis at a time. Select the larger
  remaining horizontal goal component, with deterministic Y-before-X ties. Define
  right/left as the perpendicular horizontal axes relative to that chosen leg;
  do not rotate the vehicle. Latch this reference during a bypass so a changing
  goal bearing cannot flip its meaning on every update.
- Prefer a safe forward leg; when blocked, choose the preferred safe lateral side,
  otherwise the safe alternative. When both are free and a lateral leg reduces
  existing cross-track error, prefer that goal-directed tangent; aligned ties
  retain RIGHT. HOLD when neither side is authorized. Retain
  the chosen bypass until an opening/divergence/recovery rule releases it.
- Measure a usable opening along confirmed physical lateral displacement, requiring
  continuing fresh forward clearance. A blocked/unknown forward corridor resets
  opening accumulation. Select opening/step thresholds consistent with the loaded
  envelope and the 8 m window; do not copy the old 4 m gap threshold blindly.
- Credit new best physical goal-distance progress by a configured amount. Pause
  recovery timing during stale-data, transport and STOP-handshake holds. Count
  fresh, valid algorithm-blocked decisions toward recovery so a dead end cannot
  HOLD forever. Flip preference on a bounded no-progress interval; cap recovery
  attempts and terminate with an explicit trapped/no-progress reason before the
  trial timeout. Repeated oscillation/retracing is not new progress.
- Reset heuristic state on destination, session/reset, or load/geometry changes.
  Clear the issued route on STOP reanchoring, but preserve bypass/recovery history
  across routine turn STOPs; otherwise every axial turn would restart avoidance.
  Assembly changes still require the existing confirmed STOP before replanning.

### Configuration and safeguards

`warehouse.launch` owns `algorithm` (default `astar`) and loads the proposed YAML.
Use private ROS parameters for tuning. Keep `speed` in the launch arguments; do
not duplicate it or algorithm selection in YAML. There is no live parameter polling. Validate the selected
algorithm's finite positive distances, bounded step/lookahead, timing and recovery
limits before movement. Include units and descriptions in the file. Freeze final
heuristic numeric defaults after focused geometry tests, before physical trials.

Preserve the 8 × 8 × 6 m grid, .25 m cells, requested 10 Hz, ROS
`(X,Y,Z) = Unity (X,Z,Y)` metres, Z up, .25 m exposed-face margin and rectangular
loaded geometry. Preserve .35 s plan age, .5 s observation/feedback age, 200 ms
segment lifetime, 5 cm outstanding queue bound and 25 cm lead ceiling. Neither
planner can relax these constraints to make progress. Cameras remain off during
loaded trials. Nonconvex meshes retain the documented surface-only semantics;
use existing physical colliders without changing the course to favor either mode.

## Ordered implementation and verification

### 1. Recover rules and establish the planner boundary — implemented

Extract the useful historical decisions and regression scenarios; document any
intentional adaptation to occupancy, world-axis legs and physical progress.
Introduce the small shared contract/A* adapter and remove the controller's nested
envelope dependency. Keep default A* behavior unchanged. Map planner HOLD to a
safe stop and FAILED to a terminal failure with STOP and its recorded reason,
rather than retrying a trapped result until the global timeout. Add reset and
physical progress hooks only where the stateful heuristic requires them.

**Verify:** retained A*/local-goal/clearance/controller tests, float32 arrival,
axial connectors, STOP/expiry/reset and load-change regressions. Imports of the
algorithm logic must not require ROS or Unity processes.

### 2. Implement and test the occupancy heuristic — implemented

Implement deterministic axial decisions, bypass latching, corridor queries,
opening detection and bounded recovery. Adapt meaningful historical tests to
explicit free/occupied/unknown grids and physical positions. Add focused cases
for wall beyond one window, a corner, narrow passage, blocked sides, dead end,
oscillation, moving window, subthreshold progress and interrupted observations.
A trapped case may fail safely; do not claim the heuristic is a complete planner.

**Verify:** all returned READY legs fit the declared envelope/observed region;
unknown corridors cause HOLD; progress and opening width come from measured
positions; routine STOP preserves bypass memory; destination/run/assembly changes
reset it. Heuristic tests must detect accidental calls into A*.

### 3. Wire launch-time selection, tuning and observation — implemented

Add the launch argument and selected-planner construction. Load tuning once,
validate it, and retain the existing launcher. Label navigation status and run
metadata with `algorithm` and effective tuning while retaining `occupancy` as the
observation source. Update dashboard consumers only as needed to display/record
those distinct fields. Do not overload the existing `avoidance_mode=occupancy`
field without inspecting its consumers and maintaining consistent meaning.

**Verify:** omitted/explicit A*, explicit heuristic, invalid value, invalid tuning,
independent speed/dashboard options, and unchanged selection after runtime parameter
edits. Assert one endpoint and one movement publisher in both launch resolutions.
Update README/operations/architecture/context/handoff with implemented commands;
do not describe this plan's example commands as supported before they work.

### 4. Run matched physical trials and record comparison — deferred

**Not active work.** The user deferred further tests, runs and comparison. The
procedure below is retained for a future explicit request; do not start it as
automatic wrap-up. Two additional heuristic passes and three fresh A* trials
would complete the originally proposed set.

Use fresh ROS graphs and Unity Play sessions. Before trials, verify the loaded
start and freeze YAML values and source revision/worktree identity. Run three
attempts per algorithm without manual routes or steering, keeping failures.

| Condition | Fixed baseline |
| --- | --- |
| Scene / load | Saved `TwoWarehouseDelivery`; real fixture-attached package |
| Start / destination | ROS (34,50,3) → (34,119.5,2.8) m |
| Transit / speed | 2.8 m horizontal transit; 0.4 m/s |
| Arrival | Controller radius .025 m plus stopped/empty queue |
| Physical acceptance | .05 m goal radius, stopped/empty for two seconds; no contact/detachment |
| Timeout | Existing 600 s controller / 660 s independent verifier |

Record selected algorithm, tuning, run identity, physical outcome, path length,
time, contacts, attachment, holds/reasons, decision/planning time, occupancy age
and update gaps. Measure comparable quantities for both; A* expansion counts are
algorithm-specific. Report sampled envelope clearance if instrumented as sampled,
not continuous minimum clearance. Existing run04 remains historical A* evidence,
not a new paired trial or proof of heuristic success. Publish a concise comparison
in verification.md with failures and measurement gaps visible.

**Checks during implementation:** use readable-code and one focused self-review.
Use project-verification for affected buffered unittest selections in sourced
Noetic with ROS `/usr/bin/python3` and NumPy, and run
`bash ROS1/scripts/run_typecheck.sh` after Python changes. Rebuild Catkin for
launch/install changes; `bash -n` for changed shell. Compile in Unity 6000.6.0f1
only if C#/serialized setup changes. ROS/Unity physical trials establish integration;
unit fixtures alone do not. Reuse unaffected checks instead of rerunning retired
sensor experiments.

## Later mission work and boundaries

The current completed scope covers algorithm selection and occupancy heuristic
integration with one physical heuristic pass. Matched loaded-navigation evaluation
is deferred by user instruction. It does not authorize restoring old obstacle sensors,
force flight, runtime switching, dynamic-obstacle research, detector retraining,
committing or pushing. Stay on `feat/milestone2` and preserve the uncommitted cleanup.

After this task, integrate visual pickup and placement: navigate to a known
pickup-area hover point; discover the unknown package position with the retained
RGB-D/YOLO path; align, descend, grasp, confirm attachment and lift; carry to B;
lower, release, confirm same-run detachment/settled containment and withdraw.
Retain scoped intended package/support contacts, revalidate changed geometry, and
keep a released package as an obstacle. Bounded detection/grasp failures must hold
or fail safely. Fixture-loaded navigation never counts as autonomous pickup/delivery.

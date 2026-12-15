# Selectable occupancy navigation

## Manual planning measurements — documented 2026-12-14

The user's latest manual logs were analyzed and documented. D* Lite used 7.54%
less total planning time than A* (715.588 versus 773.943 ms), with fewer calls
and a 3.62% slower average call. Both logged ARRIVED. See
[latest comparison](planning-comparison.md#latest-manual-comparison--2026-12-14).
This is log evidence, without independent physical acceptance for those sessions;
it does not establish repeatability. No new runs or implementation are active.

## Longer safe heuristic legs — 2026-12-14

The user authorized this focused plan and its execution:

1. Extend forward legs within current observed loaded clearance, up to the
   destination or 4 m (the runtime A*/D* Lite local-goal radius).
2. Preserve short lateral bypass decisions so opening detection is retained.
3. Reuse the shared acceleration/braking, fresh stopping-sweep approval and
   stop-before-turn behavior without changing A* or D* Lite.
4. Verify boundaries and safeguards with focused Noetic checks/typecheck, then
   one loaded heuristic ROS/Unity trial with the dashboard and 2 m/s ceiling.

Complete: 107 focused tests passed; required Pyright has zero errors/warnings.
One loaded physical/speed-profile trial passed on the current course, with a
1.643 m/s peak. See [verification](verification.md#longer-safe-heuristic-legs--2026-12-14).
This scope does not include changing the course, tuning other algorithms,
running a new comparison campaign, or publishing.

## Right-side cargo and manual testing — previous scope, 2026-12-14

Existing forklift and palletised cargo groups were moved from the left side into
the right corridor after the user's manual heuristic screenshot showed a long
unobstructed bypass. The scene-only edit is complete; dashboard exports were
updated afterward. No clearance or demo test ran on this final layout, by request.
The user will test manually; do not start runs automatically. Keep normal route
reuse, planner behavior, load and safety settings unchanged. No temporary blocker
or controlled/replay benchmark is requested. See [verification](verification.md#right-side-cargo-relocation--2026-12-14)
and [manual commands](operations.md#manual-dashboard-comparison).

## Staggered yard layout — completed 2026-12-14

The user authorized rearranging existing obstacles into staggered groups, checking
loaded clearance and scene references, and saving the scene without running demos.
Three cargo groups moved; their sizes and colliders are unchanged. No new
obstacles were needed. Dashboard maps match the revised scene. Edit-mode reference
and loaded-sweep checks passed. See [verification](verification.md#staggered-yard-layout--2026-12-14).
The agent did not run this layout in Play mode. The user later supplied a manual
heuristic screenshot and requested the right-side edit above. Previous accepted
trials apply to the original arrangement; the initial clearance checks do not
validate the subsequent right-side edit.

## Planning-time comparison — completed 2026-12-14

The user authorized a simple comparison in the current warehouse: add complete
planner-call measurements, verify them, run A* and D* Lite once each with the
same scene/load/start/goal and `speed:=2.0 dashboard:=true`, then document results.
This scope is complete. Each accepted run made 53 planning calls. A* used
742.103 ms total; D* Lite used 735.257 ms (0.92% less). Both passed physical and
speed acceptance. This pair does not establish a reliable performance ranking.
See [planning comparison](planning-comparison.md) for exact results and checks.
Further runs, obstacle changes and the older repeated campaign are not automatic
next steps; no commit/push was included.

## Next implementation — smooth movement up to 2 m/s, planned 2026-12-14

**Status: implemented; one final physical and smoothness pass accepted per algorithm.**
The user requested this plan for smoother loaded navigation with a 2 m/s ceiling,
then one successful ROS/Unity run for each algorithm with the dashboard enabled.
Reliability and smoothness take priority over reaching maximum speed. This
scope is complete; the older matched comparison campaign remains deferred.
The user subsequently instructed implementation, including the three acceptance runs.

### Goal and acceptance

- Treat `speed` as a ceiling: accelerate gradually on clear straight legs, slow
  before turns and arrival, and use lower speeds when route length or update
  timing prevents reliable faster movement. Use one shared policy for all planners.
- Keep default A* and default 0.4 m/s. The new acceptance runs explicitly select
  `speed:=2.0 dashboard:=true`; no runtime algorithm switching or fallback.
- Obtain one independently accepted real fixture-loaded A-to-B run each for A*,
  heuristic and D* Lite. Require attachment throughout, zero observed contacts,
  axial execution, and stopped arrival with an empty queue. Preserve the existing
  0.025 m controller tolerance, 0.05 m verifier radius and two-second arrival dwell.
- Verify actual speed changes and pauses alongside arrival. A pass alone does
  not establish smoothness. Short legs may remain slow, particularly for heuristic
  avoidance; reaching 2 m/s is not a pass requirement. One pass per mode does not
  establish repeatability or an algorithm ranking.

### Starting limits and implemented design

Before this work the controller accepted at most 1 m/s, issued at most 0.024 m
per nominal 25 Hz update, and allowed only 0.05 m outstanding. Command supply
could not exceed 0.6 m/s before delays. Unity already accepted 2 m/s but used
constant speed within each segment. Its eight-segment, 0.255 m total queue and
about 0.25 m per-segment limits remain. The starting feedback interval was 50 ms;
the completed profile now requests feedback every 10 ms. Lifetime remains 200 ms
and planning shares the command loop. These starting limits explain the changes
in the execution checkpoint below.

ROS chooses the target speed and authorizes movement. Unity's existing executor
applies gradual normal acceleration/deceleration within approved movement.
Profile commands explicitly carry duration, start/end speed and the launch
ceiling. The legacy `speed` field carries the piece's maximum speed; ramped Unity
execution uses the explicit profile fields. A lower end speed requests gradual
normal slowing. ROS uses matching profile assumptions for stopping distance and
execution time. Unity reports profile support and actual speed; missing support
holds. Callers without an explicit profile retain constant-speed behavior.
STOP/reset clears profile state.

The accepted profile uses acceleration of 1 m/s² and normal deceleration of
1.5 m/s², checked before acceptance runs. At 2 m/s, normal braking alone needs
about 1.33 m, plus travel during feedback/transport delay. Choose speed from the
remaining straight route and fresh swept-clear slowing distance. Emergency STOP,
expiry, stale input, lost attachment or contact still cancel movement immediately;
gradual slowing must never extend authorization or leave approved space.

Replace the fixed tiny step with segments sized for a short execution horizon
under the speed profile. Steady 2 m/s at 25 Hz needs 0.08 m per update, plus timing
headroom; this is not an unconditional fixed step. Slow starts need shorter steps.
Compute queued execution time using each remaining segment's own speed/profile,
not total distance divided by the newest speed. Slow queued segments can otherwise
outlive authorization.

Revise ROS's 0.05 m outstanding allowance within the existing 0.25 m command-lead
ceiling. Retain independent Unity queue/length checks, plan/observation ages and
200 ms expiry. At 2 m/s, 0.25 m covers only 125 ms. If measured refill delays
cannot support that buffer, lower speed; do not extend safety limits to reach 2 m/s.

### Ordered implementation and verification

1. **Measure timing and settle the movement budget.** Inspect occupancy ingestion,
   planner calls, command gaps, feedback/transport delay and Unity frame timing
   on this machine. Resolve the observed environment blocker first: agent-launched
   Noetic failed in rootless Podman's `newuidmap`; a normal user terminal may be
   needed. Check NumPy inside working Noetic rather than relying on the launcher's
   generic dependency error. Inspect live ROS/Unity state before touching processes:
   the user may have started a manual demo session. Derive the segment horizon,
   queue budget and speed cap with headroom under the existing limits. Freeze
   initial profile values and numeric speed-change/command-starvation acceptance
   thresholds using these measurements before full acceptance runs. Report when
   timing prevents 2 m/s instead of assuming hardware can sustain it.

2. **Implement the shared speed profile and protocol.** Use ROS
   `control/motion_controller.py`, `trajectory_execution.py`,
   `approved_trajectory.py` and Unity `ROS/DroneCommandSubscriber.cs`; use a small
   ROS-independent speed helper where it clarifies the calculation. Accept finite
   positive launch ceilings up to 2 m/s. Keep speed a launch argument; validate
   any new shared profile tuning once at startup using existing navigation config.
   Wire profile identity/parameters and actual-speed feedback consistently across
   ROS/Unity. Enforce gradual normal speed changes, approved endpoints, braking
   room and execution deadlines. Keep matching STOP/empty confirmation before
   turns/reversals, exact reanchoring, session/reset/order handling and physical
   sweeps. Fresh clearance must cover both authorized motion and planned normal
   slowing, not just a free endpoint. If clearance disappears, stop safely.
   Test slow starts, short legs, mixed-speed queues, nearly expired commands,
   feedback delays, arrival, reset, load/geometry changes and attachment loss.
   Preserve D* Lite's rounded-feedback route regression. Check Unity acceleration,
   frame stalls, collider sweeps and immediate emergency cancellation.

3. **Keep instructions arriving during planning.** Reuse a still valid straight
   route with fresh authorization. If measured planning stalls exceed the safe
   buffer, separate route computation using one bounded planner worker. Give it
   immutable map/start/goal/assembly snapshots and exclusive ownership of the
   stateful planner. Reject obsolete results after STOP, reanchor, reset, load or
   destination changes. The controller remains the sole movement publisher and
   installs results only after validation, with fresh local approval for each
   segment. Expired plans still hold. Reduce speed promptly when refill timing
   deteriorates, and recover it gradually after stable updates; avoid repeated
   speed oscillation. Focused simulated delays must establish safe slowing/STOP,
   rejection of stale results and no movement beyond authorization.

4. **Expose behavior and finish focused checks.** Record the ceiling, target and
   actual speed, limiting reason, command gaps, planning time and queue/STOP state.
   Inspect existing dashboard speed display before adding UI; preserve old status
   compatibility and keep map geometry presentation-only. Use `readable-code`
   during implementation and the same agent's single focused self-review. Use
   `project-verification` for affected buffered Noetic tests, preserving ROS paths
   and ROS `/usr/bin/python3` with verified NumPy. Reuse controller, trajectory,
   approved-stream, launch and affected dashboard suites under `ROS1/tests/`.
   Parse changed Python; run `bash ROS1/scripts/run_typecheck.sh`. Compile modified
   C# in Unity 6000.6.0f1 and inspect compiler logs. Use `bash -n` for changed shell
   and rebuild Catkin if launch/install wiring changes. Update README, architecture
   and operations for the implemented profile/queue contract. Perform short
   controlled acceleration/turn/STOP checks before the full course; extra full
   low-speed baseline flights per algorithm are unnecessary.

5. **Record one successful run per algorithm.** Use fresh graphs/Play sessions,
   the saved `TwoWarehouseDelivery` scene and real fixture load, ROS start
   `(34,50,3)` and goal `(34,119.5,2.8)` m. Keep existing timeouts. Use the same
   frozen shared speed policy and enable the dashboard. Proposed commands,
   supported only after implementation, run separately in this order:

   ```bash
   bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=2.0 dashboard:=true
   bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic speed:=2.0 dashboard:=true
   bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=2.0 dashboard:=true
   ```

   Adapt `WarehouseVerification.Begin` and `ROS1/tools/verify_warehouse.py` for
   independent recording; inspect old fixed-path reproduction drivers before
   reuse. Match dashboard and physical records to the same run. Put every attempt
   in a new ignored folder under `ROS1/build/milestone2/`, including source/config/
   scene hashes (also changed Unity scripts), physical trace, logs and speed/timing
   summaries. Preserve failures; diagnose in-scope defects and rerun affected
   checks before another attempt. A shared code/tuning change invalidating an
   earlier pass requires that algorithm to run again, so all three final passes
   cover the same implementation/profile. Do not weaken acceptance or alter the
   course to obtain a pass.

   Require recorder ARRIVED, analyzer accepted=true, no contacts/detachment and
   stopped/empty dwell. Preserve axial command/STOP history; at higher speeds a
   physical sample may span two axial legs. Investigate with command identities
   or finer recording rather than removing the axial requirement. Measure physical
   peak/cruise speed, speed changes, command-starvation pauses, distance, duration
   and goal error, accounting for sample gaps and simulation versus wall time.
   Apply the smoothness thresholds frozen in step 1 as well as arrival checks;
   filtered dashboard speed alone is insufficient. Explain lower achieved speeds
   honestly; neither an artificial route nor a forced 2 m/s peak is required.

6. **Record results and hand off.** Update verification.md with executed checks,
   all attempts and remaining limits; update this section, HANDOFF and project
   context. Stop only task-owned processes and remove disposable artifacts while
   keeping evidence/reusable tests. Completion requires three accepted runs with
   checked smoothness, not a comparative benchmark or autonomous pickup/place.
   Report environment blockers or unmet criteria without marking work complete.
   No commit/push is included in this plan.

### Execution checkpoint — complete

- Shared ramped execution, bounded queued-time accounting and normal braking are
  implemented. Fixed profile version `linear_speed_v1` defines +1/-1.5 m/s²;
  these are protocol constants rather than independently editable ROS/Unity tuning,
  avoiding mismatched acceleration assumptions. The launch speed remains the ceiling.
- Measurement justified caching dense occupancy memory and removing per-capture
  Python cell allocations. A course-sized remembered-map read dropped from about
  95 ms to under 1 microsecond in the focused reproduction. Prompt TCP delivery
  and acknowledgement reduced measured feedback receive age to about 1 ms.
  Planning remains synchronous; a planner worker was unnecessary for the accepted
  preliminary A* trace. This does not establish a general planning latency bound.
- The finalized queue uses pieces up to 20 ms, at most seven outstanding pieces,
  24 cm lead and the unchanged 200 ms lifetime. A heuristic attempt exposed one
  late frame near the old scheduling reserve; the final profile now reserves
  80 ms for delivery/frame scheduling, leaving at most 120 ms queued work. The
  controller refills at 50 Hz; feedback is requested at 100 Hz, frame limited.
  Normal routes retain their braking endpoints through execution. Emergency
  cancellation remains immediate, including a missing mid-leg continuation.
- Full Noetic suite: 290 tests passed; required Pyright: zero errors/warnings.
  Catkin rebuilt. Unity compiled and its final focused integration/sweep/STOP/
  expiry/missing-continuation smoke passed. See verification.md for the final
  acceptance results and exact check scope at completion.
- astar01–09 did not meet the combined acceptance. astar10 passed physical and
  smoothness analysis with zero underruns; a final fault-recovery guard was then
  smoke-tested. astar11 also passed, but heuristic01 safely stopped once on expiry near the
  goal, so its otherwise collision-free arrival was not accepted.
  astar12 arrived but exposed a collapsed float32 ramp phase; the captured
  regression now passes after removing microscopic phase transitions. The final
  unchanged-source set is **astar13, heuristic02 and dstar01**, all accepted
  under `ROS1/build/milestone2/speed-profile/`. They had no contacts, detachments,
  underruns, executor rejections or profile violations, with stopped/empty arrival.
  Durations were 122.358 / 310.600 / 122.187 s; peak executor speeds were
  1.731 / 0.548 / 1.727 m/s. Source hashes matched after all three. See
  [verification](verification.md#smooth-speed-ceiling--implemented-and-accepted-2026-12-14)
  for checks, failed attempts and speed-measurement limits. All task-owned
  processes stopped; no commit/push or further comparison runs are included.

## Next implementation — D* Lite, planned 2026-12-13

**Status: implemented; route-reanchor defect repaired; one physical rerun accepted.** D* Lite
is the third startup selection. The user subsequently requested one physical run;
it stalled on a rounded-feedback route-reuse defect. A later user-authorized repair
and rerun passed as dstar02. See [verification](verification.md). No matched comparison
campaign was resumed. The completed A*/heuristic work is preserved below as the
previous scope; its two-value selection requirements describe that checkpoint.
See [algorithm research](research/obstacle-avoidance-algorithm-selection.md) for
the rationale and limits. No comparative speedup or navigation advantage over
the other algorithms is established. The
[recorded runtime comparison](verification.md#recorded-runtime-comparison--2026-12-14)
summarizes existing accepted runs; matched repeatability/performance trials remain deferred.

### Outcome and command

The implemented third command is:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite
# Independent existing options remain available:
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=0.4 dashboard:=true
```

Startup/controller checks passed; the first physical attempt failed, and the
repaired rerun passed as recorded in verification. Keep `astar` as the default and preserve
explicit `astar` and `heuristic` selections. Accept exactly those three values,
read selection/tuning once at startup and reject invalid configuration before
constructing command publishers. No runtime switching or automatic fallback.

Success requires a genuine incremental D* Lite route planner, safe command-boundary
integration and truthful status records. ROS remains the sole movement owner.
Preserve occupancy/coordinates, rectangular loaded geometry and margin, fixed
heading, axial legs, altitude alignment, STOP/reset/order/expiry and freshness
limits described in [architecture](architecture.md). No Unity, scene, sensor,
pickup/place or flight-dynamics changes are planned.

### Design requirements and implementation

**Retain local-goal selection.** `MotionController` currently constructs
`LocalGoalPlanner(LocalPlanner(...), radius=4.0)`. The wrapper chooses reachable
intermediate destinations using remembered observed space; `LocalPlanner` uses
A* to construct paths to them. D* Lite will replace the inner route search and
use the same radius, candidate scoring and revisit policy. This isolates route
search changes. The wrapper's reachability search remains; do not call the whole
mode search-free or claim D* Lite eliminates all repeated planning work.

**Keep the existing planner result boundary.** Use
`mapping/dstar_lite.py`, importable without ROS, with an adapter compatible with
the wrapper's `plan(start, goal, now, evidence, clearance)` and geometry queries.
Return existing `PlanResult` READY/HOLD/FAILED semantics and paths beginning at the
actual supplied command frontier. Do not subclass A* to inherit its search, call
its `plan`, or maintain a second command publisher. Extract only genuinely shared
axial connector/path-merging helpers into `mapping/grid_geometry.py`;
preserve connector ordering and float/boundary tolerances.

**Use the same graph.** Search at the supplied fixed ROS altitude on the world
0.25 m lattice, with four horizontal neighbors and metric edge cost 0.25 m.
An edge exists only if the complete margin-expanded vehicle sweep is free under
the supplied planning evidence. Unknown and occupied cells are blocked. Use a
consistent Manhattan distance heuristic. Check exact start/goal connectors and
merge straight legs as in A*; a free node alone does not establish a free edge.
The controller continues handling vertical alignment outside the graph planner.

**Implement actual incremental repair.** Maintain `g`, `rhs`, lexicographic queue
keys and the moving-start key offset from D* Lite, with deterministic ties and
safe removal of obsolete heap entries. Seed the local goal with `rhs=0`; repair
until the current start meets the normal D* Lite consistency/priority condition.
Reuse this state when the start moves and when edge costs increase or decrease.
Extract a path only after repair completes, with finite costs, decreasing cost
along selected edges and a cycle guard. No partially repaired route is READY.
Use the [original algorithm](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated3/koenig_dstarlite_aaai02b.pdf)
as the design reference, without adopting its optimistic unknown-cell policy.

**Synchronize all accepted map changes.** First use the complete remembered
`EvidenceGrid` already supplied by the controller: compare its free mask with the
planner's retained mask, aligning world indices when bounds expand. This captures
changes across every accepted snapshot since the previous planning call, even
when several grid ingestions occurred between calls. Do not diff only the latest
rolling window, which could miss earlier accepted changes outside that window.
Re-evaluate affected nodes and incident edges using a conservative changed-voxel
neighborhood expanded by the entire envelope and one edge length; recheck both
directions. Include newly observed free regions and changes that reopen space.
The snapshot diff is linear in retained volume and current clearance construction
still costs work: measure that overhead before claiming computational savings.
Do not add a map-delta transport/journal or optimize unrelated mapping in this task.

**Separate route retirement from search reset.** Add explicit inner-planner
`reset()` behavior rather than having `LocalGoalPlanner.reset()` assign the
A*-specific `previous_path` field. A* reset clears its cached path; D* Lite reset
clears search state. Preserve D* Lite state across routine turn STOPs, command
reanchoring and stale-input holds, then synchronize evidence before reuse.
Reset on local-goal change, mission destination change, session/reset, load or
geometry change, or actual search-altitude change. Load changes with identical
boxes must reset too. Keep the existing assembly-change STOP acknowledgement
before replanning. Changes of rolling origin/bounds alone are not resets.

**Bound work safely.** Use `dstar_lite.max_expansions: 4000` in
`navigation.yaml`, validated as a positive integer (not bool) before publishers.
Count search repairs across the entire outer planning call, including candidate
retries; do not multiply the limit by the wrapper's eight candidates. On exhaustion,
return HOLD with `dstar_search_limit`, preserve pending repair and the selected
local goal, and resume on a later update after map/start synchronization. The
wrapper must distinguish budget exhaustion from an unreachable candidate rather
than discard the goal and restart repeatedly. A completely repaired no-path result
may try another candidate within the remaining budget; if none works, HOLD with
the existing no-reachable-goal behavior. Do not declare the final B goal globally
unreachable from a partially observed map. Existing overall timeout remains.

### Implementation sequence and focused verification — completed

1. **Prepare the small shared boundary.** Inspect retained connector, local-goal,
   clearance and controller tests. Extract the needed geometry helpers, give A*
   an explicit reset and update the wrapper to use it. Add only the budget-hold
   propagation needed by D* Lite. Keep A*/heuristic behavior unchanged. Verify
   exact endpoint connectors, straight-leg merging, float32 altitude and wrapper
   goal selection with affected existing tests.
2. **Build D* Lite and its graph adapter.** Implement queue repair, map-mask diff,
   loaded-edge invalidation, fixed-height connectors, resets and per-call budget.
   Add `ROS1/tests/test_dstar_lite.py`. On small deterministic grids compare route
   cost/reachability with a fresh Dijkstra/BFS oracle using the same legal graph,
   rather than requiring A*'s exact tie-dependent path. Cover open space, detours,
   blocked/reopened edges, unreachable/unknown goal, start=goal, shifted/growing
   bounds, multiple intervening snapshots, obstacle changes near an envelope edge,
   repeated unchanged input and movement within/across start cells. Verify reset
   cases, bounded repair resumption and no READY route from inconsistent state.
   Tests must show retained state and repair, not merely a cached final route;
   patch the A* search to fail if invoked in D* mode. Distinguish graph optimality
   from exact off-grid connector optimality or global unknown-map navigation.
3. **Wire selection and command safety.** Add the explicit controller branch and
   startup tuning validation. `warehouse.launch` and `run_warehouse.sh` already
   forward `algorithm`; retain that launcher instead of adding another. Extend
   `test_warehouse_launch.py` for all three selections, default A*, speed and optional
   dashboard. Extend `test_occupancy_controller.py` for D* construction, invalid
   tuning/value rejection, startup-fixed selection and no fallback. Cover budget
   HOLD, fresh approval, invalid/stale input, STOP/reversal, reanchoring, load change
   with unchanged boxes, changed boxes, reset, attachment loss and stopped arrival.
   Safety checks must not depend on search caches being current.
4. **Record behavior and check integration.** Retain existing status fields
   `algorithm`, `tuning`, `planning_seconds` and `avoidance_mode=occupancy`. Add a
   small optional `planner_stats` object for D* repair count, initialization/reset
   reason, changed edges and synchronization/repair time. Existing planning duration
   must continue covering the whole wrapper call, not just the inner queue. Update
   observer recording only where needed, with absent-field compatibility tests;
   no dashboard redesign. Use deterministic changed-map fixtures to record work
   reuse without asserting brittle wall-clock speed thresholds. Report map diff,
   clearance and local-goal overhead separately from repair where measured.
5. **Document and complete implementation checks.** Once working, update README,
   operations, architecture, context, handoff and this status with the real command,
   tuning, reset behavior and observed checks. Use readable-code during coding and
   the same agent's single focused self-review. Use project-verification for
   affected tests in sourced Noetic with NumPy in `/usr/bin/python3`, preserving
   ROS and package/tools/tests/endpoint PYTHONPATH, with unittest `-b`. Run required
   `bash ROS1/scripts/run_typecheck.sh` and parse changed Python. Rebuild Catkin
   for the installed module/config changes using the documented build helper;
   inspect that helper before execution. Run `bash -n` only if shell changes.
   Reuse unaffected results and rerun checks only when invalidated. No Unity
   compile is required unless the implementation unexpectedly changes C#/assets.

The steps above retain their implementation requirements. Steps 1–5 are complete
for ROS integration. The map-diff implementation uses a conservative bounding box
around changed voxels and rechecks cached sweeps intersecting it, rather than
materializing every expanded dirty node. This preserves coverage but can do extra
work. Search costs use integer steps to avoid floating consistency comparisons;
production edge length remains 0.25 m. The fully certified direct axial connector
is retained after repair to avoid unnecessary center detours, as in the A* mode.
Exact checks and limitations are recorded in [verification](verification.md).
No Unity/scene changes were made. The first authorized physical trial exposed
a rounded-feedback route-reuse defect missed by the initial tests. The subsequent
repair added that regression, passed all 67 affected tests and the required
typecheck, then passed a fresh physical trial. Cached routes now require exact
axial legs from the confirmed start; otherwise safe connectors are rebuilt.
Search costs and the controller one-axis safeguard remain intact.

### Physical acceptance and remaining uncertainty

The first authorized ROS/Unity trial failed; the subsequent repair and fresh
rerun passed as dstar02. See verification for results and preserved failure.
Do not resume the older matched comparison campaign automatically.
Implementation checks alone can establish the selection/search/command boundary,
not end-to-end success. When authorized, use a fresh graph and saved scene, actual
fixture attachment, the existing A-to-B start/goal/speed, a new evidence directory
and the independent recorder/analyzer in [operations](operations.md). Require no
contact or detachment and arrival within the physical tolerance with a confirmed
empty stopped queue. Preserve failed attempts. Do not restart the older matched
A*/heuristic campaign automatically or treat one D* pass as an efficiency result.

The principal risk is modest benefit: local goals change, A* already reuses valid
routes, and map diff/clearance/local-goal search remain. Efficiency is a hypothesis
to measure, not an acceptance requirement invented after the fact. If search state
cannot be safely reused, reset explicitly and record why; never bypass clearance.
If integration fails, keep the new mode unadvertised until repaired; existing
`algorithm:=astar` remains the operational alternative without automatic fallback.

## Previous scope — A* and occupancy-based heuristic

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

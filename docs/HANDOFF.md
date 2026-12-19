# Handoff — selectable occupancy navigation

## Resume here — 2026-12-14

Latest task: documented the user's three manual runs and compared A*/D* Lite
planning logs. D* Lite used 715.588 ms over 58 calls versus A* 773.943 ms over
65 calls: 7.54% less total planning time, but 3.62% slower average calls.
First-MOVING-to-ARRIVED log intervals were 127.235/131.916 s respectively.
All three algorithms logged ARRIVED; no independent physical acceptance or
same-run source/scene hash validation was performed for these manual sessions.
See [latest comparison](planning-comparison.md#latest-manual-comparison--2026-12-14)
for the table, log locations, checks and limits. This is one pair, not proof of
a reliable D* Lite advantage. Earlier acceptance results below remain separate.

Documentation-only update on `feat/milestone2`, starting clean at `f3bf68e`.
No new run, tuning, merge, commit or push was performed. Live ROS/Unity state was
not inspected or changed; the user owns any current manual sessions. No further
comparison campaign is active.

## Previous completed task — longer safe heuristic legs

Longer safe heuristic legs are implemented and verified. Clear forward legs
extend up to 4 m within observed loaded clearance and the destination; lateral
bypasses remain short for opening detection. A*/D* Lite, shared controller/speed
safeguards and scene geometry are unchanged. 107 focused Noetic tests passed;
required Pyright has zero errors/warnings. One loaded ROS/Unity trial on the
current staggered/right-side course passed physical and speed-profile acceptance:
167.494 s, 88.700 m, 1.643 m/s peak, no contacts/detachment/underruns/profile
violations, stopped/empty arrival. See
[verification](verification.md#longer-safe-heuristic-legs--2026-12-14).

Evidence is ignored under `ROS1/build/milestone2/heuristic-long-legs/heuristic02/`.
`heuristic01/` preserves a startup exit before physical sampling. Runtime/config/
scene hashes matched after the passing run. Task-owned ROS/observer processes
exited and ports 11311/10000/10002 were closed. The saved Editor was reopened.
The result is one pass on a changed layout, not a matched speedup measurement or
repeatability. No further runs, commit or push are automatic follow-up work.
Existing documentation edits were preserved; remain on the current branch.

## Previous handoff — scene layout and manual testing, 2026-12-14

The current task is documentation for switching chats. Before these documentation
edits, `git status` was clean on `feat/milestone2` at `63ed505` ("improve the speed
and smoothness and improve the difficulty of the obstacle course"). Earlier
uncommitted-work statements below describe historical checkpoints. No new commit,
push, run or tuning change is part of this handoff task.

The current scene contains the three staggered cargo groups described below,
plus two existing obstacle groups moved from the unused left side to the right:
the parked forklift moved from Unity `(14,0,77)` to `(43,0,87)` at its visual root;
the pallet/cargo group around `(15,0,99)` moved +30 m in Unity X to around
`(45,0,99)`. Visual objects and collision proxies moved together; no obstacles
were added. Coordinates are Unity metres, Y up. The right-side edit changed only
existing transform positions and received no clearance test or demo run, per the
user's instruction. The earlier zigzag clearance check does not validate this
later layout. See [verification](verification.md#right-side-cargo-relocation--2026-12-14).

Both dashboard map exports were subsequently regenerated and confirmed identical.
Current revision: `6c245f8733cf1829b7eb3552be6f8a765aaadb7de97cf3dd78ae25b4d1169b12`.
The user intends to test manually. Their screenshot of the first staggered layout
showed heuristic taking the open right corridor; that motivated the right-side
relocation. It is an observation, not an independently accepted trial. No recorded
physical or timing acceptance exists for the current right-side layout.

Keep the task simple. The user's goal is comparing practical navigation in this
warehouse, not controlled obstacle events or replay benchmarks. Retain normal
route reuse for both planners. Do not add temporary blockers, change algorithms,
start trials, restore retired workflows or publish automatically.

Manual commands and reading cumulative planning metrics are in
[operations](operations.md#manual-dashboard-comparison). Earlier measured A*/D*
Lite totals were 742.103/735.257 ms (53 calls each), on the original layout;
the 0.92% difference does not establish a reliable advantage. Do not present
those numbers as measurements of either revised layout.

Latest discussion explained the local-goal selector: A* and D* Lite plan toward
nearby reachable goals (4 m radius), while Unity supplies an 8 × 8 × 6 m occupancy
window and ROS retains observed map memory. D* Lite resets search state when its
local goal changes, limiting reuse across goals. No planner change was requested.
See [the simple explanation](astar-and-dstar-lite.md#nearby-goals-in-this-project).

Unity was last left open in Edit mode after exporting the map; current live
process state has not been rechecked during this documentation-only task. Do not
stop user-owned manual sessions. Inspect live state only when needed for the
next authorized task. The user will provide that task.

## Previous completed task — initial staggered yard layout, 2026-12-14

The user requested a harder obstacle arrangement with no demo runs. Three existing
cargo groups now alternate across the middle route; no obstacles were added.
Only 15 scene positions changed, including twelve decorative stack seams. Start,
goal, drone, planners, colliders and safety settings are unchanged. Both dashboard
maps were regenerated. See [layout verification](verification.md#staggered-yard-layout--2026-12-14)
for positions and exact check scope.

Unity Edit-mode scene references and a margin-expanded loaded zigzag clearance
check passed; the saved scene is clean and console errors are zero. No Play mode,
ROS graph or demo ran. Previous physical/timing evidence belongs to the earlier
layout; the rearranged scene has no physical acceptance yet. Temporary scripts
were removed; the restore point and inspection evidence are ignored under
`ROS1/build/milestone2/course-layout/`. Unity is left open in Edit mode for review.
No new trials, commit or push are included.

## Previous completed task — planning-time comparison, 2026-12-14

The user authorized adding planning measurements and one fresh run each of A*
and D* Lite in the existing Unity warehouse, with the same load/start/goal,
`speed:=2.0 dashboard:=true`. This scope is complete. Each made 53 planning calls,
all READY. A* used 742.103 ms total (14.002 ms average, 59.627 ms maximum);
D* Lite used 735.257 ms (13.873 ms average, 26.473 ms maximum). The total difference
was only 0.92%; it does not establish a reliable D* Lite speed advantage.

Both runs passed physical and speed-profile acceptance with no contacts,
detachment, multi-axis samples, underruns or executor/profile violations and
stopped/empty arrival. Runtime/scene/config hashes matched each other and the
checkout. Evidence: `ROS1/build/milestone2/planning-comparison/astar01/`,
`dstar01/` and `comparison.json`. The [report](planning-comparison.md) owns details.

The controller logs each completed planning call and publishes cumulative
`planning_metrics`; the existing `planning_seconds` remains the latest duration.
`ROS1/tools/analyze_planning_trial.py` checks log completeness against final
controller totals. Timing includes the full local-goal planner call and D* Lite
synchronization/repair; it excludes occupancy ingestion and movement execution.
All 49 affected Noetic tests passed; required Pyright had zero errors/warnings;
four Python files parsed. Focused same-agent review, whitespace and link checks
passed. No runtime tuning, C# or scene changes were made for this task.

Task-owned processes exited and ports 11311, 10000 and 10002 were checked closed.
Work remains uncommitted on `feat/milestone2`. No further runs, comparison
campaign, pickup/place, commit or push is authorized as automatic follow-up.

## Previous scope — smooth movement, 2026-12-14

The smooth-movement scope is **complete**: movement with a 2 m/s ceiling and one
successful loaded run per algorithm, with the dashboard. Reliability/smoothness
remain the priority; default speed stays 0.4 m/s. Use, for example:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=2.0 dashboard:=true
```

Final accepted evidence is under `ROS1/build/milestone2/speed-profile/`:

| Algorithm / run | Loaded duration | Peak executor speed |
| --- | --- | --- |
| A* / astar13 | 122.358 s | 1.731 m/s |
| Heuristic / heuristic02 | 310.600 s | 0.548 m/s |
| D* Lite / dstar01 | 122.187 s | 1.727 m/s |

All three had recorder ARRIVED and Unity/physical/speed analyzers exit 0, no
contacts/detachment/multi-axis samples, zero buffer underruns, no executor
rejections/profile violations and stopped/empty goal dwell. Runtime source hashes
matched each other and the final checkout; completion.json records it. One pass
per algorithm is not repeatability or a performance ranking. Heuristic's 0.25 m
steps keep its speed low; this run was slower than its earlier constant-speed
example. No continuous 2 m/s or autonomous pickup/place is claimed.

Latest discussion: the user asked why heuristic is slower and whether it can use
larger steps. Its current 0.25 m legs repeatedly accelerate, brake and stop;
the controller already accepts `heuristic.step_m` up to 0.5 m. Trying 0.5 m and
continuing between safe aligned steps were discussed as possible improvements.
The configured step remains 0.25 m; no 0.5 m physical trial or continuous-step
implementation has been performed. This documentation request does not authorize
changing tuning or starting trials. The accepted evidence still uses 0.25 m.
[Operations](operations.md#runtime-output) records the tuning limits;
[verification](verification.md#smooth-speed-ceiling--implemented-and-accepted-2026-12-14)
distinguishes the measured result from those proposed improvements. The user will
provide the next task.

Shared `linear_speed_v1` applies normal +1/-1.5 m/s² ramps. ROS uses pieces up to
20 ms at 50 Hz, at most 120 ms queued work, 80 ms delivery/frame reserve and a
24 cm frontier inside the unchanged 200 ms lifetime/25 cm lead ceiling. Fresh
loaded sweeps and session/reset/order/STOP safeguards remain. Unity reports profile
support and actual speed; missing continuation requires STOP/reanchoring before
restart. Normal turns drain the queue and brake first. Tiny float32 phase
boundaries preserve exact endpoints without zero-length commands. Legacy callers
without an explicit profile retain constant-speed behavior.

Dense immutable occupancy memory and removal of per-capture Python cell allocation
avoid command-loop stalls. The owned endpoint enables prompt TCP delivery and
Linux feedback acknowledgements. No third-party cache sources were edited.
Full final Noetic suite: **290 tests passed**; Pyright: zero errors/warnings.
Catkin rebuilt; Unity compiled and the focused ramp/sweep/endpoint/STOP/expiry/
missing-continuation smoke passed. The same-agent focused review and final syntax,
link and whitespace checks are recorded in verification.md.

[Verification](verification.md#smooth-speed-ceiling--implemented-and-accepted-2026-12-14)
owns full outcomes and retained unsuccessful attempts. astar01–12 and heuristic01
are preserved; preliminary astar10/11 passes were superseded by shared fixes.
Irregular Editor wall-clock samples can give misleading apparent speed spikes;
use the recorded simulation-clock sampled speeds and executor speeds together.
The test spectator still uses a 25 m far clip, explaining the short view in the
user's screenshot; longer rendering distances were not evaluated in these runs.

Task-owned ROS/observer/Editor processes stopped; ports 11311, 10000 and 10002
were checked closed. The earlier Noetic startup blocker is resolved. Work remains
uncommitted on `feat/milestone2`, based on `01c8819`; no commit/push was requested. Do not start
extra trials, the older repeated comparison campaign or pickup/place automatically.
The user will supply the next task.

### Previous completed scope

**Further physical simulation runs and algorithm comparison remain deferred by
the user. Do not resume them automatically.** Cleanup and selectable A*/heuristic
implementation are complete for the current scope, with one recorded physical
pass for each algorithm. Repeatability and comparative performance are unproven.
Do not automatically start pickup integration or deferred physical trials.

Previous publication request: update documentation/handoff with the recorded three-algorithm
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

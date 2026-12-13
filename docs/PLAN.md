# Obstacle avoidance with ideal local occupancy

## Agreed direction — 2026-12-13

Focus development and evaluation on the ROS obstacle avoidance algorithm in the
actual `TwoWarehouseDelivery` scene. Unity supplies ideal local obstacle occupancy
from colliders and executes movement; ROS maintains the map, chooses the route,
checks loaded clearance and commands the drone. No obstacle cameras, LiDAR or ray
coverage reconstruction are required by this new profile.

**Planning checkpoint only.** The occupancy publisher, ROS adapter, loaded trial
profile and new integrated mission are not implemented or verified. Existing
launchers still run their existing sensing workflows. See [handoff](HANDOFF.md),
[proposed interface](architecture.md#ideal-local-occupancy-profile--proposed) and
[operations status](operations.md#ideal-occupancy-navigation--planned).

## Goal and acceptance criteria

The first milestone is **loaded A-to-B navigation without pickup or drop-off**.
Initialize a real package physically attached to the gripper before measurement,
with the drone at the saved ROS root `(34, 50, 3)` m if loaded clearance permits.
Validate that start before motion; if it is invalid, resolve fixture placement
explicitly rather than moving obstacles or silently relocating the trial.
Give ROS a destination hover point in B, without an intermediate diagnostic route.
ROS must autonomously reach and stop at that goal with the package still attached,
no unintended contact, unchanged heading and a clear loaded stopping envelope.
Stage attachment through reusable fixture setup and actual package mechanics;
never fake attachment feedback. This milestone does not prove pickup or delivery.

Later, complete a single full mission: navigate to a known hover point above the
pickup area; stop and discover the package using downward RGB-D and YOLO; align,
descend, grasp, confirm attachment and lift; navigate to B; lower, release, verify
settled containment and withdraw. The pickup area is known, the package position
is not supplied to perception or guidance. Initially the package must be visible
from the observation point. Missing detection causes a bounded hold/failure;
search patterns are deferred.

For each milestone record physical outcome, contacts, attachment, path length,
completion time, minimum full-envelope clearance, planning cost, occupancy age,
update gaps and holds. Freeze numeric goal/stop tolerances, timeout and repeat
count before running acceptance. Three consecutive fresh starts is a proposed
repeatability target, not an already agreed or achieved result.

## Scope and decisions

- Keep ROS as the only mission/planning authority and movement publisher. Unity
  reports local geometry, executes commands, checks physical collision and handles
  package mechanics. Keep one endpoint and one Unity movement writer.
- Use kinematic flight at a fixed heading. Retain one axis per leg and confirmed
  stops before turns/reversals for the first baseline. Force-driven integration
  remains separate and later.
- Explicitly allow collider-derived local navigation observations in this opt-in
  profile. This supersedes the earlier prohibition on scene-derived navigation
  evidence for this profile only. Unity supplies no route, bypass decision, global
  scene export or intermediate waypoints. The dashboard export remains display-only.
- Keep rectangular aircraft/gripper/load geometry, the 0.25 m movement margin,
  whole-envelope swept checks and independent Unity collision observations.
  Verify geometry against the actual attachment pose. Use conservative envelopes
  initially; do not restart cylinder or sensor-layout studies.
- Preserve session/reset identity, STOP acknowledgement, feedback freshness,
  command order/expiry and command-lead safeguards. Keep current 0.35 s plan age,
  0.5 s observation age, 0.25 m command lead and 200 ms maximum segment lifetime
  as initial bounds. Select speed from available stopping space and measured
  feedback/queue delays. The old 0.1 m/s/10 cm trial bounds are historical trial
  settings, not the full-route acceptance speed/distance.
- Camera health does not gate obstacle navigation in the new profile. The 0.10 m
  depth endpoint reserve and directional validated-clearance record belong to the
  depth workflow; do not manufacture ray evidence or reuse those mechanisms to
  encode an authoritative occupancy snapshot.
- Retain existing demos, heuristic navigation, sensor study, eight-camera trials,
  package mechanics and physics bench. No code deletion, scene simplification,
  commit or push is part of this documentation checkpoint.

## Initial grid and map policy

| Setting | Starting design, pending measurement |
| --- | --- |
| World-aligned local coverage | 8 m X × 8 m Y × 6 m Z, centered near the drone |
| Resolution | 0.25 m |
| Shape | 32 × 32 × 24 = 24,576 cells |
| Requested publication rate | 10 Hz; measure achieved capture-to-use age and gaps |
| Coordinates | ROS `(X,Y,Z) = Unity (X,Z,Y)` metres; ROS Z up |
| Observation model | Ideal local collider occupancy, including behind walls |
| Outside observed bounds | Unknown; cannot authorize motion |

Use a fixed world lattice and a snapped rolling window; publish its exact origin
and integer dimensions so cell identities remain stable as the drone moves.
Define boundary/index ordering in the wire contract before implementation. Mark
cells intersecting physical obstacle geometry occupied conservatively; check thin
walls, mesh colliders, wholly enclosed cells and exact boundaries. Exclude only
the owned aircraft/gripper and actually attached package. A resting or released
package remains an obstacle. Triggers/zone markings are not physical obstacles.

ROS computes distances from geometry; no per-cell distance field is required on
the wire. Clearance is measured from the loaded envelope, not merely the root or
occupied-cell centers. Four metres from the root is less than four metres of
usable lookahead. Authorize a move only when its complete stopping sweep is
inside fresh observed free space. Invalid, stale or missing snapshots cause HOLD.

Start with a static warehouse. Retain observed cells in a session-local map for
route search, but distinguish retained knowledge from current observations.
Only current fresh occupancy can authorize the immediate stopping sweep. Clear
all map/path state on reset; invalidate approvals on load/geometry changes.
Replace free as well as occupied states within each complete new snapshot.
Do not inherit six-second ray history or old camera expiry as an implicit policy.

## Ordered implementation and verification

### 1. Freeze the loaded experiment and occupancy contract

Inspect both sides of the existing command/feedback chain and actual scene/load
geometry. Relevant existing sources: Unity `WarehouseCourse`, `WarehouseSetup`,
`DroneCommandSubscriber`, `PackageHandling`, `DeliveryPackage` and the Editor
course verifiers; ROS `MotionController`, `TrajectoryExecution`, `DepthNavigation`,
`mapping/local_planner.py` and `mapping/clearance.py`.

Define the loaded start, B hover goal, envelope, safe transit height, stop/goal
tolerances, timeout and contact policy. Check fixed-altitude feasibility against
the actual loaded scene before selecting it. The historical 2.7–2.8 m band is an
unvalidated candidate, not a route to feed the planner. If a fixed height is
infeasible, retain vertical axial planning. Keep diagnostics evaluator-only.

Specify a bounded complete snapshot: frame, origin, resolution, dimensions,
state encoding/order, acquisition timestamp, sequence, session and reset identity.
Freeze topic/message and both publisher/subscriber together. Reuse ROS-TCP
Connector/Endpoint; no additional bridge is needed. Choose new file/profile names
during implementation and update the context index then.

**Verify:** known cell locations transform correctly on both sides; loaded start
is overlap-free with the intended margin; fixture confirms real attachment and
no measurement-time teleportation. Record prerequisites before route trials.

### 2. Implement local occupancy and the ROS adapter

Add an isolated Unity publisher and matching ROS input adapter. Publish actual
collider-derived occupancy in the bounded window without camera rendering,
raycasting reconstruction or full-scene map delivery. Keep collision checking
independent of the planner. Add an opt-in launch/profile that starts neither
surround mapping nor YOLO for the loaded-only milestone.

Reuse compatible grid-query/planner interfaces. `EvidenceGrid` and `LocalPlanner`
are existing candidates; `LocalDepthMap` currently integrates timestamped rays,
so direct snapshot ingestion requires an explicit adapter, not fake depth frames.
Do not assume `KinematicSurround` supports this: it currently rejects loaded state.

**Verify:** empty space, thin obstacle, closed mesh interior, boundary cells,
self exclusion, external package inclusion, moving window, occupied-to-free
replacement, malformed/incomplete payload, out-of-order/stale snapshot, reset,
and transport loss. Confirm bounded processing and actual cadence at 24,576 cells.
An incomplete or invalid snapshot must never clear prior obstacles for execution.

### 3. Establish ROS obstacle avoidance and loaded A-to-B travel

Use the existing grid A* as the initial baseline where compatible, with local
replanning toward the B goal. Retain an accumulated observed map for search and
choose reachable local subgoals when B lies outside the window. Unknown space
can be approached only while the immediate sweep remains observed free; it cannot
be traversed speculatively. Demonstrate progress around a wall longer than the
window and a dead end. Diagnose route-search/local-goal failures as algorithm
problems rather than adding fixed detours or enlarging the grid without evidence.

Use a conservative loaded envelope and screen full stopping sweeps, including
connectors and turns. Reuse the ordered expiring command chain. Do not let planned
paths, queued endpoints or static map memory masquerade as confirmed motion.

**Verify:** focused planner/clearance/control tests for blocked corners, narrow
passages, off-grid goals, unreachable goals, stale input, queue expiry, STOP,
reset and attachment loss. Then run ROS/Unity in the real course from fixture
start to B, with no manually supplied route or intervention. Inspect the physical
trace for attachment, contact-free motion, stop and arrival. A time bound or
`COMPLETE` flag alone is insufficient.

### 4. Evaluate and improve the avoidance algorithm

After a complete baseline works, compare the intended algorithm against it using
identical local occupancy, scene, goal, vehicle/load dimensions and execution
limits. Retain failed runs. Measure success, collisions, minimum clearance,
length, time, holds and planning cost. Check whether the proposed range,
resolution and cadence suffice before tuning them. Prefer a modest grid that
preserves obstacles and passages. Dynamic obstacles and broad algorithm surveys
are deferred until the static mission works.

### 5. Add camera-based discovery and physical pickup

Keep obstacle navigation on the occupancy interface. Start with the package
resting within the known pickup area, visible from its hover point. Use downward
RGB-D plus YOLO, matching RGB/depth/calibration and acquisition pose to locate
the package surface. Grid cells support navigation and coarse clearance; they
are not the precision grasp-depth measurement or a source of package identity.

Inspect/reuse `StudyRgbTransport.take_rgbd`, `perception/study_detection.py`,
`DeliveryGuidance` and package action/acknowledgement code. Check the actual
camera mount/FOV before claiming it sees the area; do not add surround cameras.
Stop, require a stable localized target, align on separate axes, refine the
estimate, descend and grasp. Scope permitted package/support contact to the
selected object, phase and run. Do not ignore all packages in collision checks.
Confirm attachment, rebuild loaded geometry/approvals and lift before travel.

**Verify:** absent, ambiguous, stale or mixed-run detection; alignment/reach
failure; neighboring obstruction; wrong package/support; failed attachment;
reset and unexpected detachment. Observe genuine discovery, grasp and lift in
Unity without supplying the package position to ROS guidance.

### 6. Add placement, withdrawal and full-mission acceptance

Reuse loaded navigation to the known B area. Descend, allow intended support
contact only, release through the package bridge and require `DROP_DONE`, fresh
same-run detachment and settled containment. Restore unloaded geometry, keep the
released package as an obstacle and withdraw to a defined clear hover before
completion. Verify no dragging, bounce-out or premature completion.

Run the whole mission from saved start with the package resting in A. Repeat
under frozen conditions and report physical results and failures. Stage-loaded
navigation and known-position fixtures never count as autonomous pickup/delivery.

## Checks, status and remaining decisions

All six steps are pending. This revision changes documentation only; it does not
start implementation or establish navigation success. Use the configured Noetic
buffered tests and required Pyright after Python changes; compile C# in Unity
6000.6.0f1 and inspect logs; exercise actual ROS/Unity together for integration.
See [verification](verification.md#checks). Use readable-code during implementation
and the same focused self-review. Preserve dirty worktree files and `.meta` files.

Implementation must resolve the exact wire schema/names, loaded fixture and
feasible transit height, B hover/arrival/stop tolerances, failure timeout,
performance limits and repeat count. These are bounded setup decisions in stage 1;
no sensor redesign is a prerequisite. Results apply to ideal local perception,
not real camera-based obstacle navigation or force-driven flight.

## Preserved historical plan

The following is the prior onboard-sensing plan and completed LiDAR study.
Its requirements and pending execution instructions apply to those historical
profiles. The new direction above supersedes them for the ideal-occupancy profile.
Existing anchors are retained for earlier documentation links.

<details>
<summary>Historical surround-kinematic plan and LiDAR study protocol</summary>

# Autonomous warehouse delivery with kinematic flight

## Agreed direction for the long-running task

**Decision, 2026-12-13.** Fly level at the saved heading. Move along one axis
at a time in six directions, with no rotation, diagonal travel or rounded
corners. Keep mapping the surroundings continuously. For each movement,
require fresh free-space evidence only where the aircraft, gripper, load
and their safety margins will enter space that has not already been validated.

**Current status.** [Eight-camera trials](verification.md#directional-clearance-results)
verified a second 10 cm move after expiry. A longer approach stopped at
ROS Y 52.30242 m on a newly required unknown. Shortening passed offline
checks and awaits a live run. Axial search has separate tests. Integrated
detours, positioning, grasp, loaded travel and delivery remain open.
Keep force-driven flight for [later integration](#later-integration-of-force-driven-flight).

## Mission acceptance for follow-up work

Start every integrated attempt in `TwoWarehouseDelivery` at the saved ROS
position (34, 50, 3) m with the package resting in A. Short trials may end
at a milestone. Each later trial repeats earlier phases autonomously.
No relocation, staged attachment, removed obstacles, manual guidance,
scene-derived navigation or diagnostic waypoints.

In a single ROS/Unity session and reset, the drone must accomplish all of the following.

1. Reach the observation area using onboard depth and avoid obstacles.
   Recognize the package with YOLO, localize it from calibrated observations
   and align the gripper using separate axis movements.
2. Grasp through the normal package workflow, confirm attachment and lift
   clear without unintended contact.
3. Carry the package to B on fresh, approved segments. Show the actual
   aircraft, gripper and load remained clear throughout travel.
4. Lower, release and verify detachment, settling and full containment in B.
   Withdraw to a predefined clear hover, verify the package remains delivered,
   then report `COMPLETE`.

ROS owns mission decisions, mapping, planning and commands. Unity owns
sensing, motion execution, collision checks and package mechanics. Keep one
endpoint, one movement publisher and one Unity writer. Isolate this work in
the opt-in surround profile. Preserve the default depth, heuristic, pickup,
navigation, passive study, warehouse HOLD and physics bench workflows.

## Hitbox decision — 2026-12-13

Keep separate rectangular boxes for aircraft, gripper and attached package.
The [unloaded comparison](verification.md#aircraft-cylinder-results) favored
the box for level pickup travel. Include swept rotors, gear, fittings and
camera housings, the full open gripper and the actual attached load pose.
Use the same physical dimensions in Unity and ROS. Keep the 0.25 m movement
margin on each exposed face and the separate 0.10 m depth surface reserve.

### Which cells matter

Use ROS world (X, Y, Z) = Unity (X, Z, Y) in metres. ROS Z is vertical.
The six directions are ±X, ±Y and ±Z. At the saved heading the pickup
approach is +Y. Derive the sign from the requested displacement.

Let **current clearance** be the union of the margin-expanded boxes at
the confirmed pose. **Validated clearance** is the portion of that union
whose clearance has been established and remains valid. For each proposed
leg, sweep every expanded box through the furthest possible stopping pose.

**Space requiring fresh free evidence = swept volume minus validated clearance.**

For a fully validated start and a +Y move, this usually leaves a thin slab
ahead of each box, spanning its full X and Z extents. A vertical lift checks
the top faces. A different direction uses different faces. Preserve gaps
between boxes. Subtract continuous volumes **before** converting to cells.
A 1 cm advance can enter a new part of a 25 cm cell without changing its
index. A cell touching both regions still needs evidence for the new part.

| Situation | Decision |
| --- | --- |
| Unknown outside the sweep, including space left behind | Ignore for this command. Keep mapping. |
| Unknown confined to valid current clearance | Allow reuse without reobserving it. |
| Unknown or expired evidence in any newly required portion | Shorten the move if the entire stop fits, otherwise hold or replan. |
| Known obstacle in any part of the sweep, including reused clearance | Revoke conflicting clearance and stop. |
| No movement requested | No new space to authorize. Continue contact and state monitoring. |

A turn starts a new check after a confirmed stop. Reversing into space the
drone has left requires current evidence there. A previous trip through that
space gives no permanent exemption.

### How clearance becomes valid

- At startup, stop and confirm the run, pose, load and geometry. Unity checks
  physical overlap of the complete boxes. Only the verified physical volume
  can account for self-occlusion. Establish the surrounding margin from onboard
  observations. An empty physical box alone cannot validate its margin.
- In the static warehouse, retain validated space continuously covered by
  the current envelope across ordinary map expiry. Keep this record separate
  from the occupancy map. Never write artificial free cells. Keep only the
  intersection with the new envelope after each verified displacement, adding
  the newly checked portion actually reached. A proposed path or queued
  endpoint cannot advance the record.
- Require same-session, same-reset applied feedback and a successful Unity
  sweep. Invalidate on reset, load or geometry change, contact, inconsistent
  pose, loss of trustworthy feedback or evidence that an object entered the
  space. Stop and rebuild before resuming. Treat a moving or released package
  separately from static warehouse geometry.
- Keep sensor health, observation age and command expiry independent of this
  record. Initially retain the required camera freshness checks. A healthy
  camera can leave unrelated cells unknown. Any later change to which cameras
  are required needs measured coverage of the complete stopping corridor.

## Implementation sequence

### 1. Establish the kinematic baseline

**Measured.** The [recorded trials](verification.md#kinematic-surround-trials)
include the legacy startup hold, two stationary v10 runs, a deliberate reset
and the first stops. In `stop2` the aircraft stopped at ROS Y 50.099998 m.
After old evidence expired, cells (129, 198, 7) and (129, 198, 11) became
unknown. Their Y interval is 49.50–49.75 m on the 25 cm grid. They are
behind the root and outside the new +Y leading slab. Whether their overlap
with the current margin was continuously validated must be demonstrated.
Timing interruptions are a separate problem.

**Comparison completed.** v10 is active in ROS and Unity. The original
`screen_first_step` remains available for stationary comparison. See
[directional results](verification.md#directional-clearance-results) for
the matched replay and subsequent rendering changes. Preserve the v12
experiment and recordings. The following stages describe acceptance
requirements. The [handoff](HANDOFF.md) tracks partial implementation.

### 2. Define the clearance needed for one movement

Implement the directional rule in `mapping/kinematic_clearance.py` and
reuse the map snapshot and box queries in `mapping/clearance.py`.
Check occupied evidence across the complete sweep independently of the
unknown-space exemption. Report which box, axis, interval and cells blocked
a command and why. Distinguish missing initial clearance, newly entered
unknowns, occupied cells, invalid state and stale sources.

**Check.** Extend `test_kinematic_clearance.py` and `test_study_geometry.py`
for all six signs, zero travel, overlapping boxes, the gripper and load,
partial cells, a thin wall, an empty box corner, reversal, expiry and reset.
Replay the two left-side cells. They should cease blocking +Y only if the
overlap is validated. Put an unknown cell and then an obstacle in the
leading slab and require a hold. An obstacle inside reused space must also
block. Confirm that the map remains unchanged and a failed move earns no
clearance.

### 3. Enforce one axis from planner to executor

Keep the six-neighbor search in `local_planner.py`. Audit `local_goals.py`,
grid-center connections, same-cell moves, path reuse, smoothing, the depth
follower and precise positioning. Split off-axis connections into ordered
axis legs. Try another order or replan when one leg is blocked. Screen
future legs provisionally and recheck each from the confirmed pose before
execution. A speculative search node cannot establish real clearance.

In `DepthNavigation`, `MotionController`, `TrajectoryExecution` and
`DroneCommandSubscriber`, reject multi-axis segments and prevent a frame
or queue from crossing a turn or reversal. Decelerate to rest, drain or
cancel the chain and require a matching fresh STOP acknowledgement before
changing axis, sign or movement method. Preserve immediate cancellation on
STOP, expiry or contact. Apply the same rules to precise positioning.
The existing positioning request deadline alone is insufficient.

**Check.** Exercise offset endpoints, a diagonal within one voxel, a blocked
corner, path simplification, vertical alignment, delayed or duplicate STOP,
long frames, queued segments, command loss and reset. Verify actual Unity
displacements as well as ROS commands. Require unchanged heading and no
motion along a second axis during each leg.

### 4. Verify the first stop and reach pickup

Keep the current 10 cm trial bound, 0.1 m/s speed cap, 0.25 m/s² commanded
ramp and 2 cm trial queue limit for the first comparison. Calculate maximum
travel before rest from the confirmed pose, including unreported movement,
outstanding segments, frame and feedback delays and normal braking. Avoid
double-counting travel already in the queue. Limit speed or hold when this
bound cannot fit. Preserve the 0.25 m command lead ceiling, 0.35 s plan age,
0.5 s observation age and 200 ms maximum segment lifetime.

**Check.** Repeat [the bounded trial](operations.md#kinematic-surround-trials)
from fresh starts. Record acquisition gaps, oldest source age at use, planning
and detection cost, simulation rate, command sequence, actual displacement,
speed, stop position, queue and contacts. Test expiry and loss within observed
space. Hold longer than six seconds after stopping, then request another
same-axis move. Verify both a safe continuation and a forced hold with
missing leading evidence. Diagnose sequence interruptions separately from
coverage. Require repeatable stops before increasing the travel bound.

Then extend access toward the configured observation goal with fresh local
plans. Test a detour requiring an axis change. Keep `DeliveryGuidance` in
charge. Reuse `StudySensorRig`, `study_transport.py` and the joined RGB,
sampled depth, calibrated intrinsics and acquisition pose in `study_detection.py`.
Require stable top-face localization at the observation point. The successful
visible-surface detections at startup did not establish a grasp. Test stale,
ambiguous, missing and mixed-run detections before permitting descent.

### 5. Grasp, switch geometry and lift

Use `PackageActionBridge`, `PackageHandling` and `DeliveryPackage`.
Check axis-by-axis alignment, reach, jaw closure and the actual displacement
when parenting the package to the mount. Audit `WarehouseCourse.Ignore`,
which currently filters the package from aircraft sweeps. Protect it from
unintended contact. Restrict intended jaw and support contacts to the
specific pair, alignment, phase and run. Maintain clearance to all neighbors.

Stop at each load transition. Require `PICKUP_DONE`, correct ownership and
fresh attachment feedback. Discard routes, clearance and incompatible map
evidence. Rebuild geometry from the attached pose and obtain fresh loaded
views before a vertical lift. Allow separation from the verified pickup
support only during lift. Reject delayed frames and acknowledgements.

**Check.** Test incorrect package, missed grasp, misalignment, an adjacent
obstruction, wrong support, reset and unexpected detachment. Verify actual
attachment, lift clearance and a loaded stop in Unity before horizontal carry.

### 6. Carry, place and withdraw

Verify loaded camera coverage and directional clearance at entrances, in
aisles and around obstacles. Check every leg with the attached package box. Measure usable transit height and speed on the actual course.
Treat the historical 2.7–2.8 m band and legacy 3 m target as candidates.
Keep a bounded timeout for lack of progress and record the first blocked
sweep. Replan from fresh onboard observations.

Lower vertically at B. Allow package contact only with the intended
destination support during placement. Release through the package bridge. Verify `DROP_DONE`,
detachment, restored gravity, minimum settling time and fresh same-run
`delivered` feedback. Refresh unloaded geometry and sensing. Revalidate the unloaded margin, protect the released package while
separating the jaws and check each withdrawal leg independently. Add a course-specific withdrawal
phase before completion, retaining existing public mission states.

**Check** the entire box stays inside B after withdrawal. Reject premature
release, bounce out, dragging, blocked retreat, stale confirmation and contact.
Cover guidance and acknowledgement failures in ROS tests and observe the
physical result in Unity.

### 7. Demonstrate repeatability

Freeze the scene, start, workload, contact policy, speed limits, timeouts,
placement and withdrawal tolerances before comparing finalists. Compare
25 cm and 10 cm grids on matched recordings, then take viable choices through
the same full course. Prefer the coarsest resolution that preserves obstacles
and passages and meets timing and delivery requirements.

Proposed acceptance is three consecutive successful fresh starts per finalist.
Record failures and interventions, phase durations, holds, minimum clearance,
source ages, processing cost, simulation rate and placement after withdrawal.
Restart the series after a relevant fix. Document the supported launch and
measured limits in [operations](operations.md) and [verification](verification.md).

For each implementation stage, follow the [project checks](verification.md#checks).
From the repository root, run affected buffered tests in the documented
Noetic environment, including clearance, geometry, depth navigation, control
loop and trajectory execution. Require no failures or unexpected skips.
Run `bash ROS1/scripts/run_typecheck.sh` after Python changes and resolve
introduced diagnostics. Compile Unity changes in 6000.6.0f1 and inspect the
editor log and `TwoWarehouseCourseVerification.VerifyNavigationSmoothness`
results. Check both sides of any changed message, coordinate, reset or load
contract. Preserve legacy regression coverage.

## Later integration of force-driven flight

Retain `PhysicsFlightController`, `PhysicsFlightBridge`, ROS `PhysicsExecution`,
the reference model and bench evidence. After kinematic acceptance, reuse the
mission, sensor and planning interfaces with a separately selected force-driven
executor. Revalidate tilt, inertia, motor response, joint attachment, loaded
occlusion, tracking and braking before repeating the full delivery trials.
Kinematic success does not establish force-driven performance.

<details>
<summary>Historical LiDAR study and retained evidence</summary>

## Completed vertical LiDAR density study

Status: **16/32-layer study executed**, 2026-12-12.
The user authorized this earlier study's execution. Controlled loaded/unloaded and moving
pairs, three full passive repeats per density, complete replay and focused checks
are complete. 32 layers clear 1,659/3,288 targeted fine-grid sampling gaps in the
final loaded pair, but lose 108 previously free cells and worsen the passive
workload. All three candidates have stale-input rejections; baselines have none.
Both mapping/inference gates fail at both densities, and all clearance queries
still block. **64 layers are not justified and were not tested.** No permanent
count, active configuration change or promotion was selected. Interlacing was not
implemented; the current direction is RGB-D replacement as described above.
[Measured results and evidence](verification.md#vertical-lidar-density-study--2026-12-12)
record exact windows, gain/loss witnesses, stage costs and attempt limits.

## Historical LiDAR study protocol

The sections below retain the executed protocol and conditional acceptance rules;
they are not instructions to rerun the study automatically.

## Goal and acceptance criteria

Determine whether denser vertical sampling supplies valid measurements to required
space currently falling between LiDAR rays, and whether its processing cost harms
simulation responsiveness or sensor freshness. A negative or mixed result is a
valid experimental outcome; do not keep increasing density until a pass appears.

Deliver a comparison that establishes:

- Which previously unmeasured cells receive **actual valid ray evidence**, and
  which remain unknown, for forward, yaw, pickup-direction and descent queries
  at 0.25 and 0.1 m resolution. Separate sampling gaps from blind views, occlusion,
  invalid ranges and endpoint reserve; a visible cell centre alone is not evidence.
- Same-pose gains and losses, including free → unknown and newly occupied cells,
  with representative source/beam/first-hit witnesses. Report complete query
  clearance separately; this experiment need not solve all unknown space.
- Acquisition cost, actual cadence, frame/physics progress, transport volume and
  ROS decode/integration cost under comparable baseline/candidate workloads.
  Check mapping and package-inference freshness using existing gates, not FPS alone.
- Correct physics poses, mount/identity validation, range states and real
  body/casing/load obstruction at each tested density. Preserve camera behavior.
- A recommendation supported by repeated measurements: density worth retaining
  for further study, inconclusive, or density unsuitable. Report all unresolved
  freshness/clearance gates. Do not promote a configuration automatically.

## Confirmed context and scope

Read [project context](project_context.md), [HANDOFF](HANDOFF.md),
[unknown-space causes](DEBUG.md#current-checkpoint--fresh-causes-diagnosed-proposals-ready-for-discussion)
and [completed physics-range repair](verification.md#physics-range-pose-repair--2026-12-12).
The camera render-order and physics-range pose bugs are repaired. Their relevant
checks remain valid while the implementation/environment remains unchanged.

The separately selectable candidate is
`ROS1/package/config/sensor_study/warehouse-three-lidar-housing-v1.json`.
Its top head has 128 × 16 rays, 360° horizontal/90° vertical FOV, 0.3–15 m range
and 0.1 s requested interval. This is an ideal angular-grid model, not calibrated
MID-360 hardware. Keep the active `warehouse-three.json` unchanged.

The earlier 0.1 m inventory has 514 no-crossing cells whose centres are within a
usable top view. That is evidence to investigate sampling, not a current target
count or proof every such cell can be cleared. That inventory predates the range
repair. The repaired `physics-range-pose-repair/live-01` replay has unknown unions
988/16,704; all queries still block. It has no complete new cause inventory.
Re-establish the sampling-gap subset with the repaired producer before measuring
coverage gains. Do not compare unmatched historical hover counts causally.

| Existing component | Role |
| --- | --- |
| `Unity/Assets/Scripts/Sensors/StudySensorRig.cs` | `Beam`, actual synchronous range acquisition, states and record generation; dimensions already configurable |
| `Unity/Assets/Scripts/Sensors/StudyPhysicsSnapshot.cs` | Repaired physics source/body/load pose and self geometry contract |
| `Unity/Assets/Editor/StudySensorCaptureVerification.cs` | Bounded saved-start loaded/unloaded capture and live publication |
| `Unity/Assets/Editor/PhysicsRangeCaptureVerification.cs` | Reusable independent pose/first-hit controls; warehouse helper currently assumes 16-layer edge indices and adds expensive audits |
| `Unity/Assets/Scripts/ROS/StudyCapturePublisher.cs` | Exact config hash and range-image transport |
| `ROS1/package/python/drone_sorting/mapping/study_capture.py`, `study_transport.py` | Dimension/beam decoding, identities and bounded source joins |
| `ROS1/tools/analyze_study_capture.py`, `study_clearance_export.py` | Complete replay and four required-space queries |
| `ROS1/tools/study_unknown_diagnosis.py` | Recorded-ray witnesses and no-crossing/view/termination diagnosis |
| `ROS1/package/nodes/study_mapping.py` | Passive mapping, per-source decode/integration cost and readiness status |
| `ROS1/tools/analyze_study_live.py`, `analyze_study_detection.py` | Existing passive timing/health gates |
| `docs/sensor-study.md` | Capture/live setup, CPU detector workflow and verification limits |

## Approach and significant decisions

Compare only vertical density initially. Retain 128 horizontal columns, the same
FOV, optical origin/mount, housing, mass/inertia, range limits, requested interval,
cameras and pixel stride. Use distinct experiment configuration IDs with frozen
bytes; pass the identical selected file to Unity and ROS for each run.

| Variant | Rays per acquisition | Planned use |
| --- | ---: | --- |
| 128 × 16 | 2,048 | Repaired baseline |
| 128 × 32 | 4,096 | First candidate, twice the baseline rays |
| 128 × 64 | 8,192 | Conditional follow-up, at most four times baseline |

Only proceed to 64 if 32 produces useful measured gap coverage, relevant residual
sampling gaps remain, and no repeatable new responsiveness/freshness problem
appears. Stop at 64. If 32 has no useful gain or is too costly, report that result
and discuss the next approach; do not implement interlacing in this task.

`Beam` uses cell-centred angular bins. Doubling height shifts old beam elevations;
the 32-layer set is not a strict superset of the 16-layer set. Do not claim
monotonic coverage, compare beam row numbers across densities, or quietly add old
beams to the new grid. Retain gains **and losses** with their actual directions.
Horizontal gaps and physical shadows can remain even with more vertical layers.

Use two complementary comparisons:

1. **Controlled same-pose coverage:** identical aircraft/payload physics poses,
   collider geometry, query cells and camera evidence; vary only top sampling.
   Use real physics queries/valid producer returns, with each variant's own
   metadata/configuration. Never fill gaps by ray interpolation or extend self
   returns. Clearly label this controlled diagnostic separately from a complete
   hovering observation window or live transport run.
2. **Normal passive workload:** fresh loaded stationary ROS/Unity runs at each
   density, with natural interpolation and no forced equal poses. These establish
   operational cost/health and fresh whole-window clearance, not paired-pose
   coverage attribution.

Build the smallest evaluator-only adapter needed for the controlled comparison;
no new production sampling algorithm or schema is expected. Before relying on it,
prove pose/geometry equivalence and independence of the query set. Acquire variants
without a physics advance between them, or use a separate manually stepped fixture
restored to identical physical states. Do not teleport an operating flight fixture,
leave duplicate housings active, or disable interpolation globally. Bound work so
it cannot repeat the prior one-frame exhaustive-mesh stall. If exact same-pose
collection cannot be established, resolve that first; unmatched hover captures are
not a substitute. This adapter is proposed, not an existing API.

## Ordered implementation and verification (executed protocol)

### 1. Freeze the repaired baseline and define a repeatable measurement harness

Inspect Git status and preserve the dirty worktree/current branch and `.meta`
files. Save a scoped restore archive and source/config/scene hashes before edits.
Confirm retained repair evidence exists; reuse unaffected checks rather than
rerunning the completed diagnosis. Use new ignored output folders under the
proposed `ROS1/build/front-sensor-verification/lidar-density-study/` root.

Inspect producer/decoder/config limits and current fixture/observer APIs. Create
separately named 32-layer experiment config and a proposed reusable Editor/offline
comparison runner, following existing tooling structure. Add 64 only if justified
by step 3. Prefer configuration and evaluator changes; avoid production refactors.

Collect a fresh repaired 16-layer loaded baseline and identify current no-crossing
cells in usable top views. Cover both voxel resolutions and all four queries.
Retain exact witnesses and ambiguity labels; do not assume the older 514-cell set
or every no-ray cell is a density target.

Define performance collection before comparing variants. Existing physical traces
check attachment/contact but do not directly measure FPS. Use a lightweight
Editor-only observer to record monotonic wall times, distinct rendered frame count,
simulation/fixed-time advancement and frame intervals. Retain requested frame cap,
vSync, fixed timestep, time scale, GPU backend/Resident Drawer and relevant hardware.
Report achieved frames/s and simulation-time/wall-time progress, not editor-update
frequency. Record per-source capture_ms/revisit intervals, binary payload bytes,
ROS decode/integration/sweep costs and mapping/inference ages/unavailability.

**Check:** baseline completes physically, records all required heads and the full
measurement window, and decodes under existing identity/mount rules. Observer
adds no motion authority and no heavy ray/mesh audits to performance runs. Confirm
that measured timing is not primarily the forensic analysis callback itself.

### 2. Compare 16 versus 32 layers at controlled poses

Establish the controlled collection described above with at least the loaded saved
start pose and a translated/rotated control pose; include an unloaded control.
For each pose freeze one independent assembly/query definition. Replay identical
camera evidence with each measured LiDAR variant under the unchanged map policy;
label the combined evaluator data explicitly rather than forging a normal
multi-source acquisition or silently rewriting a frozen configuration.

Compare both resolutions, all four queries and exact shared cell coordinates.
Count unknown → free, free → unknown and occupied changes; verify every claimed
newly cleared target cell is traversed by a valid measured segment before its
return minus reserve. Trace representative newly cleared and still-unknown cells.
Distinguish usable-view sampling gaps from rays newly stopped by casing/body/load,
invalid ranges and spaces outside the view. Reconcile query counts and overlapping
unions; do not compare counts from different query cell sets as gains.

Use independent angular equations/first-hit controls for each density, including
external targets, real self/too-near/no-hit returns, optical/body metadata and
bounds. Do not reuse hard-coded row 15 as the bottom row at 32/64 layers; verify
physical directions and FOV-edge rays. Keep source identity and dimensions correct.
No actual missed obstacle has yet been demonstrated; coverage changes alone do
not establish thin-object detection reliability.

**Check:** a coverage gain has actual ray witnesses and unchanged query/pose inputs;
losses are retained, not suppressed. A no-gain result is documented. Do not claim
full gap elimination unless every target cell is resolved by valid evidence in
the declared tested set; remaining blind/occluded/reserve space still blocks.

### 3. Measure simulation and full passive workload costs

Start with a short unloaded correctness smoke at 32 layers, then compare the
loaded 16/32 variants under normal acquisition and real ROS consumption. Use fresh
maps/nodes/output folders for each run, the exact selected file bytes and unchanged
capture duration/settings. No aircraft motion or density-dependent cadence tuning.

Run three loaded repeats per compared density, alternating baseline/candidate
order to reduce warm-up/order bias. Use the same bounded 30-second measurement
window through `BeginWarehouse(..., live:true, loaded:true, captureSeconds:30)`;
retain normal renderer warm-up/attachment settling and analyzer startup exclusions.
The mapper/detector observers must bracket the complete declared window and source
shutdown. Keep machine/background workload and detector CPU/thread settings fixed
and recorded across comparisons. A truncated/failed run stays a failed attempt;
report the reason before replacing it, and retain valid baseline variability.

Use sourced Noetic and the existing Catkin workspace/native traversal with:

```text
roslaunch drone_sorting study_mapping.launch configuration:=<absolute variant> loaded:=true map_radius:=4 accelerated_rays:=true rgb_source:=package-view
```

This stage includes the existing real CPU detector service and inference observer
as documented in [study operation](sensor-study.md); pin its actual version,
settings and RGB input. Do not substitute the previous protocol-only smoke with
empty `rgb_source` for full workload acceptance. Start no movement nodes. Keep
all expensive forensic inventories and controlled-pose queries outside timed runs.

For each repeat report per-source p50/p95/max acquisition time, achieved cadence,
frame interval/FPS, simulation progress, byte rate, decode/integration/sweep cost,
oldest-required age, missing/unready intervals and inference health. Distinguish
published inputs, actual integrations, coalesced/replaced work and observer gaps.
Use consistent aggregation and show variation between repeats, not a single best
run. Correlate any slowdown with stage timings; do not assert LiDAR causality from
a single noisy run. Check physical attachment/no contacts throughout.

The existing passive timing gates have failed on earlier revisions/workloads.
Re-measure the baseline; do not assume it passes. A candidate is **not accepted as
freshness-safe** while the unchanged mapping or inference gate fails, even if it
looks no worse than baseline. It may still show a useful coverage/cost tradeoff for
discussion. A repeatable new candidate-only freshness failure, physical/stop timeout,
or failure to maintain the configured simulation progress is a stop/escalation
signal for density, not permission to increase thresholds. For smaller cost changes,
report absolute/relative values against the repeated baseline variation; if they
cannot be distinguished from noise, mark cost inconclusive. Do not invent a new
safety budget or diagnose/fix the pre-existing freshness issue within this task.

Only after reviewing 32-layer coverage and cost evidence apply the bounded 64-layer
condition above. If tested, use the same controlled comparison and repeated live
procedure. Do not auto-select the highest ray count.

**Check:** mapping and inference analyzers validate retained source identities and
whole-window health. Coverage and performance conclusions are separately stated.
All variants retain the same age limits and unknown/occupied blocking policy.

### 4. Verify affected tooling, report the tradeoff and preserve the checkpoint

Use readable-code during any implementation and project-verification for checks.
Compile affected Unity/C# in the pinned Editor and inspect compiler/Console logs.
Reuse `PhysicsRangeCaptureVerification` controls where applicable; adjust/add only
meaningful density/row/shape vectors. Rerun affected camera checks only if shared
capture/geometry changes invalidate earlier evidence.

In sourced Noetic, from the repository root, keep package/tools/tests, existing
endpoint and ROS paths on PYTHONPATH. Verify NumPy in `/usr/bin/python3` and run
applicable existing tests, including changed analysis tests:

```bash
/usr/bin/python3 -m unittest test_study_capture test_study_transport test_study_geometry test_study_capture_analysis test_study_unknown_diagnosis test_study_live_analysis test_study_detection_analysis -b
```

Add only missing meaningful controls: dimension/row mapping, correct wire/sample
size, same-pose/query mismatch rejection, lost as well as gained cells, and incomplete
performance-window rejection as relevant. Parse changed Python and run
`bash ROS1/scripts/run_typecheck.sh` after Python changes. Report skipped/blocked
checks honestly. Reuse unchanged native-equivalence evidence if only configurations
change; run affected native tests if traversal implementation changes.

Replay complete fresh captures and export four-query clearance at 0.25 and 0.1 m,
with the same map history/window/reserve/margin. Keep controlled-pose results
separate from complete-window reports. Deliver a compact density comparison table
with targeted gap coverage, losses, residual causes, frame/simulation behavior,
source/ROS/inference cost and unchanged gate outcomes. Explain one concrete cell
example in plain language. State whether 32 helps, whether 64 was justified/tested,
and whether the density approach is promising, unsuitable or inconclusive.

Update existing DEBUG/verification/HANDOFF/study documentation and PLAN progress.
Keep all five cause decisions, both completed repairs, original captures and
failed attempts. Recommend a follow-up; do not implement interlacing, change the
active baseline, or promote an experiment config automatically. Finish one focused
same-agent self-review, inspect fixes and rerun only invalidated checks. Remove
disposable task artifacts, retain reproducible evidence/hashes, restore settings,
and stop only task-owned services. No commit/push without instruction.

## Preserved contracts and deferred work

Keep sensor mounting/casing, mass/inertia, physical shadows, camera range/no-surface
semantics, physics/render pose separation and return states 0/1/2/3. Density changes
are experiments in the ideal model; no hardware capability is implied. No beam
interpolation/cone fill, NaN fill, known-solid exemption or self-hit extension.

Keep 0.1 m endpoint reserve, 0.25 m movement margin, six-second history,
4 m horizontal/3 m vertical replay window, 0.5 s observation age, 0.35 s plan age
and 0.25 m command lead. ROS owns motion; Unity owns physics. Reset/STOP/expiry,
physical attachment acknowledgements and unknown/occupied blocking remain intact.

Causes 1/2 (out-of-view/obstructed space) remain separate design questions. Cause 3's
identified defect is repaired; real invalid-measurement limitations remain. Cause 5
is intentional protection. Alternating/interlaced beams, horizontal-density changes,
sensor relocation/addition, hardware selection, detector/freshness repair, candidate
promotion and warehouse flight are deferred.

## Historical work and progress record

The completed physics-range repair is recorded in
[verification](verification.md#physics-range-pose-repair--2026-12-12) and
[DEBUG](DEBUG.md#physics-range-repair--implemented-and-verified). Its deterministic
before/after controls, 100 loaded and 100 unloaded full-grid audits, 46 passing
Noetic tests, actual passive protocol smoke, 17 camera compatibility groups and
fresh replay remain evidence for that repair, not results of this density study.
The preceding planning/handoff task changed documentation only. Subsequent user
authorization led to the density execution recorded above; the earlier handoff's
unexecuted state is historical. Keep all failed attempts and completed repair
records. Timing repair, interlacing, promotion and flight remain outside this task.

### Execution checkpoint — 2026-12-11

Retained anchor for older links; historical scene/startup work predates this study.

| Current task | Status |
| --- | --- |
| Rewrite density experiment plan | Complete; documentation only |
| Baseline sampling diagnosis and lightweight measurement harness | Complete; fresh full-window gap subset 0/335 |
| Controlled 16/32-layer coverage comparison | Complete; loaded/unloaded, eight moving controls, gains and losses retained |
| Repeated passive workload/cost comparison | Complete; three repeats each, both gates fail, candidate stale rejections |
| Conditional 64-layer experiment | Not justified by measured cost/freshness; not run |
| Result discussion and documentation | Results documented; discuss next approach |
| Interlacing, permanent promotion, freshness repair or flight | Outside scope |

</details>

</details>

# Historical front-sensor direct-executor study

Status: closed-loop placement study completed with thirteen recorded moving
trials. Front-only navigation passed controlled scenarios; the full warehouse
endpoint and normal ROS mission integration remain incomplete. This document
replaces the previous fixed-LiDAR execution plan.

Historical direct-executor study: current force-driven prerequisites and the
expanded sensor-type/count/mount study are tracked in [docs/PLAN.md](../PLAN.md).
The active work resumed after context handoff; these historical results do not
validate the current physics controller.

## Latest execution checkpoint

Implemented `FrontNavigationTrial.cs`, `run_front_navigation_trial.py`, the bounded
matrix runner and independent result analyzer. Python chooses actions from range
measurements and a destination; Unity executes them with physical feedback and
collision observation. This isolated test transport does not replace production
ROS movement ownership or the default fixed-LiDAR profile.

Nine of thirteen recorded moving trials reached their declared destination. All
thirteen were contact-free, and every loaded observation retained attachment.
One fixed front range head with body yaw alone completed a 28.94 m obstacle detour
in 143.3 s. Raised/lowered mounts, additional fixed depth heads, an overhang, a low
obstacle with a load, and a 4 cm post were also tested. The finite-depth-only model
and the six-second rolling-memory variant held. Extra sensors were not necessary
for the controlled course; the tests do not rule out RGB-D navigation generally.

Warehouse diagnosis separated known occupied clearance and a restrictive local
route rule from sensor unknowns. Allowing collision-checked lateral bypasses with
the same single front sensor advanced the loaded drone 79.34 m, ending 4.34 m
short of the destination at a 540 s bound. The full warehouse test did not pass.
It incurred 114 freshness holds; pipeline/route throughput remains a limitation.

The working static-memory variant deliberately retains measured static evidence
and previously certified space for a trial, while ordinary voxel history remains
six seconds and new input/command freshness remains bounded. This is a separate
experimental assumption, not a silent relaxation of the production contract.
Starting clearance was independently surveyed; unknown external cells were not
filled to force progress. Sensor models are ideal geometric ranges, not validated
hardware. Tests used level travel and do not establish normal ROS pickup/delivery,
dynamic-world behavior, real flight or repeatability.

See [verification](../../docs/verification.md#front-only-closed-loop-placement-experiments)
for the full matrix, assumptions, unsuccessful runs, coordinates and evidence.
Twenty-eight focused Noetic tests, project type checking, Unity compilation/custom
fixtures and independent result checks passed. Keep the remaining implementation
and integration gates below open rather than treating these prototype results as
production completion. Next work should address warehouse throughput, calibrated
orientation-dependent clearance and production integration before adding more
hardware merely to overcome an old enclosing-box hold.

## Earlier offline checkpoint

- Added `FrontSensorCoverageVerification.cs` and
  `ROS1/tools/analyze_front_sensor_coverage.py`. Captured 48 static cases: eight
  headings at start, pickup and yard, unloaded/physically attached. No ROS movement
  controller or autonomous turn ran; no shipping profile was changed.
- Used a fixed front origin at Unity-local `(0,0,-1.4)` m, looking along local
  `-Z`, with an 848x480 pinhole approximation to an 87-degree horizontal stereo
  depth view, about 56.5 degrees vertically, and valid optical depth 0.6–6 m.
  This is ideal rendered depth, not a hardware stereo/noise simulation. The
  package-camera mount and production stream are unchanged.
- Compared enclosing versus separate renderer boxes padded by 0.25 m. These are
  static geometry candidates, not audited collision/rotor models. Used individual
  captures, six-second-aged heading history, and explicitly conditional starting
  priors; no renderer box was treated as sensor-derived free volume.
- No unseeded case passed. Assuming the current component voxels clear also
  produced no passes. Assuming the whole current enclosing box clear produced
  eight component-model passes across 96 case/source combinations (four poses/
  headings evaluated in front-only and combined modes). At unloaded yard heading
  180 degrees, the component model passed while the enclosing box held in both
  source modes. Other conditional passes also passed the enclosing model.
- At the unloaded start facing pickup, even the whole-start-box assumption left
  34 unknown newly entered endpoint cells with both sources and retained history.
  No occupied new endpoint cells were reported there. Endpoint counts explain
  failures; continuous sweeps remain the approval check.
- Eight new offline comparison tests and six existing clearance tests passed in
  Noetic; Pyright was clean. Unity compiled and completed the custom capture.
  These are not Unity Test Framework, physical obstacle-oracle or mission results.

At that offline checkpoint the representation hypothesis had conditional support,
but Gate 3's physically
justified milestone and Gate 4 remain open. Next: classify the newly entered
unknown region against actual geometry/FOV and independently audit the component
model, including collider proxies and rotor swept volume. Establish a surveyed
starting region or a reproducible observation sequence; then test sequential
forward acquisitions and the controlled obstacle matrix. The assumed priors in
this replay are not a surveyed startup implementation. Do not promote this
partial candidate to live execution or interpret its holds as disproving the
broader front-sensor proposal.

Evidence: `ROS1/build/front-sensor-verification/20261206/captures-1/`,
`summary-final.json` and `capture-1-unity.log`. Earlier summaries are intermediate
diagnostics. The fixture command is documented in operations; detailed results
and limitations are in verification.

## Goal and question

Test whether the drone can navigate the current warehouse course using a
front-facing navigation sensor, the retained package RGB-D camera and deliberate
body turns, without requiring every voxel in the current surrounding rectangular
clearance box to have sensor-derived free evidence.

Separate two questions throughout the experiment:

1. Can the proposed physical sensor arrangement observe the space needed for the
   next movement and a safe stop, including the full body and carried package?
2. Can a justified clearance model use those observations and previously
   established clearance without demanding evidence for irrelevant space?

The first candidate is one front-facing stereo RGB-D camera, rigidly mounted to
and turning with the body, plus the existing package camera. Disable the top
LiDAR as a navigation input for this candidate. Left/right observation uses body
yaw; up/down observation initially uses the front camera's actual vertical field
of view. A pitch mechanism or front 3D LiDAR is a separately measured alternative
if a specific remaining gap justifies it, not an assumed part of the first pass.

The first milestone is a short forward segment that the existing box model
rejects because of irrelevant unknown cells, but the candidate correctly accepts,
paired with a nearby obstacle case that the candidate correctly rejects. A full
delivery is a later validation target, not the prerequisite for learning whether
this idea helps.

## Baseline and interpretation

Read [HANDOFF](../../docs/HANDOFF.md), [project context](../../docs/project_context.md),
[limitations](../../docs/LIMITATIONS.md) and the latest
[verification](../../docs/verification.md#fixed-sensor-timing-and-yaw-gate--2026-12-06)
before implementation. The earlier fixed top LiDAR plus downward package-camera
experiment remains the measured baseline:

- The bounded 120-second mission held at ROS `(34,50,3)` before pickup. Fresh
  starting-box diagnostics stabilized at 890 unknown, 1,266 free and zero occupied
  cells. Stale observations were a separate source of holds.
- Eight-heading static captures left 449 unknown starting-box cells even in an
  optimistic unaged union; normal ageing left 577. These are results under the old
  arrangement and clearance model, not proof that forward navigation needs more
  sensors or that the proposed arrangement will work.
- Timing work improved stationary throughput, but one planner-publication input
  age reached 0.519 s against the 0.5 s limit. No post-fix full mission passed.
- Autonomous yaw does not exist. Earlier successful depth deliveries used moving
  camera viewpoints; one heuristic delivery passed physically. Keep those results
  associated with their original workflows.

Current `ObservedClearance` requires all intersecting voxels in an axis-aligned
vehicle envelope to be free. Both `LocalPlanner` and `LocalGoalPlanner` reject an
unobserved starting envelope. Translation sweeps are already checked continuously
at voxel-overlap events; diagonal sweeps already avoid requiring unused corners
of an enclosing path box. Preserve those existing protections rather than
assuming every conservative behavior comes from the same approximation.

## Scope and preserved contracts

- Resume on `experiment/front-side-sensors`. Inspect Git status and
  preserve all existing tracked/untracked experiment files. Do not commit, push,
  switch branches or merge as part of executing this plan unless requested.
- Preserve the existing fixed-sensor baseline, original package workflow,
  navigation-only workflow and heuristic delivery. Add an explicit experimental
  profile rather than silently replacing their sensor or clearance behavior.
- Preserve the saved course, package, mission destinations and package-camera
  mount/calibration. Place controlled obstacles in disposable test fixtures, not
  as permanent changes to the delivery scene.
- Preserve user-owned HDRP settings and `Unity/Assets/_Recovery/` with its `.meta`.
  Keep new Unity asset `.meta` files with their assets.
- ROS owns guidance and movement commands; Unity owns physical execution and
  sensing. The motion controller remains the sole movement-command publisher.
  Mission guidance continues to own pickup/dropoff phase selection.
- Use ROS warehouse metres: `(X,Y,Z) = Unity (X,Z,Y)`, with ROS Z up. Specify body,
  sensor and optical frames explicitly; derive view direction from calibration.
- Preserve 0.5 s observation freshness, 0.35 s plan age, 0.25 m command lead and
  the existing six-second voxel evidence lifetime for the initial comparison.
  Sensor freshness and historical evidence age are separate requirements.
- Keep existing physical geometry and safety margins. Geometry refinement may
  remove enclosing-box empty space only when justified against calibrated body,
  rotor, landing-gear, sensor and load geometry; do not reduce margins to pass.
- Initial travel is slow, forward relative to the calibrated front view, with
  stopped observation turns. Sideways/backward navigation, simultaneous
  translation/yaw, dynamic obstacles and real flight are outside initial scope.
  Test ascent/descent separately before permitting them in the mission.
- Retain precise package positioning, acknowledgements, attachment checks and
  physical delivery confirmation. Forward-only travel does not automatically
  authorize existing pickup/dropoff position commands.

## 1. Specify the experiment and starting condition

Before implementation, record the candidate profile and acceptance configuration:

- Identify a documented stereo depth-camera class and record its depth horizontal
  and vertical FOV, near/far usable range, resolution, sampling, acquisition rate,
  invalid-depth behavior and mount position/orientation. Treat these as simulation
  assumptions until hardware behavior is represented and validated.
- Audit how the front mount can see past the body, rotors and load. Include the
  actual mount/housing in collision geometry. Do not reuse the legacy forward
  sensor's relocated centre/corner origins or hide real occluders.
- Record the body/load geometry model, calibration tolerance, localization
  uncertainty assumed in simulation, safety padding and supported movement types.
- Define a bounded clear starting region and how it is established. For controlled
  tests, a declared surveyed starting region may be supplied as a test-only prior;
  label every run that uses it. It must have explicit spatial bounds and run
  identity, and cannot supply the route or future obstacle layout.
- For an unseeded trial, require an actual startup observation procedure capable
  of establishing the required initial clearance. If no first movement or turn
  can be justified, report that startup limit instead of inventing clearance.
- Being stationary without contact proves neither surrounding padding nor empty
  gaps between vehicle parts are obstacle-free. Known own-solid geometry also
  does not establish free space outside those solids.
- Fix numerical trial limits before live testing: initial speed, yaw rate,
  observation timeout, heading-attempt limit, no-progress bound and tolerances.
  Derive the travel horizon from measured sensing/control delay and stopping
  behavior. Do not substitute command lead for stopping distance.

**Gate 1:** the sensor, body/load model, starting assumption and movement policy
are explicit and reproducible. Any result relying on a surveyed start is reported
as conditional on that assumption.

## 2. Add calibrated front observations and offline capture

Implement the first candidate as an opt-in source, keeping the package camera's
normal RGB-D/perception schedule and behavior intact.

- Capture from the physically fixed front origin. Publish coherent depth,
  calibration, sensor/root poses, acquisition time and session/reset identity.
  Extend Python/C# topic registrations and transport metadata together if needed.
- Model finite FOV, minimum range, missing depth, self returns and load shadows.
  Do not manufacture free evidence from invalid pixels, self-occluded rays or
  depth beyond the declared range. No renderer/collider oracle may fill the map.
- If existing depth infrastructure is reused, verify its source semantics against
  the chosen camera assumptions. Collision-proxy depth and ideal physics rays
  must not be described as validated physical stereo-camera performance.
- If reducing resolution, select measured pixels with correct intrinsics; preserve
  thin-surface samples and invalid values. Do not average away obstacles.
- Keep queues bounded and timestamps acquisition-based. Require every source
  actually used by this profile to meet its own freshness rule. Disabled LiDAR
  must not remain a required source; package RGB needed for detection must retain
  its separate validity requirements.
- Extend reusable fixture/replay tools where their responsibilities fit. Capture
  startup, pickup approach, doorways, obstacle approaches, yard, Warehouse B entry
  and delivery approach, unloaded and with a physically attached package.
- Include multiple body headings and short sequential forward acquisitions with
  realistic elapsed time. Static fixture teleports are measurement tools only;
  do not count them as safely executed turns or autonomous travel.

**Gate 2:** calibration, frame transforms, valid/invalid depth and real occlusion
are verified. Captures are sufficient to compare candidate movements without
running a mission controller.

## 3. Evaluate movement-specific clearance on the same recordings

Implement a replay-only candidate first. Define its safety argument before
wiring it into live command approval.

### Required distinctions

For each proposed action, report separately:

- Known vehicle/load solid and any voxel containing additional external space.
- Current clearance established by observations or the declared starting prior.
- New external space entered by the full body/load during the action.
- Space needed while stopping, including uncertainty and existing padding.
- Unknown space outside those required regions, which may remain unknown.

Use a calibrated union of conservative components where it improves the physical
representation. Include rotor swept regions in the collision model; their empty
air is not automatically known free. Partial voxel overlap with an own solid is
not permission to classify the whole voxel or an entire renderer box as free.

A candidate may reuse established clearance through a static region, but it must
track its provenance, acquisition age and validity. Preserve expiry and reset
handling; querying or revisiting a region must not refresh its evidence. Do not
ignore an external occupied observation because a prior or body model overlaps it.

### Movement approval

- Check the continuous occupied/safety sweep of each supported movement, including
  intermediate orientations for turns. Endpoint-only checks are insufficient.
- Require observed or otherwise explicitly justified clearance for relevant
  external space. Do not replace all-free checks with a coverage percentage or
  silently treat unknown cells along the route as free.
- Permit a short forward step only when both its execution and bounded stopping
  region remain justified. Re-evaluate before advancing toward unseen space.
- Preserve the valid current/retained clearance needed by rear and side body parts;
  forward-only operation does not make those parts irrelevant during a turn,
  braking deviation or a changed body/load configuration.
- Audit both local path search and local-goal selection. A new command check is
  ineffective if an older starting-box gate prevents either planner from reaching
  it. Conversely, deleting those gates without replacement is insufficient.
- Record why an unknown cell is irrelevant, already justified, or blocking.
  Ground-truth labels may explain a result offline but cannot grant approval.

### Paired comparisons

Replay each recording unchanged through both clearance models, preserving its
acquisition timestamps. Across sensor layouts, match poses, heading sequences,
elapsed observation budgets, map settings, starting assumptions, goals and load
state; report timing differences rather than pretending captures are simultaneous:

| Sensor input | Existing box clearance | Candidate clearance |
| --- | --- | --- |
| Fixed top LiDAR + package camera | Retained baseline/replay | Isolates clearance-model effects |
| Front RGB-D + package camera | Isolates sensor-placement effects | Tests the proposed combination |

Keep geometry refinement and retained-clearance changes separately identifiable
in diagnostics or staged runs. Report a failure where it occurs rather than
combining several changes and attributing the result to one of them.

**Gate 3:** demonstrate the first paired milestone: safe forward progress becomes
possible despite irrelevant unknown cells, while a matching collision-relevant
unknown or occupied region still blocks. If the candidate gains nothing or makes
unsafe approvals, resolve that result before live movement.

## 4. Validate geometry and decisions against an independent oracle

Use Unity scene geometry only in a separate test observer to evaluate the actual
body/load swept volume, minimum separation and contacts. Retain existing Unity
physical safety checks, but report any command they reject; collision prevention
by the executor does not make an unsafe planner approval correct.

The test oracle must not supply ROS routes, free cells, observation headings or
movement permissions. Diagnostic centre rays and a few clear probes are not
full-volume collision checks. Cross-check mathematical sweep tests with independent
segment/shape intersection or sufficiently justified continuous geometry queries.

| Controlled case | Required outcome |
| --- | --- |
| Clear forward corridor; unknown space behind/outside the required sweep | Advance when current clearance and stopping region are justified |
| Same setup with unknown space in the newly entered corridor | Hold or observe before entering it |
| Offset pole at a rotor tip; centre ray clear | Reject the conflicting action |
| Overhead beam or low obstacle beside the package | Reject the affected translation/ascent/descent |
| Partially occluded thin obstacle | Detect and reject when measured; never approve unseen relevant space as clear |
| Corner hiding the next corridor | Stop and observe; continue only with sufficient evidence |
| Clear turn endpoints but intermediate rotor/load collision | Reject the turn |
| No safe first turn or insufficient initial clearance | Hold with a startup/rotation reason |
| Depth invalid, missing, delayed or evidence expired | Begin stopping early enough to remain within justified clearance and execution validity |
| Session/reset, attachment or load geometry changes | Invalidate affected priors, plans and execution permissions |
| Narrow gap between conservative component bounds | Accept only if the physical model plus unchanged margins truly fits |
| Unloaded path that conflicts with the attached package | Reject the loaded path |

**Gate 4:** zero unsafe approvals in the controlled matrix and independent sweep
checks, plus successful progress in the intended positive cases. A model that
always holds is safe but does not establish usefulness. Test outcomes establish
behavior for these cases, not a general collision-free guarantee.

## 5. Add ordered yaw execution and bounded observation behavior

Proceed only if offline evidence shows a useful, justified sequence. Rotation is
an architecture change across ROS and Unity, not a camera-only animation.

- Specify yaw frame, sign, units, wraparound, angular rate, tolerance and duration.
  Add physical orientation feedback; derive requested bearing from the front
  camera's calibrated optical axis rather than the mesh's apparent front.
- Extend command ordering, identity, expiry, STOP acknowledgement, cancellation
  and course/session reset handling coherently on both sides. Preserve legacy
  translation behavior and keep one motion-command publisher.
- Require confirmed stopped translation before rotation. Track execution states
  explicitly: stop, observe, choose a justified action, turn, await matching fresh
  acquisition, replan, then travel. A clear rotational sweep is required before
  the first turn; the old enclosing-box test is a comparison, not the only possible
  proof, but an unchecked turn is never the replacement.
- Rotate calibrated load geometry correctly. The old root-relative world-axis
  package box cannot be reused as self-solid clearance at arbitrary yaw.
- Enforce forward travel relative to the calibrated view, within a recorded angle
  tolerance. Account for turns in path following and local-goal selection.
- Bound observation time and attempted headings. Stop retrying if evidence gains
  cease, transport is stale, no justified turn exists or no forward progress is
  possible. Report coverage, timing and execution faults separately.
- Keep observation turns out of precise pickup/dropoff until those phases are
  explicitly validated. Reacquire valid observations after a turn; do not treat
  the request or turn acknowledgement as proof that the camera saw the new view.
- Verify the stationary sensing/perception workload before executing live yaw.
  Recheck source and approval validity through execution and stopping; expiry
  handling must not rely on beginning to stop only after clearance is unusable.

**Gate 5:** bounded turns and stops execute correctly, including with the package,
with no oracle input, conflicting translation, intermediate collision or stale
approval. Stationary and turning sensor/perception workload must also satisfy the
unchanged timing rules before forward trials.

## 6. Run progressive ROS/Unity trials

Use fresh run/session identities and save configuration, revision/diff and evidence
before retries. Inspect process ownership and helper scripts before starting or
stopping anything. Change one diagnosed factor at a time.

1. Reuse the Gate 5 stationary/yaw timing results if code, configuration and workload
   are unchanged; otherwise run those checks before translation. Include navigation
   sensing, package perception and the host detector. Record acquisition
   cadence, source/worker/publication ages, dropped/incomplete bundles and startup
   separately from steady operation. Report p95 and maxima; good averages alone
   do not pass the freshness gate.
2. Run short unloaded forward segments, then a doorway/obstacle/turn sequence.
   Measure stopping after an obstacle hold, input loss and STOP. Start slowly;
   retain the configured 2.0 m/s delivery baseline for a later separate check rather
   than claiming a slow result validates that speed.
3. Repeat the same navigation cases with the package physically attached. Verify
   attachment, yawed load geometry, mount occlusion and minimum clearance.
4. Test required ascent/descent and package approach/lift/lowering transitions.
   Identify the sensor evidence or separately validated precise-positioning rule
   supporting each action. Navigation-only forward success does not validate them.
5. Run navigation-only A-to-B using the experimental profile. Compare identical
   route sections with the baseline where feasible; identify unavailable matched
   comparisons instead of comparing incompatible historical timings.
6. Run the real pickup/carry/drop mission with dashboard and a passive physical
   observer only after the preceding gates pass. Start with a 120-second diagnostic
   bound; allow a recorded bound up to 600 seconds for a progressing mission.
   End on contact, unsafe approval, failure or persistent no-progress cycling.
7. Seek three consecutive fresh-run passes for the representative unloaded and
   loaded navigation sequences, then three for full delivery if reachable. Include
   all attempts in the report. Three passes are a limited repeatability check, not
   evidence of real-world reliability.

A full delivery pass requires physical pickup, retained attachment through travel,
collision-free observed execution, release and settled containment in Warehouse B,
plus matching mission/physical run identity. `COMPLETE` alone is insufficient.
If any stage fails, preserve evidence and diagnose it; do not repeat unchanged
missions or weaken freshness/clearance to obtain completion.

## 7. Conditional sensor alternatives

If the front-camera candidate fails, first identify whether the cause is physical
visibility, map sampling, clearance representation, execution or processing.

- For a vertical blind region, compare a physically realizable pitch mount using
  the same camera against a front 3D LiDAR profile. State what coverage each gains
  and loses, observation time, self/load occlusion and added hardware complexity.
- A pitch variant needs actual calibrated acquisition orientation, finite speed,
  limits and sensor-head sweep clearance. Fixture viewpoints cannot teleport or
  move outside a realizable mount and then count as usable flight evidence.
- A 3D LiDAR variant needs a documented beam pattern, vertical/horizontal FOV,
  near range, cadence and return semantics. A 2D scan alone is not a substitute
  for checking a 3D flight corridor.
- Compare available mass, power and cost information before recommending hardware.
  No hardware purchase, extra surrounding sensors or warehouse redesign is part
  of this experiment. Report a justified alternative before expanding scope.

Do not add another sensor simply because the original box's percentage coverage
is low. Conversely, do not promise that a tighter representation can solve a
physically unobservable collision-relevant region.

## Implementation locations and verification

Use the project context map to locate callers and tests before editing. Relevant
existing ownership boundaries are:

| Responsibility | Starting files |
| --- | --- |
| Sensor capture, calibration and runtime wiring | `Unity/Assets/Scripts/Sensors/{DroneRgbCamera,RgbDepthCapture,ForwardObstacleCamera,FixedLidar}.cs`; `ROS/DroneCameraPublisher.cs`, `ROS/DroneCameraMessages.cs`; `Warehouse/WarehouseSetup.cs` |
| Source identity, synchronization and evidence | `ROS1/package/python/drone_sorting/mapping/{fixed_sensors,live_mapping,depth_map}.py`; Python/C# topic definitions |
| Shape, clearance, path and local-goal decisions | `mapping/{clearance,local_planner,local_goals}.py`; `control/{depth_navigation,depth_follower}.py` |
| Command/STOP execution and feedback | `control/{motion_controller,trajectory_execution,approved_trajectory}.py`; `Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs` and state/telemetry publishers |
| Replay, geometry checks and physical observations | `Unity/Assets/Editor/{FixedSensorCoverageVerification,DepthEnvelopeAudit,CourseDeliveryVerification}.cs`; `ROS1/tools/analyze_fixed_sensor_coverage.py`, `observe_fixed_sensors.py` |
| Explicit experiment selection | ROS `config/` and `launch/`, starting with `course_delivery.launch`, `depth_mapping.launch` and passive benchmark composition |

Short `mapping/` and `control/` paths above share
`ROS1/package/python/drone_sorting/`; shortened Unity `ROS/` and `Warehouse/` paths
share `Unity/Assets/Scripts/`. New files should follow these responsibilities;
reuse existing behavior without forcing the front-camera adapter into a decoder
whose hard-coded package-camera calibration it violates.

- Extend affected existing tests for coherent source bundles, calibration, invalid
  depth, occlusion, independent ages, resets and profile selection. Protect the
  retained package stream and absence of unintended LiDAR dependencies.
- Extend clearance/planner tests with positive and negative matrix cases,
  provenance/expiry, partial self voxels and independent continuous-sweep checks.
  Retain short-diagonal and unused-enclosing-corner regressions.
- Test yaw wraparound, stale/malformed commands, STOP/reset during turns,
  orientation mismatch, translation/rotation exclusion, intermediate-load
  collisions and missing post-turn observations. Check both ROS and Unity wiring.
- Parse changed Python and run affected buffered Noetic tests using the documented
  configured environment. Verify NumPy in ROS's `/usr/bin/python3`, not only the
  host detector environment. Run `bash ROS1/scripts/run_typecheck.sh` after Python
  changes; fix introduced diagnostics without blanket ignores.
- Run Python and Unity checks as standalone terminal calls with the working
  directory set through the tool. Follow [check commands](../../docs/verification.md#checks)
  and project instructions; do not replace the project's runners for convenience.
- Compile C# with Unity 6000.6.0f1 and inspect compiler logs. For Unity Test Framework
  runs, use explicit project/log paths and let the runner finish without `-quit`.
  Report custom Editor fixtures separately from Test Framework runs.
- Run `bash -n` on changed shell scripts. Inspect scene/prefab references and
  serialized diffs if affected. Do not run tests or replay concurrently with a
  timing acceptance check.

## Evidence, documentation and completion

Retain reusable tests and tools in source. Store raw captures, logs and summaries
in a new ignored directory under `ROS1/build/`, preserving the earlier evidence.
For each run record sensor/mount profile, clearance model, prior assumptions,
load state, source revision/diff, session/reset identity, movement limits and
actual outcome.

Report progress and safety together: distance completed, time, useful/failed
observations, turn count, hold reasons, relevant unknown space, unsafe approvals,
executor vetoes, contacts, minimum clearance and stopping/timing measurements.
A reduced unknown-cell count alone is not success. Separate startup, steady-state
and shutdown, and retain failed trials rather than presenting only passing ones.

Update the existing README, architecture, operations, project context, handoff,
limitations, verification and human-review sections when implementation changes
their subject. Keep historical evidence tied to its original setup. Document the
surveyed-start assumption and simplified sensing/localization/stopping model;
Unity results do not establish real flight or stereo performance on glass, thin
surfaces, difficult lighting or moving obstacles.

Before completion, perform one focused same-agent self-review of task changes,
including names, responsibilities, safety assumptions and both sides of any
transport change. Fix concrete issues, inspect fixes and rerun only invalidated
checks. Remove disposable task artifacts and preserve user files and evidence.

The experiment is complete when the report answers whether the candidate works
under the stated assumptions, identifies the limiting stage if it does not, and
records which gates actually passed. Update this plan's status with measured
outcomes; do not mark deferred implementation or unrun delivery tests as passed.

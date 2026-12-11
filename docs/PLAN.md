# Flight physics before sensor-placement experiments

Status: **refactoring implementation is complete; one sensing timing failure
remains open. The user agreed on 2026-12-10 to resume original-plan development
at sensor-study step 2. Capture/replay, reference sensor mass composition and
diagnostic yaw/response fixtures and passive live transport are implemented.
Static phase/mount challenges, opt-in native traversal and same-camera RGB
inference are implemented; step 2 remains partial.
Implementation is paused for compaction at the user's request on 2026-12-11.
Geometry, freshness and stopping/admission gates remain required before moving readiness.**
Prepared and implemented 2026-12-09 on `experiment/front-side-sensors`.
See [implementation and operation](physics-flight.md) and
[executed checks](verification.md#reference-flight-physics).

The [next sensor study](#planned-next-study-sensor-types-mounts-and-combinations) is planned
below. Its first capture/calibration increment is implemented. Development can
proceed with the timing issue recorded; this does not waive moving-readiness gates.

## Goal and task boundary

Make the warehouse drone accelerate, tilt, turn, brake and carry its package
through a configurable physical model. Future sensing experiments must observe
that resulting motion, rather than directly translate a block.

Deliver a tested, explicitly selected **physics flight profile**, a ROS/Unity
flight bench and measured unloaded/loaded response. This is the prerequisite for
the next sensor-placement study. Sensor comparisons, autonomous warehouse delivery,
dynamic obstacles, purchased hardware selection and real flight are later work.

“Realistic” means force-driven motion with checked assumptions and measured
response. No target aircraft mass, inertia or motor/thrust measurements have been
provided, so the first result will be a **reference simulation model**, not a
calibrated digital twin.

Use the [reuse research](research/drone-physics-reuse.md) for source and license
evidence. Preserve the [historical sensor experiment record](plans/front-sensor-direct-executor-study.md) and its recorded
progress. This physics plan is the current prerequisite; do not resume those
moving sensor trials as part of its implementation.

## Execution checkpoint

The settings asset, Flightmare calculation adaptation/MIT notice, Unity force
controller, physical rigid gripper/load, swept contact observation, explicit
profile and isolated ROS bench graph are implemented. Existing demos keep their
kinematic default; saved scenes/prefabs and sensor mounts are unchanged.

| Gate | Current result |
| --- | --- |
| 1: model/geometry | Reference parameters, saved four-rotor mount audit, positive inertia/headroom validation and independent model vectors implemented and checked |
| 2: unloaded flight | Deterministic hover, 0.5 m/s position step, yaw, progressive braking and timestep checks pass; parameters remain assumptions |
| 3: payload/contact/reset | Dynamic joint, moving release, normal Unity pickup/drop and carrying/braking reset pass; structural/body/rotor/load conflict checks retained in fixtures |
| 4: ROS bench | Parameter diagnostics, yaw settling and local-stop restart repaired; three fresh loaded and three unloaded full live runs passed with independent observers |
| 5: measurement | Refactored revision: 419 deterministic assertions, 36 rendered trials and all six physical benches pass. Five sensing runs pass; one publication age is 0.5442 s against 0.5 s. Strict sensing acceptance remains open; earlier six-run freshness passes apply to the pre-refactoring revision |
| 6: compatibility | Refactored revision: 500 Noetic tests without skips and clean type checking. One real legacy delivery passes; the historical route collision/variability is unresolved and its repair remains deferred |

[Refactoring record](REFACTOR_PLAN.md) tracks completed restructuring;
[verification](verification.md#refactoring-checkpoint--2026-12-10) owns the current
results. The agreed continuation does not mark either plan's unfinished gates
passed. New stationary study checks are recorded separately in
[verification](verification.md#configurable-study-capture--2026-12-10).

## Implemented approach and significant decisions

[Physics flight](physics-flight.md#reference-model-and-provenance) owns the model,
parameter provenance, frame conversions, physical attachment and contact geometry.
Its [bench protocol](physics-flight.md#bench-protocol) owns the ROS/Unity fields,
command ownership, expiry, stop identities and reset semantics. The
[project context](project_context.md) locates implementation and fixtures.
These references replace the completed implementation steps formerly copied here.

Keep the decisions that constrain remaining work:

- Unity Rigidbody/PhysX is the sole integrator. Selected MIT Flightmare calculations
  are adapted from the pinned version recorded in the research and attribution;
  upstream validation does not validate the C# adaptation or reference parameters.
  McGill code is not a dependency without clarified reuse terms; PX4 migration,
  propwash, batteries and suspended loads remain outside this task.
- The explicit physics profile preserves legacy defaults, warehouse geometry,
  package size, gripper reach and sensor mounts. Direct motion is allowed only
  during initialization/reset. Existing front-trial passes used a separate direct
  executor and do not establish force-driven autonomous navigation.
- The payload remains a separate dynamic body with a rigid joint; count its mass
  once. Reset removes the joint synchronously before either body is teleported.
  Release retains measured physical velocity/angular motion.
- Torque desaturation preserves collective thrust after independent motor clipping
  caused excessive climb during yaw. Yaw commands reserve 10% actuator-lag headroom.
  Forces and sweeps use physical poses rather than interpolated render transforms.
- Existing depth TTLs, evidence ages and command-lead limits remain unchanged.
  Neither those limits nor a predicted stopping anchor certify a braking corridor.

## Work sequence and verification gates

Stages 1–3 are implemented and have the local checks listed above. Their numerical
and geometry assumptions, including on-axis capture 0.15 m below the mount, remain
subject to calibration. The following work still blocks sensor-experiment readiness.

### Unity tooling

The user resumed execution after compaction on 2026-12-10. The two installed
Codex plugins are **Unity** (Unity Technologies, 0.1.10-beta) and **Unity Essentials**
(`unity-workbench`, 0.1.3). They provide guidance; neither installation by itself
connected this project to an Editor.

Use Unity's `using-unity` index and its CLI/Pipeline guides for version-correct
Editor operations. Prefer the official CLI plus one `com.unity.pipeline` bridge
when shell access is available. Use Essentials' MCP workflow to discover existing
bridges first and its Unity bug/build workflows for focused diagnosis/validation.
Do not install multiple bridges because two Codex plugins are installed.

CLI was updated from 1.0.1 to **1.3.0**, and official Pipeline **1.0.1** was
installed. A low-risk Console read confirmed successful compilation; live Editor
status confirmed advancing PlayerLoop frames in this checkout. The package diff
adds Pipeline and its dependencies only. The pre-existing HDRP manifest 17.7.0 /
lockfile 17.6.0 discrepancy remains unchanged. Pre-change source/package snapshots
are under `ROS1/build/physics-verification/resume-2026-12-10/before/`.

Keep all Editor commands pinned to the absolute project path. Use Unity CLI,
Pipeline and installed package command references for operations, with Essentials'
evidence-first bug workflow alongside them. Retain physical traces and regression
fixtures: Editor connectivity is not mission acceptance.

### 4. Connect and verify the isolated ROS flight bench

**Completed: repair the bench node's parameter typing.**
`ROS1/package/nodes/physics_demo.py` now returns typed finite numbers/vectors and
validates the full `FlightRequest` before publisher creation. It preserves numeric
inputs, rejects booleans/nonfinite values, enforces vector length three and duration
`(0,30]`, and retains the existing modes, coordinates and duration-to-HOLD behavior.
Six new `test_physics_demo.py` cases cover these boundaries and protocol rejection.
The unchanged configured type check reports zero diagnostics. The full Noetic suite
passed 481 tests without skips; all seven launch tests passed after adding the
optional `start_intent` switch. These are unit/static results, not live acceptance.

**Repaired: measured yaw settling and local-stop recovery.**
The strengthened deterministic test reproduced the old angle-only gap: yaw still
moved at 6.19 degrees/s after five seconds. The repaired controller generates a
rate target from measured heading, available torque, combined yaw inertia and
braking distance with actuator/loop lag. The expanded fixture passes 414 assertions, including final
0.5-second angular settling during the original five-second yaw window, both
loads/timesteps and twelve interrupted-yaw cases. Acceptance limits are unchanged.

The first repaired live run passed yaw, intent loss and command expiry but exposed
restart with an old stop identity when ROS missed the whole local BRAKING phase.
PhysicsExecution now requires a fresh HOLD handshake on changed stop identity,
even when Unity has already reached HOVER_READY. A regression covers both states.
The checker also awaits measured HOLD before failed-run completion when ownership
is verified, preserves the original failure, and rejects readiness timeout.

Three fresh unloaded and three loaded live benches and all independent physical
observers pass (`resume-2026-12-10/live-unloaded-{3,4,5}/` and
`live-loaded-{2,3,4}/`). The observer clears static state between runs without domain
reload and synchronizes both package setup poses before normal gripper pickup.
The current rendered matrix now passes all 36 trials with achieved-speed and
continuous-authorization checks. Earlier low-FPS, zero-stop and missed-speed
attempts remain recorded; their intermittent travel interruption was not fully
isolated. Do not infer cold-start readiness or autonomous avoidance.

The focused review corrected readiness cancellation and position/yaw dwell clocks:
0.5-second dwell uses simulation time, while wait deadlines remain wall time.
Six checker tests cover these boundaries. Independent traces from all six live
benches satisfy that dwell requirement on replay, with yaw completed within
3.90–3.95 wall seconds. At that earlier checkpoint the Noetic suite passed 490 tests without skips;
type checking reports zero diagnostics.

Use `physics_demo.launch start_intent:=false` with
`ROS1/tools/check_physics_bench.py` and `PhysicsFlightRosChecks.Begin` or
`BeginLoaded`; commands and observer contracts are in [physics flight](physics-flight.md).
The warm-up prepares a fresh measured session; it is not cold-start acceptance.
No movement source may bypass MotionController, and no stale pose may count as
settling. Preserve five-wall-second stop limits and local stabilization on loss.

Noetic access was restored after host-terminal `podman unshare id` initialization;
agent `rospy` and NumPy 1.17.4 imports work. The inherited `NoNewPrivs` flag remains,
so recheck access if namespace state is recreated. Recovery is recorded in
[verification](verification.md#plan-execution-checkpoint--2026-12-10).

### 5. Measure behavior and readiness for sensing experiments

Freeze parameters before final acceptance measurements and preserve failures and
tuning revisions. Use at least three fresh runs per final acceptance scenario,
progressing through 0.5, 1.0 and 2.0 m/s only after lower-speed cases pass and the
reserved region has enough stopping room. Measure loaded/unloaded acceleration,
tracking error, tilt, yaw, command-to-motion delay, stopping distance/time,
saturation, constraint error and timing. Achieved deceleration must be measured,
not assumed equal to its setpoint.

Manual-step 0.005/0.0025 s comparisons pass. The current 36-trial rendered
matrix also passes all speed/load/30–60 FPS pairs, with three repetitions each,
requested speed verified before braking and no lost authorization. Actual FPS
ranges are 28.52–30.06 and 56.67–60.04; maximum command gap is 0.1011 s.
Stopping/error comparisons remain within 5% or 0.01 m. See verification for
measurements and retained failed attempts.

**Pre-refactoring reference sensing freshness repaired and repeated.** Evidence in
`ROS1/build/physics-verification/freshness-throughput-2026-12-10/` passes three
fresh runs per load state, with independent physical observers. In the declared
ready-to-reset intervals, 2,181 map/publication pairs have no age over 0.5 s;
maximum publication age is 0.4206 s unloaded / 0.4083 s loaded. Live-slot selection,
fair source service, bounded publication work and equivalent ray/self-filter
optimizations are described in [DEBUG](DEBUG.md). Earlier failed revisions and
CLI setup timeout remain retained. These warm-bench repetitions do not establish
cold-start readiness, arbitrary-attitude clearance or a universal timing bound.
Noetic access recovered after host-terminal `podman unshare id`.

The later refactored revision has one 0.5442 s publication-age failure among
2,156 evaluated pairs. Its cause and regression attribution remain unresolved;
see the [current checkpoint](verification.md#refactoring-checkpoint--2026-12-10).
The user agreed to continue capture/test-area development while retaining this
failure. Moving readiness still requires the relevant profile's timing, geometry
and reserved stopping-space evidence. The
[freshness-budget research](research/sensing-freshness-budget.md) supports deriving
the eventual limit from those conditions; it does not establish a replacement
value or authorize changing the current 0.5 s contract.

The opt-in composition
`physics_demo.launch start_intent:=false sensing_workload:=true` runs one endpoint
and controller plus passive mapping/perception. `BeginSensing` and
`BeginLoadedSensing` enable existing publishers; the normal host detector runs.
Both workload benches pass physical flight, yaw, loss and reset checks. Captures
span about ±5.5 degrees roll/pitch and 90 degrees yaw; decoders check rigid mounts
and source identities. This is not a complete attitude or coverage validation.

The loaded audit first failed because child-only self geometry omitted the
separately jointed package. Camera geometry and LiDAR ownership now explicitly
include the held body. The 414-assertion fixture verifies self versus unowned
returns; the repaired loaded live audit passes. Shadows remain unknown.

Earlier checks failed the unchanged 0.5 s limit, locating long worker waits and
publication delay. The subsequent revisions exposed source starvation and
insufficient throughput before the final repair passed repeated matched runs.
[DEBUG](DEBUG.md) retains the causal evidence and failed revisions. Any new
configuration must repeat its own workload check without concurrent tests or
profiling; acquisition ages, sector coverage and unknown/occupied semantics
remain unchanged. Sensor-layout moving comparisons still require their gates.

Old world-axis carried-package filtering/envelopes do not authorize arbitrary
attitude. Keep autonomous depth travel disabled until stopping-aware clearance,
geometry and evidence contracts are implemented and verified. A geometry or
freshness failure leaves the profile unready for moving sensor-layout comparisons;
capture and calibration development can proceed with that failure recorded.

### 6. Verify compatibility and maintain supported use

Run affected ROS controller/settings/endpoint/launch/package checks and the required
`bash ROS1/scripts/run_typecheck.sh` in the documented Noetic environment. Existing
Unity legacy delivery fixtures passed. The pre-refactoring ROS/Unity
heuristic/package smoke failed; one later refactored smoke passes with physical
delivery confirmation, but does not resolve the historical route variability.
The failed smoke picked up and carried the package, then hit `Bldg_SteelFrame_S_001` at ROS
(35.025, 106.220, 3.0), about 88.91 seconds into physical observation. The new force
controller was inactive. On 2026-12-10 the user chose to finish physics/sensing
checks first and defer this legacy navigation repair. Preserve the failure; do not
claim complete compatibility or silently modify heuristic rules. The known fixed
LiDAR coverage hold is separate; preserve its evidence and margins.

[Verification](verification.md#checks) owns the environment and test commands;
[physics flight](physics-flight.md#verification-and-remaining-gates) owns fixture
commands. Use unittest buffering and preserve meaningful regression tests.
An empty selection, a skipped suite or `COMPLETE` alone is not physical success.
Record source/diff, graph, parameters, load, timestep, frame rate and outcomes.

Keep README, operations, architecture, depth-motion, verification, project context
and handoff consistent with supported behavior. Preserve Unity metadata, upstream
attribution, previous sensor evidence, research and unrelated stashes. Rollback
uses the legacy profile in a fresh launcher/Play session; restore timing overrides.

## Acceptance criteria

These remain the acceptance requirements. See verification for executed results;
local passes do not close unexecuted integration or sensing gates. Record any
justified parameter/tolerance change and invalidate affected measurements.
Hover/tracking/settling durations use simulation time; report wall duration and
real-time factor separately. Command freshness, expiry, feedback age and the
5 s stop timeout use wall time. Slow simulation must not extend authorization.

| Area | Required evidence |
| --- | --- |
| Model | Motor/allocation/rate outputs match pinned reference vectors within declared floating-point tolerance; analytic gravity/force/torque tests pass |
| Hover | After <=5 s settling, hold 20 s unloaded/loaded within 0.10 m and 2 degrees of target heading; no nonfinite state, contact or sustained saturation |
| Tracking | A 5 m level step at 0.5 m/s settles within 0.10 m in <=20 s; a stopped 90-degree yaw settles within 2 degrees in <=5 s; declared limits hold |
| Braking | All approved speeds settle below 0.05 m/s linear and 2 degrees/s angular motion for 0.5 s, inside the reserved stop volume; no early stop acknowledgement |
| Payload | Retained attachment and <=0.01 m joint position error; release point velocity/angular motion match pre-release motion within declared solver tolerance; mass counted once |
| Failures | Expiry, disconnect, delayed/reordered traffic, stale feedback and reset follow the defined outcomes; no stale restart or motor-cut HOLD |
| Collision | Body/rotor/load conflicts, an intermediate turn conflict and thin obstacle fail independently of controller success; valid package support is handled correctly |
| Timing/convergence | Halving the timestep changes stopping distance and settled-error measurements by <=5%, with a 0.01 m absolute floor for near-zero comparisons; render rate does not change selected limits |
| Sensing | Actual attitude/capture identity/occlusion preserved; existing acquisition freshness limits met under workload or readiness remains failed |
| Integration | Real ROS/Unity flight bench passes; legacy compatibility checked; no claim of autonomous avoidance or hardware validation |

## Assumptions, risks and later integration

Reference parameters are not hardware measurements. Ground-truth Unity pose,
a rigid gripper, no wind and the checked capture offset are first-stage assumptions.
Localization error, realistic sensor noise, dynamic obstacles, hardware drivers,
suspended loads and repeated autonomous delivery remain separate work.

## Original planning record

Execution resumed on 2026-12-10 at physics stages 4–6, fixed the Python
diagnostics and added real ROS bench observation/checks. Numerical interruption
and normal yaw settling checks pass. The user paused execution for plugin
assessment and documentation/cleanup, then resumed after compaction. CLI/Pipeline
are connected and repeated loaded/unloaded real benches now pass.
Current evidence and historical rendered results are distinguished in
[verification](verification.md#plan-execution-checkpoint--2026-12-10).
The sensor study has since started with stationary capture/replay; moving
readiness and the unresolved physics sensing timing gate remain open.

The initial plan inspected both executors, package handling, settings, scene
geometry, STOP/expiry contracts, fixture conventions and reuse research. After
implementation, completed procedural detail was consolidated into the operational
reference and verification record; this file retains scope, decisions, remaining
work and acceptance requirements.

## Planned next study: sensor types, mounts and combinations

Status: **step 2 partially implemented: capture/replay, live transport, physical
model/geometry and static phase diagnostics. Paused for compaction on 2026-12-11;
moving comparisons have not started**.
See [capture contract and operation](sensor-study.md). No sensor layout is
accepted as sufficient, and the original timing failure remains open.

Read the prerequisite [sensor and placement research](research/warehouse-drone-sensing.md)
before implementation. It compares modalities and documented drone layouts,
distinguishes ideal geometric sensing from device-specific validity, and identifies
calibration, manipulation occlusion, latency and dynamic-obstacle follow-up tests.
The static-world stages below remain the immediate scope; the research does not
establish a sufficient configuration or authorize dynamic flight experiments.

### Question, scope and success

Experiment with sensor types, mounting positions/orientations, sensor counts and
combinations to determine which provide enough environmental sensing for the
complete warehouse job: travel to a pickup area, observe and pick up a package,
carry it while avoiding obstacles, then approach a destination and place/release
it safely. The drone builds a local map from
body-mounted measurements and physically turns to gather more observations when
needed. It need not map the whole warehouse before moving. A downward-tilted
front camera is one candidate; it does not define the study's sensor type,
placement or count. There is no predetermined one- or two-sensor limit.

The first deliverables are calibrated sensing and short movement/pickup/drop-off
checks, followed by repeatable loaded obstacle courses. These are intermediate
tests with independent physical evaluation and explanations for progress and holds.
Final acceptance requires a complete physical warehouse pickup, transport and
drop-off mission with the selected configuration.
Dynamic-obstacle execution remains a separate follow-up phase with its own gate
below. Hardware selection, RGB-only depth estimation, gimbals and comparisons of
new navigation algorithms remain outside the immediate static study.

Start with simulated metric-depth cameras, 3D LiDAR/range sensors and sparse
directional/multizone ToF rangefinders, including combinations. Use existing capture
and mapping paths only where their measurement contracts fit. Additional sensor
models require an explicit sensing question and a validated observation adapter.
RGB alone does not supply the current mapper's distance input. Ideal rendered depth and geometric
ranges are simulation models, not validated hardware. Use the existing 1 kg
dynamic package and physical gripper/joint. Loaded transport tests may acquire it
through the normal gripper path during setup, but this does not establish autonomous
pickup. Full missions start unloaded with the package separate; sensing must
support approach, alignment, physical acquisition, loaded travel, lowering,
release and safe withdrawal. Retain attachment from acquisition until the commanded
release. Unloaded and loaded results must be identified by mission phase.

The study must report which tested configurations support each mission phase,
which complete the whole job, and why others fail. A safe HOLD is a valid finding,
but does not count as task success. Loaded course completion alone cannot establish
pickup/drop-off capability. Do not add sensors merely to eliminate unknown cells
outside the space the actual maneuver needs. Report sufficient tested arrangements
and their count/type/placement tradeoffs under the declared conditions; do not
claim a universal minimum sensor count from a finite experiment.

### Experimental design and constraints

Describe each configuration as a list of sensors with unique identities, model
type, local mount pose, intrinsics/beam pattern, valid range/return semantics,
capture rate, acquisition timing and modeled housing/mass. The list may contain
one or several sensors, including repeated types and mixed types. Keep the actual
configuration and its measured computational load with every result.

Count every sensor used by the job, including sensors dedicated to package
recognition/alignment or placement. Record each sensor's role and which phases
use it. If a shared pickup camera is held fixed during navigation comparisons,
include it in the total count and label that controlled assumption; a single
navigation sensor does not imply a single-sensor complete system. A range-only
candidate needs a validated package-localization path or an explicitly counted
complementary perception sensor before full-mission evaluation.

| Experimental factor | Comparisons |
| --- | --- |
| Sensor type | Depth vision, 3D ranging and sparse directional/multizone ToF, individually and combined; distinguish depth technologies only when their observation models support the distinction |
| Position | Front, raised/lowered front, and other audited body locations that cover travel, grasp or placement needs |
| Orientation | Level/downward/other useful fixed directions; the proposed tilted front camera is one branch |
| Count | Single-sensor and multiple-sensor configurations; increase count where useful without a preset numerical cap |
| Combination | Same-type sensors with complementary views and mixed sensor types, including the existing package camera when selected |

Use a staged comparison matrix rather than every possible Cartesian combination.
Include changes of type at fixed mount/count, changes of mount/orientation at
fixed type/count, and additions at otherwise unchanged configuration. Also test
targeted combinations, such as a new type at a new position or complementary
views, because factors can interact. A failure does not imply that another sensor
must be added: replacement, relocation, reorientation and combinations are all
candidate remedies, with no mandatory order. Include comparative candidates even
when the baseline succeeds, to measure their tradeoffs.

Freeze course, package, motion limits, mapping/clearance rules and mission/navigation policy
for paired comparisons. Keep intrinsics/sampling/rate fixed within a mount or
orientation comparison. For different sensor types, preserve each model's declared
capabilities and report differences in FOV, range, sampling, cadence, no-return
behavior and processing cost; do not manufacture equivalent observations. Use
one observation-turn policy driven by coverage needs across configurations.
After that baseline, compare predeclared observation policies on shortlisted
layouts using the same policies across those layouts. Measure the sensing-layout
and observation-policy interaction, including simultaneous views versus sequential
turning, without treating a per-layout scripted scan as an equal-policy result.
Any configuration-specific policy tuning is a separate labeled comparison.

- For the downward-camera branch, mount a camera at the earlier fixture's candidate
  local Unity position `(0,0,-1.4)` m, subject to a physical housing/occlusion audit. Body forward
  is local -Z. Define tilt as degrees below the body's horizontal forward axis:
  0 is level, positive values look down. Keep that angle fixed within a run;
  looking around uses physical body yaw. Aircraft pitch/roll still changes the
  optical view. A fixed downward camera is not an actuated scanning head.
- In that branch, screen 0, 15, 30, 45 and 60 degree tilts, including level as the
  control. Hold intrinsics, sampling, capture cadence, depth validity, mount, scene, package,
  navigation policy and speed limits constant. Start from the existing rendered
  fixture's 848x480, 87-degree horizontal pinhole model and 0.6–6 m optical-depth
  interval; derive vertical FOV from intrinsics. Freeze the supported cadence after
  workload measurement. These are simulation parameters, not hardware specifications.
- Start the loaded navigation comparison at a 0.5 m/s horizontal speed ceiling,
  at nominal root height 3 m above the test floor. Verify actual camera height and
  package-floor clearance. The ordinary physics bench starts 10 m above its floor,
  so it cannot serve the ground-view branch unchanged. Provide fixture-only
  initialization/reset placement; preserve the existing bench's default spawn.
  Before selecting a tilt/height pair, calculate floor and maneuver visibility
  using actual camera height, intrinsics and range. A 3 m-high central ray reaches
  the floor at 6 m for 30 degrees down, but at about 11.6 m for 15 degrees down.
  Do not count an out-of-range floor intersection as observed. Check the upper
  FOV boundary and body attitude as well as ground coverage; no best tilt is assumed.
- Use a declared, independently checked clear starting bay large enough for
  stabilization, stopping and initial yaw. Export only that bounded startup prior
  to navigation, with provenance and reset identity. Under the static-world
  assumption it may persist only within that original bay for the trial; it never
  grows with travel, occupied measurements override it, and reset invalidates it.
  Do not export obstacle layout,
  simulator raycasts other than sensor measurements, or surveyed future corridors.
  Unity pose is an explicit first-stage localization assumption. Destination
  and pickup-area coordinates and the vehicle's own geometry are allowed inputs.
  Exact package/grasp geometry must come from the configured sensing pipeline;
  target coordinates do not certify obstacle or placement-surface clearance.
- Only sensors declared in the current configuration supply navigation evidence.
  A single front-camera case excludes package-camera and LiDAR inputs; a combination case
  explicitly includes its selected sources. Retain the package-camera workflow
  and legacy profiles. Disable undeclared sources, legacy moving viewpoints and
  heuristic distance inputs in study runs. Every sensor stays at its declared
  body-relative mount during a run. Housing/body/load must occlude measurements;
  filtering a self return must not reveal free space behind it.
  Full-mission runs must also declare every package-perception source, including
  any RGB stream/detector used only for pickup. Disabled navigation inputs must
  not remain an undeclared route for environmental evidence.
- Keep production source freshness (0.5 s), plan age (0.35 s), trajectory lead
  (0.25 m) and physics command/request expiry contracts unchanged. Preserve the
  mapper's configured finite sensor-evidence lifetime; the explicitly surveyed
  startup bay above is a separate prior. Do not silently inherit the old
  trial's persistent static-memory/certified-volume behavior. Record source age
  separately from the age of each reused map observation. If finite history
  prevents a turn sequence, report it before proposing another memory policy.

### Evidence levels and sensor-model gate

Label every configuration/result by its supported evidence level:

| Level | What it can establish | Gate and limit |
| --- | --- | --- |
| Ideal geometric feasibility | Whether a declared mount, FOV, sampling pattern and timing can observe required maneuver space in the ideal model | Calibrated captures, real self/load occlusion and correct return semantics; does not establish physical sensor performance |
| Sensor-model stress tests | Sensitivity to explicitly modeled validity failures, errors, illumination, materials, interference and delay | Verify each implemented effect against a cited model or label its parameters as assumptions; do not rank real devices from assumed effects |
| Hardware-informed validation | Agreement with relevant device measurements and modes | Requires actual device/data comparisons; remains unverified when data is unavailable and is not a prerequisite for honestly labeled simulation findings |

`RgbDepthCapture.cs` provides rendered optical depth, not stereo matching or ToF
light transport. `FixedLidar.cs` provides ideal geometric ranges. First validate
geometry; then implement/verify the effects needed by each claimed technology
comparison in step 3. Two labels on the same ideal renderer cannot establish that
active stereo resolves a texture failure or ToF outperforms stereo. Radar/event
models require their own observation/processing paths if added in the later phase.

Use calibrated wall/floor and object-edge fixtures before mission comparisons.
For every modeled surface, light, motion or interference effect, define the
expected observation, invalid/unknown encoding and check that fusion grants no
free space from invalid data. Unsupported effects are explicitly untested, not
quietly treated as perfect. Keep ideal-model results useful and separate from
technology-specific conclusions; hardware validation is not implied by either.

### Ordered work and verification

1. **Close physics prerequisites and freeze the comparison setup.** Complete
   physics stages 4–6 above. Tooling, yaw settling and repeated real ROS bench
   failure/reset checks, rendered timing, affected Noetic checks and repeated
   fixed-sensor/perception freshness checks passed before refactoring. Current
   physical/rendered checks pass, but one refactored publication exceeds 0.5 s.
   The user agreed to proceed with step 2 while retaining that failed gate; do not
   claim the prerequisites fully accepted. The legacy route repair remains deferred
   despite one later passing smoke. Measure each candidate configuration's workload
   after building its capture path in step 2, before its moving comparisons. Record
   parameters, source/diff, dependency versions, achieved speed, timing and braking
   response. Recheck container access rather
   than assuming the previous `newuidmap` error persists. Planning and offline
   geometry analysis may proceed while blocked; moving comparisons cannot pass
   readiness until their prerequisite checks pass.

2. **Build configurable body-mounted capture and a small physical test area.** Reuse
   `DroneRgbCamera`, `RgbDepthCapture` and `DroneCameraMessages`, and extend the
   capture/replay ideas in `FrontSensorCoverageVerification.cs` and
   `analyze_front_sensor_coverage.py`. Inspect `FixedLidar.cs` and the
   `mapping/fixed_sensors.py` ray adapter for the range-sensor branch. Their current
   mount, calibration, source identity and layout checks are hardcoded; multiple
   sources or relocated/rotated heads need a study-specific configurable capture
   and decoder path, not bypassed production validation. Transform beams using
   each actual sensor pose, not just body rotation. Add an opt-in study configuration
   and physics-compatible fixture; exact new filenames can follow local conventions.
   Add the declared directional/multizone ToF observation model for the initial
   sparse-range branch. Preserve its beam/zone support and validity; one distance
   must not mark an entire cone or all space between sampled rays as free. Define
   adapters separately where existing depth/ray contracts cannot express the data.
   Audit each configuration's housing/mass/inertia and remeasure affected loaded
   motion/stop bounds before admitting it to moving comparisons.
   Inspect `PhysicsFlightProfile.cs`, course reset and package setup before adding
   the fixture-only spawn. Select it explicitly before Play and establish controller
   origin/session after initialization. Never teleport an attached assembly during
   measured motion. Existing scenes, prefabs, launchers and bench defaults stay intact.
   Each observation needs actual acquisition time, intrinsics/beam calibration,
   return semantics, sensor pose, root/body pose, sensor/run/reset identity and
   attachment geometry.
   Use ROS `(X,Y,Z) = Unity (x,z,y)` metres and existing quaternion/axial-vector
   conversions. Define any new ROS payload on both sides and document it before use.
   Verify calibrated wall/floor distances, downward-tilt sign, finite depth versus
   invalid/no-return handling, self/load shadows, and yaw/pitch/roll pose alignment.
   Validate each sensor independently before fusion. Track per-source acquisition
   time, frame, run/reset and health; combining asynchronous data must not make an
   older measurement fresh. Unknown/invalid camera returns cannot acquire a LiDAR's
   declared clear-range semantics. Conflicting occupied evidence remains blocking.
   Define which sources are required for a configuration's clearance, and test that
   source loss cannot silently authorize travel based on an unvalidated subset.
   Include views of the pickup package, approach/descent corridor, gripper alignment,
   lift-out space, drop support surface and post-release withdrawal corridor.
   The old `FrontNavigationTrial.cs` directly assigns position/rotation and rejects
   physics mode; do not enable it as the new flight executor. Its ideal ray heads
   also cannot substitute for a camera configuration's rendered depth.

   **Implemented increment:** `StudySensorRig.cs`,
   `StudySensorCaptureVerification.cs`, `config/sensor_study/`,
   `mapping/study_capture.py` and `analyze_study_capture.py` provide an opt-in
   offline path, with rendered camera depth, ideal LiDAR/ToF pencil rays,
   per-head pose/calibration/time/run checks, source-loss readiness and finite
   map replay. The fixture initializes at 3 m, hovers under force control,
   optionally attaches a real jointed load, and records independent physical
   traces. Camera wall/floor and range-head calibration are checked separately.
   This does not feed production navigation or establish sensor-model fidelity.
   The five front tilts and manipulation view are configurations, not ranked layouts.
   **Still required:** complete phase-view and mounting/occlusion audits,
   bounded tracking/attitude/joint and stopping-error checks, and the full live
   processing/transport workload. The continuation below adds mass composition,
   physical attitude/response data and a diagnostic startup-bay export; no
   production navigation consumes that prior.
   Continue these checks before claiming step 2 complete; retain steps 3–9 below.

   **Continuation checkpoint, 2026-12-11:** sensor masses are now explicit reference
   assumptions and the study composes full COM/inertia, including principal-axis
   orientation. Body/rotor/gripper/housing/load collider geometry is exported in
   the body frame. Continuous loaded physical yaw captures through eight headings
   pass calibration and capture-only age checks. Conservative oriented sweep
   screening separates sensor-only evidence from an independently surveyed,
   bounded startup bay; no production navigation consumes it yet. The first
   response probe measures peak braking excursion, unlike the older table's final
   displacement. Three fresh loaded and three unloaded forward probes now have
   independently checked peak excursions of about 0.230/0.239 m, at measured
   speeds below the requested 0.5 m/s. These do not establish a worst-case stop
   bound at the ceiling. Updated geometric screens still fail sensor-only
   clearance; prior-assisted results are labeled separately. Live ROS transport
   and passive mapping are now implemented. The changed core passes 419 reference
   assertions and 30 model assertions. Phase visibility and complete live workload
   acceptance remain pending. See
   [verification](verification.md#sensor-mass-geometry-and-response--2026-12-11).
   A shared ROS Image topic rewrites header sequence numbers; the receiver joins
   exact source frames and seconds/nanoseconds, and validates capture order from
   metadata. Initial live combined-sensor runs integrate all heads but exceed
   0.5 s at publication (0.641 s unloaded / 0.744 s loaded), with readiness false
   when stale. These runs omit detector/perception and cannot establish the full
   workload. See [live verification](verification.md#live-study-transport--2026-12-11).
   The final decoder still fails the combined loaded workload at 0.787 s. Short
   camera-only and range-only loaded runs stay within 0.5 s (0.313/0.297 s);
   these single-run component probes neither select a layout nor establish
   repeated or whole-job acceptance. The same study self-filter semantics are
   retained, and declared camera ranges now remain independent of legacy limits.
   **Static phase audit continuation:** five configurations now complete the five
   independent initialized view cases (25 runs), with package/gripper/support
   evaluator regions kept outside sensor/map inputs. The original front view
   misses the aligned/held package; the manipulation view misses approach and
   withdrawn-package views. A calibrated 85-degree pitch candidate supplies
   package-region samples in all five cases, alone and with range heads. This
   establishes neither recognition nor full surface/maneuver coverage. All maps
   retain unknown space, including own interiors without a prior. See
   [phase evidence](verification.md#static-phase-visibility--2026-12-11).
   The four-head live run never becomes ready (1.018 s maximum publication age);
   the downward three-head run also fails (0.741 s). Sensor counts and mounts are
   unranked; all configured sensors/masses still count. Farther approach and
   side-mounted checks below inform later tests without selecting a layout.
   **Resumed mount checks:** oblique wall/floor calibration and all five phase
   replays pass. At 5 m the downward-85 view has no package-region samples; the
   oblique candidate has returns. Camera-only loaded passive publication maxima
   are 0.322 s downward / 0.340 s oblique, with no unready samples/rejections in
   their evaluated windows. These short runs omit RGB/detection and do not select
   a sufficient layout. Calibration parking now includes camera optical-depth
   far corners. Low-post, body-height-bar and overhang fixtures are implemented;
   all nine three-configuration obstacle replays complete. The new unranked
   oblique-top pair retains complementary views in eight phase/challenge cases,
   but three live runs fail at 0.674/0.727/0.735 s. Its physical yaw replay passes
   acquisition/calibration while all sensor-only diagnostic sweeps remain blocked.
   One forward braking probe peaks at 0.264 m from 0.515 m/s; no accepted stopping
   envelope follows. Earlier connection removes intentional warm-up backlog but
   does not close steady timing; source rates and deadlines remain unchanged.
   `analyze_study_live.py` provides reusable strict sampled timing reports.
   **Opt-in traversal acceleration:** repeated received-all runs still miss the
   deadline, including a separately declared 4 m window. Per-source integration
   remains a major cost. A small Catkin-built CPython C helper now implements the
   same bounded voxel traversal, with explicit `accelerated_rays:=true`; the
   NumPy path and all current defaults remain unchanged. Require exact cell,
   acquisition-time and expiry-grid equivalence on synthetic boundaries and
   retained stationary/yaw observations before fresh live timing. Record backend
   identity with map settings. No coarser resolution, ray subsampling, larger
   deadline or unknown-space relaxation follows from this work.
   **Pause checkpoint:** exact native/reference cells/timestamps and 90 expiry
   grids match across 30 retained observations. Native 8 m runs still fail;
   native 4 m depth/range-only runs before block recording pass at 0.375–0.377 s. Matched 4 m/0.1 m
   replay still blocks every sensor-only forward/turn screen, including unknown
   space outside the current envelope. Thin-post offset tests expose sparse-ray
   misses without filling those gaps.
   Same-camera native RGB and real CPU YOLO inference are now read-only study
   inputs/outputs. One pilot passes map timing but has a vision health hold;
   after format-preserving block recording, one completed run passes vision but
   fails map timing (0.5795 s, 9/33 unready). No combined workload acceptance.
   A second physical capture finishes after its transport recorder is stopped;
   it is not a full trial, and a third never starts. The user has paused work.
   Latest full suite: 574 Noetic tests without skips, clean type checking;
   Unity compiles and 17 wire/serializer assertions pass. 3D localization,
   grasp processing and sensor-guided mission execution remain unimplemented.
   See the [handoff](HANDOFF.md) for current continuation.
   Do not mark stopping bounds or step 2 accepted; preserve steps 3–9 below.

3. **Validate sensor-specific models and build challenge fixtures.** Start from
   the geometric calibration in step 2 and the evidence levels above. Identify
   which real sensing effects each proposed comparison depends on. For example,
   passive/active stereo needs texture-dependent validity, while ToF comparisons
   may need multipath/interference and mode-specific near-range behavior. Reuse
   existing depth/ray ingestion and test scaffolding; add only the observation
   effects needed by the bounded comparison batch. Verify their expected outputs
   and unknown/free/occupied treatment before using them to explain a result.
   Where measured data is missing, run declared parameter sensitivity cases and
   retain the assumption; do not invent a calibrated device model.

   Add plain and repetitive surfaces, dim lighting, dark/reflective/transparent
   materials, thin posts/shelf edges/wires or mesh, and overlapping active views
   as appropriate to the selected models. Vary thin-object alignment relative to
   pixels/beams rather than relying on a favorable sample. Measure interference
   and acquisition-age changes for simultaneous versus scheduled captures when
   that effect is implemented. An ordinary Unity material or collider alone does
   not establish stereo, ToF, radar or acoustic realism. Keep geometric obstacle
   cases and sensor-response cases labeled separately. The deliverable is a
   capability/limitation record per model plus replay checks for the supported
   effects; unsupported comparisons remain unresolved, while ideal tests can proceed.

4. **Screen visibility against maneuver clearance in every phase.** Capture each candidate
   configuration through eight physical yaw headings in the known-clear bay, and representative
   low-obstacle/overhang views. Use the force controller to turn; settled snapshots
   and captures during motion serve different checks. Eight headings are a
   diagnostic capture set, not a requirement for a complete scan before each move
   or an instantaneous union of observations. Reuse local mapping and
   offline clearance tests, but replace static renderer/world-axis boxes with an
   audited conservative model containing the body's solids, rotor disks, gripper,
   sensor housings and separate attached package. Its pose-dependent sweeps must
   include tracking error, attitude changes, joint error and margins. A conservative
   enclosing model is acceptable for screening; refine component geometry only
   where it demonstrably removes irrelevant unknown space without missing contacts.
   Check newly entered space for translation, intermediate yaw orientations and
   the complete stop corridor. Declare occupied/unknown blockers by component and
   distinguish FOV, minimum/maximum range, occlusion, sampling, expiry and overly
   conservative geometry. Ground returns establish free space only along measured
   rays before their endpoints; they do not establish that the volume above the
   floor is empty. A steep downward view may never cover upper aircraft hazards
   regardless of yaw. Repeat relevant checks during unloaded approach, loaded
   transport and pickup/drop geometry transitions; attachment/release must update
   clearance and invalidate approvals based on the previous shape. Validate
   positive-clear cases and low/body/rotor/load/turn
   conflict cases against independent physical geometry. Do not authorize movement
   using the old translation-only comparison or a collision observer's look-ahead.
   Record the observation age and maximum interval without usable observations
   for each required maneuver region/component. A sequence that covers a region
   only after its earlier evidence expires fails that sequence's coverage test;
   it does not authorize extending the production age limits.

5. **Connect guarded observe–turn–move behavior to force-driven flight.** Add a
   separate experimental ROS intent source/launch, reusing `LocalDepthMap`, local
   route selection and the clearance established in step 4. MotionController stays
   the sole movement-command publisher via `PhysicsExecution`/`PhysicsFlightBridge`;
   exclude `physics_demo.py` and other request sources from the study graph. Use one
   endpoint. The bench currently accepts intent without sensor approval, so an
   explicit admission/revalidation layer is required before renewing study intent.
   Plan small forward movements (initial target lead at most 0.25 m), brake, verify
   measured stop, then turn toward useful unobserved space if needed. Body heading
   and horizontal travel bearing remain separate from each sensor's viewing axes.
   Retain the existing route-selection logic where practical, permit observed
   detours, and keep its settings fixed across layouts. Bound scan cycles and
   detect no-progress loops. Yaw requires clearance for its swept volume and drift,
   including a safe abort/stop; an unknown turn region results in HOLD.
   Measure observation-turn and settling time, maximum unseen interval by relevant
   region, and acquisition-to-command delay under the complete sensor workload.
   Include frame stalls, motion-dependent blur/dropout when modeled, and source
   loss. Count repeated or delayed observations by their original acquisition time.
   Use those measured delay bounds when checking the motion/stop envelope, rather
   than treating nominal sensor rate or combined FOV as fresh coverage.
   Before travel, reserve observed space for the maneuver plus braking, based on
   measured dynamics for the applicable unloaded/loaded state and bounded sensing,
   planning, transport and expiry
   delays. The 0.25 m lead does not bound physical stopping distance. Derive and
   verify a conservative motion/stop envelope at the frozen speed, including
   tracking/attitude error; insufficient delay/error bounds block moving readiness.
   Revalidate fresh data and clearance while executing, and command HOLD on stale
   input, approval expiry, deviation or lost required attachment. Source loss must expire
   into braking within the reserved corridor; a physical contact/fault fails the
   run. Preserve measured STOP acknowledgement and session/reset semantics. Test
   these boundaries, including delayed/reordered captures and requests, before
   obstacle-course runs. Do not reinterpret legacy approved trajectories. Full
   mission integration begins with the short checks in step 6; production
   launchers keep their current supported execution modes.

6. **Screen physical pickup/drop-off before long transport comparisons.** After
   guarded motion and phase-clearance checks pass, add the isolated study mission
   adapter needed for short pickup and placement trials in a bounded test area.
   Inspect and reuse `mission/delivery_guidance.py`, `pickup_guidance.py`,
   `dropoff_guidance.py`, `mission/delivery.py` and package perception. Unity's
   `PackageActionBridge.cs` and physical handling retain action/acknowledgement
   ownership. These workflows are not already connected to physics flight; feed
   guidance through the single experimental intent source, not another movement
   publisher. `DeliveryGuidance` remains the sole mission-phase selector and
   MotionController the sole movement-command publisher. Observation turns and
   precise movement share admission rules. Check phase-specific speeds and
   grasp/arrival tolerances against the physical controller; do not silently use
   the bench's default position speed for precise descent. Specify and verify any
   necessary protocol extension on both ROS and Unity sides.

   Run short sensor-based package observation/alignment/descent/pickup/lift trials,
   then lowering/release/withdrawal trials, before committing a candidate to long
   transport or full warehouse runs. Check minimum range through the approach,
   gripper-open/closing/closed occlusion, attachment geometry changes and support
   visibility. Measure target confidence/localization error and pose freshness
   through each transition; ground truth is evaluator-only. Physically verify
   acquisition, retained load, detachment and stable placement. Intentional capture
   and support contacts use narrowly defined exceptions; forbidden body/rotor/load
   conflicts fail the check. Test perception loss during descent and missing
   acknowledgements. Mark results by model level and phase. A candidate that
   cannot support pickup or placement may remain a navigation comparison but is
   not a sufficient whole-job configuration; revise its sensors or record the gap.

7. **Run the staged comparison matrix and diagnose failures.** Screen each
   configuration offline; move only candidates with verified maneuver/stop coverage. Use an open straight
   route, barrier detour, low package-height obstacle, overhead obstruction, narrow
   passage and constrained corner/turn. Include an intentionally impassable case
   that must stop safely. Freeze course manifests, start/goal, time bounds, policy,
   sampling and limits before final runs. Use at least three fresh loaded runs per
   retained layout/scenario, paired across identical manifests; retain tuning and
   failed runs separately. Freeze arrival as measured root position within 0.25 m
   of the goal and measured stopped state maintained for 1 simulation second.
   Record contact/near-clearance, attachment/joint error, progress, completion,
   elapsed wall/simulation time, real-time factor, scan count/time, data/plan age,
   maximum unseen/revisit intervals, acquisition-to-command delay, processing cost,
   braking and every HOLD reason. Include the supported step-3 challenge cases
   and their model-level labels. Reuse reporting ideas/tests in
   `analyze_front_trial_results.py`, but derive success from continuous physical
   traces and complete observer records, not the intent source's success flag.
   Compare isolated factor changes and targeted combined changes from the matrix;
   do not report a mixed change as proof that one factor caused the improvement.
   Ground-truth obstacle distances are evaluator-only. Distinguish safe refusal,
   sensor limitations, mapping/geometry rejection, route-policy failure and timing
   failure; a layout that holds everywhere is not successful.

8. **Refine configurations from evidence, then validate destination travel.**
   For remaining coverage or performance gaps, compare replacing sensor types,
   relocating/reorienting them, changing their count and combining these changes.
   Select the next bounded comparison batch from diagnosed gaps and promising
   tradeoffs; do not assume a fixed sequence or stop at the first working layout.
   Use removal tests on promising combinations to identify each sensor's contribution.
   Repeat the same frozen tests and report rendering/processing cost, observation
   turns, speed/progress and clearance. Re-audit mass/inertia/contact geometry
   whenever a housing, mount or count changes the physical model, invalidating
   affected braking results. Extra sensors and different types are candidates
   within the study, not guaranteed remedies or requirements.
   Repeat the short pickup/drop-off checks for configurations changed in ways
   that affect their results. Include the controlled observation-policy comparison
   on shortlisted layouts; separate its benefit from a sensor-configuration change.
   Advance successful configurations to changed obstacle placements and then a
   bounded loaded warehouse destination run with at least three fresh repetitions.
   The current bench has 20 m target/25 m travel bounds; the warehouse route needs
   a separately documented study region and stopping-aware limits before execution,
   while preserving the default bench bounds. Preserve all failures; do not claim
   full-job success from destination travel, a small course or earlier kinematic trials.

9. **Validate sensing for the complete warehouse job.** Extend the isolated
   mission graph already checked in step 6 after short manipulation and transport
   checks pass. Preserve its phase, movement and acknowledgement ownership.

   Test the candidate sensors' ability to locate the package, maintain safe
   approach/alignment/descent, confirm physical pickup, clear the pickup area,
   transport the load around obstacles, observe the destination/support surface,
   lower and release the package, and withdraw without striking it or other solids.
   Apply obstacle and stopping clearance during precise pickup/drop phases as
   well as cruise. Distinguish intended gripper/package capture and package/support
   contact from forbidden body/rotor/load collisions; a global contact exemption
   cannot make pickup or placement pass. Ground-truth package pose and obstacle
   layout remain evaluator-only. Preserve package acknowledgements and fresh,
   same-run physical attachment/delivery confirmation.

   Freeze complete mission manifests, phase time bounds, package/support geometry,
   configured sensors and tolerances before acceptance runs. Run at least three
   fresh full missions per shortlisted configuration on the declared warehouse
   cases, including changed package/obstacle placements and constrained pickup/drop
   approaches. Keep held-out placements separate from tuning cases, and include
   supported surface/light/sampling challenges. Reuse the existing course's
   physical delivered/containment checks where applicable; explicitly define equivalent support/settling checks for new
   test areas. Record phase-specific visibility, perception failures, holds,
   clearances, timings and final placement, including failed runs. A sensor layout
   passes complete-job acceptance at its declared model level only if the tested
   missions complete every phase safely. Three fresh repetitions are an initial
   repeatability check, not proof of reliability. If sensing is adequate but
   guidance/control fails, record the separate cause and leave full-job capability
   unverified; do not infer sufficiency from
   a successful transport segment.

### Later dynamic-obstacle phase: separate readiness and acceptance gate

This is a defined follow-up to the static study, not a claim that its current map,
observation policy or passed layouts support moving obstacles. Preserve static
results separately. Before executing dynamic trials:

- Define bounded obstacle sizes, speeds, accelerations, approach directions and
  visibility conditions. Select a validated tracking/prediction or dynamic-occupancy
  approach that compensates for drone motion and represents uncertainty, missed
  observations and occlusion. Sensor detections alone are insufficient. Review
  the research references before choosing that later implementation.
- Reassess map persistence, the surveyed starting prior and collision checking
  against predicted occupied space over time. Earlier free observations do not
  guarantee continued clearance. Keep production freshness/expiry limits intact;
  a new dynamic representation needs an explicit separate contract.
- Establish measured reaction/abort bounds under loaded physics and the selected
  sensor workload. Stopping alone may leave the drone in an approaching object's
  path; define the safe fallback and the obstacle-motion assumptions it depends on.
- Compare crossing, head-on, following, occlusion-entry and appearance-while-looking-
  elsewhere cases. Measure missed detections, tracking loss, prediction error,
  time to first usable avoidance decision and maximum unseen interval, along with
  physical body/load clearance and mission completion. Ground-truth actor state
  is evaluator-only. Static and dynamic success must be reported independently.
- Compare wider simultaneous sensing with deliberate turning where appropriate;
  radar/event branches require validated modality-specific observation pipelines.
  Freeze scenario bounds and pass/fail criteria before trials; missing models or
  an unverified fallback leave dynamic readiness failed.

### Acceptance, checks and reporting

- A moving readiness gate passes only with correct capture/pose/reset identities,
  validated loaded sweeps and stop bounds, required freshness and sufficient runtime
  throughput. Overhead blind spots or slow scanning may legitimately leave it failed.
  Report geometric feasibility and technology-specific stress results separately;
  a sensor-type claim requires the corresponding step-3 model checks. Unsupported
  effects and absent hardware data remain explicitly unverified.
- Every successful loaded transport run retains the physical load, has no
  body/rotor/gripper/load conflict, respects the declared clearance margin and
  motion limits, and meets its arrival/stop criterion within the frozen bound.
  Complete-job success additionally requires sensor-based pickup, confirmed
  attachment through carry/lowering, acknowledged release, detached/stably
  supported package inside the destination region and safe withdrawal. Intended
  capture/support contacts must follow their defined exceptions; `COMPLETE` alone
  is insufficient. The impassable and
  stale-input cases must brake/hold without contact. Missing observation/physical
  traces, unsafe commands, resets mid-run or expired evidence invalidate success.
- Reuse affected `test_front_sensor_coverage.py`, `test_front_navigation_trial.py`,
  `test_front_trial_results.py`, `test_clearance.py`, `test_fixed_sensors.py`,
  `test_physics_execution.py` and mapping/planner tests; add only meaningful
  geometry, transport, admission and failure regressions. Existing direct-motion assumptions need new assertions
  for the force-driven path. Include distinct sensor identities/poses, asynchronous
  fusion, source loss and mixed validity/return semantics. Compile in Unity
  6000.6.0f1 and inspect compiler logs;
  run relevant custom physics/package fixtures after shared changes, followed by
  real ROS/Unity smoke and physical outcome checks. For steps 6 and 9 include affected
  `test_delivery_guidance.py`, `test_pickup_guidance.py`, `test_dropoff_guidance.py`,
  `test_delivery_mission.py`, `test_package_perception.py` and controller/launch
  checks. Test phase transitions, attachment/release envelope changes, perception
  loss during descent, missing acknowledgements, wrong-run physical feedback and failed
  placement. Shell edits require `bash -n`.
  Cover sensor-model invalid returns, beam/zone gaps, scheduled acquisition ages,
  and modeled interference/dropout boundaries in focused replay tests. Actual
  material/light effects need model-output checks, not only screenshots or colliders.
- From this checkout, use `distrobox enter --name ros-noetic -- bash`, source
  `/opt/ros/noetic/setup.bash` and the prepared Catkin workspace, and confirm NumPy
  in Noetic's `/usr/bin/python3`. Follow [verification commands](verification.md#checks)
  for `PYTHONPATH` and buffered unittest discovery (`-b`), selecting affected suites.
  Run `bash ROS1/scripts/run_typecheck.sh` after Python changes. Skipped host tests,
  old reports or unavailable Noetic access leave the relevant gates unverified.
- Save configuration, source/diff identity, calibrated captures, physical traces,
  failed-run diagnostics and summaries in a fresh ignored directory under
  `ROS1/build/front-sensor-verification/`. Summarize the comparison with coverage
  views and measured paths. Update verification, operations, architecture, project
  context and handoff as implementation changes warrant; README changes describe
  supported entry points only. Perform the normal same-agent focused self-review.
  Remove disposable helpers while retaining evidence and Unity metadata. Roll back
  by ending the study launch/Play session and explicitly selecting the previous
  flight profile; leave legacy settings and earlier evidence unchanged.

The final comparison must list total sensor count, sensor types and mount poses,
phase roles, pickup/transport/drop-off/full-mission outcomes, required observation
turns, maximum unseen intervals, end-to-end latency and runtime cost for each
tested configuration. Include model/evidence level, unsupported conditions and
static versus dynamic status. State the supported warehouse
conditions and unresolved gaps. Recommend configurations supported by those
results, rather than selecting hardware or assuming that travel-only coverage is
enough for warehouse work.

No sensor type, mount, tilt, count or combination is selected as best by this plan.
The declared sensor models, perfect pose and static-world assumption bound the
initial conclusions. Step-3 stress models and the later dynamic phase must retain
their own assumptions and results; neither is implied by ideal static passes.

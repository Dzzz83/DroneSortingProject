# Handoff for continuation after compaction

## Plan A integration checkpoint — 2026-12-11

The current work was pushed as `a947df0`; updated scene/assets from `a9ac1a6`
are integrated on the same branch. [Verification](verification.md#plan-a-scene-integration--2026-12-11)
records reference checks, the revised geometric route, 39 passing physical fixture
checks and real stationary ROS sensor/reset/package-action smoke. Integration
publication and lifecycle cleanup are complete; see PLAN_A.md and branch history.
The target is the revised saved scene; runtime sensor/physics code is preserved.
The proposed transit root band is ROS Z 2.7–2.8 m; autonomous enforcement and
reconciliation with existing 3 m mission settings are future mission work.
No full autonomous delivery or renewed sensing-timing acceptance is claimed.
Sensor experiments remain deferred pending the user's next discussion.

## Plan A execution resumed — 2026-12-11

The user authorized execution of [Plan A](PLAN_A.md): first commit/push the
current implementation, then integrate and validate the updated warehouse scene.
The earlier pause below is historical for this scoped work; sensor experiments
remain deferred. Fresh checkpoint checks pass 574 Noetic tests without skips and
zero type diagnostics. Scene integration and runtime validation are pending.


## Paused at the user's request — 2026-12-11

The user explicitly said **stop implementation and update documentation**.
Do not resume coding, experiments or services until the user resumes work.
The objective remains the unfinished `docs/PLAN.md`: sufficient sensing for
physical warehouse pickup, obstacle-avoiding transport, placement and withdrawal.
Sensor-study step 2 is partial; no layout, stopping envelope or moving comparison
is accepted. Preserve the original plan and all existing dirty/untracked work.

Start with [project context](project_context.md), the sensor-study checkpoint in
[PLAN](PLAN.md#ordered-work-and-verification), [study operation](sensor-study.md),
and [verification](verification.md#same-camera-rgb-inference-and-block-recording--2026-12-11).
Earlier checkpoints below are historical and their pending claims may be superseded.

### Implemented and verified

- Added calibrated side-oblique views, five independent initialized phase cases,
  loaded low-post/body-bar/overhang challenges, and a 2 cm post at four lateral
  offsets. Evaluator bounds remain in physical traces, outside sensor/map inputs.
  Camera far-corner geometry now bounds calibration-package parking. A parallel
  plane-ray evaluator error is fixed; no sensor observations were rewritten.
- `oblique-top.json` combines that camera and the existing top LiDAR. Assumed
  aircraft mass is 4.27 kg, with a separate 1 kg jointed load. It retains lower
  package/post camera views and upper bar/overhang LiDAR views. These ideal
  geometric findings do not establish recognition or full maneuver clearance.
- At 5 m approach, downward-85 has no package ROI returns; oblique has 125 maximum
  endpoints. In four 2 cm-post offsets, oblique supplies ROI returns in all 18
  camera frames per case (maxima 33/34/33/35); tested LiDAR/ToF grids miss all.
  Thin-post targets exclude 0.1 m at each vertical end to avoid floor endpoints.
- Native traversal is an explicit opt-in (`accelerated_rays:=true`), built by
  Catkin from `ROS1/package/src/depth_raytrace.c` against `python3-dev`. NumPy and
  the 8 m default window remain unchanged. The ABI-tagged helper matches 30
  retained stationary/yaw observations' cells/timestamps and 90 expiry grids
  exactly. Mean offline integration is 223.67 ms NumPy / 175.52 ms native; this
  is no hard timing bound. Missing requested native support fails startup.
- Added reusable live/detection analyzers. Status records map dimensions/backend;
  the detector joins exact RGB/depth/metadata stamps, retains source sequence
  despite ROS counter rewriting, bounds work, and rechecks age at publication.
  `BeginLiveRgb` reads RGB from the same configured camera render and saves raw
  `.rgb`; no camera is added. ROS detection publishes pixel boxes/health only.
- A measured 51–62 ms per-frame recorder cost is reduced to 0.86–4.72 ms in a
  serializer-only probe by endian-correct block writes. All 15 artificial depth/
  RGB/JSON file pairs match byte-for-byte; CreateNew protection is retained.
  Artificial files were removed after hashes/timings were saved. Do not mistake
  them for flight evidence.

### Current measurements and open gates

All ages below are observed publication maxima, not continuous/worst-case bounds.
Live resolution is 0.1 m; ordinary offline reports retain 0.25 m unless explicitly
labeled otherwise. Configured intervals, deadline and unknown blocking were not relaxed.

| Workload | Outcome |
| --- | --- |
| Two-head NumPy, 8 m | Three failures: 0.674/0.727/0.735 s |
| Earlier connection before warm-up, NumPy 8 m | Every capture received; still fails at 0.722/0.727/0.710 s; startup queue warnings reduced, not eliminated |
| NumPy, declared 4 m | Three failures: 0.583/0.591/0.591 s |
| Native, 8 m | Three failures: 0.668/0.654/0.586 s |
| Native, declared 4 m, depth/range only, before block writer | Three sampled passes: 0.3761/0.3753/0.3773 s; zero unready samples in 75/77/78 publications |
| Added real RGB/CPU YOLO, original writer (run 16) | Map passes at 0.4655 s; vision has one unavailable health sample in 29 despite completed inference ages below 0.200 s |
| RGB/YOLO after block writer (run 17) | Vision passes at 0.3353 s (0/38 unready), but map fails at 0.5795 s (9/33 unready). Combined acceptance fails |

Those three depth/range-only timing passes predate the block writer and are not
current-revision timing acceptance. The faster writer increases achieved capture
throughput (run 17: 180 captures,
60 RGB), so its component speedup does not establish coupled-workload success.
No detector boxes appear in these partly occluded held-package views; recognition
is unverified. 3D localization/grasp/planning/execution load is not implemented.
The older production/refactor **0.5442 s** violation remains separately unresolved.

Physical two-head yaw completes 333 captures through eight headings. At matched
4 m/0.1 m replay dimensions, all sensor-only forward/turn screens remain blocked,
including 6,128–7,339 translation and 9,752–12,212 turn unknown cells outside the
current conservative envelope. Neither current-envelope nor outside unknowns
become free. One loaded response reaches 0.515274 m/s at braking and peaks at
0.264078 m excursion; measured braking tilt is 5.108 degrees, cross-track 0.01461 m,
height deviation 0.00409 m. These are one-probe observations, not accepted bounds.

### Verification and exact continuation point

Latest full Noetic suite: **574 tests passed without skips**. Shared production
type checking: **zero diagnostics**. Unity compiles; **17 wire/serialization
assertions** pass after the block writer. The prior force core is unchanged;
reuse its earlier verified results within their documented limits. No new
mission/end-to-end acceptance was run.

On a future user resume, start from coupled timing/coverage diagnosis and the
remaining perception work, not a declaration that step 2 is complete. Run 17's
strict combined report is `rgb-block-completed-17.json`. Run 18 reports successful
physical capture (188), but the user's stop terminated its transport recorder
17.745 s before its last acquisition: **it is not a complete workload trial**.
Run 19 never started. Existing summary tools do not yet enforce full end-of-window
recording coverage; do not use a truncated recording as acceptance. The detection
summary matches processed sequences/stamps but does not independently decode
every archived pose/calibration; use runtime/depth replay validation for those
claims. Current runtime joins validate configuration/run/pose/order.
No code changes were made after the stop request.

Retain 0.5 s observation age, 0.35 s plan age, 0.25 m lead, occupied/unknown HOLD,
sole MotionController command ownership and real package acknowledgements.
Sensor-model fidelity, accepted attitude/tracking/stopping/delay envelopes,
RGB-guided localization/manipulation and whole-warehouse execution remain open.

### Evidence and paused workspace

Branch `experiment/front-side-sensors`, HEAD
`c9978fa3bf6da6511fa1206aee0520f9d3f76f5b`; no commit/branch change. Preserve the
pre-existing root `PLAN.md` deletion; the active original plan is `docs/PLAN.md`.
Ignored evidence root: `ROS1/build/front-sensor-verification/mount-sensitivity-20261211/`.
It retains captures, JSONL, reports, logs, before-source snapshots and serializer
hash/timing evidence. `source-at-pause/` / `source-identity-at-pause.json` preserve
selected dirty-tree sources/configs, not a clean checkout. One-time runners were
removed; `pause-runner-cleanup.json` retains their source/identity for recovery.
Permanent analyzers/tests/fixtures remain. Do not assume a removed runner exists.

The task-owned Editor quit gracefully after stopped/clean state; running/profile
flags were false and FPS/VSync/background restored to -1/0/false. Task ROS,
recorder, detector and batch supervisor ended; ports 10000/10001/11311 are closed.
Settings/scene/prefab changes were not left behind. User-owned processes and
unrelated workspace changes were preserved. Await user resumption.

## Previous compaction pause — 2026-12-11

This section records the prior explicit pause. The current checkpoint above
supersedes its execution authority; retain its historical evidence and limitations
except where the resumed measurements resolve them. The goal remains the complete
warehouse workflow in `docs/PLAN.md`; step 2 remains partial.

### Latest implementation and verification

- Shared `LocalDepthMap._occupied_cells` now unions the same inclusive uncertainty
  boxes in a bitmap bounded by their clipped union extents, avoiding duplicate
  coordinates/sorting. Cells, order, timestamps, clipping, self filtering and age
  semantics are preserved. Independent box/order tests and 30 retained stationary/
  yaw observations match the previous mapper exactly, including 90 current/expiry
  snapshots. The full Noetic suite passes **548 without skips**; type checking is
  clean. **48 affected study tests** pass after capture-age diagnostic additions.
- `BeginVisibility` adds independent initialized approach, alignment, loaded lift,
  drop-support and released-withdrawal hovers. This is no performed mission.
  Evaluator-only bounds live in `physical.jsonl`, never sensor/map/ROS inputs.
  `analyze_study_visibility.py` matches the capture frame, counts actual sampled
  segments/endpoints and reports unknown/occupied/free regions. It shares capture
  completion/physical validation with `analyze_study_capture.py`.
- **25 cases** (five phases × combined-30, manipulation, combined-manipulation,
  downward-85, downward-ranges) complete and replay. All capture-only required
  ages remain below 0.5 s, with no post-startup capture-ready gaps. The original
  front view misses aligned/held-package regions; the original manipulation view
  misses approach and withdrawn-package regions. The 85-degree pitch candidate
  has package-region returns in all five tested 3 m approach/close poses, alone
  and with range heads. These are sample counts, not identity, surface-area
  coverage, RGB recognition or motion clearance. The 2 cm diagnostic tolerance
  and lack of self-volume/startup-bay prior are explicit in reports.
- `BeginCalibration` moves the unattached package away using range/mount distance.
  Review identified an unresolved generalization: camera limits are optical Z,
  so off-axis valid rays can exceed that Euclidean parking estimate. Do not claim
  arbitrary mounts are unoccluded; correct the calculation or exclude the package
  explicitly on resumption. Existing downward-85 floor calibration passes: max **0.000320 m** error over
  **527,620** floor samples; no wall is seen in that pose. No hardware/stereo
  calibration or sufficiency claim. Four-head aircraft mass is **4.41 kg**;
  downward-ranges **4.29 kg**; payload remains a separate **1 kg**.
- A deliberate metadata-path directory causes expected `exit=1 captures=0`.
  Play/running/profile flags restore false; scene stays clean; FPS/VSync/background
  restore -1/0/false. The write now sits inside the protected coroutine. Expected
  exception/report and observed state are retained, not hidden.
- New optional `BeginVisibility(..., phase, approachDistance=3)` validates 2–6 m,
  records the nominal approach distance and keeps the wall 2 m behind its package.
  This extension **compiles but has not been runtime-tested at 5 m**. Existing
  phase results precede the extension and used default 3 m; the earlier
  `approach-combined/` pilot used 4 m and must stay separate.

### Live timing remains failed

All runs are passive depth/range mapping with recording, without RGB/detector,
planning or execution workload. Live resolution remains **0.1 m**, whereas offline
phase/evidence reports use the established **0.25 m** default. No resolution,
deadline, sampling-rate or sensor-activation change was made to obtain a pass.

| Latest run | Publication maximum | Unready observations | Result |
| --- | ---: | ---: | --- |
| original combined-30 after occupied-map change | 0.6041 s | 12/21 | Fail |
| downward-ranges loaded | 0.7410 s | 16/19 | Fail |
| combined-manipulation four heads loaded | 1.0176 s | 13/13 | Never ready; two stale decode rejections |

The original refactor's separate **0.5442 s** production-workload violation remains
unresolved. No timing waiver or moving admission. Single front/range-only earlier
short passes do not establish whole-job sensing. Current source loss still makes
readiness false; old measurements are never restamped.

### Exact continuation point

On user resume, first replay already-completed `calibration-side-oblique/` with
`analyze_study_capture.py`. It has **18 successful physical captures**, but its
calibration report is **not yet analyzed**. `side-oblique.json` is a new unranked
camera mount at Unity body `(0.95,-0.6,0.5)`, yaw 225/pitch 60 degrees, retaining
existing manipulation lens/range/sampling/mass assumptions. No oblique phase or
live runs occurred. The purpose is to test farther approach visibility without
an additional camera; predicted coverage is a hypothesis, not a result.

Then check 5 m approach sensitivity (the existing phase set covers 3 m only),
oblique phases, and the still-unrun downward-85 camera-only live workload as useful.
Continue original-plan phase/occlusion and complete workload checks. Sensor-model
challenges, attitudes/low obstacles/overhangs, accepted dynamic stopping/error/
delay bounds, guarded observe-turn-move, sensor-guided pickup/drop and warehouse
acceptance remain unfinished. No camera layout or sensor count is selected.
Retain 0.5 s observation age, 0.35 s plan age, 0.25 m lead, occupied/unknown blocking,
sole MotionController movement ownership and actual package acknowledgements.

### Evidence and paused workspace

Ignored evidence roots under `ROS1/build/front-sensor-verification/`:
`mapping-throughput-20261211/` (before source, map equivalence, profiles, live run),
`phase-visibility-20261211/` (25 cases, full/compact summaries, calibration, failed
I/O probe, later live failures and source identity). Earlier evidence remains.
`all-phase-matrix-summary.json` plus per-case `*-summary.json` record the replay;
`downward-ranges-live-summary.json` / `four-head-live-summary.json` record exact
windows, including never-ready fallback window definition. Snapshots are selected
per-file task baselines, not clean Git checkouts. Preserve all existing physics
sources and the pre-existing root `PLAN.md` deletion; active plan is `docs/PLAN.md`.

Preparation and the focused same-agent review are complete. No new experiments
ran after the stop request. Review covered the bitmap equivalence, phase-frame
association, unknown/occupied semantics, lifecycle cleanup and documentation; the
calibration parking limitation above is deferred under the implementation pause.
The task-owned Editor quit gracefully from clean/stopped state; Play/profile/
running flags and frame settings were restored. Task ROS/recorder jobs ended,
ports 10000/10001/11311 are closed, and settings/scene/prefab diffs are empty.
Disposable task scripts were removed while preserving before-source snapshots,
reports, logs and reusable tests. `source-at-pause/` and `source-identity-at-pause.json`
preserve selected final sources/configurations, not a clean/full Git checkout.
Python 3.8 syntax parsing, 201 local documentation links/anchors and final diff/
whitespace checks pass. Cleanup removed 15 disposable scripts and preserved 23
selected source/configuration snapshots.

## Previous live-transport checkpoint — 2026-12-11

This earlier checkpoint records the previous live-transport increment. The current
pause and continuation state above supersede its execution authority and results.
Preserve all existing dirty/untracked work, the original plan and current branch.

Step 2 is still partial. This continuation implements passive live study
transport/mapping, not guarded navigation. Capture readiness never grants motion.
The original refactor's 0.5442 s production-workload violation remains unresolved.
The new study workload has its own freshness failures; neither gate is waived.

### Implemented components and contracts

- `StudySensorRig.Acquire` acquires once; `Save` and the new
  `ROS/StudyCaptureMessages.cs` / `StudyCapturePublisher.cs` consume that same
  acquisition. Exact seconds/nanoseconds, raw configuration-file SHA-256 and
  sampled camera/range binary data are transported on dedicated study topics.
- `mapping/study_transport.py` bounds four incomplete pairs and one completed slot
  per head. Join source frame + exact integer stamp. **ROS 1 rewrites Image header
  sequence with a shared-topic counter**; metadata alone owns source capture order.
  A regression exercises actual `rospy.msg.serialize_message` to protect this.
- `nodes/study_mapping.py` / `launch/study_mapping.launch` pin one configuration,
  run/reset, attachment state and own shape. Changed setup latches unready; start
  a fresh node/map per Unity run. No movement publisher, detector, live bay prior
  or navigation consumer. Production fixed-mount adapters remain unchanged.
- `BeginLive` connects explicitly after physical warm-up and after registering
  study topics, records 15 seconds and also saves captures/physical traces.
  `BeginLiveLoss(..., source, loaded)` withholds that source's transport after
  five seconds while all sensors continue acquiring. See `docs/sensor-study.md`.
- Study camera decoding now honors declared ranges rather than inheriting the
  production camera's fixed 0.2–15 m restriction. Inclusive self filtering tests
  only endpoints inside the assembly's enclosing region, retaining the same
  exact component boxes, ray endpoints and unknown shadows. Boundary regressions
  cover these review fixes. No production camera contract or age limit changes.

### Evidence and current limits

Ignored root: `ROS1/build/front-sensor-verification/live-transport-20261211/`.
`before/` holds task-start snapshots for selected files; it is not a clean Git
baseline. Preserve previous `model-audit-20261211/` and refactor evidence too.

- Pending core verification is closed: current flight core passes **419**
  reference assertions; **30** model assertions and **11** wire assertions pass.
  The 419-assertion CLI call timed out at 30 s, but fresh report and Editor log
  show completion; it was not rerun blindly. Unity compiles.
- Full Noetic suite passed **539 tests without skips** before the last camera
  range/filter fixes. All **41 affected study tests** pass afterward; configured
  type checking is clean. Unaffected suite results are reused, not claimed rerun.
- `live-unloaded-stamp/` and `live-loaded-stamp/` each complete 270 physical
  captures, receive both streams, integrate all three heads and reject no input.
  Their measured publication maxima are **0.6411 / 0.7437 s**, with **10/18 and
  15/16 unready publication samples** in the recorded post-startup windows.
  `live-status-summary.json` records exact windows. These are failing measurements
  on the earlier decoder, with no detector/perception workload.
- Final-registration-order `live-loaded-loss/`: 270 captures; zero decoder/setup
  rejections. In all **21** observed publications after near-field expiry while
  front/top continued updating, readiness was false. Two earlier ready samples
  exist, but ordinary timing already fluctuated; this is no clean latency pass.
  Independent replay passes calibration, 697 physical frames, max joint error
  **0.000030526 m**, capture-only max age **0.27961 s**, no capture-ready gaps.
- A small offline component probe measured mean camera decode about **53.0 →
  4.1 ms** after the self-filter change. Integration remains about 193 ms;
  snapshots about 22 ms. This is not live acceptance. `component-timings-after.json`
  retains the second probe; the first raw output was overwritten, so its measured
  means are explicitly retained in `component-timings-before-summary.json`.
- `live-loaded-filtered/`: 270 captures; final decoder still fails at **0.7872 s**
  (15 of 19 publications unready), longest sweep 511 ms, snapshot/count 39.3 ms.
  Independent replay passes calibration/698 physical frames, capture-only age
  0.26541 s, no capture-ready gaps, max joint error 0.00094295 m.
- Single-run loaded component probes pass the observed age window: `front-30`
  **0.3127 s / 77 publications**, `ranges` **0.2967 s / 56 publications**, no
  readiness gaps or input rejections. Their 55/260 captures pass calibration and
  physical replay. These are not repeated or whole-job acceptance results. The
  final internal Image field is named `transport_sequence` to prevent confusing
  ROS's counter with metadata capture order; the wire format is unchanged.

Failed attempts are retained: initial `live-unloaded/` had physical captures but
no integrated pairs (initially misattributed to startup; endpoint logs later
confirmed connection). A second run reused a pinned mapper and correctly latched
setup mismatch. `live-unloaded-fresh/` received 255 of each part but could not join
because of ROS header rewriting. The earlier loaded run had an endpoint JSON
registration error/reconnect; registration now completes before connection and
one subsequent loss probe has no such startup error. Do not claim a universal
connector-race fix. Queue-full warnings occurred; no throughput acceptance.

### Continue next

Continue targeted combined-workload timing and phase-specific visibility/occlusion
checks in PLAN step 2. Geometry screening and
assumed sensor mass/full inertia are implemented, but stopping/error/delay bounds
are not accepted. Sensor-specific challenge models (step 3), guarded motion,
sensor-guided pickup/drop-off and warehouse acceptance (steps 5–9) remain undone.
Keep unknown/occupied blocked, sole MotionController command ownership, physical
package acknowledgements and existing 0.5 s observation / 0.35 s plan / 0.25 m
lead contracts. No saved scene/prefab or intended project-setting change.

Focused same-agent review is complete, including the pending mass/inertia/geometry
continuation and new transport. It produced the camera range/filter fixes and the
explicit transport-sequence name; their affected checks pass. Latest Python 3.8
syntax, launch XML parsing and type checking pass. Before shutdown, Play/profile/
running flags were false, scene was clean and FPS/VSync/background restored.
Runtime cleanup is complete: the task-owned Editor quit gracefully without dirty
scenes, ROS launches/recorders ended, and ports 10000/11311 are closed. No detector
was started. Shutdown rewrote the two known-clean Unity physics/time settings into
new serialization formats; only those exact task-owned rewrites were restored,
with settings/scene/prefab diffs empty. Disposable status/profile scripts were
removed; captures, traces, summaries and logs remain. `source-identity.json`
records the final relevant sources; selected snapshots remain under `before/`.

The sections below describe the earlier checkpoint and remain historical.

Workspace: `/home/dzzz83/Documents/code/DroneSortingProject`.
Snapshot: 2026-12-10, branch `experiment/front-side-sensors`, HEAD
`c9978fa3bf6da6511fa1206aee0520f9d3f76f5b`. Apply global/project `AGENTS.md`, read
project context and inspect Git status first. **Refactoring is implemented and
functional verification passes; strict sensing acceptance remains open after one
publication-age outlier. The user authorized original-plan implementation;
sensor-study step 2 now has a verified stationary capture/replay increment.
Step 2 and all moving-readiness/whole-job gates remain unfinished.**

## Configurable study capture checkpoint — 2026-12-10

`StudySensorRig.cs` and `StudySensorCaptureVerification.cs` add opt-in rendered
camera/ideal LiDAR/ToF capture with a force-stabilized 3 m fixture, declared
sources, actual mounts, calibrated return semantics, a jointed physical payload
and one physical observation per game frame. No production movement path changes.
`mapping/study_capture.py` independently validates configuration/pose/run/time,
ordering and required-source freshness; `analyze_study_capture.py` checks fixture
planes outside mapping and replays finite evidence. Eight example configurations
are under `ROS1/package/config/sensor_study/`.

The full Noetic suite passed 514 tests; after review fixes confined to the new
observer/replay tool, all 15 affected tests passed. Configured type checking is
clean; Unity compiled. Final reviewed combined unloaded/loaded and package-facing
loaded captures replay successfully, including complete physical traces and
1 cm plane calibration. The detailed counts, limits and failed attempts are in
[verification](verification.md#configurable-study-capture--2026-12-10), with commands
and the format in [sensor study](sensor-study.md). These short offline checks do
not close the full-pipeline 0.5442 s freshness failure or establish live throughput.

Evidence, failed setup attempts and task-start snapshots are under ignored
`ROS1/build/front-sensor-verification/configurable-capture-20261210/`.
Use `*-reviewed` captures/summaries for final observer evidence; earlier revisions
remain historical. Preserve all pre-existing dirty/untracked work.
The task-owned Editor was closed gracefully after the reviewed cancellation check;
Play/profile/running flags and frame settings were restored. No ROS endpoint or
detector service was launched for this offline increment, and saved scenes,
prefabs and Unity project settings have no task changes.

Continue PLAN step 2: finish phase-specific visibility/occlusion and physical
attitude checks, audit added housings/mass/inertia and affected stopping bounds,
then measure the complete live processing/transport workload. No startup prior,
study motion admission, guarded turning/travel or sensor-guided manipulation is
implemented. The full study/warehouse goal remains active; do not switch to the
old direct-motion front trial or mark step 2 complete.

## Refactoring verification checkpoint — 2026-12-10

[REFACTOR_PLAN](REFACTOR_PLAN.md) is now the completion/acceptance record. Steps
1–7 are implemented; no performance algorithm or limit has been changed.
The unfinished original [PLAN](PLAN.md) is preserved, with status and continuation
notes updated; its requirements and remaining implementation steps remain intact.

- Python: 500 Noetic tests without skips and clean configured type checking;
  reused on resumption after verifying unchanged runtime source hashes.
- Unity: compiled; 419 deterministic assertions; identical saved geometry audits;
  all 36 rendered speed/load/FPS trials pass. The initial native GPU crash remains
  recorded; its retry passed after the competing workload was closed.
- Lifecycle: two successive cancellations, first-tick assertion failure and
  assertion/report failure restore settings, running flag and static execution
  state with domain reload disabled. Expected exceptions remain in the log.
- All six ROS/Unity physical benches pass ownership, hover, tracking, yaw,
  source loss, expiry and moving reset. All loaded attachment/self-geometry checks
  pass; maximum joint error is 0.00003412 m.
- One bounded real heuristic delivery passes in 108.61 s, with attachment,
  release, destination containment and no collision. No heuristic code was tuned;
  this does not resolve the historical route variability.
- Freshness: five of six runs pass. One unloaded publication sample reaches
  **0.5442 s** against 0.5 s. All four sectors are present; no new rejected captures
  occur in evaluated windows. Two isolated baseline-mapper comparisons pass at
  0.3613/0.4491 s. Cause and regression attribution remain unresolved.

See [verification](verification.md#refactoring-checkpoint--2026-12-10) and
[DEBUG](DEBUG.md#refactoring-recheck--2026-12-10) for exact windows and evidence.
At that refactoring checkpoint's runtime cleanup, task-owned ROS, detector and Editor processes were
stopped, ports 10000/10001/11311 were closed and Unity project settings had no
task diff. The later study runtime checks are recorded above.
Task-only source review, Python 3.8 parsing and diff checks are complete.
The user agreed to resume the original plan while carrying the unresolved timing
failure. This does not authorize performance fixes or a changed threshold through
refactoring. Do not claim strict timing acceptance or mark unfinished gates passed.

Ignored `ROS1/build/refactor-verification/` retains reports, traces, source identity
and the recoverable dirty-tree baseline in `20261210-185543/`. `task-final.patch`
is a task-only review diff; documentation updates after its creation must also be
reviewed. `baseline-mapping/` is an isolated comparison overlay, never a change to
production imports. Preserve existing uncommitted physics/sensing work.
The historical sections below apply to their stated earlier revisions.

### What changed in the refactor

- `mapping/observations.py` holds ROS-independent rays/geometry; offline consumers
  no longer import those through the ROS acquisition adapter.
- `DepthMappingNode.process_fixed_sensors` owns integration, aggregate state and
  publication. `FixedSensorInput` owns acquisition, bounded live slots, decoding
  and source order, without a whole-node reference. Existing fairness/budgets remain.
- `mission/physical_delivery.py` holds explicit-time physical safeguards;
  `mission_settings.py` composes parameters. ROS locking/publication and guidance
  sequencing retain their original owners.
- `control/motion_node.py` selects one complete `MotionController` or `PhysicsRos`.
  Unity's `DroneRosFrames`, `FlightGeometry` and `PhysicsVerificationSession`
  consolidate conversions, contact construction and fixture cleanup respectively.

See [architecture](architecture.md) and [project context](project_context.md) for
callers and tests. The original plan is unfinished and has not been deleted,
regenerated or marked complete.

### Clarification discussed with the user: why 0.5 seconds?

The user asked why the timing gate is 0.5 s. It is the existing configured
acquisition-age budget, not a universal robotics constant. The setting is
`maximum_observation_age: 0.5` in
[`course_delivery_depth.yaml`](../ROS1/package/config/course_delivery_depth.yaml).
The mapper checks it at decoding/publication; the path follower returns HOLD for
an observation older than its configured limit. A newly published result can
therefore be rejected because its supporting capture is old. This is separate
from the 0.35 s plan-age limit and the map's finite evidence-history lifetime.

No documented derivation proving **exactly 0.5 s** safe was found in the inspected
project references. At 2 m/s, 0.5 s corresponds to 1 m of travel; that is an
illustration of delay, not a safety calculation. The original plan still requires
measured sensing/planning/transport delays, braking, load, tracking/attitude error
and reserved clearance to establish a motion/stop envelope. Its current contracts
explicitly preserve the 0.5 s limit.

Thus 0.5442 s violates the present acceptance requirement, but does not by itself
prove unsafe movement. The passive bench's timing failure also does not establish
an unsafe approved-path execution. Do not loosen the threshold or rerun until
green and discard the failure. Root cause and any need for a performance change
remain unresolved.

### Continuation authority

The user agreed to continue the original plan with refactoring implementation
complete and strict timing acceptance still open. Resume future implementation
at sensor-study step 2: configurable body-mounted capture and a small physical
test area, followed by calibration, geometry and stopping/admission gates.
Unresolved freshness prevents moving-readiness claims, not all development.

The earlier documentation-only restriction was superseded by the user's request
to continue implementing PLAN. The stationary increment above is implemented;
remaining original-plan work is authorized within its existing gates.
The [freshness-budget research](research/sensing-freshness-budget.md) recommends
retaining 500 ms provisionally while deriving the eventual limit from regional
coverage, clearance, speed and measured response/stopping bounds. No exact
replacement value has been validated, and no threshold change is authorized.

## Objective and scope

Develop sufficient onboard sensing for the complete warehouse job: locate and
approach a package, sensor-guided pickup, loaded obstacle-avoiding transit,
supported drop-off and safe withdrawal. Compare sensor types, counts, mount
poses and combinations without a one/two-sensor cap or a mandatory order of
remedies. A downward-tilted camera plus physical body turns is one candidate,
not a selected solution. Count all job sensors, including manipulation and
localization sensors. Static experiments precede a separate dynamic-obstacle gate.
Reference physics parameters are assumptions, not hardware calibration.

The user chose to finish physics/sensing checks before repairing the failed
legacy heuristic smoke. That navigation repair remains deferred; do not silently
change heuristic rules. No sensor arrangement is selected as sufficient for the
whole job, and no force-driven autonomous warehouse mission is implemented.

## Read first

- [Project context](project_context.md): component map and essential contracts.
- [Refactoring plan](REFACTOR_PLAN.md): implemented restructuring and the open timing gate.
- [Original plan](PLAN.md): active unfinished plan; finish the partially implemented sensor-study step 2, with timing and motion-readiness gates retained.
- [DEBUG](DEBUG.md): freshness diagnosis, final repair and retained failed revisions.
- [Physics flight](physics-flight.md): model/protocol and reproducible fixture commands.
- [Current verification](verification.md#refactoring-checkpoint--2026-12-10): refactoring results and failed timing sample; later sections retain historical acceptance.
- [Sensing research](research/warehouse-drone-sensing.md): prerequisite before sensor development.

There is one active `PLAN.md`, under `docs/`. The root plan was archived as
[historical front-sensor study](plans/front-sensor-direct-executor-study.md).
Its direct-executor results do not validate force-driven navigation.

## Verified implementation and results

Existing physics work includes Unity force/motor control, physical gripper/load,
explicit profile selection and an isolated ROS bench. Yaw settling uses measured
heading, braking torque, combined inertia and actuator/loop lag. HOLD damps real
angular momentum. Changed physical stop identity forces a new ROS HOLD handshake,
including when ROS missed the entire BRAKING phase. Camera/LiDAR self ownership
explicitly includes the separately jointed package and retires it on release.

Earlier evidence under ignored `ROS1/build/physics-verification/resume-2026-12-10/`
includes **414 deterministic assertions**, three loaded/three unloaded live benches
and **36 rendered speed/load/FPS trials**. Rendered maximum stopping distance/time
is 1.9267 m / 4.6393 s in the clear bench; this is not a reserved navigation corridor.
The corrected checker uses simulation time for dwell and wall time for deadlines.
Earlier live traces were revalidated after that reader correction; do not claim
those original commands used the corrected reader. The observer resets static
state between Play sessions, since domain reload is off. Fixture gripper setup
is not sensor-guided pickup. Detailed historical results remain in verification.

Before refactoring, sensing throughput and scheduling were repaired in:

- `ROS1/package/python/drone_sorting/mapping/fixed_sensors.py`: select replaceable
  live slots; alternate ready camera/LiDAR sources; preserve LiDAR timestamp order;
  yield between integrations after 100 ms or five captures. Atomic integrations
  can exceed the processing budget. Self filtering reuses candidate points and
  unions the same inclusive boxes without changing endpoints or shadows.
- `ROS1/package/python/drone_sorting/mapping/depth_map.py`: bounded free-voxel mask,
  explicit XYZ operations and less frequent traversal-array compaction preserve
  the same measured free cells while avoiding sorting and repeated copies.
- `ROS1/tests/test_fixed_sensors.py`: regressions for in-flight slot replacement,
  fair source service, publication budget, continuous arrivals and multiple self boxes.

Pre-refactoring acceptance evidence is under ignored
`ROS1/build/physics-verification/freshness-throughput-2026-12-10/`:

- **Three fresh loaded and three unloaded ROS/Unity runs pass**, each with independent
  physical observation: hover, position, yaw, intent loss, command expiry and moving reset.
- All **2,181 map/publication pairs** after five ready seconds and before intentional
  reset stay within 0.5 s. Maximum publication age: **0.4206 s unloaded / 0.4083 s loaded**.
- Every run records all four LiDAR sectors, with zero new rejected captures in those
  intervals. Loaded self-geometry audits pass; maximum joint error is 0.00003058 m.
- Final sourced Noetic discovery passes **495 tests without skips** (26.910 s).
  Configured type checking has zero diagnostics. Same-agent self-review, AST parsing
  and diff checks pass. Final Console reads had zero errors; fixtures exited normally.

`summary.json` holds counts/windows/p95/max; `sector-and-load-summary.json` holds
sector/load checks; `source-identity.json` and source snapshots identify the tested
revision. Those hashes identify the pre-refactoring revision; they must not be treated as
current-source matches after the moves above.
These are warm-bench repetitions, not cold-start readiness or universal latency bounds.
Evidence directories are local and ignored by Git; they will not accompany a clone.

## Discoveries, remaining work and limits

Detached batches prevented replacement while processing. Live slots alone still
allowed publication delay, and pure oldest-timestamp selection could starve a
camera slot repeatedly replaced by newer frames. Fairness alone still lacked
throughput. Keep the failed revisions under `freshness-2026-12-10/`,
`freshness-worker-2026-12-10/`, `freshness-budget-2026-12-10/` and
`freshness-fair-2026-12-10/`; do not report their passes as final-revision acceptance.
Historical 0.6043 s camera-message gaps were not conclusively isolated as capture
stalls versus transport loss. Final passes do not explain every historical outlier.

The current stage is configurable body-mounted capture and a small physical
test area (sensor-study step 2 in PLAN), followed by calibration, attitude-aware
swept clearance, stopping/admission checks, short pickup/drop-off screens and
staged loaded transport/full-mission comparisons. Its stationary capture/replay
increment is now implemented as described above. Production mount/layout validation
remains hardcoded; the new study path preserves those checks. World-axis carried masks do not authorize
arbitrary-attitude movement. `FrontNavigationTrial.cs` directly sets poses and
rejects physics mode; it must not become the force-driven executor.

Preserve sole selected motion-coordinator publishing and Unity force integration, physical
package acknowledgements, full body/rotor/gripper/load clearance, and ROS linear
`(X,Y,Z)=Unity(x,z,y)` with the existing negative angular-vector swap. Keep
observation age 0.5 s, plan age 0.35 s and trajectory lead 0.25 m. Unknown stays
blocked. Configurations need their own measured workload and motion/stop bounds.

## Environment, tooling and workspace

Use Bash in the existing `ros-noetic` Distrobox; source `/opt/ros/noetic/setup.bash`
and `ROS1/build/linux-camera-workspace/devel/setup.bash`. Prepend project Python,
tool and endpoint paths while preserving `PYTHONPATH`; use unittest `-b` and
`bash ROS1/scripts/run_typecheck.sh`. See verification for full commands.

Host-terminal `podman unshare id` restored the recurring `newuidmap: Could not set
caps` failure; agent rospy/NumPy 1.17.4 imports then succeeded. `NoNewPrivs=1`
persists. Recheck access after namespace recreation; no host policy changed.

Unity/Unity Essentials guidance, CLI 1.3.0 and Pipeline 1.0.1 were used with Editor
6000.6.0f1. Read installed CLI/Pipeline guidance before operations and pin commands
to this checkout. CLI keyring delays caused a retained loaded readiness timeout;
final fixtures used the documented direct Editor launch. No community bridge was
installed. Pre-existing HDRP manifest 17.7.0 / lock 17.6.0 discrepancy is unchanged.

The earlier freshness-repair cleanup found no task-owned Editor/ROS/detector processes and no
listeners on 11311/10000/10001; recheck mutable state before a new run. No Unity settings/scenes/prefabs changed during the
freshness repair. Disposable probes and one-time repeat runners are removed;
failed evidence, summaries, reusable analysis, source snapshots and metadata remain.

Everything remains uncommitted, including substantial pre-existing untracked
physics source. Preserve unrelated changes, Flightmare attribution and all stashes,
especially `a3d2dffa8e5cc6e9bfb6268a7e2907e70157acdc` and
`fb8878322810d4de0f77dcbe71180e9bce5f4e35`. Stay on the current branch.

Starter for a fresh chat: “Read docs/HANDOFF.md and docs/PLAN.md. Preserve the
unfinished implementation and its recorded verification gaps. Work is paused for
compaction; await my resume instruction. Retain all geometry, timing and stopping/
admission gates and recorded freshness failures.”

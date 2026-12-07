# Verification and recorded results

Source paths and shell commands are relative to the repository root. Recorded
results apply to their stated source, scene and speed; fixtures and screenshots
do not establish autonomous delivery.

Current acceptance: the former moving-view depth profile has recorded physical
delivery passes, and one heuristic
delivery with preference recovery passed on 2026-12-06. The sections below are a
dated sequence: implementation-only and failed-trial entries retain their original
limits; the later [recovery trial](#heuristic-recovery-physical-trial--2026-12-06)
supersedes their pending physical-validation status. No matched comparison or
repeatability claim is established.

The combined depth profile now uses fixed LiDAR + package RGB-D sensing. Its
coverage gate fails; earlier passes do not apply. See [limitations](LIMITATIONS.md).

## Front-only closed-loop placement experiments

Documentation checked against retained results on 2026-12-07. Front-mounted
range sensing plus body turns worked for navigation and obstacle avoidance in
controlled Unity courses: nine of thirteen recorded trials reached their target.
The strongest control used one fixed front range head, no head tilt and no side
or rear navigation sensors; it completed a barrier detour in 143.3 s over 28.94 m.
The loaded warehouse follow-up exceeded its nine-minute limit before arrival.
These results support the proposal within the assumptions below; they do not
establish a completed warehouse delivery or real-hardware performance.

The user requested moving navigation tests, alternative mount positions and
additional sensors. `FrontNavigationTrial.cs` executes bounded actions while
`run_front_navigation_trial.py` chooses them from measured ranges and a destination.
This is an isolated Python/Unity prototype using a file-based test transport, not
the production ROS command graph. The standard ROS executor/launch profiles were
not replaced. Initial setup poses are fixture placements; subsequent trial travel,
body turns and head tilts are executed incrementally, with physical pose feedback.

### Configuration and evidence rules

- One ideal front 3-D range head: 70 x 77 degree FOV, 80 x 90 uniform angular
  samples, 0.3–15 m Euclidean range. Surface, explicit clear-to-range, invalid and
  self returns stay distinct. This is not factory LiDAR calibration or a specific
  hardware model. A housing is included in physical geometry.
- Nose/raised/lowered Unity-local origins: `(0,0,-1.4)`, `(0,0.6,-1.2)` and
  `(0,-0.6,-1.4)` m; optical forward is body-local `-Z`. A moving head tilts
  through down/up/forward observations at up to 120 degrees/s. Body turns are
  bounded to 15-degree commands at up to 45 degrees/s; translation is stopped
  during either observation action.
- The finite-depth alternative uses 87 x 56.5 degree FOV, 64 x 48 angular samples
  and 0.6–6 m Euclidean range, with no-return samples invalid. It models geometric
  visibility only: no RGB inference, stereo matching, noise, glass or lighting
  response. It is not a validated RGB-D device. Extra fixed depth heads use the
  same finite-return model: lower-front `(0,-0.6,-1.4)` tilted down 45 degrees;
  upper-front `(0,0.6,-1.2)` tilted up 60 degrees.
- The existing package camera/mount is retained. Normal detector/perception
  workload is not running in these trials. Loaded fixtures physically attach the
  package using its normal mechanics; autonomous package detection/pickup,
  lowering/release and settled delivery are not tested here.
- A 6 x 8 x 3.5 m starting volume is independently surveyed for external colliders
  once. Only that bounded prior enters navigation; scene obstacle positions never
  enter the controller. Current source freshness, expiring actions and 0.25 m
  command-lead limits remain enforced. Translation requests are at most 0.2 m,
  forward relative to the body, at a nominal ceiling of 0.8 m/s. Real aerodynamic
  dynamics, localization error and braking have not been validated.
- Ordinary voxel history remains six seconds. The separate static-memory variant
  retains measured free/occupied evidence and already certified reached volumes
  for the trial, without re-timestamping them; occupied evidence always wins.
  Never-observed external space remains blocked. This is explicitly conditional
  on a static scene and supplied Unity pose, not a production dynamic-world policy.
- Clearance uses a conservative all-yaw horizontal half-extent of 2.1 m, 1.51 m
  below and 1.1 m above the root. Renderer/collider corners and rotor orbit bounds
  are audited against this envelope with 0.25 m padding. Continuous translation
  sweeps are checked from evidence; Unity's separate collision observer vetoes
  contacts. A veto counts as a failed approval even if it prevents physical contact.

### Recorded moving trials

Counts below exclude the earlier development/debug attempts. Each row is one
fresh trial, not a statistical repeatability study. All thirteen ended without
reported physical contact or collision veto; all loaded trials retained attachment
in every recorded observation. Passes additionally require arrival within 0.3 m
of the declared destination and normal executor completion.

| Trial | Navigation arrangement / scenario | Result | Physical distance | Time |
| --- | --- | --- | ---: | ---: |
| `nose_barrier` | One nose range head, tilt enabled, wide barrier | Pass | 28.86 m | 159.6 s |
| `high_barrier` | One raised-front range head, tilt enabled | Pass | 28.84 m | 162.3 s |
| `low_barrier` | One lowered-front range head, tilt enabled | Pass | 28.96 m | 158.2 s |
| `camera_barrier` | Front finite-depth model, tilt enabled | Held: no observed route | 2.85 m | 48.1 s |
| `pair_barrier` | Front range head + fixed lower depth head; no tilt | Pass | 28.67 m | 151.3 s |
| `triple_barrier` | Front range head + fixed lower/upper depth heads; no tilt | Pass | 28.58 m | 174.8 s |
| `high_overhang` | Raised-front head; obstacle at rotor height | Pass | 29.18 m | 166.8 s |
| `low_loaded_obstacle` | Lowered-front head; attached load and low obstacle | Pass | 28.85 m | 164.4 s |
| `high_warehouse` | Raised-front head; loaded original warehouse scene | Held in yard | 25.86 m | 152.1 s |
| `nose_fixed` | Single nose range head; body yaw only, no head tilt | Pass | 28.94 m | 143.3 s |
| `nose_rolling` | Nose head with tilt; six-second observation memory only | Held before bypass | 7.15 m | 78.7 s |
| `nose_thin` | Nose head; 4 cm post within the body's path | Pass | 27.50 m | 132.3 s |
| `warehouse-lateral-1` | Same loaded warehouse sensor; observed lateral legs allowed | Time bound, still progressing | 79.34 m | 540.1 s |

The controlled scene has a 22 m destination offset and unknown-to-controller
obstacles; route length includes the actual detour. Overhang and low-obstacle
cases use different heights; the thin post is one specific sample, not proof
against every wire/pole alignment. Body motion remains level at ROS Z = 3 m.

The first warehouse hold was at ROS `(32.8745,74.7748,3)`. Offline replay found
zero unknown cells in the immediate directional endpoint checks. With the tested
envelope, a 0.5 m forward endpoint included 408 occupied cells; left/right/back
endpoint volumes were observed free. A smaller current-renderer bounding model
made that forward endpoint free, but this is diagnostic only, not a certified
replacement for the rotor/collider model. Separately, the controller's strict
destination-distance rule rejected useful lateral legs. The follow-up allowed
observed lateral bypasses while retaining collision/freshness checks, and passed
the old hold with the same single front sensor.

The follow-up ended at `(33.3757,115.2052,3)`, 4.34 m from `(34,119.5,3)`.
The controller's 540 s (nine-minute) test limit ended the run at 540.1 s after
79.34 m of travel. It took too long to reach the target and does not count as an
arrival pass; autonomous pickup/drop was outside this fixture's scope.
Of its 1,083 actions, 114 were
freshness holds with issue age above the 0.45 s guard. Last commands were still
advancing; the terminal reason was the time bound, not collision. Throughput and
route execution need further work; these data do not justify buying more sensors
to solve that last-stage limitation.
The holds establish a freshness-related throughput limitation; they do not
identify a specific processing bottleneck without further timing measurements.

### Conclusions and verification limits

Front-only range sensing plus body turns worked on the controlled course, including
without a tilting head. Additional body cameras were not necessary there. Changing
height alone showed no decisive benefit in these single runs; adding the upper
camera did not improve the recorded completion time. The working prototype uses
retained static evidence and certified clearance rather than demanding simultaneous
fresh visibility around the whole body. These tests do not establish that RGB-D
navigation is impossible: its finite-depth model stalled under this evidence rule.
They also do not validate real hardware, dynamic obstacles, general ascent/descent,
normal ROS mission integration or complete autonomous delivery.

Final checks: 28 buffered Noetic front-sensor/navigation/report tests passed. The project
Pyright check reported zero errors/warnings; its configured production scope does
not cover these tools/tests. Unity compiled and executed the custom fixtures;
these are not Unity Test Framework runs. Same-agent review addressed waypoint
overshoot, partial-expiry clearance retention, a rotated-AABB audit artifact,
incremental floating-point drift, retreat/lateral selection and matrix-runner input
handling. Earlier failed/debug runs are retained separately and excluded above.

Post-study self-review made execution failures, contact and time bounds take
precedence over coincident arrival, preserved infrastructure process failures in
the matrix exit status, and required configured load state, valid starting survey
and actual observations in independent report approval. Ten additional regression
cases brought the focused total from 18 to 28. Revalidating the recorded evidence
left the thirteen trial outcomes unchanged; no new moving trial was needed for
these failure/reporting corrections.

Evidence under `ROS1/build/fixed-sensor-verification/20261206/` (ignored):
`placement-matrix-2/`, `placement-controls-1/`, `warehouse-lateral-1/`,
`placement-results.json`, `front-navigation-results.png` and sibling Unity logs.
The warehouse's `clearance-diagnosis.json` is under
`placement-matrix-2/high_warehouse/`. Initial prototype/debug runs remain under
`ROS1/build/front-sensor-verification/20261206/`; snapshots distinguish controller
versions. `analyze_front_trial_results.py` checks goal error, physical completion,
contact vetoes and attachment independently of the controller's success flag.

## Front-sensor offline clearance experiment — 2026-12-06

Initial execution of the revised root `PLAN.md` added an offline front-camera
fixture/replay, without changing production sensors or movement approval.
`FrontSensorCoverageVerification.Begin` completed 48 rendered captures: eight
headings at ROS `(34,50,3)`, `(34,55,3)` and `(42,104,3)`, unloaded and physically
attached. These are fixture teleports with 1.5-second waits, not safe executed turns.
No mission, detector/perception workload benchmark or autonomous flight ran.

The fixed front origin is Unity-local `(0,0,-1.4)` m, with local optical forward
`-Z`. Its 848x480 ideal pinhole uses 87-degree horizontal FOV (derived vertical
FOV about 56.5 degrees) and finite optical depths 0.6–6 m. This is a D455-class
geometric approximation using [manufacturer specifications](https://www.realsenseai.com/products/real-sense-depth-camera-d455f/),
not exact factory intrinsics, material response, noise or stereo matching.
The package camera is captured separately at its unchanged mount. Invalid and
out-of-range pixels remain unknown; self endpoints stop rays without seeing
through the drone. LiDAR is disabled and its opt-in housing is not created.

Replay compared the enclosing box of current renderer bounds with their separate
boxes, each padded by 0.25 m. This is a static candidate, not a certified body,
collider-proxy or rotating-rotor model. Source modes were front-only and combined.
Individual captures and six-second-aged heading history produced zero unseeded
passes. An assumed clear current-component footprint likewise produced zero.
An assumed clear current enclosing box produced eight component-model passes
across 96 case/source combinations (four distinct pose/headings). Only unloaded
yard heading 180 degrees differed from the enclosing check: component pass versus
enclosing hold, in both source modes. This conditionally supports investigating
the representation; none of these priors was a physically verified survey.

At the unloaded start facing pickup, combined retained observations plus the
whole-start-box assumption left 34 unknown and zero occupied newly entered endpoint
cells. These counts concern endpoint component voxels, not a full visibility
fraction or an independent swept-collision result. Sample indices include
`(130,207,11)` at 0.25 m resolution. Fixture cardinal-direction rounding was
corrected before the final replay to avoid nanometre lateral components from
serialized float quaternions. No runtime movement tolerance was changed.

Eight new buffered Noetic comparison tests passed, including irrelevant unknown
gaps, occupied/unknown swept conflicts and preservation of occupied evidence by
the conditional prior. Self-review also made incomplete, nonfinite, reversed or
timestamp-mismatched self geometry fail explicitly rather than silently omitting
components; all eight affected tests passed after that fix. Six existing clearance
regressions passed. Pyright was
clean and Python parsed/imported successfully. The first new-test invocation
omitted the workspace setup and failed to import `message_filters`; sourcing both
documented setup files resolved it. Unity compiled and the custom fixture ended
with `FRONT_SENSOR_CAPTURE_COMPLETE`; this is not a Unity Test Framework result.
An initial invocation omitted the output variable and stopped before capture.

Evidence is ignored under `ROS1/build/front-sensor-verification/20261206/`:
`captures-1/`, `summary-final.json`, `capture-1-unity.log`. Earlier summaries are
intermediate diagnostics, not independent trials. The batch Editor exited.
Gates for audited geometry, a justified startup, sequential forward observations,
the physical obstacle matrix, yaw and live delivery remain unpassed. See the
execution checkpoint in root `PLAN.md`; this experiment is incomplete.

## Fixed-sensor timing and yaw gate — 2026-12-06

The timing/coverage plan was implemented up to its gates. Navigation depth now
has an independent 5 Hz schedule and sends exact stride-four pixel selections
(200 × 150), while package perception keeps its full 800 × 600 RGB-D at 2 Hz.
No extra camera or moving mount was added. Beam calibration is cached, finished
ray traversal arrays are compacted, and self-endpoint tests use a conservative
broad phase before the unchanged individual bounding-box tests. LiDAR scheduling
is bounded at ten sectors/s, retaining all beams over four sectors.

Replay profiling identified ray traversal and timestamp refresh as the principal
map costs. The first post-split stationary check still overloaded the worker
(input age median 0.504 s, p95 0.612 s), motivating the rate/processing fixes.
The accepted final **35-second stationary custom fixture** ran with normal
package perception and the host detector, with no mission/controller or concurrent
replay/test workload. Unity session: `96a18e97b58b45259f07213535588e72`, reset 0.
Statistics exclude the first five seconds after the first received camera capture
and the final half-second before its last capture; stages use distinct accepted
source timestamps, while map/plan ages are publication samples.

| Measurement | Median | p95 | Maximum |
| --- | ---: | ---: | ---: |
| Navigation camera interval | 0.208 s | 0.216 s | 0.243 s |
| Camera capture/readback | 38.2 ms | 66.1 ms | 104.9 ms |
| Camera receipt age (passive observer) | 41.2 ms | 82.5 ms | 108.7 ms |
| Camera bundle synchronization wait | 1.0 ms | 12.2 ms | 40.7 ms |
| Camera worker wait | 134.8 ms | 198.1 ms | 221.3 ms |
| Camera deprojection/self-filter | 21.0 ms | 35.4 ms | 40.2 ms |
| Camera integration | 58.5 ms | 95.0 ms | 147.6 ms |
| LiDAR integration | 41.8 ms | 70.4 ms | 99.4 ms |
| Map input age | 0.334 s | 0.421 s | 0.468 s |
| Input age at planner publication | 0.366 s | 0.453 s | **0.519 s** |
| Planner snapshot/diagnostic publication delay | 27.4 ms | 45.2 ms | 59.4 ms |

Observed steady rates were 4.79 camera captures/s and 8.75 LiDAR sectors/s.
All 132 steady map-status samples were active; the 0.519 s planner-publication
outlier still exceeds the unchanged 0.5 s limit. **Timing improved, but the strict
freshness gate is not fully passed.** A full flight or loaded workload was not
validated. The evidence's `self_filter_ms` includes deprojection; the current
field is named `deprojection_self_filter_ms` to make that responsibility explicit.

Across the captured session the mapper accepted 433 observations, rejected zero,
and superseded six camera inbox entries. There were no evicted incomplete camera
bundles or invalid metadata. Counters span the ROS process lifetime, so these are
session deltas, not the raw cumulative totals. Perception published 64 `DETECTIONS`
outputs during the capture span. Startup included one waiting and two stale map
samples (maximum observed age 0.770 s); shutdown correctly became stale and
expired the map. Those intervals are excluded from steady metrics.

The optional reproducible connector patch identified one connected queue overflow
on `/drone/telemetry` (487 ROS bytes); no sensor-topic overflow was logged in the
final check. It does not establish the cause of historical unlabeled warnings.
The local embedded patch was removed and the original pinned lock entry restored.

The offline yaw fixture captured eight headings at three positions, unloaded and
physically attached: 48 cases. At the starting pose, normal ageing left 577
unknown clearance cells after the last heading; even the optimistic unaged union
left 449. Its first conservative all-yaw enclosing envelope had 1,352 unknown
cells. Classification and loaded-case caveats are in
[LIMITATIONS.md](LIMITATIONS.md#body-yaw-coverage-experiment).
**Coverage fails independently of timing.** No autonomous yaw executor, unchecked
startup turn or new delivery attempt was added. The previous delivery failure
remains the latest actual mission outcome.

Final verification: **131 buffered Noetic tests passed without skips** across
`test_fixed_sensors`, `test_connector_diagnostics`, `test_local_depth_map`,
`test_live_depth_mapping`, `test_live_local_planner`, `test_course_delivery_launch`
and `test_control_loop`. This includes exact sampled-ray equivalence, invalids,
a single-pixel surface, coherent/incomplete bundles, supersession, safe diagnostic
cleanup and the reference DDA comparisons. Pyright reported zero errors/warnings.
Unity compiled the changed C# and completed custom yaw/stationary runtime fixtures;
these are not Unity Test Framework results. All 20 prior replay cases preserved
clearance, directional plans and probes exactly in separate/combined modes.
Same-agent self-review corrected diagnostic naming and made diagnostic removal
restore only its dependency entry while preserving independent edits. Unmeasured
LiDAR synchronization delay is reported as null rather than zero; the recorded
benchmark predates that diagnostic-only correction. Affected checks passed again.

Evidence under `ROS1/build/fixed-sensor-verification/20261206/` (ignored):
`yaw-study-1/`, `yaw-study-1-summary.json`, `yaw-study-1-unity.log`,
`optimized-replay-summary.json`, `timing-fix-final.jsonl`,
`timing-fix-final-summary.json` and `timing-fix-final-unity.log`.
`timing-fix-live-1` records the overloaded post-split diagnostic. Intermediate
live-2/live-3 overlap a node reload/replay and are diagnostic history, not timing
acceptance. ROS, detector, observers and fixture Editors were stopped afterwards.

## Fixed-sensor live delivery attempt — 2026-12-06

At the user's request, one rendered ROS/Unity depth delivery attempt was run with
dashboard and the existing `CourseDeliveryVerification.BeginBounded` observer.
It stopped Play automatically at 120.08 seconds, with `passed: false` and
`bounded_capture_complete`; that marker is a time-bound outcome, not mission success.
Unity session: `d5c97fb28ed24e1da38b92de50cfc164`, reset 0.

The drone stayed at ROS `(34,50,3)` for all 114 physical samples, in public
`GO_TO_PICKUP` / internal `GO_TO_OBSERVATION`, targeting `(34,55,3)`. No package
attachment, delivery or reported/observed contact occurred. Planner records for
that request during active Play contained 230 unobserved-start-envelope holds and
299 stale-map holds. The former 231/396 totals included shutdown records.
Fresh diagnostics stabilized at 890 unknown / 1,266 free / zero occupied cells in
the 2,156-cell starting clearance volume. The code's `volume_free(start)` gate
therefore blocks travel even when observations are fresh. No route was approved.

Ten queue-full warnings were captured. The full mission's transport/freshness
problem is separate from its persistent geometric/evidence gap. A later
`position_feedback_unavailable` failure occurred after the observer ended Play;
it is not the cause of the earlier hold. ROS and detector were stopped normally;
the rendered Editor was left open outside Play. No production code, mount or
clearance threshold was changed, and no repeat attempt was made.

Evidence: `ROS1/build/fixed-sensor-verification/20261206/delivery-attempt-1/`
(ignored): correlated observations, physical observer, dashboard snapshots,
summary, revision/diff, Unity log and archived launcher/ROS logs.
See [LIMITATIONS.md](LIMITATIONS.md#bounded-live-delivery-attempt).

## Fixed LiDAR and RGB-D coverage — 2026-12-06

Implemented one body-fixed LiDAR mount at Unity-local `(0, 0.85, 0)` and retained
the package RGB-D mount. Separate calibrated adapters feed the existing voxel map
and full-envelope planner; heuristic probes and moving camera viewpoints are not
inputs to this profile. Package perception retains its original RGB/depth data.

The offline Unity fixture captured 20 cases: eight poses in unloaded/attached
states, plus two small translated samples per state. Production decoders, map and
planner replayed the same data separately and together. All cases held on
`start_envelope_not_observed_free`. At loaded pickup `(34,55,3)` the unknown-cell
count fell from 1,368 (LiDAR only) to 1,012 (combined), out of 2,352 clearance
cells, but overhead and lower side/rear shadows remain. A full delivery was not
started because the prerequisite coverage gate failed.

During implementation, the initial box housing incorrectly blocked lower beams;
its geometry was corrected before the accepted coverage capture. Package-camera
vehicle returns also needed conservative endpoint suppression using known vehicle
bounds; this preserves shadows and the original perception stream. The corrected
capture has zero invalid LiDAR rays at the tested poses. A separate Unity runtime
fixture passed known-wall distance, self-occlusion and too-near-return checks.

A 35-second stationary ROS/Unity check received both live streams and integrated
their observations. It started no mission or movement controller. With bounded
per-sector buffering and final opt-in mount creation, the check received 893 LiDAR
sectors (~28.13/s) and 64 camera captures (~1.83/s); the mapper accepted 502
observations, rejected one startup acquisition and superseded 454 buffered
observations. Median transport receipt ages were 5.2 ms for LiDAR and 50.9 ms
for the camera. An initial camera
capture exceeded the 0.5 s freshness budget; stale input held planning, and map
evidence expired after Play stopped. No `Queue full` warning appeared in its Unity
log. These are stationary integration results, not flight acceptance.

Evidence: `ROS1/build/fixed-sensor-verification/20261206/` (ignored). Use
`coverage-2/`, `coverage-2-summary.json`, `geometry-unity.log` and
`live-final.jsonl`, `live-final-summary.json` and `live-final-unity.log`.
`coverage-1` and the earlier live-smoke attempts are diagnostic
history. The coverage replay writes `surfaces.svg` projections per case.
Known limits and the pending mount/sensor decision are in [LIMITATIONS.md](LIMITATIONS.md).

Focused verification: 127 buffered Noetic tests passed across `test_fixed_sensors`,
`test_local_depth_map`, `test_live_depth_mapping`, `test_live_local_planner`,
`test_course_delivery_launch` and `test_control_loop`, with no skips. Self-review
then added coverage for clearing an old goal when Unity restarts with the same
reset counter; all 12 sensor tests passed again. Pyright reported zero errors or
warnings. Unity compiled the C# changes and ran the custom geometry/coverage/live
fixtures; no Unity Test Framework suite or full flight is claimed.

## README illustrations

Captured on 2026-12-05 from the actual project, based on commit `6ff3313` with the
2.0 m/s configuration subsequently committed in `8feaa3d`.

| Asset | Source and context |
| --- | --- |
| [Unity course overview](images/warehouse-delivery.png) | Actual Unity Game-view rendering of the saved TwoWarehouseDelivery scene, captured after stopping the capture trial. Window chrome was cropped; scene contents were not altered. This is an Editor overview, not an attached-package or completed-delivery frame. |
| [Course Monitor](images/course-monitor.jpg) | Actual live port-10002 browser capture at 1920×1080, trial session `4046c4a33d794d5d8b7cdb9b45502322`, reset 0. It shows the observed approach trail and Failed status after an approximately 20 s capture attempt. It is not the port-10003 recorded preview. |

The project author subsequently confirmed that the demo worked in a manual test
at **2.0 m/s**. That is user-reported verification, without a new timed physical
acceptance recording supplied here. The agent's two capture attempts separately
stopped at pickup with `phase_timeout`; perception reported `Sequence numbers
differ`. Neither reported a contact or attachment. No cause or speed regression
was established, and no runtime fix was attempted. These attempts do not override
the author's successful run.

The selected images illustrate the real interfaces at different moments; they
are not a synchronized pair or evidence of successful carried travel. A temporary
Editor helper only focused/maximized Game view, then was removed with its `.meta`.
The task's launcher was stopped and no production runtime source was changed.

The README refactor was checked in a browser at 1280×900 and 390×844: both
images, tables, tree and Mermaid diagram rendered; the narrow page did not
overflow horizontally. Link/anchor and diff checks passed. These are
documentation checks, separate from the physical results below.

## Pickup fix — 2026-12-06

On the working tree based on `d96e8af`, the launcher changed its second detector
view from 1.5× to 2× padding. The original failed camera image was recognized by
the live detector at confidence 0.362, above the unchanged 0.25 threshold.
Failures now publish public `FAILED`; the dashboard prioritizes the mission cause.

Verification passed 79 affected Noetic tests, clean Pyright, shell syntax and
four dashboard rendering cases. Two fresh, normal Unity Editor trials at the
observer's 30 FPS target completed real pickup, attached travel and detached,
settled/contained delivery without reported contact, in 145.00 s and 169.20 s.
Both used the unchanged scene and 2.0 m/s access/carry configuration. These checks
do not establish reliability at every Editor timing. Queue-overflow warnings still
occurred and remain a separate unresolved transport issue.

Local evidence is under
`ROS1/build/course-delivery-verification/pickup-fix-20261206/` (ignored by Git).
The user stopped further validation; the third startup was stopped before Unity
Play and is not counted as a trial. No further tests or demos were run.

## Selectable heuristic delivery — 2026-12-06

The full course launcher now accepts `--avoidance depth|heuristic`, retaining
depth as its default. Both graphs share mission settings and physical package
confirmation; heuristic runs start no depth mapper. The dashboard records the
selected mode and retains common metrics without planner diagnostics.

Verification covered **151 affected Noetic tests across focused runs**: the
97 launch, launcher, settings, mission, dashboard and navigation tests passed in
the combined invocation; all 54 controller tests passed in the final controller
rerun. Initial controller fixture errors came from the newly timestamped sensor
callback reading an uninitialized ROS clock; the fixtures now supply mocked time,
while retaining their behavior assertions. No tests were skipped in Noetic.
The final project type check passed with zero errors and warnings. Shell syntax,
five real-renderer Node cases and the final diff checks also passed.

The first container attempt failed during namespace initialization. A host-only
launcher test attempt was blocked by unavailable Noetic/container access and socket
permissions; it is not counted as a passing suite. Elevated container entry then
worked for the Noetic results above.

The checks include mode selection, invalid arguments, mapper-dependent readiness,
unchanged mission settings, precise positioning, stale/malformed obstacle readings,
course reset, contact and required attachment. Unity sensor source and saved scene
wiring were inspected: the mission publishes target-relative ROS X/Y heading;
Unity maps it to X/Z and publishes the seven readings in the documented order.
Attached packages become children of the drone mount and are excluded by the
sensor's child-collider filter. The heuristic still uses narrow horizontal probes,
not the depth planner's full carried envelope.

**No demo or Unity Editor run was performed.** Physical heuristic pickup, loaded
travel, doorway clearance, dropoff and comparison with depth remain unverified.
Switch systems only between fresh launcher/Play sessions; failure or reset requires
a fresh mission. Runtime evidence remains the next user-authorized step.

Supplementary renderer check from the repository root:

```bash
node ROS1/tests/test_dashboard_render.mjs
```

## Heuristic physical trial — 2026-12-06

One rendered Unity Editor trial used the current scene, CPU detector, heuristic
full-delivery profile and dashboard, with 2 m/s access/carry settings. Fresh session
`7524bfa29a424ceda3e674f04ddadfe5`, reset 0, confirmed real pickup and attached
travel through the yard. Outside Warehouse B, the drone repeatedly moved laterally
around ROS X 39–44, Y 104–105 at root height 3 m without sustained destination
progress. The physical observer reported no contact; the package stayed attached.
The attempt was stopped without completion, release or delivery confirmation.

The controller log records right-latched bypass actions during the oscillation.
This establishes the observed behavior, not that right preference alone caused it.
No algorithm fix or further trial was performed; the user requested stopping.
ROS/detector were stopped. The trial Editor exited after a termination request
with status 139; a subsequent force-stop attempt found it already gone. This
shutdown status is separate from the observed navigation stall. No scene edits
were made.
Logs, source diff, physical samples and dashboard snapshots are retained under
`ROS1/build/course-delivery-verification/heuristic-20261206/attempt-1/` (ignored).

## Heuristic progress recovery — 2026-12-06

Implemented a 30-second no-progress recovery for heuristic horizontal travel.
Progress is credited from fresh physical ROS X/Y feedback after a cumulative
0.5 m improvement over the last credited best distance. Timeout alternates the
preferred bypass direction, retaining that distance and clearing only the current
bypass. Recovery holds if the front and newly preferred side are blocked. Inactive
or invalid-feedback intervals pause the timer; valid clearance holds still count.

The initial affected Noetic invocation passed 121 tests without skips, covering
heuristic decisions, position navigation, controller integration, settings, package
mission and launch graphs. Following self-review, switch logging was adjusted to
report actual eligible elapsed time and stale-position coverage was added; the
71 affected heuristic/navigation/controller tests passed again without skips.
Final project Pyright passed with zero errors or warnings, and diff checks passed.
Tests use controlled monotonic time and physical feedback, including stationary
and oscillating traces, cumulative/exact-threshold progress, preference retention,
both switch directions, blocked sides, inactive/stale feedback and travel resets.

No demo or Unity Editor run was performed for this improvement. Whether recovery
resolves the recorded Warehouse B stall and completes physical delivery remains
unverified. The previous stopped attempt is evidence of the original behavior,
not a test of this change. Scene, speeds, detector and depth planner were unchanged.

## Heuristic recovery physical trial — 2026-12-06

One fresh rendered Unity Editor trial with the implemented recovery rule passed
the existing passive physical observer. Session `8428b188b44647ab9e2cf5cfa5b3d6e5`,
reset 0, used the current TwoWarehouseDelivery scene, CPU detector, dashboard,
2 m/s access/carry settings and the observer's 30 FPS target. No production code,
scene geometry, safety limits or speeds were changed during this trial.

Real pickup/attachment and retained loaded travel were observed. At ROS time
1796547178.290, the controller logged RIGHT → LEFT after 30.0 eligible seconds
without a credited 0.5 m improvement, at ROS position (38.945, 103.839, 3.000).
The credited best goal distance was 15.580 m; current distance was 16.423 m.
Subsequent physical samples show passage into B near X 34 and arrival at Y 119.5.
The package was released, detached, settled and contained in the delivery zone,
with final package velocity zero. All recorded physical samples reported no
contact; the final observer record has `passed: true`. Dashboard mission and
physical identities match and `delivery_confirmed` is true.

| Measurement | Result |
| --- | --- |
| Mission duration | 105.20 s |
| Loaded navigation duration | 78.30 s |
| Physical observer duration (different start boundary) | 107.91 s |
| Sampled 3D distance | 137.49 m — partial due to telemetry gaps |
| Preference switches | One, right to left |
| Final outcome | COMPLETE, physically delivered, no reported contact |

The route samples show the yard detour and doorway passage; they do not certify
continuous geometric clearance. The final dashboard snapshot is stale after Play
ended, while its terminal timings and previously observed delivery confirmation
remain frozen. The Unity log contained no `Queue full` warnings at evidence capture.
One pass establishes feasibility; it is not a repeatability study or a matched
comparison demonstrating either system is better.

ROS and detector were stopped after success. The observer exited Play and the
Editor was left open. No second trial was started. Local ignored evidence:
`ROS1/build/course-delivery-verification/heuristic-recovery-20261206/attempt-1/`,
including source revision/diff, archived ROS logs, Unity log, physical observer
JSONL, dashboard observations/final snapshot and `summary.json`.

## Checks

Historical Noetic verification on 2026-12-05 passed **394 tests without skips**
before the final dashboard observer fixes, then **19 affected dashboard tests**
and clean Pyright after those fixes. The complete expanded suite was not rerun.
Unity compilation/telemetry fixtures, shell/JavaScript syntax and two nearby
physical navigation arrivals/reset also passed at that stage.

The later pre-push check passed 19 dashboard tests on host Python 3.14 after
updating the page-title assertion. A type-check attempt then failed before
Pyright because container entry reported `newuidmap: Could not set caps`.
Noetic entry and dependency checks subsequently worked for the README capture
runs; that does not constitute a fresh full-suite or type-check result.

Earlier performance-task checks passed 376 Noetic tests, clean type checking,
Python parsing and Unity focused checks. Exact physical evidence and its limits
remain in [FINDINGS.md](FINDINGS.md#implementation-verification).

Run static type checking after Python changes, alongside the affected tests.
Install Node.js/npm on the host and `python3.8-venv` in Noetic, then run once:

```bash
bash ROS1/scripts/setup_typecheck.sh
```

Run from the host (it enters `ros-noetic` automatically), or a native Noetic shell:

```bash
bash ROS1/scripts/run_typecheck.sh
```

`pyrightconfig.json` covers `ROS1/package/python` and `ROS1/package/nodes` in
standard mode for Python 3.8/Linux. It resolves the actual Noetic message packages
and is also read by Pylance. Tests, host detector tools and generated builds have
separate runtime environments and are not part of this static-check target.
The npm lockfile pins Pyright. An isolated, system-site-packages development venv
under `ROS1/build/typecheck-venv` provides pinned NumPy 1.24.4 type information;
Noetic's system NumPy remains unchanged. Runtime tests below exercise the system
interpreter, so passing static analysis is not a substitute for those tests.
GitHub Actions runs the same static-check setup and command on pushes and PRs;
the workflow itself must execute remotely before its result can be claimed.

For matching editor diagnostics, attach VS Code to `ros-noetic`, select
`ROS1/build/typecheck-venv/bin/python` with **Python: Select Interpreter**, and
restart the language server. Shared source/library paths live in
`pyrightconfig.json`; remove conflicting local `python.analysis.extraPaths`
overrides. Pylance and Pyright versions may still produce different diagnostics.
Fix diagnostics rather than suppressing rules; report any check that cannot run.

Stop the demo before tests; launcher tests bind demo ports. In a sourced Noetic shell
(enter `distrobox enter ros-noetic` first if needed), change to this checkout and run:

```bash
source /opt/ros/noetic/setup.bash
PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/tools:$PWD/ROS1/build/ROS-TCP-Endpoint/src:$PYTHONPATH" \
  /usr/bin/python3 -m unittest discover -s ROS1/tests -b
```

Host Python skips ROS-dependent checks. For Unity changes, compile in the editor,
then run ROS and Unity together and inspect physical pickup and placement.

## Teammate checkout readiness

On 2026-12-05, a fresh shallow clone of GitHub's `feat/depth-avoidance` at
`8feaa3d` downloaded all 900 tracked files, including both saved scenes, the
detector checkpoint and both LFS-hosted README images. No local build workspace,
Unity cache or untracked asset was copied into that checkout. The model checksum
passed; all 699 tracked Unity asset/metadata files were present, each asset had
its `.meta`, and the Unity/ROS display-map JSON files were identical.

The initial clone warned about 126 imported binaries stored directly in Git
while `.gitattributes` selected LFS for them; `git lfs fsck` reproduced that
pointer mismatch. Narrow storage exceptions for the warehouse binary extensions
and bundled TMP font fixed it without changing asset bytes or rewriting history.
In the disposable checkout, committing the corrected attributes and forcing a
full index checkout produced no pointer warnings, `git lfs fsck` passed and Git
status was clean. The documentation cleanup removes two completed plan files;
their retained evidence is indexed above and below.

Static asset-reference inspection found three existing unresolved GUIDs: two in
HDRP's obsolete diffusion-profile list and one in saved `_albedo2` entries in
imported materials. The project's corresponding shader graphs do not expose
that property. These references were left unchanged; no missing scene/script
asset GUID was identified after accounting for restored Unity packages. This is
a repository/dependency audit, not a new Unity import, compilation or rendering
test. No new setup installation or ROS/Unity mission was run.

Branch selection, member-specific setup and the later scene/map handoff are in
[team checkout and scene handoff](setup-and-troubleshooting.md#team-checkout-and-scene-handoff).
The original documentation consolidation retains all 13 dashboard acceptance
rows below. Local Markdown file/anchor checks and `git diff --check` passed.

## Dashboard acceptance

This is the historical 2026-12-05 dashboard acceptance record, consolidated from
the completed implementation plan. The original targets and measured/unmeasured
results are preserved. It predates the course-atlas presentation redesign; see
[UI review](human-review.md#course-map-presentation--latest-changes) for that
separate work. The physical delivery used 0.5 m/s access/carry.

### Acceptance criteria and results

| Area | Required evidence | Result |
| --- | --- | --- |
| Course fidelity | Scene-derived major obstacle footprints, open doors, heights and landmarks audited; layout mismatch visibly handled | 3,138 deterministic footprints; duplicate vertical projections merged, conservative mesh bounds labelled, both 4.5 m lintels classified overhead; matching generated Unity/ROS artifacts checked. Runtime layout validation passed. |
| Position/trail | Live real-transform marker and correctly aligned segmented trail; reset clears active trial; camera enable/disable has no effect | Unity fixture passed asymmetric coordinates, 0.5 m physical displacement, camera independence and reset. Live combined trail and nearby navigation/reset observed. |
| Numerical metrics | Analytic fixtures: distance within 0.01 m, unsmoothed speed within 0.01 m/s, nonzero travel heading within 1°; real-transform fixture within one source-sample boundary for timing | Analytic 3D distance/speed/direction and variable intervals passed; real transform and producer-frozen clocks verified. Exact cross-process event-to-sample timing error was not separately quantified. |
| Workflow timing | Producer-based start/arrival/completion; terminal values freeze; waits included; physical delivery distinguished from arrival; late collection visibly partial | Combined dashboard mission 239.742 s, navigation 204.547 s; physical observer 243.090 s uses a different start. Nearby navigation arrived twice after a reset and held its terminal duration. Startup-hold coverage regression added. |
| Failure visibility | Source loss shown within 1 s, with stale marker/unavailable speed; gaps and resets never add artificial travel; contacts/failure remain visible | Gap/jump/stale-source and prior-session tests passed; browser showed stale marker/unavailable speed after Unity stopped. Initial full-run gap was labelled partial rather than silently bridged. |
| Recovery/isolation | Browser refresh/reconnect restores service state; service loss/restart does not stop or command flight; repeated navigation reset and combined reset-failure procedure verified | Live refresh retained active mission/trail; real WebSocket recovery/client-limit/origin checks and launch isolation passed. Two physical navigation arrivals/reset passed. Service crash during active flight and combined mid-mission physical reset were not separately injected; existing mission reset regressions passed. |
| Readability | Reviewed screenshots at 1280×720 and 1920×1080; visible drone/trail, legible metrics, equal map scale, clear legend and no critical overlap | Both sizes inspected; fit/whole/zoom/follow and responsive layout checked. Labels/marker keep screen-space size; 720p side panel scrolls. No browser console errors observed. |
| Delivery freshness | Under nominal local load, p95 source-to-browser data age ≤250 ms using correlated host UTC clocks; distinguish source age, ROS receipt and client render time | HTTP snapshot source-age p95 0.1113 s in the full run. Live browser source ages observed; continuous source-to-paint p95 was not measured. |
| Service/browser cost | After warmup, p95 observer metric-update work <5 ms/sample; browser map rendering <16 ms/update at 720p on the test machine; no synchronous client work in ROS callbacks | Synthetic sample processing p95 0.0185 ms; 720p final navigation DOM/SVG update p95 7.2 ms. Browser measurement excludes GPU paint and is not a full-route render benchmark. |
| Bounds | 20 Hz source, ≤10 Hz browser delivery, ≤30 map renders/s; ≤5,000 displayed trail vertices with preserved segment breaks, 2 live clients, bounded queues and ≤2 MiB initial snapshot; active memory bounded through a 15-minute fixture/reconnect soak | 18,001-sample synthetic fixture retained ≤4,999 vertices, exact 720 m accumulated distance, final snapshot 67,526 bytes, process peak RSS 21,324 KiB. Client limit/reconnect tested separately; no wall-clock 15-minute browser soak or slow-client saturation run claimed. |
| Mission overhead | Paired ≥60 s matching loaded-route windows after warmup, dashboard off/on: target ≤5% increase in p95 Unity frame time and scan recurrence, no new stale-approval/HOLD pattern; record CPU/RSS/browser memory and noise | Not measured. Successful 243.09 s physical delivery with dashboard is not a controlled on/off comparison; no 5% GPU/frame-time or scan-recurrence claim. |
| End-to-end | One fresh full combined ROS + Unity delivery with live dashboard: real pickup/attached carry, detached settled/contained delivery in B, no reported contact; inspect course observations, not COMPLETE alone | Passed: real attachment, detached contained/settled delivery, zero final package velocity, no reported contact. Sampled dashboard distance 90.72 m was explicitly partial. |
| Compatibility | Existing disabled-dashboard launches/feedback contracts and relevant package, heuristic, mission/navigation regressions preserved; Python/type/C#/shell checks pass or limitations are explicit | Full Noetic suite, Pyright, shell syntax, JavaScript syntax, Unity compile/fixtures and optional launch graph checks run; exact final counts are in the handoff/evidence index. |

The full physical delivery preceded the final freshness/collection-coverage,
WebSocket slot, lintel display and orientation-helper corrections. Affected tests
and Unity/navigation fixtures covered those changes. Later observer fixes ensured
delivery confirmation is retained without a viewer, invalid workflow metadata
cannot replace accepted state, and motion is measured again after a telemetry
gap. All 19 affected dashboard tests and Pyright passed afterward; no second full
delivery or complete expanded suite was run after those final fixes.

Raw dashboard evidence is indexed by
`ROS1/build/dashboard-verification/EVIDENCE.md`. The directory is ignored and is
not included in a Git clone. No controlled dashboard-on/off GPU/frame-time or
mission-overhead claim follows from the successful delivery.

## Historical runtime results

| Workflow / configuration | Recorded outcome | Detailed source |
| --- | --- | --- |
| Combined delivery, 0.5 m/s access/carry | Final physical passes in 243.776 s and 259.409 s; real attachment, contained/settled detached delivery, no reported contact | [Findings](FINDINGS.md#final-acceptance-results) and [completed performance record](plans/completed-delivery-performance.md) |
| Dashboard-observed combined delivery, 0.5 m/s | 243.090 s physical pass; dashboard mission 239.742 s and navigation 204.547 s have different start boundaries; distance 90.72 m was partial | [Dashboard acceptance](#dashboard-acceptance) |
| Original MainWarehouse delivery, 0.5 m/s carry | Physical pickup, carry, release and settled placement; carry approximately 110 s within its 120 s limit | [Unity historical fixtures](../Unity/TWO_WAREHOUSE.md#repeatable-verification) |
| Original MainWarehouse resource probe, 1 m/s | One existing delivery completed with GPU inference and a temporary extra camera/inference load; not a depth-avoidance or large-course validation | [Feasibility report](avoidance-feasibility.md) |

### Navigation-only recorded results

Two historical unloaded runs at 2 m/s requested speed arrived with zero final
reported error and no reported contacts in 152.1 s and 151.4 s; earlier 1 m/s
runs took approximately 187–206 s. [Depth-motion evidence](depth-motion.md#navigation-only-integration)
records the conditions. The later [smoothness report](navigation-smoothness.md)
retains its separate 112.5 s result, rendered/headless differences and unresolved
recording slowdown. These results do not establish loaded delivery or repeatable
collision-free operation after subsequent changes.

Current manual 2.0 m/s delivery success is the author's report documented under
[README illustrations](#readme-illustrations). Dynamic obstacles, other layouts,
repeated delivery cycles, automatic failure recovery and a rebuilt standalone
delivery player remain outside the recorded acceptance.

## Documentation maintenance

The 2026-12-05 documentation audit compared current speed settings, launcher
composition, observer/server behavior and sensor contracts with the source.
The completed README plan was removed; dashboard acceptance moved here and its
unneeded implementation-plan text was deleted. Current commands live in
[operations](operations.md), contracts in [architecture](architecture.md), and
source/test lookup in [project_context.md](project_context.md).
No production code or scene was changed and no new mission or runtime test was
run for this audit.
Local Markdown links/anchors and `git diff --check` passed. All 13 original
dashboard acceptance rows were retained unchanged during the merge.

# Verification and recorded results

## Ideal occupancy planning checkpoint — 2026-12-13

The user selected local collider-derived occupancy to focus on ROS obstacle
avoidance. The first new milestone is loaded A-to-B navigation with a physically
fixture-attached package; visual discovery/pickup and placement follow later.
Starting grid: 8 × 8 × 6 m, 0.25 m cells (24,576), requested 10 Hz.
These are design settings, not measured results. See [PLAN](PLAN.md).

This checkpoint changes documentation only. No occupancy publisher/adapter,
loaded launch/profile or integrated run exists yet. No new runtime tests, Unity
compilation, ROS typecheck or mission results are claimed. Documentation review
checks consistency, links and whitespace. Prior results below retain their
original profiles and limits; they do not establish ideal-occupancy navigation.
Camera coverage and freshness failures remain recorded without blocking the new
profile. Future acceptance must retain physical traces, attachment/contact state,
full-envelope clearance, arrival/stop, timing and algorithm metrics. Loaded fixture
travel alone cannot establish autonomous pickup, placement or full delivery.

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

## Plan A scene integration — 2026-12-11

Source checkpoint `a947df08c16b81e6f78cedae52f54fad5b7099a8` was committed and
pushed before replacement. Scene source is
`a9ac1a62b00e340f9706bc4a58112b5ce63ae977` from `feat/warehouse-map-update`.
Imported 50 reviewed scene/asset/provenance/image paths; preserved current runtime
scripts, physics/sensing work and package versions. Git LFS fsck passes. Re-exported
both display maps: 3,148 shapes, revision
`63aaf0a2ca44f8f67cf5ec638798cba16fa7f144e501a94609b177b3fd4128d0`.

Unity 6000.6.0f1 imports/compiles the scene with zero missing scripts and zero
missing serialized references. Visual inspection of the live overview shows the
blue/red container pairs, shifted forklift and warehouse layout without missing
materials. Start/pickup/destination remain Unity `(34,3,50)`, `(34,.45,55)` and
`(34,.45,119.5)`. Saved layout has cargo A `(32,0,80)`, cargo B `(40,0,94)`,
forklift `(14,0,77)` and tall stack `(19.5,1.8,99)`; the source handoff's older
positions are historical.

The original diagnostic route is obsolete. A conservative 2.1 m horizontal
half-extent, 1.51 m below/1.10 m above the root reports steelwork/screw conflicts
on a centered entry into B. The revised evaluator uses the S-detour and an entry
at Unity X=33.4; all eight segments and waypoint volumes pass at root Y=2.8 m.
Separate endpoint-height probes at 2.7/2.8 m pass with that same envelope. Proposed
**transit root band: ROS Z 2.7–2.8 m**, level travel; at these heights the loaded
lower allowance remains below container tops, preventing overflight. Pickup/drop
are separate descent/lift phases. This proposal is not yet controller enforcement
or an accepted attitude/tracking/stopping envelope. Existing mission settings
retain their 3 m carry height; later mission integration must reconcile them.
The surveyed path is evaluator-only and never goes to navigation.

`TwoWarehouseCourseBuilder.DiagnosticRoute` now supplies the revised route to
both geometry and Play fixtures. The geometry check also rejects occupied initial
waypoints, since a cast alone can omit initial overlap. An injected cube at the
first waypoint is rejected; after removal, the route passes again. No obstacle
or saved scene geometry was altered to pass. Recompilation succeeds.

A live stationary ROS/Unity smoke receives 800x600 rgb8, 32FC1 depth, camera info
and course feedback; a real reset increments reset_sequence 0 to 1 without contact.
Separate fixture-initialized gripper alignment followed by real ROS PICKUP/DROP
messages receives PICKUP_DONE/DROP_DONE. Unity independently confirms attachment,
then release and settling back at pickup, with no contact. This is package-action
integration, not perception-guided pickup or destination delivery.

The revised custom TwoWarehouseCourseVerification Play fixture passes **39 checks**,
including actual gripper attachment, contact-free carried fixture segments,
release/settled containment in B, boundary rejection and reset. It sends diagnostic
positions directly; it is not autonomous navigation, a real ROS mission or a
Unity Test Framework suite. The later evaluator-only initial-overlap addition
passes its focused positive/negative checks; physical fixture results remain
applicable because the runtime movement and package code are unchanged.
Final Console inspection reports zero errors. Warnings include recalculated
normals for the imported model, the existing lighting-data/Input Manager notices,
existing obsolete API warnings, and the expected nonfinite-command rejection.
Visual rendering succeeds; no lighting rebake or package migration was attempted.
Play/profile/dirty state is false, frame settings are -1/0/false, task-owned
Editor quits gracefully, and ports 10000/10001/11311 are closed. No project settings
or prefab changes remain. Disposable probes were archived to JSON then removed.
No new force-driven warehouse mission, timing acceptance or full delivery claim.

Fresh pre-import checks: **574 Noetic tests without skips**, NumPy 1.17.4 in ROS
system Python, zero shared type diagnostics. Python/package/runtime sources were
preserved during scene integration, so those results are reused. No player build
or full mission was run. Reference physics core is unchanged; its historical
bench results retain their previous limits. Sensing freshness/coverage, autonomous
physics integration and height enforcement remain open under PLAN.md.

Evidence is local/ignored under
`ROS1/build/scene-integration-verification/20261211/`: import manifest, scene and
clearance reports, ROS reset/image metadata, actual package acknowledgements,
physical state checks, rendered overview, evaluator boundary result and the
39-check report. These captures do not accompany a source clone.

## Plan A checkpoint — 2026-12-11

Before the new scene import, fresh Noetic discovery passes **574 tests without
skips** (27.881 s), ROS system NumPy is 1.17.4, and shared type checking reports
zero diagnostics. Unity 6000.6.0f1 starts with compilation complete and zero
Console errors (two warnings); saved scene/prefab/settings have no diff.
This is a source checkpoint, not renewed sensing or delivery acceptance.
Scene integration is recorded [above](#plan-a-scene-integration--2026-12-11);
the completed PLAN_A.md has been removed. Historical failures remain open.

## Refactoring checkpoint — 2026-12-10

The structural work in [REFACTOR_PLAN](REFACTOR_PLAN.md) is implemented. Final
acceptance remains open because one sensing sample exceeded 0.5 s. Evidence is
under ignored `ROS1/build/refactor-verification/`; no limits were changed.

The user agreed to resume original-plan capture/test-area development with this
failure recorded. This is a sequencing decision, not a passing timing result or
a waiver of moving-readiness gates. See [PLAN](PLAN.md) and the
[freshness-budget research](research/sensing-freshness-budget.md). The subsequent
plan/documentation update ran no new runtime checks.

- Baseline: 495 Noetic tests, zero configured type diagnostics and 414 deterministic
  Unity assertions passed. Refactored Python: 500 tests pass without skips and zero
  type diagnostics. These results are reused on resumption: runtime source hashes
  did not change. Unity compiles and passes 419 deterministic assertions, including
  five added independent basis/round-trip checks; saved geometry audits match.
- `rendered-resume/`: all 36 rendered speed/load/FPS trials pass the existing
  assertions and convergence limits, with graphics enabled. The earlier
  `rendered-final/` native NVIDIA shader-creation crash is retained. The retry
  passed after the competing GPU workload was closed; that correlation does not
  establish a complete crash diagnosis.
- `lifecycle-resume/`: two successive manual Play cancellations, a first-tick
  assertion failure and combined assertion/report failure restore profile,
  frame-rate, VSync, background, running flag and static routine/frame state with
  domain reload disabled. Expected injected exceptions remain in the Editor log.
- `live-resume2/`: all six real ROS/Unity benches pass exclusive ownership, hover,
  tracking, yaw, source loss, command expiry and moving reset, with independent
  physical observers. All loaded self-geometry/attachment audits pass; maximum
  joint error is 0.00003412 m. Settings are restored after each successful session.
- `live-resume2/legacy-smoke/`: one real heuristic delivery passes in 108.61 s,
  with observed attachment, release, containment and no collision. The historical
  route failure remains evidence of variability; no heuristic repair or repeated
  legacy-delivery acceptance is claimed.

| Sensing run | Maximum map age | Maximum publication age | Freshness result |
| --- | --- | --- | --- |
| unloaded-1 | 0.3379 s | 0.3732 s | Pass |
| unloaded-2 | 0.4704 s | **0.5442 s** | **Fail: one publication sample** |
| unloaded-3 | 0.3260 s | 0.3998 s | Pass |
| loaded-1 | 0.4340 s | 0.4752 s | Pass |
| loaded-2 | 0.3376 s | 0.4046 s | Pass |
| loaded-3 | 0.3186 s | 0.3822 s | Pass |

The 2,156 evaluated map/publication pairs include that one violation. All four
LiDAR sectors are present in every run, with zero new rejected captures in the
accepted windows. Windows start five seconds after physical readiness and end at
the checker's last velocity sample preceding RESET publication. Using the first
observed reset packet instead would include a few reset-era callbacks; that
analysis error was corrected and did not remove the publication-age violation.
`analyze_sensing_windows.py` and each `summary.json` retain the calculation.

Two `baseline-comparison/` runs load the saved pre-refactoring mapping modules
through an isolated Python overlay, keeping current physics/transport/settings.
Their maximum publication ages are 0.3613/0.4491 s, with no accepted-window
rejections. They do not reproduce or explain the refactored outlier. At that
outlier, LiDAR integration took 182.35 ms followed by 59.19 ms snapshot and
13.90 ms diagnostics. Cause and regression attribution remain unresolved;
see [refactoring checkpoint](#refactoring-checkpoint--2026-12-10). Strict final sensing
acceptance is not claimed. Earlier sections apply to their historical revisions.

## Static phase visibility — 2026-12-11

Five configurations complete all five independent initialized hover cases:
approach, gripper alignment, loaded lift, loaded drop support and released
withdrawal. Twenty-five runs replay successfully with frame-matched evaluator
bounds, valid per-source identities, joint/physical traces and no post-startup
capture-readiness gaps. These are not performed mission transitions. Evidence:
ignored `ROS1/build/front-sensor-verification/phase-visibility-20261211/`.
The early `approach-combined/` pilot used a package 4 m ahead; final approach cases
use 3 m to leave body/rotor clearance behind it. Do not merge that pilot into a
matched comparison.

Numbers below are maximum sampled endpoints in the package ROI (or support top),
not recognized objects, visible surface area or a ranking. `self` means a held
package endpoint, which never becomes an occupied environmental hit or reveals
space behind it. Endpoint/segment comparisons use the declared 2 cm diagnostic
tolerance; known target bounds never enter mapping as free evidence.

| Configuration | Approach package | Aligned package | Lifted package | Drop support top | Withdrawn package |
| --- | ---: | ---: | ---: | ---: | ---: |
| combined-30 | 379 | 0 | 0 | 0 | 0 |
| manipulation | 0 | 3,623 | 3,616 self | 7,998 | 0 |
| combined-manipulation (four heads) | 379 | 3,500 | 3,614 self | 7,991 | 0 |
| downward-85 | 372 | 5,548 | 5,490 self | 4,298 | 2,105 |
| downward-ranges (three heads) | 372 | 5,548 | 5,490 self | 4,293 | 2,102 |

The 85-degree candidate changes only the manipulation camera's pitch, retaining
its assumed 110-degree vertical lens and sampling/range settings. Independent
floor calibration passes at maximum error 0.000320 m over 527,620 evaluated floor
samples; this pose sees no calibration wall. No hardware capability or stereo
fidelity is established. `downward-ranges` adds the original LiDAR/ToF heads.
The four-head aircraft mass is 4.41 kg, three-head 4.29 kg; the package remains a
separate 1 kg body. Configurations are unranked and no count cap is imposed.

Maximum capture-only required-source ages across each configuration's phase set
are 0.2534 / 0.0813 / 0.3536 / 0.0962 / 0.2707 s in table order. All end ready,
with zero post-startup capture-ready gaps; live processing/transport is excluded.
Region reports retain unknown/occupied/free counts at the existing 0.25 m offline
resolution, without a startup-bay/current-self-volume prior. Unknown own interiors
are included. The diagnostic boxes are not audited stopping/maneuver sweeps and
none of these results establishes moving clearance or sensor-guided pickup/drop.

Later loaded live checks still fail at the unchanged 0.1 m live-map resolution:
`downward-ranges` reaches 0.7410 s (16/19 unready publications); the four-head
configuration never becomes ready, reaching 1.0176 s (13/13 unready, two stale
capture rejections). The latter window therefore starts five seconds after first
acquisition rather than nonexistent first readiness; its summary labels this
explicitly. No RGB/detector/planning workload ran, and no source subset, rate,
resolution or deadline was changed to obtain acceptance.

The optional 2–6 m approach-distance extension was subsequently exercised at
5 m: downward-85 has no package-region returns, while side-oblique has up to
125 sampled external endpoints (171 at 3 m). The oblique view also has package
returns in alignment/lift/withdrawal and support-top returns at drop. Those are
ROI diagnostics, not recognition or complete maneuver coverage. Independent
oblique plane replay passes both before and after correcting calibration parking:
the corrected capture contains 68,508 wall and 371,322 floor samples, with maximum
errors 0.000793/0.006412 m. Camera parking now includes optical-depth far corners,
mount offset and a 5 m extent margin rather than assuming Euclidean maximum range.
Evidence: `mount-sensitivity-20261211/` under the same ignored verification root.

Three further loaded geometric cases add a low post, body-height bar and overhang
two metres ahead. All nine captures/replays (three configurations × three cases)
complete without observed physical faults. Maximum external obstacle ROI endpoints:

| Configuration | Low post | Body-height bar | Overhang |
| --- | ---: | ---: | ---: |
| downward-85 | 239 | 0 | 0 |
| side-oblique | 248 | 0 | 0 |
| combined-30 | 146 (front) | 24 (top) | 62 (top) |

Both downward-looking cameras retain all 26 body-bar and 130 overhang region cells
as unknown at 0.25 m replay resolution. Known target boxes never fill those cells.
The oblique-camera/top-LiDAR combination is a new unranked candidate based on
these measured complementary views; its current checks are recorded in the handoff.
No sensor model fidelity, sampled thin-object alignment robustness or moving
clearance is established by these ideal geometric cases.

Two loaded camera-only passive live runs complete 53 captures each. Downward-85
has 75 evaluated publications, max age 0.321732 s, max sweep 234.47 ms; side-oblique
has 54, max age 0.340132 s, max sweep 260.78 ms. Both have zero unready samples,
rejections or setup faults in their steady windows; after acquisition stops,
83/69 sampled publications respectively are all unready. These are short sampled
passes without RGB/detection/planning and do not close complete workload acceptance.
The new reusable `analyze_study_live.py` reproduces the previous downward-ranges
and four-head failure summaries, including the never-ready window. It matches
source sequences/acquisition stamps to the completed capture session and checks
physical coverage; it does not certify continuous ages between publications.

The oblique-top candidate subsequently completes/replays all five phase cases
and three geometric challenges. Camera package endpoints peak at 174 approach,
912 alignment, 968 held/self, and 687 withdrawn; drop support has 4,468 external
camera endpoints. Low-post returns come from the camera (250); bar/overhang
returns come from top LiDAR (24/62). All eight capture-only required-age maxima
are below 0.269 s. This preserves complementary views without selecting the layout.

Three fresh two-head loaded live runs still fail: publication maxima
0.673901 / 0.727312 / 0.734957 s, with 11/19, 15/18 and 14/18 unready samples.
No input rejections/setup faults occur. All sampled publications after acquisition
shutdown are unready (61/61/60 samples). Last-run unique accepted observations
average about 226.5 ms camera integration and 110.0 ms LiDAR integration; snapshot
mean is 39.4 ms. These status diagnostics support processing cost as a contributor,
without isolating all latency. Complete workload acceptance remains open.

Physical loaded yaw completes 333 captures through eight settled headings;
calibration/capture-age replay passes, maximum capture-only age 0.249226 s.
All sensor-only diagnostic forward/turn sweeps remain blocked. One fresh loaded
forward response completes 98 captures: actual brake speed 0.515274 m/s, peak
excursion 0.264078 m, independently matched by the physical trace. This exceeds
0.25 m and cannot be used as evidence that the existing lead alone is adequate.
The probe's accepted speed band is 0.5 ± 0.025 m/s, not a worst-case bound exactly
at 0.5 m/s; no stopping envelope is accepted. Its calibrated replay maximum
capture-only age is 0.237111 s. Neither response nor yaw grants guarded flight.

A parallel-to-wall floor ray exposed an evaluator error during live replay:
nonfinite candidate plane distances were not excluded before rectangle selection.
The fix requires a finite positive intersection; an independent parallel-ray
regression passes with the 55 affected study tests. Earlier diagnostic infinity
is not a physical sensor range error. Current reruns retain their original source
captures and acquisition times. Startup also logged connector queue warnings;
normal telemetry accumulated during deliberately disconnected physical warm-up.
The fixture now connects after registration, before warm-up, while setup/study
captures still wait for physical settling. Fresh startup/timing verification is
complete: all saved captures are received (155/155/153) and queue warnings
reduce to 27 across three runs, not zero. Publication maxima still fail at
0.721704/0.727101/0.710406 s. No connector package or queue bound changed.
A distinct 4 m horizontal-window cohort (still 0.1 m resolution, 3 m vertical
radius, same rates/deadline) fails at 0.583229/0.591178/0.591121 s, with
10/33, 9/33 and 7/33 unready samples. Every saved capture is received. Default
radius stays 8 m. Window settings are recorded in status; smaller-window
coverage is not inferred from timing. Offline replay now permits explicit
radius/resolution flags, preserving defaults 8 m/0.25 m.

The new visibility metadata write runs inside the fixture's protected coroutine.
An injected directory at its JSON path produces the expected `exit=1 captures=0`;
Play/running/profile flags become false, scene stays clean, FPS/VSync/background
restore to -1/0/false. The expected exception and observed state are retained in
`metadata-io-failure/`. Unity compiles; the full Noetic suite passes 548 tests
without skips, with clean configured type checking. Affected study tests pass
48 after adding explicit capture-age diagnostics.

## Opt-in native traversal — 2026-12-11

The Catkin-built CPython helper preserves the existing DDA free-ray union;
NumPy remains the default. A requested unavailable native backend fails startup.
The module is tagged for the ROS Python ABI and uses no NumPy C API. Normal
`-O2` is selected only for an otherwise unspecified CMake build mode; explicit
Debug/Release settings remain unchanged. No fast-math option is used.

Four new regression tests pass with the helper loaded in Noetic: random/tied/
zero-length boundary equivalence, complete integrated cells/times/window/expiry
agreement, malformed native-buffer/index rejection, and missing-helper opt-in
failure. The full suite passes **563 tests without skips**; shared type checking
is clean. A later analyzer backend-name validation passes all eight affected
live-analysis tests; unaffected full-suite results are reused.

Thirty retained stationary/physical-yaw observations match exact voxel
coordinates, independent free/occupied acquisition times and per-source stamps.
Ninety current/expiry grids match exactly. In this small offline probe, mean
integration is 223.67 ms NumPy / 175.52 ms native. These are integration means,
not hard timing bounds or complete workload acceptance. The earlier unoptimized
probe (223.71/181.78 ms) is retained separately. Source snapshots before the
kernel are in `before-native-traversal/`; profiles are
`native-equivalence-profile.json` and `native-equivalence-profile-unoptimized.json`
under `mount-sensitivity-20261211/`. Three fresh native 8 m live runs still
fail: maximum publication age 0.667711 / 0.653754 / 0.586416 s; unready samples
14 / 34, 8/32 and 6/33. Every saved capture is received (155 per run), with backend
and dimensions recorded. Maximum sweep times are 385.54/369.83/366.53 ms. This
improves processing without closing freshness. The separate native 4 m cohort
passes all three sampled depth/range windows before block recording: maximum ages
0.376059/0.375309/0.377337 s, zero unready in 75/77/78 publications. These bounded
passes do not establish full perception load, recognition or moving clearance,
and need remeasurement on the faster-recorder revision before timing acceptance. No source sampling, rate, resolution, freshness or unknown
blocking rule changed. No native-backed movement is admitted.

## Same-camera RGB inference and block recording — 2026-12-11

The opt-in RGB path uses the same configured camera render/acquisition as depth,
with full native RGB bytes and exact source stamps. `StudyRgbTransport` joins it
to validated depth/metadata, ignoring ROS image transport sequence counters.
The read-only detector graph uses the existing weights on CPU, confidence 0.25,
image size 640 and context scale 2.0. It publishes bounded pixel boxes/health,
without 3D localization, grasp estimation, mission or movement commands.

The first real-detector pilot (run 16) completes 132 physical captures, including
44 saved/received RGB frames. Mapping passes its observed window at 0.465479 s
(0/65 unready). Completed inference ages stay below 0.199855 s, but one of 29
vision messages is unavailable: the preceding processed acquisition is 0.527185 s
old before the next result arrives 16.7 ms later. Vision availability therefore
fails. No detector boxes appear in the partly occluded held-package view;
recognition is unverified. Source shutdown makes both diagnostics unready.

A serializer-only probe identifies 51–62 ms per 800 × 600 depth/RGB save with
individual float writes. Endian-correct block recording reduces that probe to
0.86–4.72 ms. All 15 artificial depth/RGB/metadata file pairs match byte-for-byte;
CreateNew protection remains. These artificial files are removed after saving
hashes/timings in `serializer-equivalence.json`. They are not flight evidence.

One fresh post-change run (17) completes 180 physical captures, including 60 RGB.
Every mapping part and RGB frame is received. Vision stays available in all 38
window publications (maximum age 0.335331 s), but mapping fails at 0.579529 s
with 9/33 unready. The faster recorder increases achieved capture load; component
speedup does not establish coupled workload success. No deadline, configured
source interval, resolution, sensor count or source-activation rule changed.
No combined acceptance is claimed.

The user's stop interrupts the next workload's recorder. Run 18 later reports
successful physical capture (188), but its last recorded status precedes its last
acquisition by 17.745 s. It is **not a complete workload trial**; run 19 never
starts. Current summary tools do not require full end-of-window recording
coverage, so a truncated trace must not be used for acceptance. No new
experiments were started after the stop; only already-completed run 17 was summarized.

Latest verification: **574 Noetic tests pass without skips**, shared production
type checking has zero diagnostics, Unity compiles, and **17 wire/serialization
assertions** pass. Eleven focused RGB/node/inference-analysis tests are included.
The detector rechecks age at publication and clears stale boxes; timer/worker
publication is ordered, setup changes latch unavailable, and pending work is
bounded. Original refactor timing and moving/whole-mission gates remain open.
Evidence is retained under `mount-sensitivity-20261211/`, including
`rgb-mapping-pilot.json`, `rgb-inference-pilot.json`,
`rgb-block-completed-17.json`, raw captures/JSONL and source snapshots.

## Occupied-map throughput — 2026-12-11

A focused component probe attributes about 103 ms of camera integration to ray
traversal and 51 ms to occupied-surface expansion. The latter used a concatenated
array of duplicate uncertainty-box cells plus sorting. The shared mapper now
unions the same inclusive boxes in a temporary bitmap bounded by those boxes'
clipped extents. Cell order remains lexicographic; timestamps, self filtering,
free rays, occupied priority and age limits are unchanged.

All 541 Noetic tests pass without skips and configured type checking is clean.
The existing independent uncertainty-box oracle now also covers dense duplicate
endpoints and exact output ordering. Thirty retained stationary/yaw observations
match the pre-change mapper exactly in cell timestamps, per-source stamps and
bounds, plus 90 evidence snapshots at current/expiry times. Reports and the
pre-change source are under ignored
`ROS1/build/front-sensor-verification/mapping-throughput-20261211/`.
The final component probe measures camera occupied expansion about 26 ms, but
full camera integration still about 185 ms; these are small offline samples.

One fresh loaded combined-head live run completes 273 captures with zero decoder
rejections, but **still fails freshness at 0.6041 s**, with 12/21 publications
unready in the same post-startup window definition used below. Its longest sweep
is 427.5 ms. This is no timing acceptance, no attribution of the older 0.5442 s
outlier, and no moving-readiness result. `combined-loaded-1-summary.json` preserves
the exact window. The earlier failed measurements below remain valid for their
stated revisions.

## Live study transport — 2026-12-11

This is original-PLAN step-2 development, separate from the older refactor's
unresolved 0.5442 s publication sample. New evidence is under ignored
`ROS1/build/front-sensor-verification/live-transport-20261211/`. No deadline,
production movement path, saved scene or intended physics setting was changed.

The native study publisher and passive mapper exchange exact source frames and
integer seconds/nanoseconds. Noetic rewrites Image header sequence numbers;
per-source capture order remains in metadata. The 539-test Noetic suite passed
without skips before final camera range/filter fixes. All 41 affected study tests
pass after those fixes, and configured type checking is clean. The ROS sequence
regression executes actual Noetic message serialization, rather than assuming
that the Unity header survives. Setup changes latch unready, wrong hash/layout/
run/return semantics fail, and delayed processing cannot refresh acquisition age.

Unity compiles. Current flight-core numerical verification passes 419 assertions;
the CLI request timed out after 30 s but its fresh report/log confirm completion.
The model and wire fixtures pass 30 and 11 independent assertions respectively.
Those core/format results remain applicable after fixture-only changes.

| Configuration/run | Captures | Evaluated publications | Unready | Maximum acquisition age at publication |
| --- | ---: | ---: | ---: | ---: |
| combined-30 unloaded, initial joined decoder | 270 | 18 | 10 | **0.6411 s — fail** |
| combined-30 loaded, initial joined decoder | 270 | 16 | 15 | **0.7437 s — fail** |
| combined-30 loaded, final camera range/filter decoder | 270 | 19 | 15 | **0.7872 s — fail** |
| front-30 camera only, loaded, final decoder | 55 | 77 | 0 | 0.3127 s — within limit |
| ranges (LiDAR + near ToF), loaded, final decoder | 260 | 56 | 0 | 0.2967 s — within limit |

Windows start five seconds after the first capture-ready publication and end at
the earliest final acquisition among required heads, excluding intentional sensor
shutdown. Ages are independently recomputed from every source's last integrated
acquisition, including publications with readiness false. The 0.5 s gate is not
hidden by excluding rejected/stale readiness samples. Zero input rejections occur
in these runs; replacement/supersession is allowed by the bounded live slots.
`live-status-summary.json` and `live-filtered-summary.json` retain exact windows.
The final run's longest processing sweep is 511 ms and snapshot/count step 39.3 ms.
These are short stationary runs with recording enabled, without detector,
perception, planning or execution workload; they establish no moving readiness.
`front-live-summary.json` and `ranges-live-summary.json` retain the single-run
component comparisons. Each stays within the current age limit, but neither is
a repeated acceptance result or a whole-job sensing solution. Differing configured
assemblies/mass and normal host variability also prevent treating these as a
controlled attribution of every combined-workload delay.

In `live-loaded-loss/`, near-field transport stops after five capture seconds
while physical acquisition and the other heads continue. All 21 observed
publications after near-field expiry, while front/top sequences still increase,
remain unready. Two preceding ready samples exist, but ordinary timing already
fluctuated; this is not a clean latency acceptance run. All 270 physical captures
complete. Independent replay passes wall/floor calibration, capture-only maximum
required age 0.27961 s with no post-startup readiness gaps, and 697 physical frames;
maximum joint error is 0.000030526 m, reported angular drift zero. This distinction
shows why offline capture age does not establish live publication freshness.
The final combined decoder also passes independent physical/calibration replay:
698 frames, max joint error 0.00094295 m, capture-only max age 0.26541 s and zero
post-startup capture-readiness gaps, despite its failing live publication age.

A small component probe over five captures/head measured camera decode means
53.0 ms before and 4.1 ms after restricting exact self-box tests to their enclosing
region. The same inclusive boxes/endpoints remain. Camera integration still takes
about 193 ms and snapshots about 22 ms in that probe. This local improvement did
not make the live gate pass. The original probe's raw timing file was overwritten;
its stdout means are retained explicitly in `component-timings-before-summary.json`,
with second-probe samples in `component-timings-after.json`.

Retained failures: `live-unloaded/` initially could not join; endpoint logs later
confirmed connection, superseding the initial no-connection explanation.
`live-unloaded-connected/` reused a mapper pinned to another run and correctly
latched setup mismatch. A fresh attempt received 255 of each part but never joined
due to rewritten header sequences. The earlier loaded run had a registration JSON
error/reconnect. Study registration now finishes before connection startup; a
subsequent loss probe has no such startup error, without proving that all connector
races are resolved. Queue-full warnings remain in the Editor log. Intentional Play
shutdown also produces endpoint EOF messages. No strict throughput pass is claimed.

## Sensor mass, geometry and response — 2026-12-11

Implementation is paused at the user's request for compaction. This is a partial
PLAN step-2/geometry checkpoint, not moving-readiness or full-plan acceptance.
Evidence is retained under ignored
`ROS1/build/front-sensor-verification/model-audit-20261211/`.

- Unity compiled. `numerical-final/model-checks.txt` passes **30 independent
  mass/COM/tensor assertions**, including products of inertia, repeated eigenvalues,
  rotated gyroscopic torque and invalid tensor rejection. The three-head reference
  model is 4.29 kg plus a separate 1 kg load; sensor masses remain assumptions.
- `reference/checks.txt` passes **419 existing deterministic assertions**, but
  predates the final quaternion-normalization guard. Rerun affected checks on
  resumption before claiming final changed-core acceptance. No new full rendered
  matrix or ROS/Unity integration run was performed in this continuation.
- The latest focused Noetic run passes **26 study tests** without skips, covering
  source/pose/return semantics, yaw/pitch sweeps, unknown/occupied blocking,
  startup-prior identity, JSON serialization and independent peak-braking checks.
  Configured type checking passed before final geometry/report edits; its final
  rerun and the continuation's focused code review remain pending. The earlier
  full 514-test result applies to its earlier checkpoint.

`yaw-continuous-loaded/` completes eight physical yaw headings with every declared
sensor active during turning/braking: 569 captures and 1,390 physical frame
observations, passing wall/floor calibration, no reported contact/fault, maximum
joint error 0.000215 m, maximum capture-only required-source age 0.24536 s and
zero post-startup unready samples. No angular-joint field was recorded in that
earlier yaw run. An earlier snapshot-only yaw run retains its multi-second gaps.

Corrected oriented component screening reports sensor-only unknown blockers at
all eight headings. With the independently surveyed bounded startup sphere,
all eight 45-degree yaw screens and five of eight 0.25 m forward screens pass;
forward screens at headings 225/270/315 retain unknown blockers. The prior does
not grow or override occupied evidence. Oriented projection checks remove empty
world-AABB corners, and continuous containment resolves only swept solids inside
the surveyed sphere; it never labels outside voxels free. This is geometric
screening with an assumed 0.25 m margin, not dynamic admission.

`forward-response-summary.json` independently checks peak root excursion, speed,
timing and settled state against each physical trace. Requested speed is 0.5 m/s:

| State / three fresh runs | Measured brake speed | Peak excursion | Time to settled stop (simulation) |
| --- | --- | --- | --- |
| Loaded Forward | 0.47642–0.47767 m/s | 0.22983–0.23012 m | 2.76867–2.78158 s |
| Unloaded Forward | about 0.48740 m/s | about 0.238736 m | 2.70803–2.71957 s |

All six have passing calibration and physical trace comparisons, no reported
contact/fault, expected attachment and zero post-startup capture-age failures.
Maximum required capture-only age is 0.25994 s. Loaded joint error is at most
0.000667 m; the angular check records 0 degrees with a 0.5 degree failure bound.
The measured speeds are below the ceiling, and these repetitions do not establish
a worst-case stopping envelope at exactly 0.5 m/s or under untested conditions.
An exploratory loaded Right probe at 0.50643 m/s peaks at 0.255743 m and settles
in 2.76144 simulation seconds; it is not part of the forward repetition set.

The original unloaded Forward attempt was refused before movement because its
2.5 m survey capsule intersected the calibration wall. The final fixture surveys
2 m, aborts acceleration beyond 1.5 m, and retains its assembly radius plus 0.5 m
reserve. Loaded repetitions used the earlier 2.5 m extent; unloaded retries used
2 m. Scene/sensor configuration and velocity control were unchanged, but this
setup difference prevents presenting these as a matched final sensor comparison.
The failed attempt and earlier reports remain retained.

Earlier reference braking measurements recorded **final displacement after
settling**, rather than maximum excursion during braking. They must not be used
as conservative peak stopping-clearance bounds. The new observer and analyzer
explicitly check the peak, including cases that overshoot and return.

At this mass/response checkpoint the live publisher/receiver was still proposed;
the [later transport checkpoint](#live-study-transport--2026-12-11) supersedes that
status. Sensor-guided package handling and autonomous moving comparison remain
unimplemented. Capture-only timing excludes file serialization, live transport,
planning and execution; it does not close the original 0.5442 s pipeline failure.
Saved scenes, the reference settings asset and Unity project settings have no
task changes. Compaction preparation adds documentation/cleanup only, with no
new flight tests or threshold changes.
The final review caught shutdown-only serialization rewrites in
`DynamicsManager.asset` and `TimeManager.asset`; both were restored to their known
clean pre-task representation and their diffs checked empty.

## Configurable study capture — 2026-12-10

The first [sensor-study](sensor-study.md) capture/replay increment is implemented,
with PLAN step 2 still partial. Evidence is under ignored
`ROS1/build/front-sensor-verification/configurable-capture-20261210/`.
No production source-age limit, movement authority, launch or saved scene changed.

- Noetic `/usr/bin/python3`, NumPy 1.17.4: full suite **514 tests, no skips**.
  The subsequent review fixed duplicate physical observations within one game
  frame and replay filename collisions between source IDs such as `front` and
  `front-left`. All **15 affected tests** pass after those fixes, including the
  added filename regression. The remaining 500 suite results remain applicable;
  the full suite was not repeated just to increase its reported count.
- Configured Pyright: zero errors/warnings. All four added Python files parse
  using Python 3.8 grammar. All eight example configurations validate.
- Unity 6000.6.0f1 compiled without new compiler errors. Final `*-reviewed`
  runs use rendered optical depth and actual physical range raycasts, with the
  aircraft stabilized by forces rather than a direct-position executor.
- The reviewed manual Play cancellation during warm-up records `exit=1 captures=0` and
  restores running/profile flags to false, frame cap -1, VSync 0 and background
  false, with Play stopped. Successful repetitions use the same cleanup path.
  The first cancellation exposed a destroyed-render-texture exception because
  disposal happened after scene teardown. The fixture now disposes capture
  resources on `ExitingPlayMode`; the repeated cancellation emits no new error,
  with current Console/compiler error counts zero. Earlier failed-attempt logs
  remain retained. Successful capture records remain applicable: their normal
  completion already disposes resources before stopping Play.

| Reviewed run | Captures | Physical frames | Maximum required capture age* | Maximum joint error |
| --- | --- | --- | --- | --- |
| Combined, unloaded | 93 | 236 | 0.2746 s | Not loaded |
| Combined, loaded | 88 | 230 | 0.2593 s | 0.000519 m |
| Package-facing camera, loaded | 18 | 226 | 0.0809 s | 0.000451 m |

All final runs finish physically without a reported contact/fault, retain their
expected attachment state, and have traces covering the acquisition windows.
All required sources are ready at the end; zero evaluated capture samples after
initial source startup fail the 0.5 s age check. Camera wall/floor range errors
are below 0.000457 m for the front view and 0.009047 m for the package-facing floor
view, within the declared 0.01 m calibration tolerance. Ideal range-head errors
are below 0.000006 m. Near-field ToF has wall samples but no floor samples: it
does not establish floor coverage. The loaded package-facing replay suppresses
113,850 self endpoints while preserving their terminating shadows; no clear-range
camera rays are granted.

*Age here is evaluated at capture completion, using the oldest required source's
original acquisition time. File serialization, live ROS transport, planning and
execution are excluded. Five-second recordings establish functional capture,
not a sustained latency bound. **The earlier full-pipeline 0.5442 s violation
remains open.** The separate ROS/Unity pipeline was not rerun for this increment.

Retained setup history includes the sandbox display/license launch failure and
an initial loaded pickup failure before any samples. The retry uses the established
fixture's transform/Rigidbody placement before attachment. Initial calibration
also exposed the original bench's collision-only floor; the study adds a matching
rendered surface without another collider. The plane evaluator excludes the known
placement support, which correctly interrupts some floor rays. An intermediate
analysis started before recording finished; final replay now rejects missing or
failed completion records, count mismatches and incomplete physical traces.
Do not substitute those early reports for final reviewed evidence.

These are ideal geometric stationary checks, not a technology comparison,
autonomous pickup/drop-off, audited maneuver envelope or moving-readiness result.
Added housing dynamics, physical attitude/phase coverage and full live workload
remain unverified. No startup prior or movement admission was added.

## Reference flight physics

2026-12-09, `experiment/front-side-sensors`, Unity 6000.6.0f1. The opt-in
[reference physics bench](physics-flight.md) is implemented. These checks use
assumed aircraft parameters (4 kg aircraft, 1 kg load); they do not calibrate a
physical drone or establish autonomous obstacle avoidance.

`PhysicsFlightVerification.Run` passed **347 assertions**, including independent
motor/allocation/rate vectors, gravity/torque signs, off-axis integration behavior,
saved-model mounts, invalid settings, hover, a 5 m step at a 0.5 m/s position limit,
90° yaw, body/rotor/load/rotational/thin-wall conflicts, structural grasp rejection,
moving release, command expiry and reset/STOP identities. Loaded and unloaded
cases each ran three repetitions at 0.005 and 0.0025 s. Tracking error after the
step was about 0.010–0.012 m; changing timestep changed it by less than 0.002 m.
The hover/step/yaw and peak-motion checks kept their original acceptance limits.
A failed convergence run exposed `ToAngleAxis` float precision near zero attitude
error; an atan2-based rotation vector removed that numerical deadband.

Maximum observed braking results across those 36 stops:

| Speed setting | Maximum distance | Maximum time including 0.5 s measured settling |
| --- | --- | --- |
| 0.5 m/s | 0.119 m | 2.78 simulated seconds |
| 1.0 m/s | 0.475 m | 3.33 simulated seconds |
| 2.0 m/s | 1.927 m | 4.63 simulated seconds |

Achieved speeds were slightly below their settings because the reference model
includes drag and finite acceleration time. These are clear-bench, static-model
measurements, not guaranteed stopping distances. For later planner investigation,
0.40/0.75/2.25 m respectively are **candidate** bench allowances (rounded observed
maxima plus at least 0.25 m), before command/sensor delay and full attitude/load
clearance. They are not implemented as navigation authorization and need further
coverage, disturbed-flight and latency testing.

`PhysicsFlightPlayChecks.Begin` checks real profile startup, normal gripper
pickup/drop, moving release, wall-clock expiry/braking and reset at target
30/60 Hz with networking disabled. Headless updates are not rendered sensing.
The final run passed at approximately 30.01/60.00 updates per second;
1 m/s stopping distances were 0.473–0.475 m and stops took 3.30–3.34 wall seconds.
Reset while still carrying and braking also passed, with zero residual velocity,
no joint/owner and invalidated command identity. The failing reset run had left
about 0.28 m/s residual motion; synchronous joint retirement before either body
teleports fixed it. The shared legacy reset path was checked again afterward.

A subsequent visible replay in the normal Vulkan Editor also passed
`PhysicsFlightPlayChecks`, showing movement, braking, loaded carry/release and
reset. Its evidence is in `ROS1/build/physics-verification/visible-demo/`
(`replay.log`, `play-checks.txt`, `carrying.png`). The temporary replay helper was
removed. This confirms the visible sequence ran; it does not close the matched
rendered-convergence or fixed-sensor/perception workload gates below.

The existing `TwoWarehouseCourseVerification.BeginFlight` fixture passed its
physical legacy pickup/carry/drop, collision-free prescribed route, delivered
package containment, restart and reset checks. This reuses the unchanged legacy
execution path and does not prove a ROS-guided mission.

The host's **13 protocol tests passed** (Python 3.14); the pure protocol module's
Pyright check passed. Affected Python files parsed with Python 3.8 syntax, and
`physics_demo.launch` parsed as XML. The required
`bash ROS1/scripts/run_typecheck.sh` could not enter Noetic: `newuidmap: Could not
set caps`. `/usr/bin/python3` NumPy availability inside Noetic could therefore
not be established. On the host, the full configured Pyright analysis reports
53 missing dependency imports (ROS messages/rospy and other Noetic packages),
with no other diagnostics. This is not a passing full project type check.
Host discovery of the affected controller/settings suites skipped all 57/6
ROS-dependent tests; those tests remain unverified, not passing.

Evidence is retained under ignored
`ROS1/build/physics-verification/implementation/`: `unity-acceptance-2.log`,
`checks.txt`, `measurements.json`, `latest-flight.csv`, `geometry.txt`,
`play-reset-fix.log`, `play-checks.txt`, and `legacy-acceptance.log`.
Earlier failed/tuning logs are retained in that directory rather than presented
as acceptance results. The task's focused self-review corrected partial
initialization handling, the continuous-flight stop-timeout condition,
malformed-request braking and atomic loaded reset; affected checks were rerun.
The 347 numerical/protocol assertions precede the final joint-reset change;
unchanged model results were reused, and the affected reset/package behavior was
rerun through PlayerLoop and legacy delivery fixtures. Automatic Editor physics/time
settings serialization upgrades were removed, retaining the legacy saved settings.

### Plan execution checkpoint — 2026-12-10

**Current status: implementation paused again for documentation/compaction; the
isolated real ROS bench passes three fresh unloaded and three loaded runs.** Overall physics
readiness still fails strict sensing freshness; a legacy heuristic smoke also
failed and its repair is deferred by the user. Current rendered checks pass.
Sensor-layout experiments have not started.

Noetic access recovered after the user ran `podman unshare id` in a normal host
terminal (`NoNewPrivs=0`). Agent commands retain `NoNewPrivs=1` but now enter the
container and import `rospy`/NumPy 1.17.4. Initial namespace creation had failed
because the inherited flag prevented `newuidmap` gaining its installed SETUID
file capability; helper capabilities and subordinate ranges were present.
Namespace reuse explains the observed recovery but was not syscall-traced.
No host security policy changed, and logout/reboot recovery is untested.
See the [kernel flag semantics](https://www.kernel.org/doc/html/latest/userspace-api/no_new_privs.html).

Python/launch checks actually executed:

- The 13 `physics_demo.py` parameter-type diagnostics were fixed with typed finite
  numeric/vector parsing and complete pre-publication `FlightRequest` validation.
  The unchanged configured type check reported **0 errors, 0 warnings**.
- The full Noetic suite passed **481 tests without skips**, including six new
  node-parameter tests. It preceded the additional launch-graph test; afterward
  all **7 launch tests** passed. These counts overlap and must not be summed as
  unique tests from one run.
- Catkin rebuilt successfully. The initial host-only skipped results and an
  attempt that accidentally replaced ROS's `PYTHONPATH` are not passing ROS evidence.

The preceding yaw-braking controller passed **411 deterministic assertions** in
`ROS1/build/physics-verification/yaw-stop-2026-12-10/full-regression/`.
That includes 12 interrupted-yaw cases (0.7/2.7/2.8 seconds, both payload states,
both timesteps) as well as the previous model, geometry, tracking, braking,
release, collision-positive and protocol checks. `authority-repair/` records the
focused interruption pass. `baseline/` reproduced the original saturation fault;
`repair/` records the insufficient rate-damping-only attempt. The normal-yaw
assertion in that earlier fixture checked angle only. Its 411 passes did not close
the angular-settling gap; the strengthened checks and repair below supersede it.

Real ROS/Unity attempts, each with an independent Unity physical trace:

| Evidence under `ROS1/build/physics-verification/` | Observed result |
| --- | --- |
| `ros-live-2026-12-10-a/` | Cold startup: `stop_timeout` at 0.3533 simulated seconds, stationary and contact-free; feedback became stale |
| `ros-live-2026-12-10-b/` | Warmed hover and 5 m step passed; angle-only yaw arrival was followed by HOLD and sustained motor saturation |
| `ros-live-2026-12-10-c/` | Previous controller passed hover/position checks; settled yaw timed out at five wall seconds, approximately 0.23° heading error but 5.98°/s angular speed |

The observer now prepares rendering in a command-free, network-disabled legacy
session (at least 10 wall seconds and 120 frames, bounded by 60 seconds), then
starts a fresh measured physics session. This does not prove cold-start readiness.
The resumed execution fixed the moving yaw reference, local-expiry restart
handshake and checker failure shutdown. It also fixed observer static state reuse
when domain reload is disabled and synchronized package setup before detection.
Evidence under `ROS1/build/physics-verification/resume-2026-12-10/`:

- `baseline/`: the strengthened normal-yaw assertion reproduces the original
  defect (6.19 degrees/s at five seconds, no final settled interval).
- `repair/`: **411 deterministic assertions passed**, including final angular
  settling in all twelve normal yaw trials (loads/timesteps/repetitions), twelve
  interrupted-turn cases and existing model/contact/release/reset checks. Normal
  yaw remains settled for about the final 1.65 seconds of its five-second window.
  The CLI response timed out at 55 seconds, but the fixture continued and wrote
  its complete passing report; Editor logs confirmed completion.
- `live-unloaded-{3,4,5}/` and `live-loaded-{2,3,4}/`: **six full real bench passes**,
  three per load state. All passed hover, position, settled yaw, intent loss,
  command expiry, recovery and moving reset. All independent physical observers
  passed: no fault/contact, load retained until reset and physically stopped at
  completion. Maximum loaded joint error was 0.0000342 m (limit 0.01 m).
  The review corrected the reader's position/yaw dwell clocks to simulation time
  while retaining wall deadlines. Independent traces from these six runs satisfy
  that requirement on replay (`simulation-dwell-replay.json`): position within
  12.14–12.23 wall seconds and yaw within 3.90–3.95 seconds.
- `live-unloaded-1/`: yaw and both losses passed, then stale restart identity
  prevented further travel; the original failed result and controlled HOLD cleanup
  are retained. `live-unloaded-2/` records the observer warm-up state-reuse failure;
  `live-loaded-1/` records pre-readiness pickup setup failure. None counts as a pass.
- `rendered/`: the first current comparison failed at 12.23 measured FPS versus
  target 30, despite physical travel/stop passing. The background-enabled attempt
  `rendered-background/` completed 36 trials but failed convergence because one
  unloaded 1 m/s trial recorded zero stop distance/time. It overlapped the unit
  suite and lacked an achieved-speed assertion. The fixture now records actual
  speed, requires 95%–105% of requested directional speed before braking, and is
  checked in `rendered-isolated/` with tests/ROS/detector stopped. That isolated
  attempt failed achieved speed in a loaded trial. Its exact intermittent cause
  was not conclusively captured; do not attribute it solely to concurrent tests.
- `rendered-command-gaps/`: **36 current rendered trials passed**, including
  achieved speed, continuous authorization, real render/update rates and all
  paired stop/error comparisons. FPS ranged 28.52–30.06 and 56.67–60.04 against
  30/60 targets (10% tolerance). Maximum command gap was 0.1011 s; maximum stop
  distance/time were 1.9267 m / 4.6393 s. Background/FPS/VSync were restored.
- `sensing-loaded-1/`: physical flight passed, but the observer failed because
  camera self geometry omitted the separate jointed load. Both camera metadata
  and LiDAR classification now include the currently held assembly, without
  extending measured rays behind it. `sensor-ownership-regression/` passes
  **414 deterministic assertions**, including self/unowned return checks.
- `sensing-unloaded-1/` and repaired `sensing-loaded-2/`: full physical bench and
  independent observer passed with passive mapping/perception and normal detector
  active. Captured roll/pitch span about ±5.5°, yaw about 90°. This is not complete
  attitude/coverage validation. Strict freshness remains failed:

  | Ready interval after first 5 s, before reset | Map age p95/max | Observation age at publication p95/max |
  | --- | --- | --- |
  | Unloaded | 0.3800 / 0.5473 s | 0.4261 / 0.5851 s |
  | Loaded, ownership repaired | 0.4091 / 0.5049 s | 0.4605 / 0.5477 s |

  At worst samples, transport receipt age was about 20–24 ms versus 224–336 ms
  worker wait; batches took 296–303 ms. See [DEBUG](DEBUG.md) for the next focused
  investigation. Acquisition timestamps and the 0.5 s limit were not changed.
  `checkpoint-summary.json` records counts/windows; reset-identity mismatches were
  rejected rather than treated as fresh evidence.
- `legacy-heuristic-1/`: real detector/ROS/Unity mission observed pickup and loaded
  travel, then collided with `Bldg_SteelFrame_S_001` at ROS (35.025, 106.220, 3.0),
  physical elapsed 88.905 s. The force controller was inactive. The final observer
  reports `passed:false`; physical traces and this run's ROS logs are archived.
  The user chose to finish physics/sensing checks first and defer legacy repair.
  This is a failed compatibility smoke, not a passing delivery.

The final **490-test Noetic suite passed without skips** in 26.843 s with ROS
stopped; the configured type check reports zero diagnostics. It includes six
checker shutdown/readiness/clock tests, fourteen protocol tests and eight launch
checks. Earlier 481/487-test snapshots remain historical. A prior launcher port
conflict was resolved by stopping the live bench before the full rerun.
The final focused self-review fixed readiness cancellation and simulation dwell
clocks; affected tests passed. Unity compilation succeeded; the current Console
had zero errors. Its retained buffer contained five understood failed fixture
assertions from the preserved attempts. All task ROS/detector processes and the
Editor were stopped; no scenes were saved/discarded. Inspected automatic physics/
time settings serialization upgrades were restored to the pre-run contents.
CLI 1.3.0 and official Pipeline 1.0.1 connected to this checkout's Editor with
successful compilation and confirmed PlayerLoop progress. Package diffs add only
the bridge and its dependencies; existing HDRP resolution is unchanged.

Earlier rendered measurements are retained as **historical results before the
current yaw-controller changes**, not current-controller acceptance. The
`execution-2026-12-10/rendered-speeds/` run passed 36 loaded/unloaded trials at
30/60 FPS, three repetitions per speed/load/rate combination. Rendering reached
29.99–30.05 and 59.93–60.01 FPS, real-time factor 0.9998–1.0018. All paired
stopping/error comparisons met 5% or 0.01 m. Maximum values were:

| Commanded speed | Stop distance | Stop time (wall) | Paired 30/60 FPS distance difference | Settled position error |
| --- | --- | --- | --- | --- |
| 0.5 m/s | 0.1182 m | 2.8004 s | 0.00057 m | 0.0025 m |
| 1.0 m/s | 0.4748 m | 3.3357 s | 0.00046 m | 0.0040 m |
| 2.0 m/s | 1.9265 m | 4.6340 s | 0.00020 m | 0.0095 m |

The same directory preserves frame measurements, summary, source manifest and
logs; `rendered-editor/` and `rendered-final/` retain two earlier 12-trial 1 m/s
runs. A Vulkan batch attempt completed no camera frames and correctly failed;
the rendered entry point now rejects batch mode. Authorized Editor access worked
after a sandboxed licensing failure. The current matrix above supersedes those
controller-specific measurements. These clear-bench, perfect-pose measurements are
not navigation stopping guarantees or sensor-workload results.

The [current investigation](DEBUG.md) and [active plan](PLAN.md) track continuing
execution. Remaining gates are strict sensing freshness and attitude-aware
geometry/admission for moving comparisons; legacy navigation repair is deferred. Historical
moving-camera or kinematic trials do not close these gates. No sensor type/count/
mount is selected as sufficient for the complete warehouse job.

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

Initial execution of the revised [historical front-sensor study](plans/front-sensor-direct-executor-study.md) added an offline front-camera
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
execution checkpoint in [historical front-sensor study](plans/front-sensor-direct-executor-study.md); this experiment is incomplete.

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

### Freshness optimization checkpoint — 2026-12-10

Resumed mapping work replaces duplicate free-voxel sorting with a bounded mask;
DDA rays, acquisition ages and unknown/occupied semantics are unchanged. The
18 local-map, 15 fixed-sensor and 25 live-mapping Noetic tests pass; configured
type checking reports zero diagnostics. AST parsing and diff whitespace checks pass.
Twelve synthetic 30,000-ray integrations per version measured median 178.34 ms
before / 160.83 ms after, with 9,390 cells each. This is a cost probe.

One fresh unloaded and one loaded real sensing bench and independent physical
observer pass in `ROS1/build/physics-verification/freshness-2026-12-10/`. After
five ready seconds and before reset, map age p95/max is 0.3625/0.5418 s unloaded
and 0.4122/0.4932 s loaded; publication age is 0.4112/0.6189 s and
0.4581/0.5333 s respectively. Publication still fails the unchanged 0.5 s gate.
Recorded unloaded camera capture timestamps have a 0.6043 s gap; capture stalls
versus missing transport messages remain unresolved. Counts/windows and source identity
are retained in `summary.json` and `source-identity.json`; these single runs do
not establish repeatability or improved live tail latency. Unity Console had
zero errors during both runs; the fixture exited before the final unloaded
Console read, which returned `EDITOR_NOT_RUNNING`. No C# code changed.

The subsequent live-inbox scheduling change passes 17 fixed-sensor tests
(including replacement during integration and bounded continuous arrivals),
25 live-mapping tests and configured type checking. One fresh unloaded run in
`ROS1/build/physics-verification/freshness-worker-2026-12-10/unloaded/` passes
ROS and independent physical checks. In its five-ready-seconds-to-reset window,
281 map/publication samples have maxima 0.3163/0.4042 s and p95
0.2513/0.3056 s; none exceeds 0.5 s. All four LiDAR sectors are recorded, with no
rejections. This single run does not close loaded or repeatability acceptance.
The loaded directory retains a readiness timeout caused by delayed Editor setup;
the fixture rejected reuse of that directory. Later Noetic namespace access
failed at `newuidmap: Could not set caps`, blocking the fresh loaded retry.

### Final reference sensing freshness acceptance — 2026-12-10

The final worker keeps captures replaceable, alternates ready sources, retains
LiDAR timestamp order and yields between integrations after 100 ms or five
captures. Equivalent voxel traversal/self-return classification removes repeated
sorting and array copies. Acquisition timestamps, sampling, 0.5 s freshness,
0.35 s plan age, 0.25 m lead and unknown blocking remain unchanged.

Three fresh unloaded and three loaded ROS/Unity sensing benches pass with
independent physical observers under the normal detector workload. The declared
interval remains after five ready seconds and before intentional reset. Final
source identity, physical/timing traces and summaries are under ignored
`ROS1/build/physics-verification/freshness-throughput-2026-12-10/`.

| Run | Map maximum age (s) | Publication maximum age (s) | Pairs |
| --- | --- | --- | --- |
| unloaded-1 | 0.3209 | 0.3839 | 362 |
| unloaded-2 | 0.3576 | 0.3986 | 361 |
| unloaded-3 | 0.3760 | 0.4206 | 370 |
| loaded-1 | 0.3485 | 0.3946 | 368 |
| loaded-2 | 0.3313 | 0.3730 | 361 |
| loaded-3 | 0.3642 | 0.4083 | 359 |

None of the 2,181 pairs exceeds 0.5 s. All four LiDAR sectors are recorded in
every run, with zero new rejected captures in the intervals. All loaded geometry
audits pass; maximum joint error is 0.00003058 m. Hover, position, yaw, intent
loss, command expiry and moving reset pass. The Console reads during final runs
have zero errors; fixtures then exit normally. No C# or serialized Unity change
was made for this repair.

Final Noetic discovery passes **495 tests without skips** in 26.910 s; configured
type checking has zero diagnostics. Focused same-agent review, AST parsing and
`git diff --check` pass. New regressions cover waiting-slot replacement, fair
camera service, publication budget, bounded arrivals and multiple self boxes;
existing tests compare ray traversal with the scalar geometric reference.

Earlier voxel-mask, live-inbox, budget-only and fairness-only failures remain in
`freshness-2026-12-10/`, `freshness-worker-2026-12-10/`,
`freshness-budget-2026-12-10/` and `freshness-fair-2026-12-10/` respectively.
They do not count as final-revision acceptance. The CLI keyring readiness timeout
is retained separately from flight results. Host-terminal `podman unshare id`
restored namespace access; final fixtures used the documented direct Editor launch.

These six warm-bench repetitions establish initial repeatability for this
reference workload, not a universal latency bound or cold-start readiness.
Historical camera-message gaps are not fully explained. Attitude-aware swept
clearance, guarded autonomous motion, configurable sensor comparisons and the
complete warehouse job remain unverified. The legacy heuristic repair is deferred.

## Three-sensor warehouse baseline — 2026-12-11

Implementation working tree based on `b73021d`; exact head settings are in
`config/sensor_study/warehouse-three.json` under ROS1/package. Scene assets unchanged.
Evidence: ignored `ROS1/build/front-sensor-verification/warehouse-three-initial/manifest.json`,
`warehouse-three-start-01/{capture-result.txt,model-audit.json,replay.json}` and
`warehouse-three-live-01/{capture-result.txt,mapping-report.json,detection-report.json}`;
observer JSONL is in adjacent `warehouse-three-live-01-observer/`.

- Saved-start capture: 69 acquisitions (18 front, 17 package-view, 34 top),
  contact-free physical trace; aircraft 4.39 kg, package 1 kg, unloaded.
  Capture-only required-source age maximum 0.287901 s. Plane calibration not
  established: historical bench calibration ROIs have zero matching samples here.
- Offline final-pose screens (0.25 m voxels, 4 m radius): forward 0.25 m has
  900 unknown/0 occupied cells; yaw 45 degrees has 1,096 unknown/0 occupied.
  Unknown outside current envelope: 580 and 776 respectively. Both blocked;
  no scene oracle/startup bay was supplied. This is diagnostic, not stop clearance.
- Live capture: 205 acquisitions; 0.1 m voxels, 4 m radius, 3 m vertical radius,
  native traversal and real CPU detector. Mapping: 147 evaluation samples,
  zero unready, maximum publication age 0.445483 s. Inference: 34 samples,
  zero unready, maximum age 0.204782 s, zero processed frames with boxes.
  Full observer windows covered; both sampled timing checks pass this run.
  Shutdown source expiry was observed unready on both paths.
- Focused analyzer suite: 21 tests pass in Noetic, including new healthy-prefix
  truncation regressions for mapping and inference; ROS NumPy 1.17.4 verified.
  Type check: zero errors/warnings/information. Unity compilation and stationary
  Play capture succeed; final Console has zero errors. A diagnostic query after
  the first capture ended caused a transient null-reference evaluation error;
  it was not a flight/runtime failure. Endpoint logs disconnect at Play shutdown.

No package recognition, 3D localization, phase-specific/loaded capability,
physical stopping/band validation, planner workload or autonomous delivery is
established. The detector's empty boxes alone do not identify their cause.
Warehouse movement reception remains disabled pending validated admission.

## Warehouse package recognition — 2026-12-11

[DEBUG](DEBUG.md) records the confirmed saved-start camera-direction mismatch.
Original target center projects outside 800x600; package-camera yaw 0 (pitch 60,
mount unchanged) brings it into view. Real unchanged HTTP inference yields no boxes
in 53 original frames and target boxes in all 18 candidate frames, confidence
at least 0.980984; each has evaluator target-box IoU above 0.5. Candidate Unity
capture completes 71 acquisitions. Production config validation and 14 Noetic
capture tests pass. No scene, detector/model or production code changes; no new
live timing, loaded/phase, localization or flight acceptance. Detector stopped,
Play/profiles/frame settings restored and scene clean. See ignored
`ROS1/build/front-sensor-verification/package-recognition-debug/http-comparison.json`
and `warehouse-three-package-yaw0-01/` for exact captures and comparison evidence.

### Applied recognition fix

Active `warehouse-three.json` now contains the yaw-0 configuration with distinct
ID `warehouse-three-package-yaw0`; original exact bytes are frozen in
`warehouse-three-original.json`. Fresh active-file capture `warehouse-three-fixed-01`
completes 70 acquisitions. HTTP replay: target recognized in 18/18 RGB frames,
minimum confidence 0.981068, all projected target-box IoUs above 0.5. Evidence:
`package-recognition-debug/fixed-http.json` under the existing ignored run root.
The 14 sensor-capture tests pass again. No production Python/C# changes or new
whole-pipeline timing claim. Scene clean, Play/profiles/settings restored, detector
stopped. Remaining phase/depth/clearance/mission limitations are unchanged.

## Startup clearance diagnosis — 2026-12-11

[DEBUG](DEBUG.md) diagnoses both rejected saved-start screens using unchanged
complete captures. Corrected camera replay still blocks: 0.25 m voxels yield
1,040/1,221 unknown cells for forward/yaw. Replay inadvertently uses
`clear_range_evidence=false` while live study uses true. Enabling the live policy
in a disposable same-input diagnostic reduces counts to 929/1,075, but 585/731
unknown cells remain outside the current envelope; occupied required cells are zero.
At 0.1 m/live policy both screens also remain blocked. End-of-replay source ages
are all below 0.156 s, so staleness is not the cause at that instant.
A required external point ROS (34.875,49.875,2.625) lies outside all nominal angular
views in all 70 corrected acquisitions. Self-AABB intersection suggests additional
self shadows but is a conservative proxy; remaining sampling/occlusion causes are
not fully isolated. No current-body exemption or surveyed startup prior was applied.
All 34 existing study geometry, local depth map and capture-analysis tests pass.
Evidence: ignored `ROS1/build/front-sensor-verification/clearance-debug/`. Diagnosis
only: no production/config repair, live run, physical stopping or mission acceptance.

## Clearance replay repair and measured export — 2026-12-11

Replay explicitly enables the live study clear-range policy and reports map
settings/configuration hash. A regression verifies that a clear LiDAR ray frees
its sampled corridor without filling an unsampled neighboring corridor. Export
regression retains unknown evidence and all four diagnostic queries.

Fresh corrected-capture replay at 0.25 m resolution/4 m radius produces:

| Query | Free | Unknown | Occupied |
| --- | --- | --- | --- |
| Body forward 0.25 m | 452 | 929 | 0 |
| +45 degree Unity yaw | 583 | 1,075 | 0 |
| Pickup direction +ROS Y 0.25 m | 421 | 972 | 0 |
| Startup descent 0.1 m | 393 | 877 | 0 |

All remain blocked. Evidence under ignored
`ROS1/build/front-sensor-verification/clearance-plan-execution/` includes replay.json,
required-cells.json and required-cells.html. The viewer is measured-data slice
inspection, not the earlier conceptual illustration. JavaScript syntax checked;
browser layout/interaction has not been inspected. All 36 affected Noetic tests
pass (sweep/map/replay/export). Type check has zero diagnostics; no production
module was changed. No new Unity capture or live-map snapshot comparison ran.

Analytic solution proposals are in solution-proposals.json. Wider vertical FOV,
mount changes and a targeted additional near-body head require actual Unity
acquisitions before selection; no sensor candidate or motion is accepted here.

## In-view unknown-region ray diagnosis — 2026-12-11

All 70 corrected-start acquisitions were traced using exact sampled directions and
map voxel traversal. In-view external-unknown cells: forward 317, yaw 455. Exclusive
causes respectively: self-return directions only 123/152; invalid LiDAR only 157/257;
invalid camera only 9/13; self+invalid LiDAR 24/28; self+invalid camera 4/5. No in-view
case is explained solely by absent sampled directions. No unshortened valid measured
ray traverses these external-unknown cells; surface reserve or downstream integration
is not demonstrated as the cause there. Counterfactual extensions are diagnostics,
never free evidence. Source/frustum/cell-center limitations remain explicit.

Three stationary Unity probes repeatedly find 660/2,048 top LiDAR directions hitting
StudyHousing before 0.3 m; valid hits include Drone 262, rotor swept regions 100 and
Radio antenna 2. Readout diagnostics identify rendered no-hit and near/far camera
rejection. A collider/render discrepancy remains: 328 front and 179 package-camera
no-hit pixels have physics hits; exact mesh/material/alignment causes are unresolved.
These are new nearby-pose diagnostics, not precise historical pixel identities or
motion trials. Active settings/code unchanged. Complete captures and raw audits are
under ignored `ROS1/build/front-sensor-verification/ray-diagnosis/`; DEBUG.md records
causal limits. No new sensor solution or flight acceptance.


Fourth stationary mesh audit resolves the apparent no-depth/collider-hit discrepancy
for its sampled pixels: all 327 front and 179 package-view collider-hit rays miss
actual child meshes. These are collider bounding-volume hits through empty mesh
space; no depth shader defect is established. Counts differ slightly from the
third probe's separate hover pose. Evidence: unity-nohit-mesh-audit.txt under the
ray-diagnosis root. The original NaNs remain lossy upstream evidence; recreated
raw probes establish mechanisms, not exact historical raw-pixel recovery.

## LiDAR model interpretation correction — 2026-12-11

Following the housing visualization, the user supplied a MID-360 product image
showing an optical dome above its casing. The generic rear-box/single-aperture
arrangement should not be interpreted as that intended 360-degree sensing layout.
The 660/2,048 near housing hits remain valid measurements of the existing simulated
model; no corrected model, manufacturer-specific capability or hardware result
has been verified. Image appearance does not establish vertical FOV, minimum range,
beam pattern, mass or exact origins. See [model limitation](sensor-study.md#lidar-housing-model-limitation).
This documentation/handoff update ran no runtime checks and changed no sensors.

## LiDAR housing correction checkpoint — 2026-12-12

Work stopped at the user's explicit request. Uncommitted candidate
`warehouse-three-lidar-housing-v1.json` selects `below_aperture_box_v1`, a uniform
box centered `(0,-0.04,0)` in Unity sensor-local metres below the unchanged top
optical mount. Dimensions, mass, FOV, sampling/ranges and both cameras are retained.
The shared resolver drives rig construction and mass/inertia composition. Defaults
retain old behavior; active `warehouse-three.json` is unchanged. This is an ideal
model correction, not calibrated MID-360 hardware or flight acceptance.

Completed evidence under ignored local
`ROS1/build/front-sensor-verification/lidar-housing-v1/`:

- Unity 6000.6.0f1 compilation completed without errors. Final Console read shows
  `compilationFailed=false`, `consoleErrors=0`; no Console clear was performed.
- `StudyModelVerification.Run`: 52 assertions pass, including new independent
  below-aperture COM/full tensor and rotated-mount vectors. Evidence `model/`.
- Reusable `StudyHousingVerification.Run`: 11,301 ray checks pass in Play Mode,
  including 11,296 independent slab comparisons (0.00001 m distance tolerance),
  four cardinal external targets and a too-near opaque target. Evidence
  `ray-regression/housing-checks.txt`. Horizontal own-casing hits are
  rear 1,431/3,600 versus corrected 0/3,600; sampled grid hits 660/2,048 versus
  280/2,048. Remaining downward casing intersections are retained, not cleared.
- `old-unloaded`, `new-unloaded`, `old-loaded`, `new-loaded`: fixture completion
  exit=0, total captures 67/69/56/67. Physical traces report no contacts, correct
  unloaded/loaded states, max loaded joint errors 0.000109/0.000584 m. Fixture
  attachment is not actual pickup. Summary/model data: `checkpoint-summary.json`.
- Identical-pose paired ray audit in `new-unloaded/paired-ray-audit.json`:
  clear returns 675 → 1,095; casing too-near 660 → 280; Drone hits 262 → 121;
  conservative rotor hits 100 → 128. Other genuine first hits remain. Audits in
  loaded-run folders ran before fixture attachment and are NOT loaded-ray audits.
  Full capture windows use slightly different hover poses (first unloaded roots
  differ approximately 2.3 mm); do not claim exact full-window pose matching.
- Real unchanged CPU HTTP detector: target association IoU >0.5 in 17/17 old and
  17/17 candidate unloaded frames. Minimum reported confidence 0.981245/0.980752.
  Evidence `recognition.json`; this does not establish matched depth validity or
  loaded/all-phase recognition/localization. Detector stopped at handoff.
- Host Python 3.14/NumPy 2.5.5: `test_study_capture test_study_transport
  test_study_geometry test_local_depth_map test_study_capture_analysis`, 64 total,
  58 pass/6 ROS-dependent skips. Changed Python parses; whitespace check passes.
  This is fallback evidence, not Noetic acceptance.

The required Noetic test/typecheck commands could not enter Distrobox in the agent
session: `newuidmap: Could not set caps`. A direct host Pyright fallback reports
59 missing-import errors because ROS/aiohttp dependencies are unavailable there;
no clean typecheck is claimed and rules were not changed. User independently ran
`distrobox enter --name ros-noetic -- bash -lc 'source /opt/ros/noetic/setup.bash &&
/usr/bin/python3 -c "import rospy, numpy; print(\"Noetic OK\", numpy.__version__)"'`
in a normal host terminal and reported success. The container is healthy; agent
container access is restricted. Do not create a replacement container.

An initial disposable ray probe attempted runtime scene creation in Edit Mode
and threw; the corrected reusable fixture runs in Play Mode and passes. An initial
Python test wrongly compared LiDAR angular-grid output against a ToF projection;
the assertion now compares old/new housings within the same sensor kind. These
were fixture issues, not demonstrated production sensing faults.

Not run: new clearance replays/exports at either resolution, full loaded first-hit
attribution, common-cutoff live/replay equivalence, combined live timing/source-loss
checks, or autonomous flight. Candidate promotion remains gated on these checks.
No updated startup unknown counts or safe-motion result is established. Unity left
open, Play false, scene clean, both profile flags false, fps -1, vsync 0, background
false. User will supply the next instruction; experiments must not resume on their own.

## LiDAR housing validation resumed — 2026-12-12

The user explicitly resumed the plan after the earlier stop. Noetic container
access now succeeds (system NumPy 1.17.4). All 64 affected capture/transport/
geometry/local-map/replay tests pass without skips, and
`bash ROS1/scripts/run_typecheck.sh` reports zero errors/warnings/information.
This supersedes the earlier environment blocker for the resumed session only.
No source or safety-limit changes were needed for these checks.

Eight replays (four retained old/new unloaded/loaded captures, each at 0.25 and
0.1 m, 4 m horizontal/3 m vertical radius, camera stride4, 6 s history, clear rays
enabled) complete with independent physical-trace validation. Warehouse fixture
`calibration_passed=false` remains expected because its bench plane ROIs do not
intersect this scene; it is not a measured sensor calibration error or a pass.

| Query | Unloaded old → candidate unknown, 0.25 m | Loaded old → candidate unknown, 0.25 m | Unloaded old → candidate unknown, 0.1 m |
| --- | --- | --- | --- |
| Forward 0.25 m | 929 → 795 | 863 → 730 | 11,895 → 11,445 |
| Unity yaw +45° | 1,075 → 892 | 1,011 → 839 | 16,525 → 15,579 |
| Pickup direction +ROS Y 0.25 m | 972 → 772 | 902 → 738 | 12,371 → 11,321 |
| Startup descent 0.1 m | 877 → 738 | 799 → 710 | 11,674 → 11,160 |

Every query remains blocked; occupied required cells are zero. Counts across
resolutions are not equal volumes. Full windows differ slightly in hover poses,
capture count and resulting query geometry. The old loaded window also has three
capture-only unready samples and peak required age 0.601315 s, versus candidate
0.307638 s/no unready; this is not an equal-load live timing experiment.

To isolate geometry, `paired-unloaded-02/{rear_box_v1,below_aperture_box_v1}/` records
all three actual sensor acquisitions in one synchronous call at exactly identical
root/body poses; the aperture remains fixed. These are evaluator-only snapshots,
not full accepted capture windows. At 0.25 m the query cell sets are identical:

| Query | Unknown old → candidate | Unknown → free | Free → unknown |
| --- | --- | --- | --- |
| Forward | 937 → 795 | 176 | 34 |
| Yaw | 1,088 → 898 | 258 | 68 |
| Pickup direction | 972 → 772 | 234 | 34 |
| Descent | 880 → 738 | 176 | 34 |

All lost cells have old free-ray witnesses at grid indices now invalidated by the
lower casing. `paired-loss-attribution.json` records counts; diagnostic old-ray
paths never enter the candidate map. Both camera arrays have identical finite masks
and bit-equivalent finite values (maximum depth difference 0). Real detector target
association remains 17/17 per unloaded model; all 25 target-center patch pixels are
finite in every frame, median depth ranges 3.66655–3.66967 m old and 3.66850–3.67164 m
candidate. These are startup depth observations, not 3D localization or grasp proof.

`loaded-audit-02/` waits for assembly export **after actual fixture attachment**,
checks `HasPackage`, and then compares first hits at one fixed loaded pose. Old/new
casing too-near hits 656→276, clear 681→1,089, Drone 256→125, rotor proxies 100→128.
No top ray hits the package at this pose; this does not prove absence of payload
occlusion at other poses/heads. All three apertures pass actual 1mm overlap checks;
source casing positions match the selected model. Completion exit 0, 64 captures.
The prior pre-attachment audits inside loaded-run folders remain labeled correctly.

### Passive integration and exact replay comparison

Two fresh candidate runs use real endpoint/ROS mapping/same-camera RGB/CPU HTTP
inference with external flight disabled. Observer windows cover the entire declared
steady window and continue through natural source loss. No configuration/run/reset/
ordering rejections or setup faults occur. After sources stop, both mapping and
inference become unready as required. No continuous-age guarantee is inferred.

| Check | live-01 (one in-memory snapshot audit) | live-02 (standard supported launch) |
| --- | --- | --- |
| Physical captures | 173 | 185 |
| Map publication samples / unready | 93 / 3 | 100 / 0 |
| Maximum map publication age | 0.602726 s | 0.486707 s |
| Map sampled freshness result | Fail | Pass |
| Inference samples / unavailable | 33 / 3 | 35 / 3 |
| Maximum age of published processed result | 0.330288 s | 0.363962 s |
| Maximum inference processing duration | 276.60 ms | 264.91 ms |
| Inference continuity result | Fail | Fail |

Inference failures are health-timer `UNAVAILABLE` events, reason
`No fresh processed study RGB acquisition`. In the standard steady window the last
processed acquisition is 0.627779, 0.572922, 0.552405 s old at those three events, beyond
the unchanged 0.5 s limit. Successful result ages alone cannot pass continuity. Exact
upstream allocation among source cadence/render readback/transport/scheduling/HTTP
processing remains unisolated. Neither rejection counters nor empty detections
explain these events. The instrumented and standard runs are distinct workloads;
do not infer that instrumentation caused the first mapping outlier from one pair.

The audit wrapper records actual accepted integration order and one in-memory map
snapshot, writing only on shutdown. Replaying those same 81 integrations at cutoff
1797043245.006264 gives identical bounds/shape and **zero differing cell states**
(90,178 free /3,739 occupied) on native 0.1 m / 4 m / 3 m,6s history. This establishes
accepted-prefix equivalence, not all-capture chronological replay or future timing.
The initial task-local launch wrapper attempts failed before measurement due node
lookup and working-directory assumptions; corrected invocation is retained in
`live.launch` and `live-map-audit.py`. Production nodes were not modified.

Evidence remains ignored in `ROS1/build/front-sensor-verification/lidar-housing-v1/`:
`*/replay-{0.25,0.1}.json`, matching clearance JSON/HTML, `clearance-comparison.json`,
`paired-comparison.json`, `paired-loss-attribution.json`, `loaded-audit-02/`,
`live-0{1,2}/`, their observer folders, `live-map-report.json`,
`live-inference-report.json`, `live-02-{map,inference}-report.json`,
`live-snapshot.json` plus `.npy`, `snapshot-equivalence.json`, and health-gap reports.
Reproduction scripts remain alongside this evidence. The visual at
[images/lidar-housing-comparison.png](images/lidar-housing-comparison.png) uses the
same grid and declared dimensions; invalid casing endpoints are explicitly
reconstructed, not invented sensor measurements. Rendered figure inspected.

**Decision:** housing geometry repair verified for this ideal model; candidate
promotion is blocked by live inference freshness. Active `warehouse-three.json`
remains byte-identical to the yaw-0 baseline. No new sensor, smaller margin, filled
unknown region, timing relaxation or flight authorization was added. Residual
angular/downward/body shadows and full-delivery gates remain open. Explicit grazing/
inside-solid producer fixtures and broader pose calibration are not claimed by the
11,301 casing-ray checks; current-pose aperture overlap checks and existing decoder
failure tests are the bounded evidence.

Final Unity state: no compiler/Console errors, Play=false, scene clean, both profile
flags false, fps -1 / vsync 0 / background false. Console warnings include `Vulkan -
Suboptimal memory type used for buffer because of low memory`; this is a performance
risk observed after runs, not an isolated cause of timing gaps. Task-owned detector,
launches and observers stopped. No whole mission was executed. The focused review
reused unchanged code checks and inspected new diagnostics/docs; failures above
remain visible and are not converted into acceptance by documentation.

## Loaded unknown-clearance inventory — 2026-12-12

Executed the loaded diagnosis scope in PLAN, without sensor changes or movement.
The complete retained `lidar-housing-v1/new-loaded` capture has 67 acquisitions,
75 independent physical samples, continuous attachment and maximum joint error
0.000583649 m. Its config bytes match the separately selectable corrected-casing
candidate. Original code/scene hashes were not embedded in the capture; the new
input manifest hashes retained files and separately identifies the current
replay code/scene. Do not claim those hashes recover historical build identity.

`study_unknown_diagnosis.py` replays the production decoder/map/sweeps with the
same final cutoff, radius 4 m / vertical 3 m, six-second history, stride 4 and
clear-range evidence. Every retained query cell/state reproduces at both grids.

| Query | Unknown 0.25 m | Current envelope | External | Unknown 0.1 m |
| --- | ---: | ---: | ---: | ---: |
| body_forward_025m | 730 | 279 | 451 | 10674 |
| unity_yaw_45deg | 839 | 279 | 560 | 14343 |
| pickup_direction_025m | 738 | 279 | 459 | 10658 |
| startup_descent_010m | 710 | 279 | 431 | 10681 |

Across queries, unique unknown unions are **905 / 14,868 cells**, corresponding
voxel-union volumes 14.140625 / 14.868 m³ at the two resolutions. Query unions
include 279 / 3,437 current-envelope unknowns; external unions are 626 / 11,431.
These are voxel volumes, not missing-sensing volume entirely outside the aircraft.
Bounds are conservative; four coarse unknown cells lie wholly within an exported
component box, while many other current-envelope cells cross component boundaries.
Repeated component names retain independent index identities.

At 0.25 m, 817/905 centres lie below the root, but only 74 cells lie wholly below
the package's world AABB; 136 cells intersect its 0.25 m vicinity. Unknown centres
span approximately body FLU forward -1.86…1.89 m, left -2.11…2.14 m,
up -1.88…0.37 m. This is not simply a cluster underneath the payload.
At 0.1 m, 11,619/14,868 centres are below the root and 671 cells wholly below the
package. Zone labels overlap; centre tests do not classify entire voxels.

### Recorded-ray explanation and its limits

Every unknown cell retains query membership, world bounds, body coordinates,
conservative component intersection/full containment, zero-margin sweep/margin
roles, package-relative metrics and per-source view diagnostics. Every retained
acquisition is inspected, keeping exact frame/sequence/time and sampled pixel/
beam witnesses. Counterfactual extensions only diagnose direction; none enter
free evidence. Camera optical-Z and LiDAR Euclidean ranges remain distinct.

| Overlapping union mechanism | 0.25 m cells | 0.1 m cells |
| --- | ---: | ---: |
| No sampled ray crosses voxel interior | 367 | 6,753 |
| Invalid LiDAR sample along a crossing direction | 350 | 4,187 |
| Recorded self return before cell | 231 | 3,605 |
| Invalid camera sample along a crossing direction | 73 | 818 |
| Valid segment reaches cell only inside 0.1 m endpoint reserve | 4 | 203 |

Mechanism rows overlap and must not be summed. Exclusive combinations are in
`diagnosis.json`. There are zero unexplained valid rays reaching beyond the
mapper's reserve into these unknown cells. All observations fall within the
six-second history; this does not establish future live freshness.
At 0.25 m none of the 367 sample-less cells has a usable-view centre. At 0.1 m,
543 sample-less cells do have such a centre: a demonstrated sampling gap at this
grid. Other sample-less cells include view-boundary cases. Centre/corner labels
and ray intersections are distinct; they do not prove a whole voxel is outside
all frusta or fully observed.

### Stationary attached-load producer probes

New ignored evidence is under `loaded-clearance-diagnosis/`. Supplementary
same-call snapshots are explicitly identified as snapshots, not complete windows
or exact reconstructions of the retained historical pose. Each containing fixture
completed with actual independent joint attachment and a checked physical trace.
Operational depth/range values are saved before diagnostics. Camera raw shader
output is read from the existing same-acquisition readback, without changing
near/far limits or filling NaNs. Actual LiDAR first-hit identity/range is recorded.

`probe-04-diagnosis` has 1,015 unique unknown cells from three same-call sources;
35 retain a render/mesh disagreement. It is a different pose and history from
`new-loaded`; its cell counts must not be substituted into the retained table.
Its invalid LiDAR crossings are below-minimum first hits on `StudyHousing`.
Self terminations include body, rotor proxies, GPS/antenna and the attached
package. Camera invalidity separates rendered no-surface zero, below-minimum
optical depth and beyond-maximum optical depth. No-surface physics hits on
external conservative proxies miss their child meshes in tested cases.

The initial `probe-02` mesh comparison produced unreadable-mesh assertions;
its mesh classifications are invalid. `probe-03/04` use
`MeshUtility.AcquireReadOnlyMeshData` and direct triangle intersections;
`probe-08` additionally restricts checks to active enabled renderers. These still
find some package/landing-gear front-face intersections with zero rendered depth.
Do not attribute this to transparency, back-face culling or a shader bug without
another discriminating check. `probe-05` disables/restores occlusion culling:
both camera finite masks and finite values are unchanged. `probe-06` registered
its render observer too early and recorded no projections; `probe-07` registers
after Play initialization and measures both requested dimensions/projections,
matching declared intrinsics. A reversible per-renderer property-block CPU-path
comparison (`probe-09`) also leaves both camera masks/finite values unchanged.
It neither establishes nor repairs GPU Resident Drawer causality. Keep failed/
inconclusive probes labeled.

### Verification and continuation

New diagnostic and existing capture/geometry/map/replay suites: **60 tests pass**
in sourced Noetic, no skips. Required project typecheck: **0 errors/warnings/info**
(production scope; the standalone diagnostic is covered by parsing/tests).
No Unity production code changed. Stationary probes completed; the initial mesh
assertions above are retained in Console history, while later read-only probes
introduced no further assertions. Final editor/runtime settings are checked separately.

`study_unknown_view.html` produces the loaded side/top/slice viewer, explicit
attached-package label, all-query counts, current-envelope filter and selectable
ray witnesses. Control/data/syntax checks exercise all four queries, both views,
external filtering and slices at widths 320/736 in a mock DOM. **Actual browser
rendering has not been inspected.** Full-precision data is in `diagnosis.json`;
inline drawing coordinates are rounded for size only. No sensor solution,
configuration promotion, movement, mission or full-delivery success is claimed.

Final review preserved independent identities for repeated component names and
kept an integration-gap warning even when a separate same-acquisition probe exists.
Added regressions cover that warning and an empty unknown-ray inventory; final
suite total is 60 passing tests. Input manifests now include supplemental probe
and physical-trace inputs, as well as current evaluator/template hashes.
All nine containing probe fixtures pass independent physical-trace checks; none
is a performed pickup or delivery. Final Unity: Play=false, scene clean, both
profile flags false, fps -1, vsync 0, background false; no current Console errors
or compiler failure. The 410 historical unreadable-mesh assertions from probe-02
remain in history; they were not hidden or treated as passing mesh evidence.

## Camera depth/GPU scene synchronization — 2026-12-12

Diagnosis only, before further loaded unknown-cell analysis or coverage solutions.
Unity 6000.6.0f1, Vulkan, installed HDRP `0fde43047655` and SRP Core
`1691dee1b9ce`; GPU Resident Drawer mode `InstancedDrawing`. Current configuration
remains `warehouse-three-lidar-housing-v1.json`, selected separately from the
active baseline. No production code, saved scene, material or pipeline asset was
changed. Temporary scripts/shaders and distinct fixture outputs are under ignored
`ROS1/build/front-sensor-verification/loaded-clearance-diagnosis/`.

**Finding:** on-demand Editor capture can use GPU scene data that has not caught
up with the current CPU geometry. Updating that data at an unchanged loaded pose
recovers missing camera surfaces. This diagnoses the reproduced producer defect;
a supported permanent repair has not been implemented or verified.

| Discriminating check | Measured result |
| --- | --- |
| `probe-10`: nearest visible renderer/submesh/triangle, native depth and metric GPU/CPU readback | Native direct and sampled depth are far/zero at tested disagreement pixels. Both cameras have zero metric GPU/CPU differences. Floor-marking mesh optical Z 2.115379 m versus metric 2.115310 m. Loss precedes metric conversion/readback. |
| `probe-14/17`: native depth after postprocessing; actual HDRP camera constants | Later sampling remains empty at disagreement pixels. HDRP camera position/rotation/projection matches CPU camera, with the expected camera-relative view translation. |
| `probe-15`: independent explicit-matrix render of affected meshes | Recovers landing-gear surfaces absent from normal camera depth. Temporary reference target/shader disposed. |
| `probe-16/17`: full deferred prepass, then full prepass plus no object-motion exclusion | Effective settings recorded; camera arrays remain exactly unchanged under these same-frame overrides and after restoration. |
| `probe-18`: actual GPU Resident Drawer disabled/reinitialized | Representative missing rail/foot/package depths recover. The containing fixture later fails `stop_timeout`; this is supporting renderer evidence, not a completed physical run. |
| `probe-19`: invoke the drawer's normal late-update synchronization once, without disabling it | Representative depths recover and repeat identically; fixture completes normally. |
| `probe-20`: invoke only GPU `WorldProcessor.Update`, with independent nearest-triangle comparisons | All 25 historical disagreement pixel directions have positive depths matching nearest visible meshes within 0.00002266 m. Same frame 247; body, package and camera poses bit-identical before/after. Repeated arrays before and after are each exactly identical. Fixture completes normally. |

The 25 directions come from the 35 unresolved cells of the separately identified
`probe-04-diagnosis`, not the primary retained window. At the fresh `probe-20`
pose, 20 directions start at zero and five have finite but inaccurate depth;
after synchronization all 25 agree with geometry. The whole package-camera image
changes at 23,587 pixels: 8,934 zero→positive and 20 positive→zero. Scene-data
synchronization corrects evidence; it does not monotonically add free space.
These numbers are pixels, not cell counts. The maximum error is about 0.023 mm,
within the 0.1 mm diagnostic comparison bound, not a hardware accuracy claim.

The current fixture calls acquisition from `EditorApplication.update`;
`RgbDepthCapture.Capture` immediately submits a render request. The installed GPU
drawer processes scene changes in `PostLateUpdate`, just before
`FinishFrameRendering`. Its `WorldProcessor.Update` processes camera, renderer,
material/mesh and transform changes and updates GPU instance data.
`Physics.SyncTransforms` does not perform that synchronization. The exact internal
dispatch subtype and the full callback timeline were not separately instrumented;
the confirmed intervention is GPU world-data synchronization. Scope remains the
reproduced Editor fixture, not every runtime producer or exact historical pose.

Probe execution used `unity command --project-path <repo>/Unity script eval
--file <repo>/ROS1/build/front-sensor-verification/loaded-clearance-diagnosis/depth-investigation/ProbeWorldUpdate.cs
--timeout 90`, with fresh output paths. Its private reflection call is temporary
diagnostic instrumentation, not a proposed production API. `summary.json` retains
input/source hashes and independently checked results. All 71 physical samples in
`probe-20` remain joint-attached with no contacts; maximum joint error
0.00089361 m, capture `exit=0`, 63 ordinary acquisitions.

Negative/inconclusive work is preserved: `probe-11` material substitution changes
depth but immediate restoration does not recover the baseline, so it does not
isolate a material defect. `probe-12` same-frame motion-vector toggles do not
change arrays. `probe-13` saves cross-frame arrays and restores settings, but its
final JSON report fails on a Unity-vector reference loop; changing poses also
prevent exact array equality comparisons. `probe-18`'s stop timeout remains in
Console history. Earlier property-block `probe-09` did not directly disable GPU
Resident Drawer and therefore did not rule it out. Old `probe-02` mesh evidence
remains invalid.

All executed diagnostic scripts compile in Unity after correcting a temporary
matrix-probe variable name. Data checks assert exact poses/frame/repeats, all 25
nearest hits and depth agreement, continuous attachment/no contacts and successful
`probe-20` completion. Final Editor: Play=false, scene clean, study/bench/warehouse
flags=false, GPU mode restored to InstancedDrawing, fps=-1, vsync=0,
background=false. Current Console ground truth: zero errors, no compilation
failure, one warning; retained history contains the `probe-18` exception. Earlier
Python tests/typecheck were not rerun because this continuation changes only
documentation and ignored diagnostic sources. No ROS services or flight enabled.

Next: the rewritten [PLAN](PLAN.md) defines a supported synchronization repair
and geometry/depth regression. Planning is complete; implementation and repair
verification have not started. Then capture/replay fresh loaded data before
proposing coverage changes. Keep the
historical inventory intact. Newly recovered landing-gear depths are still below
the package camera's 0.2 m minimum; package surfaces are self returns. Neither
recovery proves free space, resolves angular blind regions, passes live inference
freshness or authorizes motion.


## Camera capture synchronization repair — 2026-12-12

Implemented after the diagnosis above. `RenderedCaptureScheduler` waits for a
public player-loop scene-update opportunity after preparation and then drains
bounded producer work from a normal game-camera `endContextRendering`. It filters
sensor-only contexts and prevents recursive drains. Missing render opportunities
fail visibly after two seconds while the player loop is advancing. Producers
revalidate connection, owner/reset and explicit-view identity. Acquisition stamps,
poses and self geometry are sampled at execution; pending work is cancelled before
resource disposal. Package RGB/clearance deadlines are recomputed there so newly
due consumers share the render. GPU Resident Drawer remains enabled.

The default physics-only forward path remains synchronous. The optional rendered
forward path prepares its mount and per-renderer CPU eligibility before normal GPU
processing, then applies/restores its own-body mask only around sensor rendering.
Study acquisition and direct Editor rendered fixtures use the same boundary;
study physical supervision continues independently from Editor update. No topic,
message schema, sensor configuration, saved scene or safety limit changed.

Evidence root: ignored
`ROS1/build/front-sensor-verification/capture-synchronization/`.

| Check | Result |
| --- | --- |
| `lifecycle-01`, unchanged original path versus supported boundary | All 25 historical directions fail immediate capture; all 25 match after the normal context, maximum error 0.000018444 m. Containing physical fixture passes. |
| Loaded geometry sessions `final-03`, `final-04`, `final-05` | Each passes 17 groups: both cameras, two passes over all 25 historical package directions, analytic opaque/oblique/near/far/no-surface controls, aligned RGB, continuous interpolated motion, body masking, cancellation/coalescing and obsolete identity. Historical-direction maximum errors are 0.000016213 / 0.000022471 / 0.000012448 m. |
| Independent physical traces for those three sessions | 288 / 290 / 278 samples, continuously attached, no contacts; maximum joint error 0.002137 / 0.002192 / 0.000368 m, all below 0.01 m. Captures 269 / 272 / 276, all `exit=0`. Rails, rubber feet and actual package/tape surfaces are exercised in every session. |
| `lifecycle-final/scheduler-lifecycle.json` | Removing normal render opportunities produces the expected timeout, no acquisition; rendering resumes normally, cancelled work never executes. |
| Final runtime publisher, `runtime-03` | Physical fixture `exit=0`, 198 study captures. Actual ROS recorder retains 16 complete package bundles, 30 complete clearance bundles, 14 shared acquisitions; matching stamps/poses/calibration, no duplicates and no acquisition in disabled/disconnected intervals. Both streams resume; maximum observed receipt age 0.180797 s. Requested cadence is not guaranteed. |
| Fresh offline loaded fixture | `fresh-loaded-01`, `exit=0`, 67 acquisitions. Config bytes match the separate corrected-housing candidate. |
| Existing physics-only geometry regression | `FixedSensorCoverageVerification.BeginGeometry()` passes known wall, self shadow and below-minimum return checks through its original Editor-update path. Physics-only depth-scan and separate flight checks retain their original scheduling. |
| Unity compilation | Successful; final Console ground truth has no compiler failure/errors. Historical compiler/test faults and transport warnings are retained, not cleared. |

The new evaluator initially mishandled front-image dimensions and static batching.
It now uses actual image dimensions, `Renderer.localToWorldMatrix` and only that
renderer's assigned combined-mesh submeshes. The 1 mm near plane also exposes a
separate numerical projection bias: at geometric Z 2.899994 / 3.876617 / 7.899994 m,
metric depths are 2.899870 / 3.876379 / 7.899036 m. The rounded projection predicts
these within 0.000007 m. Historical near-body samples retain the 0.1 mm geometric
bound. Far front-camera and analytic controls additionally declare the absolute
projection-derived bias before comparison; reports retain both errors and bounds.
No shader/range change or hardware accuracy claim follows from this allowance.

Failed attempts remain explicit: regression 01 has an evaluator index error;
02–04 investigate mesh/projection comparisons; 05's broad cleanup message releases
the fixture load; component-scoped cleanup fixes it, and 06 passes. `final-02`
is cancelled before acquisition by a harness restart before actual Edit Mode
entry. The reusable fixture now awaits `EnteredEditMode`. Runtime 01 covers only
package output because the one-time clearance enable did not exercise that path;
02 exercises both, and 03 reruns the final at-acquisition deadline correction.
The first late-connect runtime attempt also produces telemetry queue warnings;
intentional disconnects produce endpoint socket-close messages. These are not
silently counted as clean transport runs.

Per-run hashes distinguish revisions. Three geometry sessions cover the retained
render boundary/low-level implementation; later startup-preference restoration
and runtime-deadline changes are exercised by the fresh/passive/runtime sessions.
Their unaffected geometry results are reused. `fresh-loaded-01-build-manifest.json`
and `fresh-acquisition-source/` preserve exact matching producer/config/scene bytes;
`final-source-hashes.json` records the final source identities.

Repeat the reusable checks through Pipeline (fresh absolute outputs):

```text
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline script eval 'return await CaptureSynchronizationVerification.RunWarehouse("<config>", "<fresh-output>");' --timeout 120
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline script eval 'return await CaptureSynchronizationVerification.RunSchedulerLifecycle("<fresh-output>");' --timeout 60
```

The retained `FinalRegression.cs`, runtime probe/observer and
`check_runtime_transport.py` record the actual multi-session and ROS checks.
No production Python changed; historical Python tests/typecheck were not rerun.
No autonomous mission, physical pickup/drop or warehouse flight was enabled.

### Passive timing and fresh inventory

Standard passive launch: `study_mapping.launch`, exact candidate configuration,
`loaded:=true map_radius:=4 accelerated_rays:=true rgb_source:=package-view`,
existing CPU detector with normal 2× context. Unity uses
`BeginWarehouse(..., live:true, loaded:true)`. The complete `live-01` fixture has
172 acquisitions and physical `exit=0`. Mapping has zero rejected inputs/setup
faults, but **one unready sample**, peak publication age **0.534530 s**. Inference
has zero rejections/setup faults but **three unavailable samples**; processed
replies peak at 0.258258 s age. Both observers cover the full steady window and
report natural source loss as unready. Timing gates fail; no thresholds change.
This run does not isolate a scheduling contribution from other workload costs,
and does not resolve the previously documented inference blocker.

Fresh replay/inventory uses the production decoder, four unchanged queries,
4 m horizontal / 3 m vertical radius, six-second history, clear-range evidence
and 0.25 m geometric margin. Each `study_unknown_diagnosis.py` invocation also
writes its replay and clearance export. `fresh-reconciliation.json` independently
checks every query's unknown set against its inventory, union equality, zero
occupied cells and all retained input hashes. No query passes clearance.

| Resolution | Forward / yaw / pickup / descent unknowns | Unique union |
| --- | --- | --- |
| 0.25 m | 724 / 834 / 724 / 700 | 893 |
| 0.1 m | 10,557 / 14,348 / 10,548 / 10,567 | 14,838 |

Outputs are `fresh-grid-025` and `fresh-grid-010`. Compare with historical
905/14,868 unions only with their different hover poses/windows stated; this is
not a paired-pose attribution of the count changes to synchronization. The old
35-cell report and every original capture remain intact. Recovered too-near gear
stays invalid, and package surfaces do not reveal free space behind them. Fresh
HTML layout remains uninspected. Sensor solutions, candidate promotion and motion
admission remain separate decisions.

Task-owned ROS launch, observers and detector were stopped. Editor returns to
Edit Mode with a clean scene, profile flags false, GPU InstancedDrawing,
frame rate -1 / vsync 0 / background false. The task's focused self-review fixed
physical-supervision, cancellation/prepared-identity and startup-restoration gaps;
affected checks ran as described above. No commit or push was requested.

## Fresh unknown-space diagnosis — 2026-12-12

Executed the diagnosis/proposal plan after the camera repair. This task analyzes
the retained synchronized capture; it does not implement or trial solutions.
[DEBUG](DEBUG.md#current-checkpoint--fresh-causes-diagnosed-proposals-ready-for-discussion)
owns the readable forward example, full per-query mechanism table, uncertainties
and ranked alternatives with later acceptance tests.

Input remains `capture-synchronization/fresh-loaded-01` and its `fresh-grid-025`
and `fresh-grid-010` reports. The exact corrected-housing candidate stays separate
from the active baseline. Original captures, reports and the historical 35-cell
snapshot are unchanged. The completed renderer/physical checks above are reused.

New ignored output root:
`ROS1/build/front-sensor-verification/unknown-space-diagnosis/`.

| Newly executed retained-input check | Outcome |
| --- | --- |
| `analyze_retained.py`: input/evaluator identity | 171 input hashes and eight evaluator/scene hashes match per grid; eight archived capture source/config/scene files match their manifest. |
| Exact query and union reconciliation | All four unknown sets and memberships match at each resolution; unions 893/14,838, zero occupied required cells. Exclusive combinations sum to each query and union. |
| Recorded witness validation | All 646/8,786 witness references match raw stored samples, source, sequence, timestamp and six-second history. Camera optical-Z samples are converted to ray distances for comparison; range states remain distinct. |
| Analytic fixed-mount casing intersection | 176/178 coarse and 280/282 fine distinct invalid-LiDAR witness beams intersect the modeled cuboid at 0.029781–0.059367 m, below the 0.3 m minimum. Two beams miss it; actual first-hit identity remains unrecorded. |
| `plot_forward.py` and visual inspection of its actual PNG | Side slice has 62 unknowns; top slice 180. Both current-envelope and external cells are included. Body/gear/package bounds, root, sensors, 0.25 m displacement and one measured self ray versus hypothetical continuation are labeled. The older HTML layout is not newly verified. |

The first diagnostic casing check tested the hypothesis that every invalid witness
direction intersects this cuboid. That hypothesis failed: `(15,119)` and `(15,8)`
are exceptions. The final report retains those exceptions; the check was changed
to report measured support/limits rather than assert the rejected explanation.
No production behavior or test rule was weakened.

Coarse forward 724 unknowns comprise 278 current-envelope, 86 additional zero-margin
conservative sweep and 360 margin-only cells. Its exclusive mechanisms are
324 no sampled crossing + 86 self-only + 191 invalid-LiDAR-only + 87 self/invalid
LiDAR + 16 invalid-camera-only + 17 self/invalid-camera + 3 reserve/self/invalid
LiDAR. Shared causes do not make the other queries identical: coarse yaw has
556 external unknowns, forward/pickup 446 each, descent 422. Fresh full-union
location counts are 806 centres below root and 69 whole voxels below package AABB.

Fine-grid union: 6,751 no-crossing cells include 514 usable-centre/top-view cells;
3,602 have self paths, 4,177 invalid LiDAR paths, 800 invalid camera paths and 207
reserve paths. The latter counts overlap. Coarse no-crossing cells have zero
usable centres. Four coarse cells lie wholly inside conservative package bounds;
fine containment includes non-solid conservative Drone/gripper regions, so blanket
exemption is unjustified. Known-solid accounting is a separate proposed design
question from external measurement coverage. No valid-ray integration/history
loss is demonstrated in the retained trace.

Reproduction from the repository root (host Python/NumPy/Matplotlib; no ROS graph):

```bash
python3 ROS1/build/front-sensor-verification/unknown-space-diagnosis/analyze_retained.py
python3 ROS1/build/front-sensor-verification/unknown-space-diagnosis/plot_forward.py
```

No production Python/C#, configuration, sensor, scene or map policy changed.
No Unity/ROS process, new loaded acquisition or mission was started; tests/typecheck
and renderer runs were not repeated for unchanged code/inputs. The task's focused
self-review checked the analysis scripts, counts, evidence qualifications, figure
and documentation scope/links. It made the exclusive query-role calculation more
explicit and clarified slice/overlap labels; affected analysis and plotting checks
ran again successfully. `git diff --check` passes. Exact camera invalid subtypes and first-hit
identities remain unresolved; selecting a concrete mount or range change would
need more evidence. No predicted gain is presented as measurement. Passive timing,
candidate promotion and motion admission remain blocked. Proposals are delivered
for discussion; no solution is selected or implemented.

## Invalid-return follow-up — 2026-12-12

The user requested diagnosis and fix proposals for invalid camera measurements
and the two exceptional top LiDAR directions. No production repair or coverage
solution was implemented. Exact configuration, casing/origin geometry, sensor
ranges, camera semantics and endpoint reserve remain unchanged.

Ignored evidence root:
`ROS1/build/front-sensor-verification/invalid-return-diagnosis/`.
`InvalidReturnProbe.cs` runs ephemerally through Pipeline outside Assets. Probe
source snapshots, raw bottom-up metric depth, operational samples/metadata,
same-acquisition physics hits and mesh checks are retained with `summary.json`,
`analyze_results.py`, `input-hashes.json`, Editor log and source restore archive.
No `.cs` or `.meta` files were added to Unity Assets.

| Newly executed check | Outcome |
| --- | --- |
| Temporary C# compile | Initial dry run needed `using DroneDelivery`; corrected script compiles without diagnostics. Later runs compile and execute their declared versions. |
| `stationary-01`, representative camera/raw/mesh and top audit | Physical `exit=0`, 386 regular captures, 1,073 physical samples, attached throughout/no contacts; maximum joint error 0.000024319 m. Three audits per camera; 32 top audits, both exceptional beams state 3 throughout. |
| Camera targets in that passing run | Union of 112 front and 628 package-view historical witness pixel directions, reacquired at new poses. Front aggregate: 303 no-rendered-depth and 33 beyond-range; package-view aggregate: 1,684 no-rendered-depth, 198 below-minimum, two valid. Per-audit targets and full stride-4 categories are retained. |
| Camera ranges/mesh controls | Front beyond-range optical Z 8.677496–27.366875 m exceeds its 6 m maximum. Package-view optical Z 0.126194–0.155843 m is below its 0.2 m minimum, with rail/foot first hits. Ten front and 12 package-view zero-depth mesh controls across the passing audits have no mesh hit on either face. |
| `stationary-02`, exhaustive zero-depth mesh comparison | All 101 front and 562 package-view zero-depth targets at that acquisition have no front/back mesh intersection within camera clipping planes. But the long same-frame audit stalls the main thread: containing fixture fails `stop_timeout`, three regular captures and only two physical samples. It is static comparison evidence, **not** a physical or timing acceptance pass. |
| `stationary-03`, lightweight top-only pose/first-hit audit | Physical `exit=0`, 407 regular captures, 434 physical samples, continuously attached/no contacts; maximum joint error 0.000170231 m. Of 160 audited top acquisitions, 157 have two ordinary self returns and three have both invalid (six invalid ray samples). |
| Same-acquisition discrimination in those three events | Actual nearest collider is `Drone/Study_top/StudyHousing`, at 0.029545–0.029600 m (<0.3 m). Visual-pose ideal box misses the ray; physics/visual body-position differences are 0.124–0.164 mm. Counterfactual rays calculated from the current Rigidbody physics mount pose instead hit `Drone` at ~0.938116 m in all six cases. No geometry or interpolation setting changes. |
| `analyze_results.py` | Rechecks raw-to-operational range/NaN conversion for every saved audited camera image, sampled pixel values, LiDAR states/ranges and first-hit classifications. Confirms the two passing versus one failed fixture and six Unity source files byte-identical to the pre-diagnosis archive. Coordinates/limitations are explicit in the summary. |
| Cleanup/Console | Fixtures restore Edit Mode, clean TwoWarehouseDelivery scene, study/bench/warehouse false, fps −1, vsync 0, background and PlayerSettings background false, GPU InstancedDrawing. Final ground truth: compilationFailed false, current Console errors 0, warnings 1; cumulative history retains one expected failed-probe error. Task-owned Editor is closed cleanly without saving or discarding scene changes. No ROS/detector started. |

To rerun a passing diagnostic from a clean Editor using a fresh output name:

```text
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline script run --file <repo>/ROS1/build/front-sensor-verification/invalid-return-diagnosis/InvalidReturnProbe.cs --entry InvalidReturnProbe.Run --args '["fresh-name",160,true,false]' --timeout 160
```

For the representative camera audit use arguments `["fresh-name",32,false,true]`.
The script's present capture window is 30 seconds; `stationary-01` used an earlier
25-second version. `ProbeStationary02.cs` and `ProbeStationary03.cs` retain the
later exact versions; no identical-source claim is made for all sessions. Avoid
repeating the all-zero-mesh mode in a live loaded fixture: its main-thread cost
invalidated physical acceptance. The retained failed report remains available.

Diagnosis supports a physics-range pose-consistency repair, separately from the
completed GPU rendered-camera repair. The proposed change must align range rays,
source/root/body metadata and body/load self geometry with a physics snapshot,
preserving rigid mounts, real casing blockage, visual interpolation and camera
render ordering. ROS `decode_capture` derives expected mount poses from each
record's root/body pose, so changing only ray origins is incomplete. A later
implementation needs independent interpolated-pose/range/identity controls and
affected integration checks; the counterfactual diagnostic queries are not a
verified production fix, map evidence, clearance acceptance or timing result.

No camera conversion defect is demonstrated at the probed directions/poses.
Historical NaN subtypes and collider identities remain historical gaps; the new
same-acquisition evidence does not retroactively recover them. No Python
production/tests, Unity production source, configuration or scene changed in this
task, so production tests/typecheck were not rerun. The focused self-review covers
only this task's diagnostic sources, evidence interpretation and documentation.
It preserves the failed probe's limits, qualifies the proposed repair and historical
NaN gaps, and checks actual versus counterfactual queries and coordinate frames.
The analyzer and focused raw/state checks pass; diagnostic C# compilation and
`git diff --check` pass. No permanent repair verification is claimed.

Subsequent physics-pose repair planning and compaction preparation changed
documentation only. [PLAN](PLAN.md) is ready but unexecuted; the diagnostic results
above remain the measured baseline. No new compile, ROS/Unity run or repair
acceptance result is claimed by those documentation updates.

## Physics-range pose repair — 2026-12-12

Executed the preceding physics-range repair plan after user authorization. Production changes are limited
to `StudySensorRig`, new `StudyPhysicsSnapshot` and the demonstrated study assembly
basis correction in `StudyGeometryAudit`. Range aperture/rays, source/root/body
metadata and renderer local-corner self bounds share current physics poses; the
separately jointed payload uses its own pose. Cameras retain the visual geometry
path and render scheduler. No schema/topic/configuration/scene/safety limit changed.

Ignored evidence root:
`ROS1/build/front-sensor-verification/physics-range-pose-repair/`.
It retains a dirty-baseline source restore archive/status, before/after controls,
loaded/unloaded regular captures plus extra pose audits, actual ROS status, camera
compatibility, complete replay/clearance exports, scripts, summary and hash manifests.
`PhysicsRangeCaptureVerification.cs` is the reusable permanent Editor fixture.

| Newly executed check | Outcome |
| --- | --- |
| Baseline moving regression, `before-controls` | Fails old producer: source differs from independent physics mount. Controlled translation and rotation create interpolation differences without waiting for a rare grazing failure. |
| `after-controls-01` | Range and LiDAR/ToF boundaries pass. Setup still reports visual-root offsets 5.35–10.51 mm; this demonstrates the additional setup-basis correction. |
| `after-controls-03`, final controls | Eight moving acquisitions, each 2,048 independent angular/first-hit comparisons; physics source/root/self bounds and setup root pass. Optical axes agree. Both LiDAR/ToF cover external, below-minimum, no-hit, inside-solid, real body self return and an adjacent external obstacle outside all self bounds. Real casing invalids remain. |
| `live-01`, loaded producer and physical audit | Physical `exit=0`, 166 regular captures, 118 physical samples, continuously attached/no contacts, maximum joint error 0.000850201 m. 100 audits × 2,048 independent first-hit comparisons pass; 54 audits have position difference >1 µm, maximum 0.000318036 m. Both grazing beams state 3 in every audit. Aircraft/payload bounds match independent renderer corners. |
| `unloaded-01` | Physical `exit=0`, 195 regular captures, 157 physical samples, no attachment/no contacts. 100 × 2,048 independent first-hit comparisons pass; 64 audits with position difference >1 µm, maximum 0.000008530 m. Both grazing beams state 3 throughout. |
| Real passive ROS/Unity smoke | Exact candidate bytes, loaded, radius 4 m, native traversal, empty `rgb_source`. Graph contains only rosout, study mapping and endpoint. All 166 metadata and 166 sample inputs received; zero rejected/setup faults; all three sources integrate, with 154 distinct integrations observed across 133 session status snapshots. No motion admission. Snapshot observation count is not a claim of exhaustive integration logging. |
| Real producer decoder controls | Existing decoder accepts repaired range records and rejects a 1 cm source mismatch (`study_mount_mismatch`) and wrong self-geometry run (`study_self_geometry_identity`); no tolerance relaxed. Complete replay independently decodes all 166 records. |
| Focused sourced Noetic tests | 46 tests pass without skips: study capture, transport, geometry and capture analysis. NumPy 1.17.4 verified in ROS `/usr/bin/python3`. Initial invocation overwrote ROS PYTHONPATH and skipped six import-dependent tests; corrected invocation retains ROS packages and runs all 46. |
| Camera compatibility, `camera-compatibility-01` | All 17 existing geometry/RGB-depth/range/lifecycle report groups pass. Physical `exit=0`, 229 captures, 163 physical samples, attached/no contacts; maximum joint error 0.000080585 m. |
| Complete loaded replay / clearance | 166 captures replayed with the existing evaluator and native-equivalent traversal. Four-query state/unique-cell accounting agrees at both resolutions; zero occupied required cells and all queries blocked. |

Fresh loaded unknown counts, forward/yaw/pickup/descent: **788/927/799/772** at
0.25 m; **11,717/16,122/11,673/11,558** at 0.1 m. Unique unions **988/16,704**.
`grid-025` / `grid-010` hold `replay.json` and `clearance.json`; `summarize.py`
reconciles exact counts, state agreement across shared cells, source identities,
physical traces and protocol acceptance. This different pose/window and corrected
assembly basis cannot establish a causal count improvement or regression against
the earlier 893/14,838 reports. Those reports and their cause inventory stay intact;
a full new forensic inventory was unnecessary for this measurement repair.

Commands use the pinned Unity 6000.6.0f1/Vulkan/GPU InstancedDrawing Editor:

```text
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline script recompile
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline script recompile_status
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline editor.playmode start
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline script eval 'return await PhysicsRangeCaptureVerification.RunControls("<fresh absolute output>");' --timeout 30
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline editor.playmode stop
unity command --project-path <repo>/Unity --caller plugin --skill unity-pipeline script eval 'return await PhysicsRangeCaptureVerification.RunWarehouse("<absolute candidate>", "<fresh absolute output>", true, true);' --timeout 160
```

For the live fixture, first source Noetic and the configured Catkin workspace, then
run `roslaunch drone_sorting study_mapping.launch configuration:=<absolute candidate>
loaded:=true map_radius:=4 accelerated_rays:=true`; leave `rgb_source` empty.
`observe_protocol.py` records passive status, with no request publisher. Replays
run `replay_repair.py` in sourced Noetic with package/tools/native-extension paths;
`summarize.py` runs offline from the host. Production Python did not change, so
project typecheck was not repeated. The exact focused test selection is:

```bash
/usr/bin/python3 -m unittest test_study_capture test_study_transport test_study_geometry test_study_capture_analysis -b
```

Attempt limits: initial fixture compile had an unnamed-tuple declaration error,
corrected before the baseline run. `loaded-01` completes physically (`exit=0`, 184
captures) and runs 100 audits, but report serialization fails on Unity Vector3;
it is not a complete verification report. The corrected `live-01` passes. Failed
attempts stay retained rather than being relabeled. Expected baseline/report
errors remain in Console history; final ground truth is checked separately.

The focused self-review checks only task changes against the saved dirty baseline,
coordinate/pose contracts, local-corner geometry, supported ownership, camera
isolation, test independence, report clarity and documentation consistency. It
adds explicit optical-axis and adjacent-obstacle checks; only those affected
controls rerun (`after-controls-03`), with unchanged production/warehouse results
reused. No self-hit endpoint is extended behind the body; no free prior or broad
self exemption is introduced. Timing acceptance, hardware calibration, actual
pickup/drop, coverage solutions, candidate promotion and autonomous flight remain
unverified/deferred. Cleanup and final compiler/Console state are recorded below.

Final observation: compiler completed with no errors; Console ground truth has
`compilationFailed=false`, zero current errors and zero current warnings. The scene
is clean in Edit Mode, study/bench/warehouse flags false, fps −1 / vsync 0 /
background false (including PlayerSettings), GPU Resident Drawer InstancedDrawing.
The task-owned ROS launch/master/endpoint and observer stopped; the task-owned
Editor closed cleanly with no scenes saved or discarded. Reusable reports/scripts
and the restore archive are retained; task script caches are removed. Source/input
hashes and a snapshot of acquisition source/config/scene bytes are retained.
`git diff --check` and final documentation/link inspection pass. No commit or push.

Subsequent density-study planning and new-chat preparation are documentation-only.
[PLAN](PLAN.md) now proposes 16/32/conditional 64 vertical layers, same-pose coverage
comparison and repeated passive performance/inference measurements. None has run.
The handoff refresh checks essential retained JSON readability, repository state
and absence of Unity/its Pipeline descriptor; it does not repeat runtime checks or
revalidate every historical input hash. Repair results above remain their original
measured evidence. No density-output folder or density acceptance result exists.

## Vertical LiDAR density study — 2026-12-12

Executed [PLAN](PLAN.md) after user authorization. **32 vertical layers improve
measured coverage but worsen the current passive workload; no promotion and no
64-layer experiment.** Cause 4 is partially improved, not eliminated. Causes 1/2
remain separate design work; cause 3's remaining physical/range limitations and
cause 5's endpoint reserve remain intentional. Neither completed sensing repair
was reopened. No aircraft motion, actual pickup/drop, hardware validation or
mission acceptance is established.

### Scope, tooling and retained evidence

New experiment `warehouse-three-lidar-32-v1.json` changes only ID and height from
`warehouse-three-lidar-housing-v1.json`. Horizontal columns remain 128; optical
mount/casing, 360°×90° FOV, 0.3–15 m range, 0.1 s requested interval, both cameras,
mass/inertia and all safety/map limits remain unchanged. Active
`warehouse-three.json` and the 16-layer candidate are unchanged.

New `StudyDensityVerification` observes distinct rendered frames with monotonic
wall/simulation/fixed clocks and performs evaluator-only pairs using the fixture's
existing rig/housing. It changes sampling synchronously, restores the configuration
in `finally`, and checks physical poses and independently transformed self bounds.
No duplicate housing or operating-aircraft teleport is introduced. Both maps reuse
identical, normally acquired camera depth/metadata under their original identities;
these cameras have their own visual acquisition poses, preceding the physics pair.
The composite is explicitly labeled and never submitted to live transport.
`PhysicsRangeCaptureVerification` now accepts configurable layers/paired moving
controls and optionally saves independent first-hit collider paths/distances.
`analyze_study_density.py` validates equal poses, geometry and query cells, traces
gains/losses, and summarizes the existing mapping/inference analyzers plus frames
and stage costs. `test_study_density.py` protects comparison/measurement failures.
No production sensing, mapping, motion, schema, topic or saved scene changed.

Ignored local evidence root:
`ROS1/build/front-sensor-verification/lidar-density-study/`.
It contains the dirty-source restore archive/baseline hashes, all attempted captures,
normal frame/physical traces, exact configurations, observers/graphs, complete
replays, controlled comparisons, scripts, summary and source/input hashes. This
is local evidence, not Git-backed; check availability on another machine.
Primary controlled reports: `loaded-pair-final/`, `unloaded-pair-final/` and
`final-moving-pair-0` through `final-moving-pair-7`. Earlier `*-analysis*` and
`moving-*-01` results retain their own revisions/poses and are not relabeled.
Exact collider exports were added after timed runs only to the diagnostic path;
the performance observer and production acquisition path remained unchanged.

### Controlled coverage and fresh baseline

A complete repaired 16-layer loaded window (`loaded-diagnostic-01`) has unknown
unions **892/14,522** at 0.25/0.1 m. Four-query counts are
717/830/722/696 and 10,425/14,033/10,377/10,407. Its usable-view/no-crossing subset
is **0/335** cells, replacing neither the old 514-cell report nor other windows.
This capture includes diagnostic work and is not a performance run.

The final same-pose loaded pair (`loaded-diagnostic-02/paired`) has the following
results. Query sets are exactly equal within each resolution; positive traversal
before the actual return minus the unchanged 0.1 m reserve witnesses every gain.
Counts overlap between queries; sum neither query totals nor mechanisms as unions.

| Grid | Query | Unknown 16 → 32 | Unknown → free | Free → unknown |
| --- | --- | ---: | ---: | ---: |
| 0.25 m | Forward | 831 → 802 | 31 | 2 |
| 0.25 m | Yaw | 928 → 877 | 55 | 4 |
| 0.25 m | Pickup direction | 813 → 784 | 31 | 2 |
| 0.25 m | Descent | 798 → 773 | 25 | 0 |
| 0.1 m | Forward | 11,978 → 10,957 | 1,101 | 80 |
| 0.1 m | Yaw | 16,467 → 14,602 | 1,963 | 98 |
| 0.1 m | Pickup direction | 11,966 → 10,901 | 1,145 | 80 |
| 0.1 m | Descent | 11,887 → 11,064 | 894 | 71 |

Loaded union: **1,005 → 949** coarse, with 62 gains/6 losses; **17,139 → 15,153**
fine, with 2,094 gains/108 losses. Of the controlled fine baseline's **3,288**
usable-centre/no-crossing cells, **1,659** are cleared (about 50.5%). No such
coarse target is present. The other 435 fine gains involve different earlier ray
terminations; they are not counted as cleared sampling-gap targets. Directions
shift rather than retaining every old ray. All four queries still block, with
zero occupied required cells. Blind views, body/casing/load obstruction, invalid
measurements and endpoint reserve remain; more rays cannot solve them all.

The final unloaded pair has 930 → 874 coarse unknowns (62 gains/6 losses), and
16,133 → 14,149 fine unknowns (2,092 gains/108 losses), clearing 1,657/3,288 targeted
fine gaps. Eight independently moving/rotating range-only control pairs also pass
exact same-pose comparisons at both resolutions. These small synthetic geometry
controls are distinct from warehouse coverage; no thin-object detection reliability
or missed physical obstacle is established.

Concrete example: fine cell `(318,492,33)` occupies ROS world
X [31.8,31.9), Y [49.2,49.3), Z [3.3,3.4) m. It was between sampled rays at 16
layers. The 32-layer beam `(20,89)` enters it at **2.272561 m**, then actually hits
`Warehouse A/Cardboard_Shelf/Cardboard B2/Cardboard_B2/Cardboard_B` at **8.729474 m**.
Its valid free segment ends at **8.629474 m** after reserve, well beyond the cell.
This measured line supplies missing evidence; no filled cone or invented depth
is used. The query union/window differs from the complete baseline above, so
3,288 and 335 are separate target sets, not a regression or causal comparison.

### Repeated full passive workload

Three loaded 30-second captures per density, fresh maps/nodes/observers each time,
in order **16,32,32,16,16,32**. Every run uses the normal warehouse fixture,
`study_mapping.launch loaded:=true map_radius:=4 accelerated_rays:=true
rgb_source:=package-view`, and real CPU HTTP inference. The graph contains only
rosout, endpoint, mapping, detection and the read-only observer; no motion node.
Observers bracket the full declared windows and natural source expiry. All six
physical captures pass, continuously attached/no contacts, maximum joint error
0.001020923 m. Each complete capture replays at both resolutions; all 48
query/resolution/run results still block, zero occupied required cells.
Unmatched hover-window counts are retained in each `live-*-grid-*/clearance.json`
and are not the causal coverage comparison above.

Settings: Unity 6000.6.0f1, Vulkan, GPU Resident Drawer `InstancedDrawing`, requested
60 fps, vSync 0, time scale 1, fixed step about 0.005 s, background enabled during
capture. AMD Ryzen 5 5600H/12 logical CPUs, RTX 3060 Laptop GPU, 15,833 MB system
RAM. Actual rendered-frame increments are one in the recorded windows; these are
rendered frames/s, not Editor update frequency. Native mapper, 0.1 m voxels,
4 m horizontal/3 m vertical bounds and six-second history remain unchanged.
Detector: Python 3.11.16, PyTorch 2.5.1+cpu, Ultralytics 8.3.195, local package
weights, CPU, confidence 0.25, image size 640, context scale 2, four intra-op/one
inter-op threads; inherited OMP_NUM_THREADS=1. These are newly measured baselines,
not transfers of historical workloads' timing acceptance. No forensic audit,
replay or unit/type check ran during the six timed windows.

| Run | Frames/s | Simulation/wall | Mapping max age | Mapping unready / samples | Stale rejects | Inference unready / samples |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 16 `live-16-02` | 2.934 | 0.888 | 0.785 s | 67/155 | 0 | 54/114 |
| 32 `live-32-01` | 2.177 | 0.705 | 2.138 s | 80/80 | 7 | 98/127 |
| 32 `live-32-02` | 2.916 | 0.865 | 1.322 s | 46/49 | 5 | 64/118 |
| 16 `live-16-03` | 3.059 | 0.897 | 0.739 s | 66/138 | 0 | 59/118 |
| 16 `live-16-04` | 2.981 | 0.873 | 0.748 s | 79/158 | 0 | 67/123 |
| 32 `live-32-03` | 2.623 | 0.817 | 1.296 s | 60/60 | 6 | 77/128 |

Both gates fail for every run; unchanged 0.5 s limits remain in force. Candidate
rejections report stale/future capture/transport, not setup/configuration faults.
All published metadata/sample inputs are received (16: 238/240/233; 32: 192/237/216),
but receipt is not successful integration. Per-source observed integration counts
and pending slots remain in the raw reports. They are sampled lower bounds, not
an exhaustive accounting of coalesced/replaced work or continuous availability.
ROS connector queue-full warnings occurred; their exact topic/stage attribution
is unresolved. Do not claim transport had no drops simply because study counters
match. No new freshness repair or threshold change follows.

The following ranges are across the **three per-run medians**, not pooled samples:

| Cost/progress | 16 layers | 32 layers |
| --- | ---: | ---: |
| Front capture | 98.20–119.71 ms | 110.75–130.91 ms |
| Package-view capture | 33.23–35.15 ms | 34.34–47.72 ms |
| LiDAR capture | 3.46–3.70 ms | 5.67–6.08 ms |
| LiDAR ROS decode | 2.12–2.20 ms | 2.14–2.45 ms |
| LiDAR integration | 96.33–106.56 ms | 176.48–178.11 ms |
| Mapping sweep | 52.29–129.87 ms | 253.79–420.07 ms |
| CPU inference | 262.93–284.12 ms | 271.21–288.03 ms |
| LiDAR achieved cadence (whole common cost window) | 2.90–3.05 Hz | 1.98–2.79 Hz |
| LiDAR binary payload/acquisition | 16,384 bytes | 32,768 bytes |

Per-source p50/p95/max capture, revisit, decode/integration; payload rate; mapping
age/sweep/snapshot; inference cost; and frame distributions are retained in
`live-*-report.json` and `comparison-summary.json`. For example, per-run LiDAR
integration p95 spans 180.03–197.40 ms versus 286.89–331.94 ms, and frame-interval
p95 spans 445.83–496.43 ms versus 491.33–700.16 ms. Inference cost distributions
overlap; there is no isolated detector regression claim. Top integration/acquisition
costs consistently increase, and candidate-only stale rejections plus reduced
frame/simulation progress make escalation to 64 unjustified. Absolute performance
is poor even at baseline. Exact allocation among CPU/GPU, map size, scheduling
and queueing remains unresolved; three repeats are not a general worst-case bound.

### Checks, attempt limits and continuation

Unity compilation passes. Final controls exercise both LiDAR/ToF near/inside-solid,
no-hit, external, self and immediately adjacent-external cases; all eight moving
16/32 pairs pass full independent angular/first-hit/optical/self checks, including
first/last rows rather than a hard-coded row 15. Loaded/unloaded final pairs each
pass 6,144 independent first-hit comparisons. Reused camera geometry/lifecycle
checks remain applicable: camera acquisition/render code was not changed.

75 focused sourced Noetic tests pass without skips, followed by **8 final density
tests** after the witness/cost validation additions (two new row/audit regressions).
NumPy 1.17.4 is verified in ROS `/usr/bin/python3`. Changed Python parses and final
`bash ROS1/scripts/run_typecheck.sh` reports 0 errors/warnings/informations.
No traversal implementation changed; its existing equivalence evidence is reused.
Final Console has compilationFailed=false, zero errors and one warning; retained
history includes existing obsolete-API/HDRP reinitialization warnings and live
queue warnings. No warning was hidden to claim a clean performance pass.

Attempt limits: `live-16-01` is a harness startup timeout caused by waiting on
buffered log text, before any Unity capture began. Its graph log is retained and
task-owned processes were stopped. Readiness now checks actual ROS registrations;
`live-16-02` is a separate completed baseline. First diagnostic captures have
completed physical reports but predate exact collider export; final `*-02` pairs
retain their own source revision and poses. The frame observer was adjusted to
begin during warm-up and dispose at reload before all six timed runs. An attempted
render-mode query used the wrong generic API and failed to compile as an eval;
public asset-property inspection then confirmed `InstancedDrawing`. This did not
change project source, mode or any timed run.

The focused same-agent review checks task-only changes against the dirty restore
archive, readability, unchanged producer/contracts, query equality, actual ray
witnesses, physical/return boundaries, rejected-input reporting and source/window
qualifications. It adds first-hit identity/distance and self-geometry equality
checks, with affected pair replays/tests rerun; unaffected timing runs are reused.
Final source/config/scene bytes and hashes, original/failed captures and
reproducible scripts remain local. Pre-study hashes establish unchanged production
acquisition sources; the final evaluator snapshot includes the later diagnostic
collider export. Per-run Editor binaries were not archived; the final source
snapshot is not claimed as a contemporaneous binary manifest for every run. Disposable task caches are removed. Final scene is clean in
Edit Mode, study/physics flags false, fps −1/vSync 0/background false, GPU mode
unchanged; task-owned graph, detector and Editor are stopped without saving scenes.
No commit/push or active configuration change.

**Recommendation:** keep 32 as an unpromoted experiment, do not test 64 under this
workload. Discuss bounded alternating/interlaced directions as a possible next
cause-4 experiment, with coverage losses/history/freshness constraints, before
implementing it. Coverage of blind/occluded space (causes 1/2), timing repair and
known-solid accounting remain separate. Preserve the completed repairs, expected
invalid-return semantics, 0.1 m endpoint reserve and 0.25 m movement margin.

## Warehouse HOLD and camera trials

2026-12-12, TwoWarehouseDelivery, actual saved start. Evidence under ignored
`ROS1/build/warehouse-mission/`. No bench teleport, fixture attachment or
movement through unknown space. Camera trials were passive and separate from
the ROS HOLD run. No motion approval, pickup or delivery has passed.

### Saved-start HOLD

With `warehouse_hold.launch` and the matching Editor profile, ROS ran one
motion controller and the endpoint. The profile omits the intent subscription.
Unity rejected a separate well-formed POSITION probe after STOP confirmation,
remaining stopped at the same target. The Rigidbody was dynamic with gravity,
legacy writer and package action components disabled. In `run01/hover.json`,
33 and 53 flight samples before/after a real course reset stayed within 1 cm
of ROS (34, 50, 3) m. Both intervals ended HOVER_READY with acknowledged
commands, same Unity session, reset 0 then 1, maximum sampled state age under 25 ms.
All 31 and 49 course observations showed no contact, attachment or delivery.
No travel limits beyond the existing bench protocol have been validated.

### Rendered camera trials

Each row uses a different physical assembly. These are independent unloaded
screens, so differences in counts cannot establish matched-cell gains.
The diagnostic is a 25 cm translation toward pickup along ROS +Y. It includes
a 25 cm margin, no dynamic stopping bound. Every layout keeps package-view.
A 4 m horizontal radius, six seconds of history and stride 4 were used.

| Capture | Camera layout | Unknown at 25 cm | Unknown at 10 cm |
| --- | --- | ---: | ---: |
| surround01 | Six outward views plus package | 1,203 | 14,701 |
| cross01 | Four opposing views plus package | 343 | 8,058 |
| corners03 | Eight total, balanced corner arrangement | 19 | 2,375 |
| corners04 | Eight total, revised lower positions and sampling | 16 | 2,262 |

The upper outward view returned no usable sampled depth. The first two corner
designs (`corners01`, `corners02`) failed motor headroom validation before
capture. Rebalancing the mount locations retained the 0.12 kg per-camera
assumption and original motor limits. The eight-camera aircraft weighs 4.96 kg
before pickup. All completed rows still block forward, turn, pickup-direction
and descent checks. Bench calibration targets are absent in this scene.

### Passive ROS and Unity

One 30-second capture per row, 4 m map radius, native traversal, CPU package
detector at 640 pixels with four intra-op threads and one inter-op thread.
The detector context scale changes whether it also processes a padded view.
Use `live0N-mapping.json` and `live0N-inference.json` for the exact windows.

| Run | Layout, grid, context scale | Mapping unready / sampled, max age | Inference unready / sampled, max age |
| --- | --- | --- | --- |
| live01 | crossview v1, 10 cm, 2 | 2/221, 0.556 s | 12/90, 0.524 s |
| live02 | crossview v1, 25 cm, 1 | 0/848, 0.412 s | 0/83, 0.225 s |
| live03 | corners v4, 25 cm, 1 | 0/744, 0.407 s | 0/84, 0.186 s |

All three observers bracketed the measured windows. No setup faults or
rejections. The last two passed sampled freshness and reported boxes in all
measured processed frames. Timing changes are confounded. Single-view inference
has no close-grasp validation. The Editor logged queue warnings, though ROS
received all 472, 505 and 808 depth inputs respectively. Startup is separate.
The full live03 acquisition replay reached 0.710 s with four unready samples.
Never assume readiness from a steady-window result.

For live01, extending replay history from 6 to 31 seconds reduced unknowns
toward pickup from 352 to 328 at 25 cm and 8,039 to 7,576 at 10 cm. For live03,
both histories left the same 16 unknowns at 25 cm. Full saved pixels with 31 s
history left six, matching a separate corners04 dense replay. Full pixel
processing is offline only. To reproduce from a sourced Noetic checkout,
use fresh output paths and compare the same input with and without overrides.

```bash
/usr/bin/python3 ROS1/tools/analyze_study_capture.py ROS1/build/warehouse-mission/live03 --map-radius 4 --map-resolution .25 --camera-stride 1 --history-s 31 --accelerated-rays --output /tmp/warehouse-report.json --clearance-output /tmp/warehouse-cells.json --summary
```

### Warehouse hitbox trials — 2026-12-13

At the saved start, the v5 aircraft occupies Unity body bounds
(-1.330, -0.753, -1.330) to (1.330, 0.522, 1.358) m and the gripper
(-0.520, -1.010, -0.135) to (0.520, -0.090, 0.135) m. Both passed the
snapshot overlap check in `hitbox01`. There was no payload. Grouping
`corners05` by the same roles gave matching bounds within 0.01 mm.
In `hitbox-edge`, a temporary 2 cm cube intersected no component colliders.
The snapshot check rejected it in an empty corner and at 1 mm overlap,
then accepted a 2 cm gap. It was removed before the next physics step.
All four common unknown cells fit inside the aircraft. Occupied evidence
and raw unknown counts remain unchanged by the classification.

Final-pose exposed unknown counts in the 4 m window, with zero occupied
cells in these queries. Columns represent body forward 25 cm, Unity yaw
45 degrees, ROS +Y 25 cm toward pickup and descent 10 cm respectively.

| Capture | Grid / stride / history | Forward | Yaw | Pickup | Descent |
| --- | --- | ---: | ---: | ---: | ---: |
| historical-boxes and hitbox01 (v5) | 25 cm / 1 / 31 s | 0 | 43 | 1 | 0 |
| hitbox01 (v5) | 10 cm / 1 / 31 s | 351 | 1724 | 337 | 249 |
| hitbox03 (v6) | 25 cm / 1 / 31 s | 1 | 40 | 4 | 1 |
| hitbox-live (v7) | 25 cm / 4 / 6 s | 3 | 67 | 5 | 3 |
| hitbox-live (v7), hitbox-v8, hitbox-v9 | 25 cm / 2 / 6 s | 0 | 36 | 0 | 0 |

The mixed-stride v10 replay (`--transport-sampling`, 25 cm, six seconds)
had 0, 41, 0 and 0 exposed cells respectively. A separate v9 diagnostic
using the last three frames per source showed one unseen cell (133,208,13)
for a 35 cm pickup-direction sweep. That length is a sensitivity probe,
not a measured stopping bound.

The nine-camera attempt in `hitbox02` failed motor reserve before capture.
V6 and v7 instead adjusted the upper right and upper left rear views
respectively relative to v5. V8 uses the v7 layout with stride 2 on the wire.
Replay uses all saved frames. Zero exposed unknowns here excludes dynamic
stopping and does not grant movement. The original sensor-only gate still
reports the four internal cells as unknown.

Passive ROS/Unity timing with CPU inference, 30-second captures. Counts
are unready publications over measured publications in each analyzer window.
See the corresponding `-mapping.json` and `-inference.json` reports.

| Capture | Mapping / maximum age | Detection / maximum age |
| --- | --- | --- |
| hitbox-live (v7) | 838/838, 1.973 s | 124/129, 0.610 s |
| hitbox-retry (v7) | 8/627, 0.559 s | 17/90, 0.290 s |
| hitbox-v8 | 10/459, 0.682 s | 27/96, 0.548 s |
| hitbox-v9 | 5/522, 0.592 s | 4/84, 0.228 s |
| hitbox-v10 | 0/546, 0.489 s | 3/90, 0.293 s |
| hitbox-small (v10, 320) | 0/544, 0.417 s | 0/87, 0.222 s |
| hitbox-repeat (v10, 320) | 14/571, 0.603 s | 2/90, 0.446 s |

V9 reduced package-view to 480×360, detector input to 416 and the requested
interval to 120 ms. V10 kept stride 2 only on upper-left-front, upper-left-back,
upper-right-back and lower-left-front. The other four cameras use stride 4.
All 816 v10 images arrived and all 87 processed detection samples in the
measured window contained boxes. The complete acquisition replay still saw
15 unready samples, including startup.

With CPU detector input 320, all 87 and 88 processed window samples
respectively had boxes. Package-view exceeded 0.5 s in ten repeat mapping
publications. Six heads exceeded that limit at least once. The runs had
no setup faults or rejections. One passing window is insufficient.

In `hitbox-repeat-sampled.json`, `pickup_sensitivity` adds the maximum
corner displacement for an attitude error to the 25 cm margin. At 3°
the 10 cm sweep has no exposed unknowns and the 25 cm sweep has one
(133,208,13). At 6° the same sweeps have 33 and 34. No attitude or
braking limit has been validated for this aircraft. No movement was sent.

Unity reported Vulkan memory pressure. After editor restart the first
attempt (`hitbox-fresh`) failed unloaded initialization before setup.
The retry improved timing but still missed the 0.5 s gate. V8 received
all 672 depth images with no setup faults or rejections. The package
camera took a median 86 ms after five samples, with 345 ms median
revisit and 603 ms maximum revisit. Detection ages describe publications
with a source stamp. Unavailable gaps count separately.

#### Small yaw replay

The two saved v10 snapshots `hitbox-small-sampled.json` and
`hitbox-repeat-sampled.json` under `ROS1/build/warehouse-mission/` gave
identical counts for the unloaded **box** at the saved warehouse start.

| Unity yaw from start (degrees) | 0 | 1 | 2 | 3 | 4 | 5 | 7 | 10 | 15 | 20 | 30 | 45 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Unresolved cells outside the fully contained set | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 4 | 6 | 12 | 28 | 41 |

The read-only Noetic calculation used each matching `assembly-geometry.json`,
the union of exported query states and the recorded root and attitude.
For each angle apply the negative ROS world-Z rotation as in
`study_clearance_export.py`, then call `AssemblyShape.swept_cells` with
the 25 cm margin and 25 cm cells. Count occupied cells everywhere and
unknowns outside `interior_cells` at the start. All requested cells had
exported states. These are independent sweeps from the same starting pose.
No views were acquired during rotation. The result gives no stopping
bound, guaranteed 7° limit or evidence of a complete series of turns.

#### Aircraft cylinder results

**2026-12-13. Keep the aircraft box for fixed-heading access.** Unity measured
29 aircraft colliders before grouping, including eight v10 housings. The
rotor proxies set the maximum horizontal corner distance at 1.880901 m.
Rounding out to millimetres gives radius 1.881 m and vertical bounds
−0.753 to +0.522 m about the root. Both recordings matched the configuration
hash and grouped aircraft and gripper bounds within 0.01 mm.

The saved scene in a batch Editor passed the initial overlap check. A 2 cm
cube tangent on +X was detected. The enclosing square (4.262 m wide with
margin) and separate gripper cleared the saved start to pickup transit pose
and eight diagnostic route segments through both entrances and aisles at
fixed heading. The first segment transitions from 3 to 2.8 m. This survey
excludes grasp descent, payload, tracking and braking. It supplies no map data.

Both [v10 replays](sensor-study.md#aircraft-cylinder-replay) rebuilt 16,520 free
and 483 occupied cells each. Every tested sweep had zero occupied conflicts
and four wholly internal unknowns. Exposed unknown counts matched across runs.

| Unloaded sweep from saved start | Box | Cylinder |
| --- | ---: | ---: |
| Stationary with 25 cm margin | 0 | 32 |
| Body forward 25 cm | 0 | 63 |
| Descent 10 cm | 0 | 38 |
| Unity yaw 7° / 10° / 45° | 0 / 4 / 41 | 32 / 32 / 32 |
| Pickup 10 cm with 0° / 3° / 6° allowance | 0 / 0 / 33 | 32 / 47 / 90 |
| Pickup 25 cm with same allowances | 0 / 1 / 34 | 35 / 49 / 94 |
| Pickup 35 cm with same allowances | 1 / 1 / 35 | 36 / 50 / 100 |

The cylinder removes aircraft yaw expansion but starts with a wider footprint.
The gripper still rotates. The box uses the existing conservative sampled
sweep. The cylinder uses distance to the level solid along the root's
axis-aligned bounds, padded for recorded tilt. Both add a rotation chord
for the declared attitude allowance. Extra travel is a sensitivity probe.
No stopping bound, continuous turn, loaded clearance or live timing was
verified. The warehouse lacks the bench calibration planes.

Unity compiled and completed the survey with existing obsolete API warnings.
Noetic ran 40 tests across cylinder, capture analysis, geometry and capture.
All passed. Project Pyright reported zero diagnostics. Reports under
`ROS1/build/warehouse-mission/` are `cylinder-survey.json`, `cylinder-small.json`
and `cylinder-repeat.json`.

### What still blocks motion

The [passive hitbox trials](#warehouse-hitbox-trials--2026-12-13) account
for the four internal cells at the saved start. Repeatable timing, clearance
during braking and controlled package contact remain unresolved. The v5
measurements below explain the original problem with component bounds.

The earlier candidate, `warehouse-corners-v5.json`, turns the lower left rear
camera toward the two remaining external cells. In `corners05` the 10 cm
pickup-direction replay still has 2,062 unknowns at stride 4. At 25 cm,
strides 4, 2 and 1 leave 8, 5 and 4 unknowns respectively. The full-pixel
result (`dense05.json`) has 1,480 free and zero occupied cells for that
query. Forward and descent also have four unknowns, yaw has 30. The four
common cells are the Cartesian product of ROS indices {135,136} × {199,200}
× {12}. They intersect the **starting** assembly. Any swept move that includes
this starting volume must resolve them, even before adding braking distance.
The v5 capture had four unready samples and a 0.648 s maximum required age.
Live timing of v4 does not transfer to v5 or to full-pixel processing.

Unity collider probes in `contact.txt` used the original vehicle in HOLD at
the same saved pose. At Unity root offsets (±0.125, 0.125, ±0.125) m the
points are inside the Drone collider. At (±0.24, 0.24, ±0.20) m the points
are outside all active non-trigger aircraft box colliders. These pairs lie
within the same four cells. The additional v5 housings are away from these
points. Neither a centre test nor the chassis box justifies treating these
mixed cells as entirely internal. The queries cannot be made safe by simply
subtracting the current envelope. A finer geometric treatment must still
prove clearance of each exposed portion and preserve occupied evidence.

There is also a separate, reproducible grasp conflict. In the warehouse
HOLD session, `Physics.ComputePenetration` evaluated virtual vertical approach
poses using the actual gripper proxy and resting package, without moving
either body. At 0.37 m mount-to-centre distance they are separated. At
0.35 m they overlap by 0.01 m, at 0.23 m by 0.13 m and at 0.22 m by 0.14 m.
The single open-gripper box spans the jaw gap. `FlightContactObserver`
counts contact with an unowned package outside the 0.22 m reach as a fault.
`PackageHandling` requires entry into that reach. A centred descent therefore
meets a forbidden overlap before pickup, even without adding clearance margin.
This was a geometric check, not an attempted grasp.

The 0.25 m general movement margin also cannot separate that proxy from
the intended package at capture. The [plan](PLAN.md#2-define-the-clearance-needed-for-one-movement)
requires contact-policy review before any relaxation. Retain the current
limits. A possible design for review is to represent the physical open jaws
separately and constrain intended contact to the selected package and actual
gripping surfaces. The approach, load/support separation at lift, release
and jaw withdrawal need independent negative controls for nearby objects,
misalignment, stale identities and failed attachment. No exemption, flight
permission or collision suppression was added.

**Follow-up, 2026-12-13.** The user selected [simple hitboxes and controlled
package contact](PLAN.md#hitbox-decision--2026-12-13). Separate jaw colliders
were an earlier proposal. The measurements above describe the previous
geometry and do not validate the proposed hitboxes.

Unity compiled with no errors. Two historical Console exceptions were the
rejected corner designs. Connector queue and offline disconnection warnings
were observed. The Noetic control and launch selection ran 87 tests, the
study selection 61, and the final replay/transport selection 67 (overlap
between selections). All passed without skips. Project Pyright reported
zero errors, warnings or information diagnostics. No full mission was run.

## Kinematic surround trials

2026-12-13, Unity 6000.6.0f1 and Noetic together in the saved
`TwoWarehouseDelivery` course. See [commands](operations.md#kinematic-surround-trials).
Retained trial directories below are under `ROS1/build/warehouse-mission/`.
The editor verifier samples the physical state independently of ROS. A bounded
exit is a measurement window only.

- `kinematic-base` (batch) and `kinematic-rendered` (rendered editor) ran
  the original combined depth graph with CPU YOLO 640. Both 30 s trials
  requested GO_TO_OBSERVATION and remained at (34, 50, 3) m with no contact
  or attachment. Both editor logs show the two-second normal-camera render
  timeout in DroneCameraPublisher. The new profile retries startup scheduling
  before its first assembly capture. Legacy defaults are unchanged.
- `kininematic-v10` and `kinematic-repeat` used eight cameras, native traversal,
  25 cm cells, 4 m horizontal radius, six seconds of history, CPU YOLO 320,
  context scale 1, four threads. From three seconds after the first setup
  receipt to the last trajectory feedback or reset, 430/430 and 360/360
  mapping publications were ready and screened a direct 10 cm step toward
  pickup. Maximum oldest-source ages were 0.346 and 0.374 s. Largest observed
  per-source acquisition gaps were 0.290 and 0.278 s. All 121 and 70 joined
  observations localized one visible surface. None supported a top-face grasp.
  Only STOP was published. The deliberate reset in the repeat cleared the
  queue, invalidated setup and ended the active mission with
  `course_reset_during_mission`. This is a negative test.
- At identity Unity rotation, measured v10 aircraft bounds relative to the
  root in ROS metres were approximately X ±1.330, Y −1.330 to +1.3585,
  Z −0.7525 to +0.5218. The gripper was X ±0.520, Y ±0.135,
  Z −1.010 to −0.090. These are unloaded bounds before adding 0.25 m
  clearance per face. The separate 0.10 m surface reserve applies to rays.
- The editor's `TwoWarehouseCourseVerification.VerifyNavigationSmoothness`
  passed the ordered queue, stale STOP, expiry, restart, reset, long-frame,
  occupied-corner and thin-wall probes (`first-stop/probe2.log`). The
  initial long-frame fixture used the pose before a preceding descent and
  correctly failed restart. The corrected probe uses the applied pose.
- `first-stop` reached ROS Y 50.099998 m with four connector/sequence
  interruptions. At 50 Hz the observer saw feedback gaps longer than the
  200 ms maximum segment lifetime. `stop2` used 25 Hz and four cameras per
  frame. One chain reached the same endpoint, STOP 35 was acknowledged and
  the queue was empty. After older evidence expired, cells (129,198,7)
  and (129,198,11) were exposed unknowns. The 26.15 s post-warm-up window
  had 13 unready mapping publications and one unavailable inference report.
  The next trial restored all due cameras per frame and changed only the
  lower-left-front camera yaw from 45 to 20 degrees in v11.
- `stop3` (v11, eight cameras) held at the saved start. The last diagnostic
  with blockers showed unknown cells (131,206,12) and (131,206,13). The
  configuration is retained in `stop3/configuration.json`.
- `stop4` (v12) restored v10 and added a ninth, left-facing camera.
  The aircraft reached ROS Y 50.099998 m with no observed contact. Four
  `sequence_or_connector_mismatch` reports interrupted the chain. The final
  feedback acknowledged STOP 66 with zero queued segments. In the 25.95 s
  window from three seconds after first setup receipt to last trajectory
  feedback, all 522 map reports were capture-ready. Of these, 236 reported
  an observed route and 286 reported that the start envelope was not
  observed free. The last blocker sample contained (129,198,7). All 120
  package estimates in this window lacked sufficient top-face samples.
  The physical verifier ended at its time limit without pickup or delivery.

These runs used the full-sweep rule. The logs establish separate timing and
clearance failures. They do not isolate the cause of each command rejection
or prove the [proposed directional rule](PLAN.md#which-cells-matter) would
admit another move. The ROS observer's `samples.jsonl` contains status,
setup, detections, candidates and trajectory traffic. It lacks the full
time-indexed occupancy grids needed to reconstruct clearance history.

### Directional clearance results

Local evidence is under `ROS1/build/warehouse-mission/axis1` through
`axis11`. Each run has a physical `profile.jsonl`, `ros.log` and
`grids/` with snapshots and `events.jsonl`. The persistent editor log
for runs 5–11 is in `axis5`. Use the last Unity feedback time as the end
of the live window. The ROS process can outlive the editor.

- **Matched replay.** The original full sweep in `axis1` reached STOP 75
  with interruptions. Eight-camera v10 SHA-256 was
  `4892c0b7960732e28d0a30d8fe9e0afca75b914c705744774e7278a73424cd25`.
  Replaying the same grids with latest preceding Unity feedback, 269 of
  271 old start-envelope holds allowed directional continuation. Two lacked
  valid feedback. The next 10 cm screened clear in all 269. This comparison
  preceded scheduling changes.
- **Timing.** Capturing two cameras per frame gave one clean stop in
  `axis2`, a stationary hold in `axis3` and only 5.12 cm in `axis4`.
  Pipeline sampled 130 ms and about 150 million triangles in `axis5`.
  Reducing depth-only effects and spectator effects alone still left
  `axis6` with a position feedback failure. Switching the spectator to
  follow with 25 m far clipping gave a 40 ms sample and 4.8 million
  triangles in `axis7`. These are individual samples. Sensor clipping,
  camera count and freshness limits stayed unchanged.
- **First stop.** Three fresh Play sessions and ROS graphs, `axis7–9`,
  reached STOP 35 at Y 50.099998 m in one chain each with no reported
  contact and empty queues. Some post-stop snapshots held for source age.
- **Continuation.** In `axis10` the second chain began about 7.2 seconds
  after the first STOP command. The preceding grid still showed both
  (129,198,7) and (129,198,11) unknown. STOP 69 confirmed Y 50.200001 m
  with an empty queue and no reported contact.
- **Access.** With the revised braking and queue checks, `axis11` reached
  STOP 588 at (34, 52.302418, 3) m. The 120 s verifier ended without
  contact, attachment or delivery. Cell (131,216,9) was unknown in the
  new leading slab. Offline replay of `1797141360.020252.npz` with the
  subsequent shortening change returned Y 52.391479 m. This endpoint has
  not flown. Of 730 candidate grasp estimates, six reported ready, 128
  lacked enough top samples and 596 failed top-face size or completeness.
  No stable grasp at the observation point was established.

The initial focused Noetic selection passed 137 tests. Later overlapping
selections passed 29 planner and goal tests and 84 clearance, control-loop
and trajectory tests. Project Pyright passed. Unity Pipeline compilation
passed and the editor executed the approach. The full suite was not run.
The earlier stops predate the final braking changes. The later queue
exception import, shortening and recording cutoff have no integrated rerun.

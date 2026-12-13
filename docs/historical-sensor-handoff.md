# Historical sensor evidence through 2026-12-12

These notes preserve the earlier LiDAR, housing and capture investigations,
including local evidence paths. The [active handoff](HANDOFF.md) supersedes
the instructions and status below.

The [recorded density results](verification.md#vertical-lidar-density-study--2026-12-12)
were the checkpoint before camera-only trials. Final loaded same-pose comparison: at 0.1 m,
1,659/3,288 targeted sampling-gap cells clear; total gains/losses are 2,094/108.
The coarse pair gains/loses 62/6. All queries remain blocked. Three normal passive
30-second loaded repeats per density show stale-input rejections in all 32-layer
runs (5–7), versus none at 16; median LiDAR integration rises from 96–107 ms to
176–178 ms. Both densities fail mapping/inference freshness. No active sensor
configuration, production sensing/mapping/motion, safety limit or scene changed.

New separately selectable config: `warehouse-three-lidar-32-v1.json`.
New evaluator: `StudyDensityVerification.cs` with `.meta`; analysis/regressions:
`ROS1/tools/analyze_study_density.py`, `ROS1/tests/test_study_density.py`.
`PhysicsRangeCaptureVerification` supports density pairs and independent collider
witnesses. [Study operation](sensor-study.md#vertical-lidar-density-comparison)
records APIs and commands. Ignored evidence root:
`ROS1/build/front-sensor-verification/lidar-density-study/`.
Primary controlled results: `loaded-pair-final`, `unloaded-pair-final`, eight
`final-moving-pair-*` folders. Passive reports are `live-*-report.json`, with
complete two-resolution replays, raw observer/frame/physical traces and source/
input hashes. `comparison-summary.json` preserves all six repeated measurements.
These are local/ignored artifacts; they do not automatically transfer with Git.

75 focused sourced Noetic tests pass without skips; 8 final density tests pass
after additional row/audit checks. NumPy 1.17.4 and required typecheck (0/0/0)
pass. Unity compilation, loaded/unloaded pairs and eight moving controls pass;
final Console has zero errors and one warning, with retained transport/engine
warning history. Initial `live-16-01` timed out on buffered-log readiness before
capture; its graph/cleanup is retained, and all six complete runs have fresh names.
Settings restore to clean Edit Mode, profile/study flags false, fps −1, vSync 0,
background false and InstancedDrawing. Task services are stopped; no scenes saved.

The fresh complete 16-layer diagnostic has unknown unions 892/14,522 and a
usable-view/no-crossing subset 0/335 at 0.25/0.1 m. The controlled snapshot above
has a different pose/window and target set. Never compare its 3,288 targets to
335 or historical 514 as a causal improvement/regression. The older camera and
physics-range repairs stay closed; preserve their evidence and intended physical
limitations. No permanent sensor count is selected.

`StudySensorRig.Acquire` now uses one `StudyPhysicsSnapshot` for physics-backed
LiDAR/ToF aperture checks, rays, source/root/body metadata and self bounds. Local
renderer corners are transformed at their owning Rigidbody's physical pose; the
separately jointed payload has its own pose. Unit-scale roots without nested
bodies are required; unsupported owners fail visibly. `StudyGeometryAudit.Capture`
also exports physics-based setup geometry after a moving control demonstrated a
visual-root discrepancy. Camera `CaptureSelfGeometry(stamp)`, visual interpolation,
render scheduler, schemas, topics, mount validation and all safety limits remain.

New reusable fixture: `Unity/Assets/Editor/PhysicsRangeCaptureVerification.cs`.
Ignored local evidence root:
`ROS1/build/front-sensor-verification/physics-range-pose-repair/`.
`summary.json`, `summarize.py`, `replay_repair.py`, `observe_protocol.py`, source/input
hashes, dirty-baseline restore archive and all attempted runs are retained there.
These artifacts are local/ignored, not Git-backed; check availability on another machine.

- `before-controls` fails the old producer's physics-mount assertion. Final
  `after-controls-03` passes eight deliberately moving/rotating interpolated
  acquisitions, source/root/optical/self/setup checks, both LiDAR/ToF boundaries
  and an external obstacle immediately beside the body. No rare-event wait is
  needed to expose the old metadata defect. Prior stationary grazing evidence
  remains under `invalid-return-diagnosis/`; its counterfactuals stay diagnostic.
- `live-01` and `unloaded-01` each pass 100 full-grid audits (204,800 independent
  first-hit comparisons each). Both grazing beams remain state 3; real casing
  invalids remain. Loaded: 166 regular captures, 118 physical samples,
  continuously attached/no contacts, joint error ≤0.000850201 m. Unloaded: 195
  captures, 157 physical samples, no attachment/no contacts. Aircraft/payload
  self bounds match independently transformed local corners.
- Actual passive ROS receives 166 metadata + 166 sample inputs, zero rejects or
  setup faults, all three sources integrated; 154 distinct integrations visible
  in status snapshots. Only rosout/mapping/endpoint were active, no detector or
  motion nodes. This protocol run includes audit workload and is not timing acceptance.
- All 46 focused Noetic tests pass without skips. Real producer bad mount/run
  metadata is rejected under existing tolerances. Production Python unchanged;
  no new typecheck claimed. Camera compatibility passes all 17 report groups,
  229 captures, 163 physical samples, continuously attached/no contacts.
- Complete `live-01` replay and exact four-query cell/state reconciliation pass.
  Unknown counts forward/yaw/pickup/descent: 788/927/799/772 at 0.25 m;
  11,717/16,122/11,673/11,558 at 0.1 m. Unions **988/16,704**, all queries blocked,
  zero occupied required cells. Different pose/window and corrected setup basis
  prevent a causal count comparison with earlier 893/14,838. Earlier cause reports
  remain historical; no new full forensic inventory or coverage gain is claimed.
- Keep attempt failures explicit: first fixture compile needed tuple names;
  `loaded-01` physically passes and runs 100 audits but its report serializer fails.
  Corrected `live-01` passes. Initial ROS test invocation skipped six imports after
  overwriting PYTHONPATH; corrected sourced invocation runs all 46 without skips.
- Final review adds optical-axis/nearby-external checks and reruns only affected
  controls. Final compiler/Console ground truth: no compile failure/current errors
  or warnings. Clean Edit Mode, profile flags false, fps −1/vsync 0/background false,
  GPU InstancedDrawing. Task-owned ROS services/observer stopped; task-owned Editor
  closed cleanly without saving/discarding scenes. Script caches removed.

### Earlier sensor decisions and explanation preferences

The user wants one plain-language topic at a time, tied to delivering in the Unity
scene. They questioned whether fine cells and the generic scan model are necessary
or appropriate; surround RGB-D replacement is now selected, but no specific camera
layout or clearance resolution is selected. Explain tradeoffs without treating
10 cm cells, more rays or physical
hardware selection as predetermined requirements. The laser-pointer/box explanation
belongs to the completed physics-pose bug, distinct from GPU camera ordering.

The five causes and the agreed disposition for each are:

| Cause | Decision / current status |
| --- | --- |
| 1. Required space outside sensor views | Add drone-mounted sensors, preferably RGB-D cameras, oriented to cover the required blind regions. Count and mounts are undecided; implementation and coverage verification are pending. |
| 2. Body/gear/package blocks the view | Add drone-mounted sensors at different viewpoints to see around the obstructions. Prefer RGB-D cameras; check unloaded and loaded coverage. Preserve physical occlusion; layout and verification are pending. |
| 3. Invalid measurements | Keep expected physical/range limitations: legitimate downward casing blockage and the inspected camera range/no-surface behavior. Do not float the sensing point above the casing or lower ranges to clear cells. The two LiDAR exceptions are a demonstrated physics-pose defect, repaired and verified in [recorded results](verification.md#physics-range-pose-repair--2026-12-12). Real casing occlusion remains. |
| 4. Gaps between sampled rays | 16/32-layer study complete: useful gains plus losses and increased cost. No 64 trial or promotion. The selected follow-up direction is LiDAR replacement with surround RGB-D and mission-based clearance-resolution selection; implementation has not started. No movement through unknown space is authorized. |
| 5. Mapper stops short of a measured surface | Intended protective behavior. Keep the 0.1 m endpoint reserve; do not shrink it to reduce unknown counts. This differs from the 0.25 m movement-volume margin. |

Known body/package volume accounting is a separate unselected proposal, not one
of those five sensor-path causes. Never silently exempt conservative bounds or
surrounding unknown space.

### Broader unknown-space diagnosis (before the physics-range repair)

The [fresh findings and proposals](DEBUG.md#current-checkpoint--fresh-causes-diagnosed-proposals-ready-for-discussion)
and [verification](verification.md#fresh-unknown-space-diagnosis--2026-12-12) preserve
the broader diagnosis. The exact historical coverage proposals were not selected
in that diagnosis; the later drone-mounted RGB-D direction is recorded above.
Use their side-view forward example as background if needed. Do not repeat
the completed camera repair or retained inventory work. Coverage solution trials,
timing repair, candidate promotion and flight remain outside the completed repair plan.

New ignored output root: `ROS1/build/front-sensor-verification/unknown-space-diagnosis/`.
`analysis.json` retains full query summaries/exclusive combinations and exact
representatives; `analyze_retained.py` reproduces them. `plot_forward.py` produces
`forward-explanation.png`, whose actual rendering was inspected. Older HTML viewer
layout remains uninspected. No ROS/Unity service was started or live state rechecked.

- Forward coarse query: 724 = 278 current-envelope + 86 additional zero-margin
  conservative sweep + 360 margin-only; 446 external in total. Exclusive causes:
  324 no ray, 86 self only, 191 invalid LiDAR only, 87 self/invalid LiDAR, 16 invalid
  camera only, 17 self/invalid camera, 3 reserve/self/invalid LiDAR.
- The pre-range-repair synchronized unions are 893/14,838. Mechanisms overlap; every query/cell membership
  is reconciled. New checks validate 171 input hashes and eight evaluator/scene
  hashes per grid, eight archived capture files, and 646/8,786 stored witnesses.
- Coarse no-ray union 365 has no usable-view centres. Fine no-ray union 6,751
  includes 514 with usable top-LiDAR centres (forward 167/yaw 463/pickup 131/descent
  122). Sampling changes cannot resolve the separate blind/occluded groups.
- Fresh union location: 806 centres below root, 69 whole voxels below package AABB.
  Forward: 645 and 36. Do not reuse historical 817/905 and 74/905 as fresh figures.
- Four coarse voxels are wholly inside conservative package bounds. Sensor-only
  replay supplies no known-solid free prior; distinguish that accounting question
  from the external sensing problem. Bounds, gripper regions and mixed voxels
  cannot automatically be exempted. No mapper defect or valid-ray integration loss
  is demonstrated by this trace.
- Analytic casing check supports below-minimum blockage for 176/178 coarse and
  280/282 fine distinct invalid-LiDAR witness beams, at 0.029781–0.059367 m. Beams
  `(15,119)` and `(15,8)` miss the ideal casing. Actual first-hit and camera NaN
  subtypes remain unknown; no new pose was used to relabel old measurements.
- Recommended proposal categories: first establish safe known-solid accounting;
  design complementary lower/side measurement origins while preserving package
  recognition; compare denser/interlaced top sampling for the fine-grid gap;
  resolve raw/first-hit details when selecting exact geometry/range. No exact
  mount, head count, hardware product, measured gain or accepted solution selected.
  Each option's tradeoffs, residuals and later acceptance tests are in DEBUG.

Discussion decision: preserve the LiDAR sensing-point/casing geometry. Residual
downward casing blockage is expected physical occlusion, not another bug. The
user rejects a floating sensing point raised independently above the casing.
Keep the corrected horizontal behavior and treat the downward blind region as a
constraint for complementary coverage proposals. No solution implementation or
trial is authorized by this geometry decision. The later invalid-return follow-up
above explains new reproductions; original samples still lack exact hit identities.

The user's agreed intended sequence is: explain why required cells are unknown,
then compare and discuss targeted solutions, before any implementation. They asked
what “inventory” means and found earlier visualizations difficult to interpret.
Use plain language: it is the list of cells, their locations, movement memberships
and recorded sensor-ray evidence. Start with one clearly labeled side-view example
from the fresh **forward 0.25 m displacement query at 0.25 m voxel resolution**
(724 unknown cells); then explain representative cause groups and check the other
queries and 0.1 m grid. The displacement and voxel resolution are separate values.
Unknown means missing evidence, not an observed obstacle. Do not overwhelm the
initial explanation with the full historical investigation or assume counts alone
make the cause clear.

The current reports already trace the 67-acquisition window. Reuse them; check
only missing details that distinguish concrete follow-up options if authorized.
In `study_unknown_diagnosis.py`, `unresolved_checks` can flag a missing
NaN subtype, LiDAR first-hit identity or self-component identity. That flag is not
by itself evidence of a renewed camera bug. Stored NaNs cannot recover these
details; any new unchanged-config probe describes its own acquisition/pose and
must not silently relabel old rays. Overlapping mechanisms are not additive cell
counts. Proposals must name the cause/region, expected valid evidence, physical
and workload tradeoffs, remaining uncertainty and a later acceptance test.

- Implemented `RenderedCaptureScheduler.cs`: preparation before normal scene
  processing, a subsequent public player-loop generation and guarded normal-camera
  `endContextRendering`; no private GPU flush. Nested/sensor-only renders cannot
  drain work. Coalesced requests revalidate identity; missing opportunities fail
  visibly after two seconds while the loop advances. Direct unsafe capture fails.
- Runtime package/clearance and optional rendered forward producers, plus Editor
  callers, use that boundary. Metadata belongs to acquisition, not queue time.
  Physical study supervision continues while waiting. Default physics-only
  navigation and range sensing remain synchronous. Own-body masking is prepared
  before GPU processing and restored per capture; spectator visibility is retained.
- Three loaded geometry/lifecycle sessions (`final-03`–`final-05`) pass, including
  all 25 historical directions twice, both cameras, analytic/interpolated-motion
  controls and physical checks. Historical-direction error is below 0.000023 m.
  Missing-render timeout/recovery passes. Later startup-preference restoration and
  at-acquisition deadline coalescing are separately exercised; hashes distinguish
  revisions rather than claiming identical source bytes for every run.
- Final actual runtime ROS check (`runtime-03`): 16 complete package bundles,
  30 clearance bundles, 14 shared acquisitions, no duplicate stamps or acquisition
  while disabled/disconnected. Matching poses/calibration and successful resume;
  maximum observer age 0.180797 s. Requested cadence is not a guarantee.
- Standard passive `live-01`: physical `exit=0`, 172 acquisitions, no rejected
  inputs/setup faults. Mapping has one unready sample at 0.534530 s; inference has
  three unavailable samples. Both timing gates fail. Cost attribution remains
  unresolved; keep all limits and corrected-housing promotion blocked.
- Fresh `fresh-loaded-01`: physical `exit=0`, 67 acquisitions. Coarse unknowns
  724/834/724/700; fine 10,557/14,348/10,548/10,567. Unique unions **893/14,838**.
  All four queries still block with zero occupied required cells. Both resolutions'
  exact query/union equality and all input hashes are independently checked.

Current ignored evidence root:
`ROS1/build/front-sensor-verification/capture-synchronization/`.
Use `fresh-grid-025/diagnosis.json` and `fresh-grid-010/diagnosis.json` for full
precision/membership/witnesses; their replay/clearance exports and a fresh coarse
HTML viewer are alongside them. Actual browser layout remains uninspected.
`fresh-reconciliation.json` records the independent checks.
`fresh-loaded-01-build-manifest.json` and `fresh-acquisition-source/` preserve exact
capture source/config/scene bytes; `final-source-hashes.json` records final code.
Retained scripts/reports and failed-attempt limits are indexed in verification.

The new evaluator accounts for static-batched mesh matrices/submesh ownership.
Far controls expose predictable rounding from the 1 mm camera near plane:
projection-derived bias is declared separately from the 0.1 mm bound. Historical
near-body directions retain the original bound. No shader/range change follows.
Do not silently relabel the old 35-cell report or old 905-cell viewer. Recovered
gear depths below the camera minimum remain invalid, and package hits do not clear
space behind the load. New/old inventory count differences are not paired-pose
proofs of the repair's coverage effect.

Read [project context](project_context.md) for ownership/contracts and
[study operations](sensor-study.md#warehouse-saved-start-capture) for APIs.
No new scheduler runner or serialized scene/prefab was introduced. No production
Python changed in this task; historical tests/typecheck were not rerun.

## Preserved loaded diagnosis evidence (historical)

Read the current [DEBUG](DEBUG.md) and
[dated results](verification.md#loaded-unknown-clearance-inventory--2026-12-12).
New reusable tooling: `ROS1/tools/study_unknown_diagnosis.py` and
`study_unknown_view.html`; tests `ROS1/tests/test_study_unknown_diagnosis.py`.
New ignored evidence root: `ROS1/build/front-sensor-verification/loaded-clearance-diagnosis/`.

- Historical primary config is `warehouse-three-lidar-housing-v1.json`; its capture
  remains `lidar-housing-v1/new-loaded`. Exact config bytes match. Original build/
  scene hashes were not embedded; the tool separately hashes current evaluator/
  scene and all retained inputs. Do not claim historical build recovery.
- `grid-025` / `grid-010` retain full `diagnosis.json`, replay, clearance export and
  input manifests. All retained query cells/states match. Unknown counts are
  730/839/738/710 and 10,674/14,343/10,658/10,681. Unique unions: 905/14,868;
  current-envelope unknowns: 279/3,437; external unions: 626/11,431.
- Complete inventory retains world bounds, body FLU positions, package-relative
  metrics, query memberships, independently indexed conservative components,
  containment/boundary/sweep/margin roles, views and exact pixel/beam witnesses.
  No cells were silently omitted. Camera near/far use optical Z.
- Recorded mechanisms overlap: coarse union 367 no-crossing-direction, 350 invalid
  LiDAR, 231 self terminations, 73 invalid camera and 4 endpoint-reserve cells.
  Fine union has 543 usable-view centres without a crossing sampled direction;
  reserve explains 203 cells. No traced valid ray reaches unknown space beyond
  the reserve. Historical invalid returns cannot recover all exact subtypes.
- Producer probes `probe-01`…`probe-09` are distinct complete stationary fixtures
  with separately labeled same-call snapshots. Their counts are **not** the
  primary retained-window counts. `probe-04-diagnosis` traces its 1,015-cell
  snapshot union and retains its historical 35 unresolved raw-zero/mesh-disagreement
  cells; the resumed probes below now establish a GPU synchronization mechanism.
  Actual attached-package self returns are demonstrated; no package hit is
  inferred merely from overlapping its conservative bounds.
- `probe-02` mesh results are invalid (unreadable-mesh assertions). `probe-03/04`
  use `MeshUtility.AcquireReadOnlyMeshData`, with front/back tests in 04;
  `probe-08` filters to visible enabled renderers and retains disagreement.
  `probe-05` culling toggle has identical before/after masks/values. `probe-06`
  registered its render observer too early (zero samples); `probe-07` records
  actual HDRP dimensions/projection matching declared K. `probe-09` reversible
  property-block CPU path also leaves both cameras identical. These are negative
  results, not source/safety repairs. All temporary settings were restored.
- **Producer diagnosis:** `probe-10`…`probe-20` and
  `depth-investigation/summary.json` retain the resumed investigation. Metric
  GPU/CPU readback agrees; the missing surfaces are absent in native depth.
  Updating only GPU `WorldProcessor.Update` by temporary reflection recovers all
  25 historical directions at a fresh same-frame pose. No supported permanent
  repair has been implemented. Preserve the original 35-cell report and collect
  fresh data after a tested capture-ordering repair; do not merely relabel it.
  Earlier property-block results did not disable GPU Resident Drawer.
  `probe-18`'s containing fixture fails `stop_timeout`; `probe-13` fails final
  report serialization. Strongest `probe-20` completes with 71 attached/no-contact
  physical samples and exact before/after poses. Reflection is diagnostic only.
- 60 focused Noetic tests pass; required production typecheck 0/0/0. Viewer mock
  DOM checks cover four queries, side/top, external filtering and slices at
  widths 320/736. Actual browser rendering remains uninspected. No new Unity
  production source/scene edits, sensor changes or flight in this diagnosis turn.
  These Python/typecheck results predate the resumed C# probes, which did not
  require new production Python checks.

Loaded visualization now available outside Git:
`/home/dzzz83/.codex/visualizations/2026/12/11/01a264ac-5713-7351-b456-d28b44aea1ce/loaded-unknown-clearance.html`.
It uses the corrected **complete loaded** retained capture at 0.25 m. The attached
package is explicitly labeled; assembly outlines are conservative projections and
cells are sliced. Full precision/witnesses remain in the JSON reports. Reload the
full visualize skill before updating it.

### Latest discussion: location of unknown space

The user still finds the loaded visualization difficult to understand and asked
whether the unknown space is mostly underneath the drone. Clarification: **817
of 905 unknown-cell centres (about 90%) lie below the drone root**, but only **74
whole voxels lie below the attached package's world AABB**. These statistics cover
the complete union of all four 0.25 m queries, including current-envelope cells;
they are not the count for one selected slice, one movement or external-only view.
The root is a reference point, not the underside of the physical body. Unknown
regions spread below and beside the assembly, including landing-gear and package
vicinity. Location alone does not establish a package shadow. Unknown means
missing sensor evidence, not an observed obstacle.

The latest loaded viewer selection was forward 0.25 m, top view, slice centre
0 m, external-only=true, cell 41, witness 0. This is presentation state, not a new
measurement. Any later explanation should begin with a simple side view and clear
body/package labels; improving that presentation has not been implemented or
accepted as a new task. See [viewer interpretation](sensor-study.md#interpreting-the-loaded-viewer).

### Visualization misunderstanding to preserve

The earlier inline visualization, `remaining-clearance-space.html`, used **unloaded**
old/new capture data. The user found it hard to understand and thought marker ②
was an attached package; it is the package camera. Clarification was given. Do not
claim those unloaded cells surround a real attached package. The loaded distribution
has since been measured separately, as summarized above. Default side/slice filters
can emphasize below-drone space; label their scope explicitly.

Visualization location outside Git:
`/home/dzzz83/.codex/visualizations/2026/12/11/01a264ac-5713-7351-b456-d28b44aea1ce/remaining-clearance-space.html`.
Controls/data consistency were checked with mock execution at widths 320/736;
actual browser layout was not inspected. Last selected state: corrected setup,
`startup_descent_010m`, side view, sliceIndex 136, outsideCurrentEnvelopeOnly=true.
Reload the full visualize skill before creating or updating a visualization.

## Implemented candidate and preserved behavior

- Optional per-head `housing_model` in Unity `StudySensorRig.Head` and Python
  `mapping/study_capture.py`. Missing/null/empty or `rear_box_v1` means old geometry;
  LiDAR-only `below_aperture_box_v1` means corrected casing. Unknown/model-kind
  combinations fail validation. Schema 1/topics/sample layout unchanged.
- `StudyMassProperties.HousingCenterFor` is shared by casing construction and
  COM/full inertia. Uniform box size `(0.12,0.04,0.04)`m retained; corrected center
  `(0,-0.04,0)` Unity sensor-local metres, 2cm below aperture at its top. Collider,
  renderer and mass agree; self/assembly exports use actual geometry.
- Candidate `warehouse-three-lidar-housing-v1.json`, matching ID, changes only
  configuration ID and top selector. Optical mount remains `(0,0.85,0)`, quaternion
  `(0,1,0,0)`, ideal 128×16/FOV 360°×90°/range 0.3–15m/interval 0.1s/mass 0.15kg.
  Both camera configurations and total assumed 4.39 kg aircraft / 1 kg separate payload
  unchanged. This is not a calibrated MID-360 simulation.
- **Active `warehouse-three.json` remains byte-identical to
  `warehouse-three-package-yaw0.json`, ID `warehouse-three-package-yaw0`.** Candidate
  is selectable separately but not promoted because the passive gate fails.
- `StudyModelVerification` adds independent COM/tensor and rotated-mount vectors.
  `StudyHousingVerification.Run(output)` is an async Play-Mode-only regression in a
  disposable local physics scene; caller owns outer session. Its `.meta` exists.
- `BeginWarehouse(configPath,outputPath,live=false,loaded=false)` supports independent
  jointed fixture attachment before measurement. It is not actual pickup. External
  flight reception remains disabled. No production mapper/detector timing changes.

## Results that establish the housing correction and its limits (historical)

Unity compilation and existing 52 mass assertions / 11,301 independent ray checks pass
(reused unchanged from earlier execution). Horizontal own-casing hits 1,431/3,600→0;
actual-grid casing hits 660/2,048→280. Downward casing blockage remains legitimate.
No body/rotor/load/obstacle suppression was added.

All 64 affected Noetic tests now pass without skips; project typecheck reports 0/0/0.
Container access recovered on resume, so the earlier `newuidmap` blocker no longer
applies to this session. NumPy 1.17.4 verified in Noetic `/usr/bin/python3`.

Eight complete-capture replays cover old/new loaded/unloaded at 0.25 and 0.1 m with
identical mapping policy. All four queries still block, zero occupied required
cells. Unloaded 0.25 m unknown cells: forward 929→795, yaw 1,075→892, pickup 972→772,
descent 877→738. Full windows differ slightly in hover poses. Loaded baseline has
three capture-only stale samples; do not infer equal-load live speed improvement.

New same-pose three-source snapshots isolate casing geometry: identical poses and
query cells, forward 176 unknown→free  / 34 free→unknown; yaw 258/68. Every lost cell
has a beam witness newly blocked by lower casing. Both camera finite arrays/masks
are identical (depth difference 0). Real detector target association 17/17 per
unloaded model remains verified; all 25 target-center depth pixels are finite in
each 17-frame set. This is not 3D localization, grasp or all-phase perception.

True loaded first-hit audit after attachment (`loaded-audit-02`) confirms old/new
casing hits 656→276 at that pose, clear 681→1,089. Aperture overlap checks pass for all
sources. Earlier paired files inside `old-loaded`/`new-loaded` ran before attachment;
keep them labeled as unloaded, rather than replacing their history.

## Live blocker and exact map equivalence

Two complete passive ROS/Unity runs with real CPU HTTP inference:

| Run | Mapping result | Inference result |
| --- | --- | --- |
| live-01, one diagnostic in-memory snapshot | 3 unready; max age 0.602726s, fail | 3 UNAVAILABLE; fail |
| live-02, normal supported launch | 0 unready; max age 0.486707s, pass | 3 UNAVAILABLE; fail |

No setup/identity/input rejections. Both become unready after natural source loss.
Successful inference outputs are fresh (peak ages 0.330288/0.363962s), but health
between outputs drops because last processed acquisitions exceed 0.5 s. Standard-run
gap ages 0.627779 / 0.572922 / 0.552405 s match `StudyDetectionNode.health` guard. Exact
source/render/transport/scheduling/inference contribution remains unresolved;
do not change timer/thresholds or blame casing/snapshot instrumentation without
isolation. Vulkan low-memory buffer warnings were observed after runs, a performance
risk without proven causality. Standard run is not a retroactive pass of live-01.

Actual live accepted prefix (81 integrations) replayed at cutoff 1797043245.006264
with same order/settings/bounds matches **zero differing cells**, 90,178 free / 3,739 occupied.
This is native 0.1 m / 4 m horizontal / 3 m vertical / 6 s history. It is not a claim that an
all-capture chronological offline map has identical scheduling or freshness.

## Evidence, reproduction and external state

Ignored local root `ROS1/build/front-sensor-verification/lidar-housing-v1/` retains:

- `old/new-{unloaded,loaded}/`: original complete captures, replays 0.25/0.1 and
  clearance JSON/HTML. `clearance-comparison.json` separates common-cell changes
  from changed query geometry. `checkpoint-summary.json` covers original captures.
- `loaded-audit-02/`, `paired-unloaded-02/{rear_box_v1,below_aperture_box_v1}/`,
  `paired-comparison.json`, `paired-loss-attribution.json`: matched geometry/depth
  and ray witnesses. Paired snapshots are evaluator-only, not complete sessions.
- `live-01/`, `live-02/` plus matching observer folders; reports
  `live-map-report.json`, `live-inference-report.json`,
  `live-02-map-report.json`, `live-02-inference-report.json` and health-gap JSON.
- `live-snapshot.json` plus `.npy`, `snapshot-equivalence.json`: actual accepted
  trace/cutoff and equality check. Audit wrapper writes the snapshot only on shutdown.
- Task-local `.py`, `.cs`, `live.launch` sources retain reproducibility; initial
  Edit-Mode scene-creation and diagnostic launch/path attempts failed before the
  corrected measured runs. Do not repeat obsolete invocations or overwrite evidence.
- `model/`, `ray-regression/`, `recognition.json`, approved plan copy.
  New tracked figure `docs/images/lidar-housing-comparison.png` inspected; caption
  distinguishes sampled directions and reconstructed invalid casing endpoints.

The normal sandbox could not write Podman runtime state on this turn; existing
Noetic access succeeded with escalated `distrobox enter`. No container was
recreated. Use sourced Noetic and workspace; `PYTHONPATH` includes package/python, tools,
tests/endpoint as needed. Tests: `/usr/bin/python3 -m unittest test_study_capture
 test_study_transport test_study_geometry test_local_depth_map
 test_study_capture_analysis -b`; required `bash ROS1/scripts/run_typecheck.sh`.
Normal passive launch: `roslaunch drone_sorting study_mapping.launch
 configuration:=<absolute candidate file> map_radius:=4 accelerated_rays:=true
 rgb_source:=package-view`, separate existing detector/observer, fresh graph per run.
Use exact file bytes on Unity/ROS. The audit `live.launch` wraps production mapping
with task-local recording; normal live-02 uses no wrapper.

Task-owned passive ROS launch/master, observers and detector were stopped after
repair verification. Last observed then: Editor in Edit Mode, scene clean,
study/bench/warehouse flags false, GPU InstancedDrawing, fps -1 / vsync 0 /
background false; compilation has no failures/errors; historical failed probes, evaluator faults and transport
warnings remain in Console history. No saved scene/prefab or safety limit changed.
Useful ignored evidence and the pre-repair source restore archive are retained;
disposable detector/plot caches are removed. The one focused self-review addressed
physical supervision, cancellation/prepared identities and startup restoration;
affected checks and the final publisher coalescing check ran as recorded above.
No commit or push requested.

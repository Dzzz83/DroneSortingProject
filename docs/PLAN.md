# Diagnose sensing gaps and propose warehouse sensor solutions

Status: **execution started; replay repair and initial measured-cell viewer implemented; investigation remains incomplete**.
Rewritten on 2026-12-11 after discussing the startup clearance failures. Preserve
existing work and remain on the current branch. Execution now includes replay repair and recorded-data export. Sensor settings
remain unchanged; further live/geometry/candidate checks are pending.

## Latest decision: correct the LiDAR model before adding coverage

The user-provided MID-360 image shows its optical dome above its casing. Our
single-point emitter plus rear box does not represent that intended horizontal
360-degree layout. The measured housing shadows belong to the current simulation
model; do not treat them as a verified physical sensor limitation. Hardware vertical
coverage, minimum range, beam pattern and exact aperture geometry are not verified
by the photo, and our grid/mass settings are still idealized assumptions.

The next candidate work, when requested, is to correct the LiDAR-specific aperture/
housing arrangement, preserving sensor mass/collision clearance and genuine drone
occlusion, then repeat the fixed startup queries before adding sensors. No exact
new model is selected or implemented in this documentation turn. A housing-ignored
trial would be explicitly idealized; hiding a mesh alone cannot remove collider
hits. Address geometry, self bounds and full inertia together, and use a distinct
model/config identity. The original results remain valid for their old model.

## Goal and definition of success

The immediate goal is to explain **why required movement space remains unknown**,
show the real gaps clearly, and propose evidence-based solutions. Determine which
problems belong to sensor placement/coverage, self-occlusion, sampling/depth,
replay/mapping, or the clearance representation before selecting a repair.

The ultimate objective remains a complete autonomous delivery in
`Unity/Assets/Scenes/TwoWarehouseDelivery.unity`:
Warehouse A → recognize/localize and physically pick up the package → travel around
static obstacles → Warehouse B → release the package stably and withdraw safely.
All environmental sensors must be mounted on the drone. Transit must stay in a
validated height band that requires detours; flying over the obstacles is not success.

Immediate acceptance requires:

- Reproducible replay using declared settings consistent with the live study.
- A visualization of actual required cells, evidence and sensor/vehicle geometry,
  with forward translation and turning examined separately.
- A cause table linking each significant unknown region to evidence, confidence,
  unresolved alternatives and a discriminating check. Approximate geometry or
  a cell-center projection cannot establish exact occlusion/whole-cell visibility.
- A short, ranked set of solutions, with controlled diagnostic results where
  practical, tradeoffs, remaining failures and a recommended next experiment.
  A precise negative result is acceptable; unexplained HOLD or a prettier diagram
  alone is not a complete investigation.

Completing this investigation does not establish safe motion or delivery. Full
success still requires real ROS/Unity flight, physical attachment through carry,
collision-free detours, band compliance, genuine DROP_DONE, detached settled whole-
package containment in B and safe withdrawal, without manual steering or resets.

## Starting configuration and evidence

Use the corrected active configuration
`ROS1/package/config/sensor_study/warehouse-three.json`, byte-identical to
`warehouse-three-package-yaw0.json`, ID `warehouse-three-package-yaw0`.
The original exact bytes remain in `warehouse-three-original.json`, ID
`warehouse-three`. Match exact configuration bytes on ROS and Unity and restart
the graph for a changed configuration; filenames alone are not source identity.

Mounts below use Unity root-local metres `(x,y,z)`: +x left, +y up, forward -z.
ROS world metres are `(X,Y,Z) = Unity (x,z,y)`, Z vertical. Use existing rotation
conversions; a coordinate swap alone does not convert quaternion/angular data.

| Source | Active mount/direction | Settings retained for the starting comparison |
| --- | --- | --- |
| Front depth | `(0,0,-1.4)`, forward/down 30° | 848×480, FOV 87°/56.484916°, optical depth 0.6–6 m, interval 0.2 s, mass 0.12 kg |
| Package RGB-D | `(0.95,-0.6,0.5)`, yaw 0°/pitch 60°, toward +Unity Z/down | 800×600, FOV 124.587073°/110°, optical depth 0.2–15 m, interval 0.2 s, mass 0.12 kg |
| Top LiDAR | `(0,0.85,0)`, fixed body mount | 128×16 ideal beams, FOV 360°/90°, Euclidean range 0.3–15 m, interval 0.1 s, mass 0.15 kg |

All three are required. RGB and depth come from the same package-camera
acquisition. Preserve declared camera stride 4 and range-state semantics initially.
Intervals are minimum delays, not achieved frame rates. Assumed sensor/housing
mass totals 0.39 kg: aircraft 4.39 kg, separate payload 1 kg. Physical sensor models,
noise and real hardware performance are not established by this ideal simulation.

### Confirmed results and remaining uncertainty

- Saved-start recognition is repaired: original view gave no boxes in 53 recorded
  frames; corrected active-file fresh capture gives target detections in 18/18
  frames, minimum confidence 0.981068. Phase/loaded recognition and 3D localization
  remain unverified. Preserve this result when evaluating coverage changes.
- Both clearance failures persist with the corrected view. At 0.25 m voxels using
  the live LiDAR policy, forward has 929 unknown cells (585 outside the current
  envelope); yaw has 1,075 (731 outside). Occupied required cells are zero.
  The 0.1 m replay also blocks. Counts across resolutions are not comparable volumes.
- Offline `analyze_study_capture.py` omits `clear_range_evidence`, defaulting false;
  live `nodes/study_mapping.py` sets true. Controlled replay proves this inflates
  unknown counts but is not the sole reason for either failure. Permanent repair
  of this mismatch is still pending.
- A required external point ROS `(34.875,49.875,2.625)` stays outside every head's
  angular view across all 70 corrected acquisitions. At the evaluated replay end,
  source ages are below 0.156 s, so source staleness does not explain that result.
- Self-AABB intersections suggest additional self shadows. Exact rendered/collider
  occlusion versus sparse sampling, invalid depth and external occlusion has not
  been apportioned. A nominal frustum does not prove usable sensing evidence.
- One original-view 4 m/native live mapping + RGB/inference run passed sampled
  timing (max publication ages 0.445483/0.204782 s). That result does not transfer
  to the corrected view or added localization/planning workload. Earlier timing
  failures remain valid for their own configurations.

[DEBUG](DEBUG.md) owns the current diagnosis. [Verification](verification.md#startup-clearance-diagnosis--2026-12-11)
owns dated results; [study operations](sensor-study.md) describes capture/transport.
Reuse [warehouse sensing research](research/warehouse-drone-sensing.md) and
[freshness research](research/sensing-freshness-budget.md) without assuming a
hardware capability that the implemented model does not represent.

## Clearance question and preserved contracts

The existing local planner uses A*. The rejected startup screens instead call
`maneuver_screen`/`AssemblyShape.swept_cells`; they are not failed executed routes.
A* selects a path; clearance checks the space occupied throughout a proposed action.
Do not replace the planner before diagnosing the observation/query mismatch.

Check the full body, rotors, sensor housings and attached load, plus justified
tracking/attitude and braking/abort reserve. Do not demand arbitrary surrounding
map cells. For forward translation this is a movement corridor; a turn sweeps
side/corner regions even if the root stays still. Distinguish actual solids,
conservative component bounds, current envelope, newly entered space, margin and
stopping reserve. Review unjustified conservatism with counterexamples; never
silently shrink geometry/margins or label external unknown cells free for a pass.

At saved startup the model's body forward is -Unity Z, while the pickup lies in
+Unity Z. Keep the existing body-forward 0.25 m and +45° Unity-yaw tests as repeatable
baselines, and add separately labeled pickup-directed translation and startup
vertical-descent queries. Passing body-forward does not prove mission progression.

Preserve these constraints throughout the investigation and later execution:

- All sensing stays body-mounted. Scene geometry may independently evaluate
  visibility/collision/target identity, but cannot enter live navigation or package
  localization as an oracle. Known mission goals remain permitted.
- Unknown/occupied required space blocks motion. Known self geometry cannot make
  unknown external space free. A diagnostic clear startup bay, if investigated,
  must be bounded, independently validated and explicitly labeled as an assumption;
  it contains no route geometry and is never reported as sensor-only clearance.
- No unsafe observation turn: inspect initialized stationary poses first. Physical
  scanning needs observed maneuver-plus-stop clearance before turning, not afterward.
- Keep acquisition timestamps, run/reset/source identity and finite history intact.
  Observation age remains 0.5 s, plan age 0.35 s and command lead at most 0.25 m.
  Six-second cell history and fresh-source readiness are different quantities;
  source freshness alone does not prove fresh regional clearance.
- Preserve one motion coordinator/command publisher, DeliveryGuidance phase
  ownership, PhysicsExecution/PhysicsRos/bridge expiry and STOP/reset safeguards,
  real package acknowledgements and Unity PhysX as sole movement integrator.
  No direct transform movement during measured flight or while carrying a load.
- `BeginWarehouse` currently keeps the saved scene/start and disables external
  flight reception. `BeginVisibility`/`BeginResponse` are bench fixtures, not
  warehouse trials. Do not accidentally teleport to the bench or enable movement.
- Candidate transit root band ROS Z 2.7–2.8 m (nominal 2.75) remains unvalidated.
  Saved startup is 3 m. Tracking/tilt/load/braking margins and guarded descent must
  be validated before adopting/enforcing the band. Pickup/drop exceptions must be
  bounded and cannot authorize overflight. Do not silently widen the band.

## Ordered work and verification

### 1. Make replay and the required-region query trustworthy

Ground the work in `ROS1/tools/analyze_study_capture.py`,
`ROS1/package/nodes/study_mapping.py` and production `mapping/{depth_map,study_capture,
study_geometry,clearance,local_planner}.py`. Preserve the original failing reports.
Reproduce the original and corrected-view comparisons before changing analysis.

Make replay explicitly use the live study's clear-range policy, and include that
policy and all map settings in its report. If retaining a legacy-policy option,
label it and exclude it from live-equivalence acceptance. Keep invalid camera
measurements unknown and self returns from clearing behind the body/load. Expose
configuration hash, source/code identity, resolution, map bounds, history, surface
margin, sampling, source ages and chosen maneuver/geometry margin in evidence.

Trace which cells the query requests. Validate coordinates, translation/yaw
conventions, attachment geometry and conservative bounds against independent known
poses. Explain any excess region with an explicit geometric bound. Quantify whether
unknown cells intersect current solids, conservative empty corners or newly entered
external space; do not simply exempt the entire current envelope.

**Verification/gate:** known LiDAR clear rays contribute their sampled free cells;
NaN/too-near depth, self shadows and unsampled gaps remain unknown; known occupied
cells remain blocking. Compare replay and live-map snapshots at the same acquisition
cutoff, with matched settings/source identities (or explicitly record unmatched
live validation as pending). Positive-clear and injected body/rotor/load/turn
conflicts give the expected result. Reproduce retained failures, reporting changes
caused by policy separately from sensor changes. Use existing map/geometry/clearance
and replay suites, adding a meaningful clear-ray-policy regression.

### 2. Show actual unknown regions and establish their causes

Extend reusable study diagnostics, starting from the retained `clearance-debug/`
evidence and `StudySensorRig`, `StudyGeometryAudit` and capture analysis. Produce a
recorded-data visualization with top, side and height-slice views, separately for
forward motion, yaw, pickup-directed travel and startup descent. Display actual
vehicle/housing geometry, apertures, calibrated views, sampled rays and map cells.
Toggle current/newly entered regions and margin; distinguish proposed stopping
reserve from a physically validated bound. Filter to required cells by default.

Use labels as well as colors for observed free, occupied and unknown; distinguish
reconstructed measurements, geometric approximations and conceptual illustrations.
A selected unknown region should show source/frame/time, why it is requested,
which sensors could geometrically view it, and what happened to their actual rays.
Export data with the views so a picture cannot hide its settings or uncertainty.

Classify regions using progressively stronger checks:

| Candidate explanation | Discriminating check |
| --- | --- |
| Outside angular view | Project region bounds through calibrated source poses across the actual capture window; distinguish centers, voxel extent and physical region |
| Near/far range exclusion | Compare optical-Z camera limits or Euclidean range limits with recorded valid/invalid states |
| Self or load occlusion | Match rays/depth to independent physical/rendered geometry at that acquisition pose; self AABBs are a screening proxy, not final proof |
| External occlusion | Identify the nearer sensed/evaluator surface; keep its shadow unknown |
| Sparse sampling or invalid depth | Inspect exact beam/pixel locations and return validity; use a separately labeled denser diagnostic to distinguish missed sampling from view/occlusion |
| Evidence handling or expiry | Trace the same acquisition through decode, filtering, traversal, fusion and expiry at a fixed cutoff; separate source age from cell age |
| Excess query conservatism | Compare requested cells with continuous component sweep, margin and independently checked poses; preserve safety with counterexamples |

Retain overlapping possible causes and an explicit unresolved category rather than
forcing every cell into one explanation. For each significant region, report volume
at a fixed resolution, count, location, actual occupied conflicts, primary/secondary
causes, confidence and a specific next check. Recheck the known blind point and
representative points inside nominal frusta. Do not infer that all side space is
unseen from one point or treat no observed occupancy as collision-free truth.

**Gate:** the user can see the measured missing regions and distinguish confirmed
causes from hypotheses. Every region that blocks the first useful maneuver has a
supported cause or a bounded check to resolve it. No unsafe motion is used to
obtain that evidence. Record remaining uncertainty honestly.

### 3. Compare targeted solutions with bounded diagnostic experiments

Turn the cause table into a small ranked experiment matrix. Each candidate must
name the region/cause it addresses, its predicted effect and its verification.
Do not begin another broad mount sweep or assume that three sensors are sufficient.
Prefer reuse of the current heads when they can cover the demonstrated gap without
losing another essential function; add a head if geometry shows that reuse cannot.

| Solution family | When to test it | Main tradeoff to measure |
| --- | --- | --- |
| Replay/filter/query repair | Evidence is discarded, misrepresented or unnecessarily queried | Correctness and retained obstacle/unknown rejection, not just fewer unknown cells |
| Mount or angle change | Required space is outside a view or hidden by the body | New blind regions, housing collision/COM/inertia, self/load shadows and package visibility |
| Wider vertical coverage | Angular analysis shows missing near-body elevations | Actual supported model/lens, sampling density at fixed beam count and processing cost |
| Denser beams/pixels or shorter usable near range | Ray/return checks isolate sampling or range as the cause | Model support, noise assumptions, throughput and thin-object retention |
| Additional side/downward sensing | Existing heads cannot jointly preserve package and required-region views | Count/mass/inertia, wiring/fusion, timing and residual occlusion |
| Staged observation/shorter intent | A useful first action already has observed sweep-plus-stop clearance | Progress, revisit/expiry, braking reserve and bounded no-progress handling |
| Explicit clear startup bay | Quantified startup deadlock remains | Added external assumption and exactly which first action it permits; separate from sensor-only results |

Test one meaningful factor at a time, with unique configuration/policy IDs and
frozen scene, poses and map settings. Do not change sensor, map resolution/history
and motion margin simultaneously. A changed sensor model must support its declared
FOV/near range; do not fabricate free evidence by interpolating between rays.
Any wider/dense ideal diagnostic is not an acceptance result for the original head.

Use retained replay for software-policy changes. Mount/FOV/sampling changes need
new actual Unity acquisitions at reproducible stationary warehouse poses. Extend
warehouse-specific capture cases as needed; existing bench phase APIs cannot stand
in for them. Diagnostic initialization is separate from a performed mission phase,
and never moves an attached aircraft assembly. Include unloaded startup and,
when relevant to a proposed solution, independent loaded poses and gripper/load
occlusion. Housing fit, source calibration and mass must be recorded.

For each candidate compare required-region free/unknown/occupied volume, confirmed
blind regions, introduced gaps, package detection/association and valid matched
depth, then source/processing ages and workload. Preserve the real detector and
same-camera RGB/depth identities; a ROI return does not prove recognition. Keep
false positives, absent/occluded packages and invalid near depth in the checks.
The 0.15 m grasp tolerance remains a future physical-feasibility requirement.
A good coverage picture cannot excuse stale observations.

**Gate:** evidence supports either a promising candidate or a precise remaining
blocker. Screen promising candidates with the actual combined ROS/Unity workload
at 0.1 m resolution, 4 m horizontal/3 m vertical radius, six-second history and
native traversal as the declared reference, not a universal optimum. Record
sensitivity variants separately. Repeat at least three fresh combined timing runs
for a recommended candidate, using complete windows and retaining failed runs;
localization/planning workload still needs inclusion before future flight acceptance.
Never admit flight on the basis of these stationary tests alone.

### 4. Deliver the diagnosis and recommended solution

Update [DEBUG](DEBUG.md), the existing [verification](verification.md) sections
and [study operations](sensor-study.md). Keep the main conclusion understandable:
which required space is missing, why, which solution addresses it, its cost and
what remains unverified. Include actual top/side evidence and a compact comparison
of the starting setup, proposed alternatives, failures and recommended candidate.

Rank by necessary coverage and preserved package capability, then timing, physical
feasibility and complexity. Do not select the fewest heads at the expense of a
required function. State whether each result is sensor-only, uses an assumed startup
bay, is replay-only, or is a new physical capture. Retain the original and corrected
baselines and all failed variants. If none works, identify the next targeted change
rather than declaring the task solved or running unbounded experiments.

**Deliverable:** a reviewable diagnosis and solution proposal with measured limits,
plus the next concrete implementation/validation step. The full-delivery milestone
remains open. Do not mark safe movement, all-phase perception or mission completion
from stationary coverage, pixel detections, A* output or COMPLETE alone.

## Follow-on work toward full delivery

These remain required after the immediate diagnosis/proposal milestone; no prior
requirement is waived by this rewrite:

1. Validate the candidate across actual pickup approach/alignment, loaded exit A,
   detour/turn, entry B, lowering/release and withdrawal. Implement same-camera
   package 3D localization/association using existing perception contracts.
2. Measure loaded/unloaded physical tracking, tilt, joint error, command delay and
   peak braking/abort excursion. Begin with a 0.25 m/s horizontal ceiling, not an
   assumed safe speed; consider at most 0.5 m/s only after lower-speed validation.
   Establish vertical/phase speeds from measurements, repeat final relevant boundary
   conditions at least three fresh times, and validate the proposed transit band.
3. Add guarded experimental mission/intent integration through the sole coordinator,
   reusing DeliveryGuidance, physical_delivery and package actions. The current
   bench's 20 m target/25 m travel limits need a separately validated warehouse
   operating region, not global enlargement. Preserve expiry, reset and STOP
   identities on both ROS/Unity sides. Reserve whole maneuver-plus-stop clearance,
   enforce guarded startup descent and phase/band limits, and HOLD/brake on stale
   data, lost approval, attachment change or failed handling. Test source loss,
   reordered/stale input, wrong-run acknowledgements and reset before useful flight.
4. Connect real mission sections promptly into a full autonomous run. Freeze scene,
   setup, policy, start/package and destination regions, speeds, height/phase limits,
   stop bounds and tolerances. Begin with a 2,100 wall-second mission bound and
   existing phase timeouts; justify revisions before a new acceptance cohort.
   Travel arrival requires within 0.25 m and physically stopped for one simulation
   second; handling retains its stricter validated tolerances. After one verified
   full delivery, obtain at least three fresh final-configuration full missions.
   Independently verify contacts, retained load, detour, band, actual release,
   stable containment and withdrawal. Manual intervention/reset/missing trace fails
   acceptance. An impassable/source-loss safe stop is required failure evidence,
   not a successful delivery. Optional sensor-removal studies come after success.

The diagnostic S-route, independent scene/collision observer and older direct-
executor studies never supply live navigation commands or free-space evidence.

## Verification, evidence and project maintenance

From the repository root, use the environment in [verification](verification.md#checks)
and component/test indexes in [project context](project_context.md). Production
edits belong in `ROS1/package`, not generated Catkin copies. Use readable-code
and project-verification during implementation and its single focused self-review.

| Change | Required focused verification |
| --- | --- |
| Replay, mapping, geometry/query diagnostics | Existing `test_study_capture_analysis.py`, `test_study_geometry.py`, `test_local_depth_map.py`, `test_clearance.py`, `test_clearance_diagnostics.py`; meaningful regressions for the changed behavior |
| Sensor config/capture/transport | Existing study capture/transport/visibility suites, production config validation, Unity compilation and actual source/frame/calibration/geometry checks |
| RGB/timing | Study detection/live-analysis suites; real detector and complete same-run capture/observer windows, including unready samples, source loss, rejections and faults |
| Flight/mission integration later | Affected perception/guidance/physics execution/launch tests, physical positive and failure cases, real ROS/Unity smoke/full missions |

Python changes require parsing affected files, sourced Noetic `/usr/bin/python3`
unittest with `-b`, NumPy verification in that interpreter and
`bash ROS1/scripts/run_typecheck.sh`. Unity/C# changes require applicable Unity
skills, project-pinned compilation and fresh compiler/Console inspection, then
affected fixtures. Shell changes require `bash -n`. Match topics/types, frames,
source ordering and run/reset/attachment contracts for integration changes.
Do not run unrelated checks or claim tests passed without successful execution.

Save fresh runs under ignored `ROS1/build/front-sensor-verification/`, with exact
source/configuration hashes, settings, poses/attachment, commands/versions,
complete captures/observers, actual-region data, images, metrics and conclusions.
Keep historical evidence immutable; label any derived new analysis and its policy.
Reject truncated/empty timing windows. Reuse earlier checks only while their inputs,
code, dependencies and conditions remain applicable. Do not promote an assumed
geometry/view model into measured hardware performance or universal latency bounds.

Before consequential edits retain a recoverable task checkpoint. Preserve unrelated
work and Unity .meta files. Stop only task-owned services, restore Play/profile/frame
settings after success/cancellation/failure, and remove disposable probes once their
useful evidence is retained. Update relevant existing documentation as behavior or
entry points change. Never reset the whole workspace or force-push for cleanup.

## Historical work and progress record

| Work | Current status |
| --- | --- |
| Updated scene integration | Complete within diagnostic scope; commits a947df0/b73021d |
| Corrected three-head warehouse startup capture | Implemented; passive, external flight reception disabled |
| Startup package recognition | Repaired/verified in active config; 18/18 fresh frames; later phases pending |
| Initial clearance diagnosis | Reproduced; view gap and replay-policy mismatch confirmed; exact residual causes incomplete |
| New step 1: consistent replay / query audit | Clear-ray replay repair implemented/tested; live snapshot equivalence and full query audit pending |
| New step 2: measured-region visualization / cause table | Actual-cell viewer and recorded-ray cause groups implemented; startup mechanisms confirmed; full visualization/calibration and other phases pending |
| New step 3: targeted solution comparisons | Housing/aperture correction discussed first; not implemented/tested |
| New step 4: recommended solution report | Pending |
| Guarded flight, all-phase perception and full delivery | Pending; no autonomous force-driven warehouse delivery demonstrated |

### Execution checkpoint — 2026-12-11

The initial original-view baseline, corrected startup recognition and subsequent
clearance diagnosis remain documented in
[warehouse baseline](verification.md#three-sensor-warehouse-baseline--2026-12-11),
[recognition verification](verification.md#warehouse-package-recognition--2026-12-11)
and [clearance diagnosis](verification.md#startup-clearance-diagnosis--2026-12-11).
This rewrite changes the next work sequence and preserves those outcomes/limits.
No new experiment, replay repair, sensor change or flight is performed in this
planning turn. Update progress with actual configuration/run identities on execution.

The removed PLAN_A results remain in
[scene-integration verification](verification.md#plan-a-scene-integration--2026-12-11).
The [historical physics/sensor plan](https://github.com/Dzzz83/DroneSortingProject/blob/b73021d03c89b1c15eeaf442f1bdcd3e4380ea5e/docs/PLAN.md)
and [completed scene plan](https://github.com/Dzzz83/DroneSortingProject/blob/b73021d03c89b1c15eeaf442f1bdcd3e4380ea5e/docs/PLAN_A.md)
remain in Git. The unresolved older 0.5442 s refactor publication-age outlier and
other configuration-specific timing failures remain recorded; no prior failure
is retroactively passed by a new view or this investigation plan.

Execution evidence is recorded in [replay repair and export](verification.md#clearance-replay-repair-and-measured-export--2026-12-11). No changed-sensor candidate or movement is accepted.

### In-view ray investigation — 2026-12-11

Latest steering requires diagnosis before further proposals. Recorded rays now
explain all 317/455 in-view forward/yaw external-unknown centers as self termination,
invalid near LiDAR or invalid camera directions, with overlaps. Repeated Unity probes
identify near housing obstruction and the rotor-collider sensing assumption.
Camera no-return/near/far rejection is isolated; a subsequent mesh-intersection
probe explains the sampled collider/render disagreements as rays missing actual
meshes inside conservative collider bounds. No sensor
settings changed or new solution selected. See [DEBUG](DEBUG.md) and
[ray evidence](verification.md#in-view-unknown-region-ray-diagnosis--2026-12-11).

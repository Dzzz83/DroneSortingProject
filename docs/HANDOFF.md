# Handoff: warehouse sensing and LiDAR housing correction

## Repository state

Source-base snapshot: 2026-12-11. Repository `/home/dzzz83/Documents/code/DroneSortingProject`,
branch `experiment/front-side-sensors`, HEAD `b73021d` (scene integration).
The user subsequently requested publishing the current source/configuration/docs
checkpoint to this same branch. Git history is authoritative for the resulting
publication commit; `b73021d` above is its scene-integration base. Sensor configs
and clearance exporter/viewer are included in that checkpoint; raw evidence under
ROS1/build remains ignored and local. Stay on this branch and preserve any later
worktree changes. Publication does not implement the pending sensor-model fix.

## Objective and latest user steering

Ultimately complete force-driven delivery in the updated TwoWarehouseDelivery
scene: Warehouse A → real pickup → navigate around static obstacles → Warehouse B
→ real release, stable containment and safe withdrawal. All environmental sensors
must be drone-mounted. Use a height band requiring detours, not obstacle overflight.

The immediate work is understanding sensing/clearance failures before choosing
solutions. User needed visual explanations of beams, meshes, colliders and housing.
**Latest correction:** user supplied a Livox MID-360 product image showing an optical
dome above its casing, permitting horizontal viewing around the casing. Our generic
box-behind-one-aperture model is inappropriate as a representation of that intended
360° arrangement. Its measured blockage is a simulator-model problem, not evidence
that a correctly modeled 360° LiDAR inherently loses those horizontal directions.

User proposed removing housing; discussion instead arrived at correcting aperture/
housing layout while retaining mass and collision geometry and genuine drone
occlusion. Hiding its mesh alone would not help physics raycasts. Ignoring housing
would be an explicitly idealized diagnostic, not a hardware-fidelity fix. No such
change has been implemented or accepted. The image does not verify vertical FOV,
near range, beam pattern, dimensions, mass or exact internal emitting origins.
Do not claim our 128×16/90° model is a calibrated MID-360 simulation.

This turn was documentation/handoff only. The user will give the next task in the
new chat; do not automatically launch experiments from this handoff. The natural
continuation, if requested, is the LiDAR aperture/housing model correction and a
controlled repeat of the same startup cases before adding sensors.

## Read first

1. [Project context](project_context.md): source map and essential ROS/Unity contracts.
2. [PLAN](PLAN.md): current investigation, constraints, gates and full-delivery backlog.
3. [DEBUG](DEBUG.md): per-ray findings, confidence and interpretation limits.
4. [Study operations](sensor-study.md#measured-clearance-export): replay/export usage;
   [housing-model limitation](sensor-study.md#lidar-housing-model-limitation).
5. [Verification](verification.md#in-view-unknown-region-ray-diagnosis--2026-12-11):
   measured outcomes and probes. Earlier scene, recognition and replay sections are
   linked from PLAN; no need to rediscover historical bench failures.

## Implemented and measured

- Scene/assets from source branch `feat/warehouse-map-update` commit `a9ac1a6`
  integrated and pushed in `b73021d`, after source checkpoint `a947df0`.
  Compilation/reference, 39 physical fixture and stationary ROS smoke checks passed.
  These did not establish autonomous flight on the updated course.
- Active `ROS1/package/config/sensor_study/warehouse-three.json` is byte-identical to
  `warehouse-three-package-yaw0.json`, ID `warehouse-three-package-yaw0`. Original
  bytes are preserved in `warehouse-three-original.json`, ID `warehouse-three`.
  Match exact config bytes on Unity/ROS and restart the graph after changes.
- Heads: front depth camera at Unity-local `(0,0,-1.4)`, down30°; package RGB-D at
  `(.95,-.6,.5)`, yaw0°/pitch60°; top LiDAR at `(0,.85,0)`, quaternion `(0,1,0,0)`.
  Exact lenses/ranges/sampling are in config and PLAN. All three required.
- Package-camera yaw225° excluded the actual target at saved start. Changing only
  yaw to 0° repairs startup recognition: original 0/53 RGB frames detected anything;
  corrected fresh active-file capture detects the target in 18/18, confidence
  >=0.981068, evaluator target-box IoU >0.5 through unchanged real HTTP detector.
  No all-phase recognition/localization/grasp success is established.
- `PhysicsFlightProfile` has explicit warehouse selection. `BeginWarehouse` retains
  saved scene/start, omits bench fixtures, adds study heads/RGB and composes mass
  before measured capture (after initial profile startup). Aircraft is 4.39 kg,
  separate package 1 kg. External flight reception stays disabled in warehouse
  mode pending admission. Session restores profile/frame/background settings.
- Replay now enables LiDAR clear-range evidence like live study; camera invalid
  depth remains unknown. Reports expose map settings/config SHA. Timing analyzers
  reject truncated steady windows. Original reports retain their original policy.
- `ROS1/tools/study_clearance_export.py` + `study_clearance_view.html`, invoked by
  `analyze_study_capture.py --clearance-output`, export actual cells and a standalone
  top/side slice viewer. This is an initial viewer, not complete ray/frustum UI.

### Current clearance and exact in-view causes

Corrected retained capture `warehouse-three-fixed-01`, 0.25 m voxels/4 m radius,
6 s cell history, live clear-ray policy:

| Query | Unknown cells | Outside current envelope |
| --- | --- | --- |
| Body-forward 0.25 m | 929 | 585 |
| +45° Unity yaw | 1,075 | 731 |
| Pickup direction +ROS Y 0.25 m | 972 | 628 |
| Startup descent 0.1 m | 877 | 533 |

Occupied required cells are zero; all queries still block. These were proposed
geometric screens, not attempted movements. Body forward (-Unity Z) is opposite
saved pickup displacement (+Unity Z). Source ages at replay end are below 0.156 s.
A* is the existing route planner; these diagnostic screens do not run A*.

For in-view AND in-range external-unknown centers, forward has 317, yaw 455.
Exclusive recorded-ray groups respectively: self-return-only 123/152; invalid
LiDAR-only 157/257; invalid camera-only 9/13; self+invalid LiDAR 24/28;
self+invalid camera 4/5. Every such voxel has sampled directions through it.
No unshortened valid measured ray reaches these unknown cells, so this remainder
is not demonstrated as a sampling-only, endpoint-reserve, expiry or integration loss.
Counterfactual extended rays were diagnostic labels, never free evidence.

Four nearby-pose stationary Unity probes repeatedly found top LiDAR:
660/2,048 rays hitting StudyHousing before its 0.3 m minimum; valid self hits include
Drone 262, Physics rotor swept region 100, Radio antenna 2. Recorded invalid states
come from too-near hits, not source loss. The old capture has roughly 658 invalid
beams per frame; retain differences, do not claim identical historical poses.
Camera invalid remainder reproduces rendered no-hit and near/far rejection. Original
NaNs collapse upstream reasons; probes expose mechanisms, not exact historical raw
pixels. Mesh audit resolves tested render-no-hit/physics-hit discrepancies: all
327 front/179 package rays missed actual child meshes inside conservative collider
bounds. No shader defect was established. Separate out-of-FOV gaps still exist,
including a point outside every head across all 70 retained acquisitions.

## Code boundaries and likely continuation

- Current problematic casing: `StudyMassProperties.HousingSize=(.12,.04,.04)` m,
  `HousingCenter=(0,0,-.04)`, sensor-local. `StudySensorRig` creates the same solid
  box for every head, including 360° LiDAR; nearest rear face is 2 cm from aperture.
  Mass/inertia assumes this box. A model correction must reconcile geometry,
  aperture/ray origins, self bounds, mass/inertia and clearance—not merely hide mesh.
- `StudySensorRig.Acquire`: Physics.Raycast includes all normal colliders; too-near
  LiDAR hit leaves range/state zero. Camera uses rendered RgbDepthCapture; shader
  zero/no hit and out-of-range depth normally become NaN. Do not turn all NaNs free.
- `FlightGeometry.AddRotorRegions` adds solid conservative collision proxies. LiDAR
  sees those colliders; camera sees mesh surfaces. This is an explicit sensor-model
  assumption needing evaluation, not proof of actual spinning-blade occlusion.
- Study input: `mapping/study_capture.py`; map/query: `depth_map.py`,
  `study_geometry.py`, `clearance.py`, `local_planner.py`. Existing code owns
  sensor ordering, timestamp/pose validation and unknown/occupied blocking.

Any future correction needs a new model/config identity, housing/source calibration
and loaded/unloaded self/clearance checks. Compare same scene/poses/policy, report
both lost and gained coverage, then actual combined timing. Preserve package-view
fix. No new head is selected yet. A hardware-specific model needs verified device
specs; the user image is only evidence of intended external layout.

## Evidence, verification and environment

Ignored local evidence under `ROS1/build/front-sensor-verification/` exists:
`warehouse-three-{start-01,live-01,package-yaw0-01,fixed-01}/`,
`clearance-debug/`, `clearance-plan-execution/`, `ray-diagnosis/`.
Last directory contains trace.json, in-view-trace.json, raw-depth/collider/mesh audits,
three later diagnostic capture folders plus new-capture, and diagnostic sources.
`required-cells-with-reasons.html` adds per-cell source/sequence/cause inspection;
its browser rendering has not been inspected. These files are local, not in Git.
A copy of the previous long handoff is `ray-diagnosis/handoff-before-refresh.md`.

Latest code checks: 36 Noetic sweep/map/replay/export tests pass, type check zero
diagnostics, changed Python parses and viewer JS syntax passes. Viewer browser UI
is unverified. Earlier 14 configuration tests and real detector replay passes remain
scoped to startup recognition. One original-camera 4 m/native live run passed map/
inference publication ages 0.445483/0.204782 s; do not transfer it to the corrected
view or added workload. Historical 0.5442 s refactor outlier remains unresolved.
No tests/experiments were rerun for this documentation-only handoff refresh.

Use sourced Noetic in `distrobox enter --name ros-noetic` with `/usr/bin/python3`,
NumPy 1.17.4 last verified. Source `/opt/ros/noetic/setup.bash` and the prepared
`ROS1/build/linux-camera-workspace/devel/setup.bash`; add package/python, tools and
relevant tests/endpoint paths as documented in verification. Python changes require
`bash ROS1/scripts/run_typecheck.sh` and affected tests with `-b`.
Unity 6000.6.0f1/Pipeline CLI commands must target this checkout and follow skills:
`unity command ... --project-path /home/dzzz83/Documents/code/DroneSortingProject/Unity --caller plugin --skill unity-pipeline`.
If closed, `unity open /home/dzzz83/Documents/code/DroneSortingProject/Unity --until-ready --timeout 180 --format json`.
Host Unity/Noetic commands have needed sandbox escalation; no package upgrades needed.
Read helper scripts before running them; avoid global process cleanup.

No task-owned detector/ROS launch/recorder processes found at handoff refresh.
Last Unity check: Editor left open, Play false, scene clean, both profile flags
false, fps -1, vsync 0, runInBackground false. Recheck before mutating, not assumed
current. Sensor/diagnostic work was local until the later explicit publication request.
No branch switch or new experiment is part of that publication.

## Remaining gates

Full source/plane calibration, live snapshot equivalence, all-phase RGB/depth package
localization, changed-view full workload timing, measured stopping/abort and
tracking bounds, guarded startup descent, transit-band enforcement, warehouse
operating region, mission adapter/admission and real full delivery remain unfinished.
Proposed transit root ROS Z 2.7–2.8 m is geometric only; saved start is 3 m and old
mission settings still use 3 m. Do not silently relax the band, safety limits or
unknown blocking. Keep one ROS motion publisher and Unity PhysX integration;
preserve run/reset/STOP/expiry and real pickup/drop acknowledgements. No scene
oracle, hardcoded route, manual intervention or fixture attachment counts as full
mission success. Stationary diagnostics cannot authorize an observation turn.

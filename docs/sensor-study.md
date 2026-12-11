# Configurable sensing study

This opt-in capture/replay and passive live mapper were implemented under the
previous physics/sensor study. The rewritten [PLAN](PLAN.md) reuses these components
for a proposed three-head warehouse experiment; that experiment has not started.
The existing capture/mapper supplies no navigation permission. Production decoders,
launchers, freshness limits and saved scenes remain unchanged.

## Operation

Use Unity 6000.6.0f1 with graphics enabled and the installed CLI/Pipeline. Save any
scene edits and stop Play first. Offline capture needs no ROS launch, detector or endpoint.
Configurations in `ROS1/package/config/sensor_study/` include front-camera tilts
0/15/30/45/60 degrees, range-only, a three-head combination and a package-facing
camera. These are unranked ideal-model examples; [verification](verification.md)
identifies the runtime evidence for each tested configuration.

Invoke `StudySensorCaptureVerification.Begin(configurationPath, outputPath, loaded)`
through Pipeline `script eval`, using absolute paths and a fresh output directory
under `ROS1/build/front-sensor-verification/`. For example, replace `/repo` with the
absolute checkout path:

```bash
unity command --project-path /repo/Unity script eval --caller plugin --skill unity-pipeline 'StudySensorCaptureVerification.Begin("/repo/ROS1/package/config/sensor_study/combined-30.json", "/repo/ROS1/build/front-sensor-verification/my-study-run", true);'
```

The fixture selects the physics profile before Play, disables network startup and
undeclared sensor publishers, initializes an unloaded aircraft 3 m above the bench
floor, then establishes the controller/bridge origin. It adds a rendered floor,
calibration wall and placement support. The loaded option positions only the
unattached package before normal gripper attachment. No attached assembly is
teleported during recording. After stabilization/warm-up, all heads remain active
for at least five wall seconds and five captures per head. Nominal intervals are
minimum delays after capture completion; achieved revisit times are measured.
Frame stalls never cause fabricated backdated captures. This short window is a
functional capture check, not a sustained workload or worst-case latency bound.

Wait for `capture-result.txt` with `exit=0`; early cancellation/failure retains a
failed result. Play ends automatically and the fixture restores its prior profile,
frame-rate, VSync and background settings. Stop Play manually to cancel. End the
study before starting another profile; no saved scene or asset is created.

In the sourced Noetic environment and repository root, with the documented Python
paths from [verification](verification.md#checks):

```bash
/usr/bin/python3 ROS1/tools/analyze_study_capture.py ROS1/build/front-sensor-verification/my-study-run --output ROS1/build/front-sensor-verification/my-study-summary.json
```

Replay requires successful completion, every recorded sample file and a physical
trace covering the acquisitions. Inspect `calibration_passed` (1 cm fixture-plane
tolerance), per-source wall/floor sample counts, source ages/revisit intervals,
`unready_samples_after_startup`, attachment and joint error. No sampled floor
points means no floor calibration evidence for that head. The independently known
wall/floor/support geometry is evaluator-only; it never enters the evidence map.
Support occlusion is excluded from floor comparisons. The timing calculation
includes acquisition/capture cost, excluding file serialization, live transport,
planning and execution. It cannot close the production sensing timing gate.

## Static phase visibility

`StudySensorCaptureVerification.BeginVisibility(configurationPath, outputPath, phase, approachDistance=3)`
initializes one independent physical hover for `PickupApproach`, `GripperAlignment`,
`LoadedLift`, `DropSupport` or `ReleasedWithdrawal`. It does not perform the mission
transition. Lift/drop cases use the normal jointed fixture load; others leave the
package unattached. The approach package defaults to 3 m ahead; the optional
2–6 m distance places its wall 2 m farther away. At 5 m, the downward-85
camera has no package-region samples; the side-oblique candidate has samples.
These results apply only to the tested initialized poses. Alignment initializes above the package at the existing gripper
capture offset. Drop/withdrawal cases add a 2 × 2 m,
0.5 m-high support. No attached body is teleported during recording.

The file `visibility-fixture.json` declares the case. Each `physical.jsonl` frame
also contains evaluator-only package/gripper/support/diagnostic-region bounds in
ROS warehouse metres. These never enter sensor observations, ROS setup payloads,
map integration or movement decisions. Replay associates targets by wall timestamp
and requires the same simulation frame as the acquisition.

```bash
/usr/bin/python3 ROS1/tools/analyze_study_visibility.py ROS1/build/front-sensor-verification/my-phase-run --output ROS1/build/front-sensor-verification/my-phase-report.json
```

The report separates external and self endpoints in each region, plus actual ray
segment crossings. Both endpoint and segment comparisons use a declared 2 cm
collider/renderer tolerance. Counts are diagnostic samples, not object recognition
or surface-area coverage. Final region counts use the existing 0.25 m offline
map resolution, with free/occupied/unknown states. No surveyed-bay or current-self-
volume prior is applied; unknown own interiors are therefore included. Known
region bounds never convert unknown space to free, and these diagnostic boxes
are not audited motion/stopping sweeps. Yaw replay additionally partitions
unknown sweep cells inside/outside the current conservative assembly envelope.
This diagnosis never treats that envelope as a free-space prior: its boundary
voxels and open corners of component bounds may include unsensed external space.
Both offline analyzers accept
`--map-radius` (default 8 m) and `--map-resolution` (default 0.25 m), and record
both. To compare bounds at the live voxel size, explicitly use
`--map-radius 4 --map-resolution 0.1`. Existing reports retain their declared
0.25 m offline resolution; neither default nor live resolution changed.

`combined-manipulation.json` combines the existing front, LiDAR, ToF and manipulation
heads. `downward-85.json` changes only the manipulation camera's body pitch to
85 degrees, preserving its assumed lens/range/sampling. `downward-ranges.json`
combines that camera with LiDAR and ToF. These are unranked geometric candidates;
all configured sensors and assumed masses count. `side-oblique.json` adds an
unranked side mount `(0.95,-0.6,0.5)` with yaw 225/pitch 60 degrees. Its
wall/floor calibration and five initialized phase replays pass. It has
package-region returns at both tested approach distances, 3 m and 5 m.
The single/four-head comparisons
must not be treated as a sensor-count restriction or hardware validation.
`oblique-top.json` pairs the same side camera with the existing top LiDAR
(assumed aircraft mass 4.27 kg, separate 1 kg payload) to investigate their
complementary lower/upper views. It is an unranked candidate, not accepted sensing.

For a changed mount, `BeginCalibration(configurationPath, outputPath)` moves the
unattached package beyond the full sensing sphere plus mount offset and a 5 m
extent margin, then uses the normal independent wall/floor replay. For cameras
the sphere includes the optical-depth far corners using both FOVs; ray sensors
use Euclidean maximum range. This corrects the previous optical-Z/Euclidean
parking mismatch. Both downward and oblique plane checks pass in their tested
poses. A downward camera may supply floor calibration without seeing
the wall. Phase observations do not by themselves prove a collision-free approach,
pickup, release, withdrawal or complete live processing workload.

`BeginVisibilityChallenge(configurationPath, outputPath, challenge, lateralOffset=0)` initializes
one loaded hover with `LowPost`, `BodyHeightBar`, `Overhang` or `ThinPost`
two metres ahead. The optional Unity-X offset is bounded to ±0.2 m and recorded
separately for pixel/beam alignment sensitivity. `ThinPost` has a 0.02 × 2 × 0.02 m
collider; its evaluator target excludes 0.1 m at each vertical end so floor
returns near the base cannot count as thin-post ROI endpoints.
The low post is 0.15 × 2 × 0.15 m with its base on the floor; the body-height bar
is 3 × 0.15 × 0.15 m centered 0.1 m above the root; the overhang is
3 × 0.2 × 1 m centered 0.65 m above the root (Unity X/Y/Z dimensions).
These are ideal geometric visibility checks, not technology response models or
performed avoidance. `visibility-fixture.json` identifies the challenge;
each physical frame supplies a `challenge_obstacle` evaluator target. The same
visibility replay reports sampled returns and unknown space without inserting
its known bounds into the map. A missing per-frame challenge target fails replay.

## Capture contract, version 1

The file transport is an offline directory. `configuration.json`
freezes a named configuration and its declared sources. Every source has a unique
ID, kind (`camera`, `lidar` or `tof`), required flag, body-relative Unity mount
position/quaternion, sampling dimensions, FOV, range and nominal capture interval.
Unity body axes are X right, Y up, forward -Z; a head's optical axes are local
X right, Y down, Z forward. Positive downward tilt points toward body -Y.
The initial models are ideal geometric models. ToF zones are **single pencil
rays at zone centres**, with zero angular support; they do not certify a cone or
fill gaps. LiDAR is a declared angular grid, not a calibrated device scanner.
Camera depth is rendered optical depth; invalid/out-of-range pixels remain unknown.
The configuration's `minimum_range`/`maximum_range` bound optical Z for cameras
and Euclidean ray length for range heads.

Each acquisition produces JSON metadata and little-endian float32 samples.
Depth is written as endian-correct blocks, preserving the previous BinaryWriter
bytes (including NaN/signed zero) and CreateNew collision behavior.
Metadata includes configuration/source/frame identity, sequence, UTC acquisition
time, simulation time, Unity session/reset, actual sensor and body poses in ROS
warehouse metres `(X,Y,Z) = Unity (x,z,y)`, calibration, loaded state, and same-capture
self/load bounds. Rotations are normalized ROS optical/body quaternions, not a
component swap of Unity quaternions. Camera samples are optical Z depth with NaN
invalids. Range samples are ray lengths with separate states: 0 invalid, 1 surface,
2 explicitly clear to maximum range, 3 self return. Invalid distances use zero.
Only sampled rays are evidence. Self endpoints terminate rays without revealing
space behind the aircraft/load. Renderer bounds conservatively classify camera
self endpoints; they are not an audited maneuver envelope.

Replay validates the frozen source calibration, mount against the captured body
pose, run/reset, timestamp, sequence and sample semantics independently per source.
A required source that is absent, unhealthy or stale fails aggregate readiness.
Combining asynchronous captures uses the oldest required acquisition time; it
never restamps an older observation. Even successful replay readiness is only
capture readiness, not motion admission. No external geometry or ground-truth
package pose enters mapping through this format.

## Live transport contract

The live study uses the existing single ROS-TCP endpoint, with separate study
topics so production fixed-mount validation stays unchanged. Initial ROS/Unity
runs integrate all declared heads, but fail freshness; see
[verification](verification.md#live-study-transport--2026-12-11).

| Topic | ROS type | Meaning |
| --- | --- | --- |
| `/drone/study/capture` | `std_msgs/String` | Version-1 acquisition record plus exact UTC seconds/nanoseconds, source/frame/sequence and SHA-256 of the original selected configuration file |
| `/drone/study/samples` | `sensor_msgs/Image` | Same source frame and exact acquisition stamp as its metadata; native binary samples; ROS owns the header sequence |
| `/drone/study/setup` | `std_msgs/String` | Current configuration hash/ID, Unity session/reset, attachment state and own assembly geometry; repeated once per second, with no external layout |
| `/drone/study/status` | `std_msgs/String` | ROS-only acquisition readiness, per-source integration sequence/time/cost, receipt counts, finite evidence counts and rejection/setup faults; never movement approval |

Camera transport selects original pixels `(0, 4, 8, ...)` in both dimensions and
sends `32FC1` optical Z, preserving NaN invalids. Metadata retains the original
dimensions and intrinsics; the receiver reconstructs only that sparse pixel grid,
without interpolating unknown pixels. The stride is explicitly declared and must
divide both original dimensions. Range heads use `32FC2`: Euclidean range followed
by the exact integer return state (0/1/2/3) as float32. Invalid ranges are zero;
clear returns terminate at the declared maximum. Both image formats are top-down
and declare byte order/row step.

Pair metadata and image by source frame and exact seconds/nanoseconds, never
arrival order. Noetic's `rospy.msg.serialize_message` overwrites Image header
sequence with a shared-topic transport counter; metadata retains the per-source
capture sequence for ordering. Reusing a capture stamp is rejected. The exact
stamp join remains integer based even when floating-point UTC seconds round.
Four incomplete pairs and one completed slot are retained per head; replacement
does not refresh acquisition age. Reject wrong configuration hash/run/reset,
layout, pose or return semantics before integration. A missing required source
must hold readiness. Only accepted observations refresh source health. Setup data
describes the vehicle, not sensed environmental geometry. The startup bay remains
an offline diagnostic export; live transport does not yet carry or consume it. No study
sensor publisher gains movement authority from this transport.

In the sourced Noetic environment, build the existing workspace after adding the
node, then start the passive graph:

```bash
catkin_make -j2 -l2 -C ROS1/build/linux-camera-workspace
roslaunch drone_sorting study_mapping.launch loaded:=true
```

The default configuration is `combined-30.json`; pass `configuration:=/absolute/file.json`
to select another. `map_radius` declares the horizontal local mapping radius in
metres (default 8); the current 4 m sensitivity is a distinct workload/coverage
experiment, not a change to resolution, sensor sampling or freshness limits.
The optional `accelerated_rays:=true` selects the Catkin-built CPython traversal
helper; false remains the NumPy default. A requested missing helper fails startup
rather than silently claiming acceleration. Build it in Noetic with Python
development headers (`python3-dev`) and the normal Catkin build above; no NumPy
C API or extra runtime library is required. Explicit Debug/Release build flags
are retained; an unspecified build mode optimizes only this helper with `-O2`.
The helper returns the same bounded union of actual ray voxels, including tied
faces and clipped window exit; no interpolation or cone fill occurs.
Status records `map_settings` (0.1 m live resolution, selected radius, 3 m vertical
radius and traversal backend), and timing replay rejects settings changes within a run. Unknown space
beyond that window remains blocking. The Unity fixture and ROS node must use the same original
file bytes and attachment setting. Start a fresh node/map for every Unity run;
changed setup latches unready. Invoke `BeginLive(configurationPath, outputPath, loaded)`
instead of `Begin` through the same Pipeline command. It registers study topics
before explicitly connecting ahead of physical warm-up, avoiding an intentional
ten-second disconnected telemetry backlog. Setup and study captures begin only
after warm-up/attachment, with 15 seconds of
stationary data. Stop the task's ROS launch after Play completes. This graph
starts no motion coordinator, mission or detector; it cannot establish complete
perception workload acceptance. Captures are also saved, so measured workload
includes recording cost.

`BeginLiveLoss(configurationPath, outputPath, source, loaded)` withholds only the
named source's transport after five capture seconds. That head still acquires
and saves data; other heads continue publishing. Use live status to verify source
expiry without restamping it. `capture-result.txt` reports the physical capture
fixture result, not transport acceptance; inspect live diagnostics independently.

Record each `/drone/study/status` message as JSONL with
`received_utc_s` and the decoded `status` object, then evaluate the completed
capture and that recording together:

```bash
/usr/bin/python3 ROS1/tools/analyze_study_live.py ROS1/build/front-sensor-verification/my-live-run ROS1/build/front-sensor-verification/status.jsonl --output ROS1/build/front-sensor-verification/live-report.json
```

The analyzer pins the capture session, matches integrated source sequences/stamps
to retained acquisitions, and verifies the independent physical trace. It starts
its steady window five seconds after first readiness and ends at the earliest
last required-source acquisition. A never-ready run instead starts five seconds
after first acquisition and remains a failure. Stale ages are recomputed from
integrated stamps even when the ready-only age field is null. Empty windows,
missing required heads, unready samples, setup faults or input rejections cannot
pass the observed publication check. Natural acquisition shutdown is reported
separately. This is sampled status evidence; it neither observes continuous ages
between messages nor covers RGB/detection or motion admission.

`BeginLiveRgb(configurationPath, outputPath, source, loaded)` additionally reads
RGB from that same configured camera render, saves native top-down `.rgb` bytes,
and publishes `/drone/study/rgb` (`sensor_msgs/Image`, `rgb8`). It adds no sensor.
Metadata declares `rgb_encoding`, and setup declares the single `rgb_source`.
Frame and integer seconds/nanoseconds match the original depth acquisition;
RGB retains native dimensions while mapping depth retains its declared stride 4.

Select the matching `rgb_source` in the passive launch to start
`nodes/study_detection.py`; start the existing host detector separately with its
normal model/settings. For example, in the sourced Noetic environment:

```bash
roslaunch drone_sorting study_mapping.launch loaded:=true configuration:=/repo/ROS1/package/config/sensor_study/oblique-top.json map_radius:=4 accelerated_rays:=true rgb_source:=package-view
```

`/drone/study/detections` is ROS-only `std_msgs/String` diagnostics/pixel boxes.
The receiver joins RGB to the validated depth/metadata acquisition using exact
source stamps, ignoring ROS-rewritten image transport counters. It bounds four
pending RGB frames and one completed depth capture, retains only coherent work,
and validates config/run/reset/mount/lens/order before inference. Detector replies
must echo the source capture sequence and contain finite bounded pixel boxes.
The 0.5 s check runs again at publication; stale results lose their boxes and
health becomes unavailable after source expiry. A changed setup latches unavailable
until a fresh node is started. No acquisition time is replaced with receipt time.

After recording, inspect both the mapping and inference traces; a successful
physical `capture-result.txt` alone is insufficient:

```bash
/usr/bin/python3 ROS1/tools/analyze_study_detection.py ROS1/build/front-sensor-verification/my-live-run ROS1/build/front-sensor-verification/detections.jsonl --output ROS1/build/front-sensor-verification/detection-report.json
```

Record detection messages as JSONL objects with `received_utc_s` and `detection`
(the decoded message). The inference analyzer checks saved RGB byte counts,
physical coverage, processed acquisition/box identities, ages and health holds.
It reports empty/never-processed windows as failures. Timing analyzers now require observations to bracket their declared steady window;
truncated healthy prefixes cannot pass. Independently inspect gaps as well. A run stopped before its
last acquisition cannot count as full workload acceptance.

This opt-in path measures RGB acquisition/transport and real detector inference
alongside mapping. It does not yet perform 3D localization, grasp estimation or
sensor-guided manipulation and cannot establish complete perception or mission
acceptance. `PROCESSED` means a fresh inference completed, including an empty
box list; it is neither package recognition success nor movement permission.

## Limits

Sensor housings participate in occlusion/contact geometry. Their composed mass
and inertia are checked reference assumptions; complete motion/stop bounds remain
unaccepted. Loaded captures use a fixture-attached
physical joint, not a sensor-guided pickup. Material response, stereo matching,
ToF multipath/interference and hardware accuracy are not modeled. Moving readiness,
guarded navigation and whole-job sensing sufficiency remain unverified.

## Mass, geometry and diagnostic motion

The current examples declare assumed complete sensor/housing masses of 0.12 kg
for a camera, 0.15 kg for a range head and 0.02 kg for sparse ToF. Each is modeled
as a uniform 0.12 × 0.04 × 0.04 m housing centred 0.04 m behind its aperture.
This generic layout is inappropriate as a model of the discussed dome-above-case
360-degree LiDAR arrangement; see the [current limitation](#lidar-housing-model-limitation).
These are controlled reference assumptions, not real-device specifications.
`StudyMassProperties` adds those masses once to the original 4 kg aircraft,
computes the weighted COM and full parallel-axis inertia, and represents its
principal moments and orientation. The 1 kg jointed package remains separate.
`ConfigureStudyModel` applies the clone only during unloaded initialization;
saved reference settings and default profiles remain unchanged. The controller's
rate/gyro calculations and force allocation account for the composed model.

`model-audit.json` records actual assigned mass, COM and inertia.
`assembly-geometry.json` records all enabled non-trigger solids, including rotor
swept regions, gripper proxy, housings and the separate load. Conservative boxes
are expressed in Unity body coordinates; replay converts them to ROS body FLU.
They are collision geometry, never sensor free-space evidence. A changed shape,
attachment or mass invalidates affected screening and response results.

`BeginYaw` captures continuously through eight force-driven yaw headings and
braking/settling. Its fixture-only collider survey first verifies a clear sphere
enclosing the assembly plus 0.5 m reserve; excessive drift/contact fails the run.
`startup-bay.json` records only that bounded sphere, static-world assumption,
configuration and session/reset identity. It never grows with travel. The map
keeps finite sensor history; occupied observations override the prior. Replay
reports sensor-only and prior-assisted screening separately, so successful yaw
inside the surveyed bay is not evidence that a sensor layout observes the maneuver.

`mapping/study_geometry.py` encloses intermediate translation and shortest-SLERP
rotation with bounded sampling error. Projection tests reject irrelevant corners
of rotated component world AABBs. Clearance still requires occupied/unknown space
to be resolved; a continuous containment proof may cover only the required solid
inside the surveyed bay, without labeling boundary-crossing voxels free. Its
current 0.25 m margin is a screening assumption, not validated dynamic admission.

`BeginResponse` characterizes 0.5 m/s body-forward or body-right travel in a
separately surveyed capsule, with every declared source active. It records peak
root excursion from brake initiation through settled stop, alongside final pose,
speed and wall/simulation time. The analyzer compares that peak with the physical
trace independently. Earlier reference tables used final displacement after
settling; those smaller values are not peak stopping-clearance bounds. Fresh
response repetitions are recorded in [verification](verification.md#sensor-mass-geometry-and-response--2026-12-11).
Their measured speeds do not establish a worst-case stop bound at exactly the
requested ceiling. Response replay also reports measured braking tilt, cross-track
deviation relative to initial horizontal velocity, and height deviation. These
are per-probe observations, not accepted worst-case tracking/attitude bounds.
Complete live delay/transport checks, phase visibility and
changed-model motion acceptance remain unfinished. The reference numerical core
has been rechecked. Those earlier bench runs exceeded the freshness limit; the
separate warehouse baseline below has one sampled timing pass, with movement
and complete-workload acceptance still open.

## Warehouse saved-start capture

`StudySensorCaptureVerification.BeginWarehouse(configurationPath, outputPath, live)`
opens the course in explicit warehouse physics mode, retains saved aircraft/package
poses and course geometry, and excludes bench floors/walls/teleports. Use
`ROS1/package/config/sensor_study/warehouse-three.json`; package-view RGB is required.
This unloaded stationary diagnostic keeps external flight command reception disabled.
`live=false` saves RGB/depth/range locally; `live=true` additionally publishes them
for the existing passive graph, with `loaded:=false`, the exact configuration and
`rgb_source:=package-view`. Start a fresh graph per run and record both health topics
through the end of acquisition. Sensor mass is composed before measured capture;
initial profile startup precedes the composition. No mission launcher is supplied yet.

Final-pose replay reports forward/yaw screens even without a yaw fixture. These
screens grant no motion permission. Bench plane-calibration ROIs do not intersect
the actual warehouse: `calibration_passed=false` there is not a measured calibration
error. Run dedicated plane calibration separately before claiming its acceptance.

The saved-start recognition fix
`ROS1/package/config/sensor_study/warehouse-three-package-yaw0.json` changes only
package-view yaw from 225 to 0 degrees. Use its exact bytes for both Unity and ROS
when evaluating it; the original three-head baseline remains available as `warehouse-three-original.json`.
The active `warehouse-three.json` is now byte-identical to the named yaw-0 file,
with configuration ID `warehouse-three-package-yaw0`. Restart the study graph
when changing from the original configuration; match file bytes on both sides. See
[recognition diagnosis](DEBUG.md) for the 0/53 versus 18/18 HTTP replay comparison
and the remaining phase/depth/timing checks. No live timing acceptance transfers
from the original camera direction to this candidate.

## Measured clearance export

Replay now uses the passive live study's `clear_range_evidence=true`, retaining
NaN/invalid camera depth as unknown. Reports include all map settings and the
configuration SHA-256. Older reports retain their original policy; do not compare
them as if the ray policy were unchanged. Live snapshot equivalence is still pending.

From the project root in the sourced Noetic environment:

```bash
/usr/bin/python3 ROS1/tools/analyze_study_capture.py ROS1/build/front-sensor-verification/warehouse-three-fixed-01 --map-radius 4 --clearance-output ROS1/build/front-sensor-verification/clearance-plan-execution/required-cells.json --output ROS1/build/front-sensor-verification/clearance-plan-execution/replay.json --summary
```

The optional export creates JSON and a sibling self-contained HTML view of actual
required cells: top/side slices, current-envelope filtering, cell state/coordinates,
component bounding boxes and projected source positions. The JSON preserves the
source poses and query endpoints. It covers body-forward 0.25 m, +45 Unity yaw,
warehouse pickup direction +ROS Y 0.25 m and startup descent 0.1 m. These last two
are saved-start diagnostics, not generalized goal selection or executed flight.
The queries use a 0.25 m geometric margin without an established braking reserve.
This first viewer does not yet display actual sensor rays/frusta, cause selections
or exact surface occlusion; component outlines are world AABBs. A colored cell is
measured map evidence, not a universal visibility or physical-clearance guarantee.

## LiDAR housing model limitation

StudySensorRig currently uses the same rear housing box for cameras and LiDAR.
StudyMassProperties defines its 0.12 x 0.04 x 0.04 m size, center (0,0,-0.04) in
sensor-local metres, mass composition and inertia. Physics range sampling hits that
box; a rearward horizontal ray meets its near face 2 cm from the aperture, below
LiDAR minimum range 0.3 m. Four stationary probes find 660/2,048 top directions
blocked inside the minimum range. This result measures current simulator geometry.

The user showed a MID-360 image with its optical dome above the casing. It supports
correcting our aperture/case arrangement before interpreting this shadow as real
360-degree hardware behavior. It does not calibrate vertical FOV, range, beam
pattern, mass or precise ray origins. No specific hardware model has been implemented.
Do not present the current 128x16/90-degree head as a validated MID-360 model.

A future correction must preserve physical mass/collision geometry and genuine
body obstruction while locating/modeling the sensing aperture appropriately. Merely
hiding housing rendering does not remove physics hits. An ignored-housing comparison
is an explicit idealized diagnostic, not a physical-model fix. Use a distinct model
identity, recompute geometry/self bounds/inertia and repeat the same captured cases,
recognition and complete workload checks. No correction or new experiment ran as
part of the handoff refresh; movement remains disabled in warehouse capture mode.

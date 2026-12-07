# Handoff for a fresh chat

Updated 2026-12-07 after checking documentation against the local working tree
and retained evidence. Start with this file, [project_context.md](project_context.md),
[LIMITATIONS.md](LIMITATIONS.md) and the latest [front-sensor results](verification.md#front-only-closed-loop-placement-experiments).
Apply global/project `AGENTS.md` and inspect Git status before making changes.

## Current priority

Follow-up: the user authorized moving tests, sensor relocation and extra sensors.
The isolated Python/Unity front-sensor study has thirteen recorded moving trials;
nine reached their declared destination. A single fixed front range head plus
body yaw and static memory completed the controlled obstacle course without extra
navigation cameras. Other mounts, finite-depth camera models, upper/lower cameras,
overhangs, a carried load, a thin post and the original warehouse were tested.
Read root `PLAN.md` and the closed-loop placement section in `verification.md`.

The loaded warehouse follow-up advanced 79.34 m without reported contact, then hit its
540 s (nine-minute) time limit while still progressing, 4.34 m from the destination.
It took too long to reach the target; it did not stop because of a collision.
There were 114 sensor-data freshness holds among 1,083 actions. Endpoint arrival
was not achieved, and autonomous pickup/drop was outside this fixture's scope. The
experiment uses a surveyed start, ideal geometric sensors, perfect supplied pose
and retained static evidence; normal ROS mission integration, dynamic sensing,
general vertical flight and real hardware remain unverified. Production profiles
and their translation-only executor remain unchanged. Evidence is under
`ROS1/build/fixed-sensor-verification/20261206/{placement-matrix-2,placement-controls-1,warehouse-lateral-1}`.
The fixed-LiDAR status below remains the production baseline, not a result for the
new front layout. The user requested preserving this work on
`experiment/front-side-sensors` and restoring the original local branch to
`f052437` afterward.

The project transports a package from Warehouse A to Warehouse B in Unity, with
ROS owning decisions and movement commands. The user wants realistic sensing
that could later transfer to a physical drone, with low cost and few sensors.
The production depth profile uses **one fixed top LiDAR plus the existing fixed package
RGB-D camera**. The user asked to measure limitations before choosing another
sensor or changing a mount.

The fixed-sensor demo is still blocked before pickup. Timing improvements are
implemented, but coverage still fails even after offline observations at eight
body headings. **No production ROS yaw controller is implemented.**
[Verification](verification.md) records that executed work and its failed gates.
Root [PLAN.md](../PLAN.md) tracks the follow-up front-sensor experiment. Executed
turning and obstacle avoidance passed in the isolated prototype; production ROS
yaw integration, warehouse endpoint arrival and autonomous delivery remain open.

## Repository state

- Workspace: `/home/dzzz83/Documents/code/DroneSortingProject`. Resume this
  experiment on `experiment/front-side-sensors`; `feat/depth-avoidance` is the
  established-demo branch being restored to `f052437`.
- Experiment base: `f052437` — `improve the heuristic avoidance system slightly`.
  This branch preserves the sensor/timing implementation, experiment tools,
  tests and documentation. Build outputs and detailed run evidence remain
  ignored/local; the documented result tables travel with the branch.
- Unrelated local Unity settings/recovery changes were saved in the local stash
  named `Preserve local Unity settings and recovery before experiment rewind`.
  They are not included in this experiment commit.
- Preserve the user-owned changes in
  `Unity/Assets/Settings/HDRP High Fidelity.asset`,
  `Unity/Assets/Settings/HDRPDefaultResources/HDRenderPipelineGlobalSettings.asset`,
  and `Unity/Assets/_Recovery/` with its `.meta`. Do not include them automatically
  in a sensor-code commit or delete them during cleanup.
- Keep Unity `.meta` files with new assets. Build output/evidence, local
  environments, `.agents/` and `.impeccable/` are not shipping source.
- The optional diagnostic connector embedding was removed and the original pinned
  dependency lock entry restored. Recheck process ownership before starting or
  stopping anything; the preceding sensor task stopped its ROS, detector,
  observers and fixture Editors.

## Implemented state and measured results

| Area | Current implementation / evidence |
| --- | --- |
| Fixed LiDAR | Unity-local optical origin `(0,+0.85,0)` m; 360° horizontal, ±45° elevation, 32 × 512 beams, 0.3–15 m range. Four instantaneous sectors per revolution, capped at ten sectors/s. Housing appears only when this profile/fixture enables it. |
| Package camera | Fixed Unity-local `(0,-0.55,-0.60)` m, 55° downward tilt, 110° vertical FOV. Original 800 × 600 RGB-D remains on its independent 2 Hz schedule. |
| Navigation depth | Same physical camera, independent 5 Hz deadline. Sends exact original pixels at rows/columns 0,4,8,… as 200 × 150 depth with corrected intrinsics. No added navigation RGB readback or moving viewpoint. |
| Mapping | Bounded coherent acquisitions, independently aged sources, self endpoint suppression, cached beam calibration and finished-ray traversal compaction. Both sources must be fresh; unknown/occupied cells still block travel. |
| Actual fixed-sensor mission | One 120-second rendered attempt stayed at ROS `(34,50,3)`, targeting pickup observation `(34,55,3)`. No attachment, delivery or observed contact. This predates the latest timing changes; no subsequent full mission was run. |
| Body-yaw experiment | 48 static fixture captures: eight headings at three positions, unloaded/attached. At the unloaded start, normally aged evidence left 577 unknown clearance cells after the final heading; even an optimistic unaged union left 449. The conservative first-turn envelope also failed. |
| Final stationary timing | With package perception/detector active: 4.79 camera captures/s, 8.75 LiDAR sectors/s. Input age p95 0.421 s; age at planner publication p95 0.453 s, maximum 0.519 s against the unchanged 0.5 s limit. One telemetry queue overflow remained. Strict timing acceptance is not fully passed. |
| Other workflows | One heuristic delivery with 30-second preference recovery passed physically. Earlier depth delivery passes used relocating camera viewpoints and do not validate fixed sensing. Navigation-only retains its separate camera profile. |

An unknown cell is a 25 cm cube with insufficient usable measurement. The planner
requires all cells intersecting the local vehicle/load clearance box and its
margin to be free before it permits movement. **449 is missing evidence, not an
obstacle count or a requirement to observe the whole warehouse.** Turning helps
some camera views but does not eliminate the top LiDAR's vertical blind cone or
all body/load shadows. The unaged union is evaluation only, never approval.

## Where to continue

Use the component index in [project_context.md](project_context.md) and the
[human review guide](human-review.md#fixed-sensing-timing-and-yaw-evaluation).
The main entry points are:

- Sensing and transport: `Unity/Assets/Scripts/Sensors/FixedLidar.cs`,
  `ROS/DroneCameraPublisher.cs`, `ROS/DroneCameraMessages.cs`, `Sensors/RgbDepthCapture.cs`.
  The shortened Unity paths share `Unity/Assets/Scripts/`.
- ROS ingestion/planning: `fixed_sensors.py`, `live_mapping.py`, `depth_map.py`,
  `local_planner.py`, `clearance.py` under
  `ROS1/package/python/drone_sorting/mapping/`.
- Profile/targets: `ROS1/package/config/course_delivery_depth.yaml` and
  `course_delivery.yaml`. Current unloaded/carried upper clearance extent is
  1.10 m for the fixed mount; old moving-camera reports used 0.772 m.
- Offline evaluation: `Unity/Assets/Editor/FixedSensorCoverageVerification.cs`
  and `ROS1/tools/analyze_fixed_sensor_coverage.py`.
- Passive workload: `ROS1/package/launch/fixed_sensor_benchmark.launch` and
  `ROS1/tools/observe_fixed_sensors.py`. The optional
  `ROS1/tools/connector_diagnostics.py` installs/removes guarded local diagnostics.
  See [operations](operations.md#fixed-lidar-and-package-camera-checks) for use.

The placement study supports front-only sensing for the controlled course; extra
upper/lower navigation cameras were not necessary there. The warehouse follow-up
needs timing/route-execution diagnosis and a completed endpoint test before
production integration. Its timeout alone does not establish a need for more
sensors. Do not treat unknown space or an
entire renderer bounding box as free to force completion. Faster processing alone
cannot resolve a physical blind region.

Production body-yaw integration requires a safe first turn, rotational swept
clearance including the load, orientation feedback, ordered STOP/reset/expiry
handling and correctly transformed load geometry on both ROS and Unity sides.
The production ROS executor translates only; its carried-package box uses root-relative
world-axis bounds and is unsuitable for arbitrary yaw. Offline fixture teleports
and diagnostic scene rays do not provide permission for real movement.

## Verification and evidence

The earlier fixed-LiDAR implementation passed **131 buffered Noetic tests**, clean Pyright,
Python parsing, Unity compilation and custom coverage/stationary fixtures.
Affected tests/type checking passed again after focused self-review fixes.
These were focused checks, not a new full suite, Unity Test Framework run,
repeatable-delivery study or real flight. This documentation audit did not rerun
runtime checks or change production code.

The later front-sensor study passed **28 buffered Noetic tests** covering coverage,
navigation and report integrity, with zero Pyright errors/warnings in its configured
production scope, which excludes the prototype tools/tests. Unity compiled and
executed the custom moving fixtures. Nine of
thirteen recorded trials reached their destination; all thirteen had no reported
contact or collision veto, and loaded trials retained attachment. See the
[front-sensor verification section](verification.md#front-only-closed-loop-placement-experiments)
for assumptions, the full trial table and evidence. This documentation update
checked existing evidence; it did not run new trials or tests.

Evidence is local/ignored under `ROS1/build/fixed-sensor-verification/20261206/`:
`coverage-2/`, `delivery-attempt-1/`, `yaw-study-1/` and its summary/Unity log,
`optimized-replay-summary.json`, `timing-fix-final.jsonl`,
`timing-fix-final-summary.json`, `timing-fix-final-unity.log`, and
`timing-yaw-source/`. Exact run identities, sampling windows and intermediate
attempt caveats are in [verification](verification.md#fixed-sensor-timing-and-yaw-gate--2026-12-06).
Do not delete evidence before preserving anything needed for a new diagnosis.

## Running and project contracts

Use Unity **6000.6.0f1** and ROS 1 Noetic. On this machine Noetic is in Distrobox
`ros-noetic`; source `/opt/ros/noetic/setup.bash` and the Catkin workspace at
`ROS1/build/linux-camera-workspace/devel/setup.bash` inside it. Production Python
is `ROS1/package/python`; host detection uses `ROS1/build/detector-venv` separately.
See [setup](setup-and-troubleshooting.md) and [check commands](verification.md#checks).

When a new run is requested, from the host repository root:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --avoidance heuristic --dashboard
bash ROS1/scripts/run_demo.sh --course-delivery --avoidance depth --dashboard
```

Choose one mode per fresh launcher/Play session. Depth selects the current
experimental fixed-sensor profile and is expected to hold until its gaps are
resolved. Save Unity edits before using the launcher; wait for `[READY]`, then
Play `TwoWarehouseDelivery` with `HardcodedWarehouseFlight` disabled. Stop Play,
then Ctrl+C. Endpoint: 10000; detector: 10001; read-only dashboard: 10002.

Preserve ROS `(X,Y,Z) = Unity (X,Z,Y)` in metres, the sole movement publisher,
physical package acknowledgements/attachment/delivery checks, full vehicle/load
clearance, 0.5 s observation freshness, 0.35 s plan age and 0.25 m command lead.
The six-second voxel evidence lifetime is separate from input freshness.
Dashboard layout is display-only, never planner input. `COMPLETE` alone does not
prove physical delivery or collision-free travel.

The broader team objective remains two comparable heuristic/depth presentations
on the current scene, then reruns after M1/M2's warehouse/yard improvements.
M3/M4 develop against the current scene before integrating the replacement.
The [three-tab team plan](https://docs.google.com/document/d/1eXFapQNx3dT_JFVfot1wei__XViqn3mtFox2WXItdvE/edit)
and [scene handoff rules](setup-and-troubleshooting.md#team-checkout-and-scene-handoff)
provide that context. A matched comparison and automated saved-run comparison
are not completed features/results.

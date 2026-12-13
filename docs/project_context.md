# Project context

Compact source map for AI agents. Paths are repository-relative. Start with
[HANDOFF](HANDOFF.md) and [PLAN](PLAN.md) for the active task. Source and launch
files define implemented behavior; [verification](verification.md) defines measured
results. This map does not replace applicable `AGENTS.md` instructions.

## Current direction — ideal local occupancy, planned

On 2026-12-13 the user selected obstacle avoidance as the project focus. Unity
will publish a bounded collider-derived free/occupied grid; ROS will maintain the
map, choose routes, check full loaded stopping clearance and command movement.
Local scene-derived navigation observations are explicitly allowed in this new
opt-in profile, including occupancy behind walls. Unity must not supply routes,
full-scene exports or diagnostic waypoints. The dashboard export stays display-only.

First milestone: real package attached by fixture setup, autonomous A-to-B loaded
travel, then a confirmed stop. Later: navigate to the known pickup area, discover
an unknown package position with downward RGB-D/YOLO, grasp, lift, carry, place and
withdraw. Keep kinematic fixed-heading axial movement initially. Force-driven
flight and dynamic obstacles are deferred.

Starting grid: 8 × 8 × 6 m, 0.25 m cells, 32 × 32 × 24, requested 10 Hz.
These are unverified design settings. Outside the fresh observed bounds remains
unauthorized for movement; map memory supports route search. Preserve loaded
rectangular geometry, margins and STOP/reset/expiry safeguards. See
[proposed contract](architecture.md#ideal-local-occupancy-profile--proposed).

**No new runtime profile exists yet.** No topic/message or executable name is
established for occupancy. Existing `kinematic_surround.launch` and
`Sensors/KinematicSurround.cs` still implement the eight-camera unloaded trial;
the latter explicitly rejects attachment. Do not resume that access trial as the
new project's default. See [planned operation](operations.md#ideal-occupancy-navigation--planned).

## Existing implementation and reuse candidates

- ROS `mapping/depth_map.py` owns timestamped ray evidence and `EvidenceGrid`.
  A direct occupancy adapter is needed; do not fabricate depth observations.
  `mapping/local_planner.py` and `clearance.py` provide grid search and envelope
  queries. `local_goals.py` supplies local-goal behavior to inspect for reuse.
- `control/{motion_controller,depth_navigation,trajectory_execution}.py` and
  Unity `ROS/DroneCommandSubscriber.cs` own the ordered command/feedback chain.
  `control/axial_motion.py` supplies axial and braking calculations.
- Unity `Warehouse/WarehouseCourse.cs` and `WarehouseSetup.cs` own course wiring,
  reset and observations; `Packages/{PackageHandling,DeliveryPackage}.cs` own
  attachment/release. Editor course verifiers are fixture/evaluator candidates,
  never a source of navigation routes.
- Later visual pickup can reuse `StudyRgbTransport.take_rgbd`,
  `perception/study_detection.py` and `DeliveryGuidance`. Inspect actual camera
  mounting/calibration and the acknowledgement chain before reuse.

The detailed component/test index below covers implemented workflows. Add new
file ownership and launch entry points when implementation creates them.

## Existing workflows and historical evidence

Existing delivery, navigation, heuristic, dashboard, passive study, warehouse HOLD
and force-driven bench workflows remain intact. ROS 1 Noetic/Python owns decisions;
Unity 6000.6.0f1/C# owns execution. ROS-TCP-Connector/Endpoint uses port 10000;
the host YOLO service uses port 10001. See [README](../README.md) and
[operations](operations.md) for supported commands.

The revised scene integration is recorded in [verification](verification.md#plan-a-scene-integration--2026-12-11).
Prior sensor work includes camera synchronization and physics-range pose repairs,
a completed 16/32-layer density comparison and eight-camera kinematic trials.
The latter passed short stops/continuation but its approach stopped after 2.30 m.
The 8.91 cm shortening result is offline only. No loaded surround delivery was
verified. Preserve [historical kinematic handoff](historical-kinematic-handoff.md),
[historical sensor handoff](historical-sensor-handoff.md), [DEBUG](DEBUG.md),
[sensor study](sensor-study.md) and their retained evidence. Their camera coverage
and ray-freshness blockers are not new-profile implementation prerequisites.

## Directory map

```text
ROS1/
  package/                     Catkin package drone_sorting
    nodes/                     Thin executable ROS entry points; monitor.py reports status
    python/drone_sorting/       Production Python; component index below
    launch/                    Node composition and ROS parameter overrides
    config/                    YAML profiles and mapping/planning parameters
    web/dashboard/             Local browser course map and metric presentation
    CMakeLists.txt, setup.py    ROS installation and Python package wiring
  scripts/                     Supported launch/setup/type-check commands
    internal/                  Environment selection, workspace build and ROS supervision
  tools/                       Host detector, memory/process helpers, depth-map replay
  tests/                       Python regression tests
  requirements/, models/       Dependency pins and detector weights/provenance
  build/                       Generated workspace, environments and run logs
Unity/
  Assets/
    Scenes/, Prefabs/           Saved scene and serialized component wiring
    Scripts/                   Runtime code; component index below
    Editor/                    Scene preparation, audits, verification and player build
    Resources/, Shaders/       ROS connection prefab and sensor/rendering resources
    UnityWarehouseSceneHDRP/    Imported warehouse assets
  Packages/, ProjectSettings/   Dependencies and Editor settings/version
  Verification/                Historical Unity/ROS verification evidence
  Library/, Temp/, Builds/      Generated caches and players
docs/                          Detailed design, diagnosis, evidence and planning documents
```

Production edits belong in `ROS1/package`, not a generated workspace copy.
The prepared Catkin workspace links that package under `ROS1/build/`.
Generated folders and imported assets are not the starting point for code lookup.

## ROS components and tests

Module paths in this table are relative to **`ROS1/package/python/drone_sorting/`**.
Test filenames are relative to **`ROS1/tests/`**. Entry-point filenames are under
**`ROS1/package/nodes/`**; their names need not match runtime ROS node names.

| Responsibility | Modules / entry point | Relevant tests |
| --- | --- | --- |
| Stable Unity transport registrations | `interfaces/endpoint.py`; entry `unity_endpoint.py`, launch `unity_endpoint.launch` | `test_endpoint.py`, `test_course_delivery_launch.py` |
| Coordinated depth view request/capture identity | `interfaces/depth_scan.py`; capture synchronization/advancement in `mapping/live_mapping.py` | `test_live_depth_mapping.py`; Unity sensor checks |
| Package mission transport, targets and actions | `mission/delivery.py` (`DeliveryMission`), `physical_delivery.py` safeguards, `mission_settings.py` parameter composition; entry `mission.py`, runtime name `camera_pickup` | `test_delivery_mission.py`, `test_control_loop.py` |
| Mission phase selection | `mission/delivery_guidance.py` (`DeliveryGuidance.update_command`) | `test_delivery_guidance.py`, `test_mission_phases.py` |
| Travel ascent, arrival and observation hover | `mission/travel_guidance.py`; experimental destination progress uses `navigation/guidance.py` | `test_delivery_guidance.py`, `test_navigation_guidance.py` |
| Package selection, alignment, descent and lift | `mission/pickup_guidance.py` | `test_pickup_guidance.py`, `test_mission_phases.py` |
| Lowering, release acknowledgement, settling and optional physical confirmation | `mission/dropoff_guidance.py` | `test_delivery_guidance.py`, `test_dropoff_guidance.py` |
| Navigation destination, arrival, progress and failure; startup reset | `navigation/guidance.py` (`NavigationGuidance`), `navigation/demo.py`; entry `navigation_demo.py` | `test_navigation_guidance.py`, `test_navigation_demo.py` |
| Movement coordination and ROS publishers | `control/motion_node.py` selects one complete coordinator; legacy `motion_controller.py` (`MotionController._update_command`); entry `motion_controller.py`; opt-in bench `control/physics_execution.py`, `physics_ros.py`, intent entry `physics_demo.py` | `test_control_loop.py`, `test_physics_execution.py`, `test_physics_demo.py`, `test_physics_bench_check.py` |
| Controller parameter loading/validation | `control/motion_settings.py`; shared readers `interfaces/parameters.py` | `test_motion_settings.py`, `test_parameters.py`, `test_config.py` |
| Ordinary position steps and heuristic bypass/recovery | `control/position_navigation.py`, `control/heuristic_avoidance.py`; physical progress supplied by `control/motion_controller.py` | `test_position_navigation.py`, `test_heuristic_avoidance.py`, `test_control_loop.py` |
| Coherent movement requests and movement-method changes | `interfaces/movement_request.py`; `control/motion_controller.py` waits for execution readiness without tracking pickup phases | `test_movement_request.py`, `test_control_loop.py` |
| Depth path requests and approved on-path steps | `control/depth_navigation.py` (`DepthNavigation.update`), `control/depth_follower.py` (`FollowDecision`, `PathApproval`) | `test_depth_navigation.py`, `test_depth_follower.py` |
| Unity STOP/restart, status validation, execution timing and message encoding | `control/trajectory_execution.py`, `control/approved_trajectory.py` | `test_trajectory_execution.py`, `test_approved_trajectory.py`, `test_control_loop.py` |
| Depth observation ingestion, voxel evidence, local planning and clearance | `mapping/live_mapping.py`, `depth_map.py`, `local_planner.py`, `local_goals.py`, `clearance.py` (all under `mapping/`); entry `depth_mapping.py` | `test_live_depth_mapping.py`, `test_local_depth_map.py`, `test_live_local_planner.py`, `test_local_planner.py`, `test_local_goals.py`, `test_clearance.py` |
| Fixed LiDAR and package-camera input, self returns and independent source ages | `mapping/fixed_sensors.py` acquisition/decoding, pure `observations.py`, shared `mapping/live_mapping.py` and `depth_map.py` | `test_fixed_sensors.py` |
| Package camera synchronization, localization and grasp selection | `perception/package_perception.py`, `camera_validation.py`, `camera_geometry.py`, `package_localization.py`, `package_grasp.py` (all under `perception/`); entry `perception.py`, runtime name `package_perception` | `test_package_perception.py`, `test_camera_geometry.py`, `test_package_localization.py`, `test_package_grasp.py` |
| Detector service and startup/process management | `ROS1/tools/detector.py` and `ROS1/scripts/` (repository-relative) | `test_detector.py`, `test_launcher.py`, `test_course_delivery_launch.py`, `test_processes.py` |
| Read-only course dashboard and metrics | `dashboard/{telemetry,metrics,observer,server}.py`; entry `dashboard.py`; assets `ROS1/package/web/dashboard/`, map `ROS1/package/config/course_maps/two_warehouse.json`; observational producer clocks `interfaces/run_observation.py` | `test_dashboard_metrics.py`, `test_dashboard_server.py`, `test_course_delivery_launch.py` |

## Unity components

Runtime paths below are relative to **`Unity/Assets/Scripts/`**.

| Responsibility | Files |
| --- | --- |
| Apply absolute positions or ordered trajectory segments; report STOP/position | `ROS/DroneCommandSubscriber.cs`; feedback also in `ROS/DroneStatePublisher.cs` |
| Force-driven reference bench, motors, control, expiry, physical state and swept contacts | `Flight/{PhysicsFlightProfile,FlightSettings,FlightMath,FlightGeometry,PhysicsFlightController,PhysicsFlightBridge,FlightContactObserver}.cs`; settings `Unity/Assets/Settings/Flight/Resources/ReferenceFlight.asset` |
| Camera messages, seven-distance readings and topic definitions | `ROS/DroneCameraPublisher.cs`, `ROS/DroneCameraMessages.cs`, `ROS/DroneObstacleSensorPublisher.cs`, `ROS/DroneRosTopics.cs` |
| Package RGB/depth capture; navigation forward/six-direction observations | `Sensors/DroneRgbCamera.cs`, `Sensors/RgbDepthCapture.cs`, `Sensors/RgbDepthFrame.cs`, `Sensors/ForwardObstacleCamera.cs`, `Sensors/PhysicsObstacleDepth.cs` |
| Shared rendered acquisition boundary, coalescing, identity/cancellation and missing-render timeout | `Sensors/RenderedCaptureScheduler.cs`; callers own cadence and publication |
| Fixed top LiDAR range sectors, opt-in physical mount | `Sensors/FixedLidar.cs`; package clearance/self geometry in `ROS/DroneCameraPublisher.cs` |
| Package requests, acknowledgements, attachment and release | `ROS/PackageActionBridge.cs`; `Packages/PackageHandling.cs`, `Packages/GripperController.cs`, `Packages/DeliveryPackage.cs` |
| MainWarehouse runtime wiring; course reset, contact and delivery evaluation | `Warehouse/WarehouseBootstrap.cs`, `Warehouse/WarehouseSetup.cs`, `Warehouse/WarehouseCourse.cs` |
| Spectator views; separate offline flight demonstration | `Warehouse/SpectatorCamera.cs`, `Warehouse/WarehouseCourseViews.cs`, `Warehouse/HardcodedWarehouseFlight.cs` |
| Independent physical telemetry and display layout | `ROS/DroneTelemetryPublisher.cs`, shared coordinate helpers `ROS/DroneRosFrames.cs`; generated resource at repository path `Unity/Assets/Resources/CourseMap.json` |

Editor code is in **`Unity/Assets/Editor/`**: `DemoLauncher.cs` opens/validates a
scene; `TwoWarehouseCourseBuilder.cs` prepares the saved course;
`TwoWarehouseCourseVerification.cs` contains course/executor checks;
`DepthEnvelopeAudit.cs` measures runtime clearance extents.
`CaptureSynchronizationVerification.cs` independently checks mesh depths, analytic
controls/interpolated motion and render lifecycle; its geometry never enters ROS. Scene/prefab references
and runtime-added components matter alongside the C# source.
`PhysicsFlightVerification.cs` checks the reference model and repeated loaded/unloaded
response with manual physics stepping; `PhysicsFlightPlayChecks.cs` checks normal
profile startup, gripper actions, wall-clock braking and reset in Play Mode.
`PhysicsVerificationSession.cs` shares their lifecycle/settings restoration while
keeping scenarios and physical assertions separate. These are custom fixtures, and direct fixture packets do not establish ROS integration.
`PhysicsFlightRosChecks.cs` records independent physical traces of the real ROS
bench, with an explicit renderer warm-up and optional fixture-attached load.
`ROS1/tools/check_physics_bench.py` supplies its sole intent source through
the selected motion coordinator and tests source loss, command expiry and reset. Its dwell uses
simulation time and deadlines use wall time; boundary tests are in
`ROS1/tests/test_physics_bench_check.py`. Optional `BeginSensing`/`BeginLoadedSensing`
and `sensing_workload:=true` compose passive mapping/perception with that bench. Launch
`physics_demo.launch start_intent:=false` for that check; the default launch still
uses `physics_demo.py`. See [commands and evidence](physics-flight.md).
`CourseMapExporter.cs` exports/validates the saved scene for display;
`CourseDashboardVerification.cs` checks physical telemetry and bounded nearby ROS
navigation/reset separately. `CourseDeliveryVerification.cs` runs a read-only observer of the real ROS mission
in Play Mode, recording physical attachment, contacts, containment and completion.
`DepthScanCoverageVerification.cs` exports calibrated production depth observations
with a real attached package at fixed slow-section poses; `ROS1/tools/analyze_depth_coverage.py`
replays them for coverage and timing comparisons. These fixtures do not prove
autonomous delivery. Verification owns profile-specific results; FINDINGS.md records
the historical moving-camera performance work.

`FixedSensorCoverageVerification.cs` captures fixed LiDAR and package-camera depth,
checks physical range/occlusion and provides a bounded stationary live smoke test.
`ROS1/tools/analyze_fixed_sensor_coverage.py` replays separate/combined coverage;
`ROS1/tools/observe_fixed_sensors.py` records source/map/planner timing and perception.
`ROS1/package/launch/fixed_sensor_benchmark.launch` runs passive mapping plus normal package
perception without movement; `ROS1/tools/connector_diagnostics.py` installs/removes
optional ignored connector diagnostics. Offline yaw classification stays in the
fixture/replay tool and never supplies production free-space evidence.

`FrontSensorCoverageVerification.cs` and
`ROS1/tools/analyze_front_sensor_coverage.py` are separate offline-only front-depth
experiments. They compare enclosing/static component clearance, aged observations
and explicitly assumed starting priors; they do not implement yaw or a live
front-sensor profile. See [historical front-sensor study](plans/front-sensor-direct-executor-study.md) for the execution checkpoint and remaining
geometry/startup gates, and verification for recorded results.

`FrontNavigationTrial.cs` is the separate moving test executor.
`ROS1/tools/run_front_navigation_trial.py` owns navigation decisions through an
isolated file-based experiment protocol; `run_front_trial_matrix.sh` runs bounded
placement/scenario comparisons and `analyze_front_trial_results.py` verifies physical
outcomes and plots recorded paths. The existing production planner/map are reused,
but the prototype's static-memory policy and surveyed start are explicit test
assumptions. No scene obstacle layout supplies navigation. Tests are
`ROS1/tests/test_front_navigation_trial.py` and `test_front_trial_results.py`; results and remaining integration
limits are in verification and [historical front-sensor study](plans/front-sensor-direct-executor-study.md).

`Unity/Assets/Scripts/Sensors/StudySensorRig.cs` is the configurable camera/LiDAR/ToF capture rig for the new
physics study. `Sensors/StudyPhysicsSnapshot.cs` owns coherent range poses and
local-corner self bounds at aircraft/payload physics poses; cameras retain visual
poses. `Editor/PhysicsRangeCaptureVerification.cs` checks independent moving rays,
range boundaries and actual loaded/unloaded warehouse acquisition.
`StudySensorCaptureVerification.cs` owns its opt-in test area,
initialization, physical load, stationary/yaw/response probes and frame traces.
`Flight/StudyMassProperties.cs` composes reference sensor masses and full inertia;
`Flight/StudyGeometryAudit.cs` exports assembly solids and surveys diagnostic
space. `Editor/StudyModelVerification.cs` checks independent mass/tensor vectors.
Configurations live in
`ROS1/package/config/sensor_study/`; `mapping/study_capture.py` validates replay
identities, actual mount transforms, returns and per-source readiness.
`ROS/StudyCaptureMessages.cs` selects binary camera/range samples and
`ROS/StudyCapturePublisher.cs` publishes them on the existing connection.
`mapping/study_transport.py` joins frame/exact stamps with bounded per-head slots;
`nodes/study_mapping.py` pins one run/shape and owns passive live integration/status.
An optional `src/depth_raytrace.c` CPython kernel accelerates the existing mapper
ray union only when requested by the study launch; NumPy remains default. Catkin
builds `_drone_sorting_raytrace` with `python3-dev`, independently of NumPy headers.
`test_native_raytrace.py` covers exact equivalence, bounds, availability and expiry.
`launch/study_mapping.launch` starts that node and an optional endpoint, with no
motion or detector nodes. `Editor/StudyTransportVerification.cs` checks independent
wire vectors. Opt-in `BeginLiveRgb` adds native RGB from the same camera;
`mapping/study_transport.py:StudyRgbTransport` joins it with validated depth/metadata.
`nodes/study_detection.py` and `perception/study_detection.py` perform bounded
HTTP inference and publish pixel boxes/health only; no localization or commands.
`test_study_detection.py` covers identity, bounded work, detector replies and stale
publication/setup holds. `test_study_transport.py` covers joins, ROS header rewriting, setup
changes, actual map evidence and source expiry.
`mapping/study_geometry.py` encloses intermediate body/load sweeps and validates
bounded startup-prior provenance. `ROS1/tools/analyze_study_capture.py` compares
fixture wall/floor measurements, replays finite map evidence and independently
checks peak braking traces. It never supplies movement approval.
`ROS1/tools/analyze_study_live.py` checks recorded passive publication ages against
retained capture identities, including never-ready runs and observed source expiry.
`ROS1/tests/test_study_live_analysis.py` covers its failure/window semantics.
`ROS1/tools/analyze_study_detection.py` checks same-camera pixel-inference timing,
saved RGB byte counts and health holds; `test_study_detection_analysis.py` covers
its current gates. Truncated status recordings are not workload acceptance.
`ROS1/tools/analyze_study_visibility.py` audits frame-matched evaluator regions
from the independent `BeginVisibility` poses; these targets never enter sensor
or ROS mapping data. `BeginVisibilityChallenge` adds loaded low-post/bar/overhang
fixtures with the same evaluator-only boundary. `BeginCalibration` parks the
package beyond each head's full sensing sphere, including camera far corners,
for mount-specific independent plane checks. Tests include `test_study_visibility.py`,
`test_study_capture.py`, `test_study_capture_analysis.py` and `test_study_geometry.py`;
[study documentation](sensor-study.md) owns the format, commands and limits.

## Task lookup

| Change or investigate | Start here, then inspect |
| --- | --- |
| Movement, drift, stopping or feedback loss | `MotionController._update_command` → `TrajectoryExecution` for trajectory state, or `PositionNavigation` for ordinary steps → `Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs` |
| Fixed-sensor stall, timing or body-yaw coverage | `docs/LIMITATIONS.md`, `docs/verification.md` and [historical front-sensor study](plans/front-sensor-direct-executor-study.md) → fixed-source mapping and fixtures; moving front-sensor prototype is separate from the production translation-only executor |
| Historical moving-camera delivery slowdown | `docs/FINDINGS.md` and `docs/plans/completed-delivery-performance.md` → measured coverage holds, scan coordination, shared evidence grids and acceptance for that earlier profile |
| Live course dashboard | `docs/operations.md#live-course-dashboard`, `docs/verification.md#dashboard-acceptance` → `dashboard/metrics.py`, observer/server, map exporter and independent telemetry; browser renderer/style and presentation review for UI work; no movement authority |
| Obstacles, route holds or clearance | `DepthNavigation.update` → `DepthPathFollower.next_step` → `mapping/live_mapping.py` and planner/clearance modules → `config/depth_mapping.yaml` or combined `config/course_delivery_depth.yaml` and launch overrides |
| Pickup/carry/drop or combined integration | `DeliveryGuidance.update_command` → travel/pickup/dropoff handlers → `MotionController._update_command` → Unity package bridge/handling; combined `config/course_delivery{,_depth}.yaml` and `launch/course_delivery.launch`; pickup-only `config/course.yaml` and `launch/demo.launch` |
| Destination, heights, speeds or timeouts | Package profiles `config/demo.yaml`, `config/course.yaml`, `config/course_delivery.yaml`; navigation arguments in `launch/navigation_demo.launch`; loaders in mission/settings code |
| Topic or message change | Python `interfaces/ros_topics.py` ↔ Unity `ROS/DroneRosTopics.cs`, then both publishers/subscribers |
| Startup, scene selection or dependencies | `ROS1/scripts/run_demo.sh`, `ROS1/scripts/run_navigation.sh`, `ROS1/scripts/internal/`; `ROS1/package/package.xml`, `ROS1/package/CMakeLists.txt`, `ROS1/package/setup.py`; `Unity/Packages/manifest.json`, `Unity/ProjectSettings/ProjectVersion.txt` |

In the task table, `config/`, `launch/` and `interfaces/` use the ROS bases defined
above. Locate the relevant tests in the component table before broad repository searches.

## Data flow and essential contracts

These describe existing runtime workflows. The planned ideal-occupancy profile
replaces obstacle depth/ray acquisition with explicit local collider occupancy;
see the [proposed contract](architecture.md#ideal-local-occupancy-profile--proposed).
Ownership, coordinates, ordered movement, physical package acknowledgement and
reset/STOP safeguards remain. Camera sensor ordering remains relevant to visual
pickup and the preserved sensing profiles. The historical depth clearance
validation record is not required for direct occupancy snapshots.

- Package workflow: Unity camera → ROS perception ↔ host detector → delivery
  guidance → coherent movement request → motion controller → Unity; package actions travel
  separately through `PackageActionBridge` and acknowledgements return to the mission.
- Navigation workflow: Unity depth/pose → ROS map/planner → approved path →
  depth follower → controller/trajectory execution → Unity executor → feedback.
  `NavigationGuidance` monitors the destination; it is not the local obstacle planner.
- Dashboard: Unity physical telemetry and additive ROS run observations → read-only
  metrics/service → local SVG browser display. Static scene export is presentation
  ground truth only; it is never consumed by navigation. Session/reset identity,
  source monotonic durations, bounded history and explicit data gaps keep runs
  separate. Operations, architecture and verification own exact fields, commands
  and measured limits.
- ROS coordinates are `(Unity x, Unity z, Unity y)` in metres: ROS Z is vertical.
  `current_position` is physical feedback; `target_position` is the mission goal;
  `command_position` is the last commanded position. Ordinary feedback does not
  rewind the command; a confirmed STOP supplies a safe restart position.
- Combined delivery now uses the fixed-source contracts in
  [architecture](architecture.md#fixed-lidar-and-package-camera-input); both sources
  must remain fresh and unknown regions still block travel. The opt-in mount is
  created only for fixed-LiDAR operation/fixtures, preserving legacy geometry.
- Older camera-based navigation captures use calibrated centre and side mounts: 0.5 m below the root,
  with corner offsets 1.25 m behind and perpendicular to horizontal viewing
  direction (positive ROS X for vertical views). Each bundle carries its actual lens/pose. Sparse ray
  grids alternate measured pixels; no interpolation fills unknown samples. The
  measured attached-solid box filters only self returns/volume while preserving
  package shadows and existing occupied evidence. See [depth geometry](depth-motion.md#geometry-gate--required-before-allowing-movement).
- Coordinated volume scans use mapper-owned view requests and timestamp-matched
  capture metadata (`std_msgs/String` JSON). Requests include session/run identity
  and one of 24 direction/mount/grid variants. Producer capture sequences remain
  independent of transport header counters. The mapper advances only after valid
  integration; the next capture can overlap planning, but retains its original
  acquisition timestamp and all existing age limits. Legacy heading-only sensing
  remains separate. Exact topics and payload fields are in `architecture.md`.
- `DeliveryGuidance` alone selects mission phases. Travel uses configured avoidance;
  pickup/dropoff use precise positioning. Diagnostic pickup phases never select
  movement in the controller. `/drone/movement_request` (`String` JSON, ROS-only)
  atomically carries method, target, speed, ROS issue time, package requirement and
  course run. Requests expire after 0.5 s. Launchers enable this input; legacy
  target/speed input remains opt-in by omitting `use_movement_requests`.
- The shared controller is the sole movement-command publisher. Ordinary point
  commands use 20 Hz by default; navigation opts into 50 Hz expiring segments.
  `TrajectoryExecution` produces messages and the controller publishes them.
  With trajectory execution enabled, precise positioning also uses ordered,
  expiring segments authorized by the mission request. It does not claim planner
  approval; depth travel still requires `PathApproval`. Method changes discard
  old paths and require matching fresh STOP confirmation before switching.
- A depth MOVE carries an immutable `PathApproval`. Plan age 0.35 s, observation
  age 0.5 s and command lead 0.25 m remain safety limits. Unknown and occupied map
  space block planning; clearance covers the full drone (and measured carried load).
- Trajectories retain command order, course `reset_sequence`, expiry and matching
  fresh STOP confirmation. A course reset invalidates previous-run commands.
  Unity enforces its own segment queue/expiry checks; `control/approved_trajectory.py` and
  `Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs` are the two sides of this protocol.
- Public package sequence: `IDLE → GO_TO_PICKUP → WAIT_FOR_PICKUP → GO_TO_DROPOFF
  → WAIT_FOR_DROP → COMPLETE`, with terminal `FAILED` on error; package stages
  depend on Unity `PICKUP_DONE` or `DROP_DONE`. Internal guidance phases differ from
  public mission state. Existing
  ROS dropoff completes after `DROP_DONE` and a settling timer; Unity's separate
  `delivered` observation verifies physical placement and is not a ROS mission
  completion condition for the original demo. The combined profile requires fresh,
  same-run detached/`delivered` feedback after its release request, plus `DROP_DONE`
  and minimum settling, with a bounded confirmation wait. It validates clean startup,
  attachment through lowering, collision/reset and 0.5 s feedback freshness in
  `mission/delivery.py`. Attachment telemetry selects the mapper's unloaded/carried
  envelope; a missing carried envelope blocks loaded planning.
- Seven-distance array order: front, upper-front, lower-front, left, right, up,
  down; `-1` means no obstacle within range. This is separate from six-direction
  physics-depth sensing. `HardcodedWarehouseFlight` is disabled for ROS operation.
- Full heuristic delivery launches no depth mapper and retains immediate point
  commands. Its controller requires fresh course feedback, matching reset identity,
  no contact and required attachment, plus valid obstacle readings within 0.5 s
  during travel. The default legacy heuristic workflows keep their existing
  timeout settings. Mode changes require a fresh launcher/Play session. Dashboard
  workflow metadata optionally includes `avoidance_mode`; common metrics do not
  require planner diagnostics. See [operations](operations.md#two-warehouse-course).

## Detailed references

- [Warehouse drone sensing research](research/warehouse-drone-sensing.md): sensor
  families, documented drone layouts, active perception, manipulation visibility,
  static/dynamic distinctions and experiment-design recommendations. Its
  [LiDAR scan recheck](research/warehouse-drone-sensing.md#lidar-scanning-ray-gaps-and-current-project-suitability)
  distinguishes discrete rotating/non-repetitive scans, the coarse ideal simulator,
  range accuracy versus coverage, and LiDAR/depth alternatives. No new flight
  tests; candidate sufficiency remains unverified.
- [Drone physics reuse research](research/drone-physics-reuse.md): source-based
  comparison of reusable dynamics, Unity/PX4 integration and licenses. Selected
  Flightmare calculations are now adapted in the [reference physics bench](physics-flight.md);
  this is not a complete Flightmare or PX4 integration.
- [README](../README.md): illustrated overview, component summary and quick start.
- [Operations](operations.md): workflows, tuning, dashboard and recording;
  [architecture](architecture.md): topics, data flow and sensing;
  [verification](verification.md): check commands, dated outcomes and image provenance;
  [setup/troubleshooting](setup-and-troubleshooting.md): environment and startup issues.
  Its [team handoff](setup-and-troubleshooting.md#team-checkout-and-scene-handoff)
  covers the shared branch, M1/M2 scene work and M3/M4 code integration.
- [Depth movement](depth-motion.md), [planner/clearance](depth-planner.md),
  [navigation smoothness](navigation-smoothness.md): implementation details and measured limits.
- [Course coordinates, controls and historical fixtures](../Unity/TWO_WAREHOUSE.md):
  scene-specific context and links to retained prior evidence.
- [Team overview plan](plans/team-overview-plan.docx): original team responsibilities,
  heuristic/AI comparison requirements and evaluation criteria. Obstacle-label
  inference and algorithm comparison remain separate from the current depth demo.
- Python checks: `ROS1/scripts/run_typecheck.sh` and `ROS1/tests/` in Noetic;
  exact setup/test commands are in [verification](verification.md#checks).
  Python checks do not establish physical pickup, placement or collision-free arrival.

Update this map when files move, component ownership changes or workflows change;
keep detailed run results in their existing documentation rather than here.

## Historical study locators

The references below describe preserved sensing experiments, not new-profile
requirements or continuation tasks.

The [historical three-head checkpoint](PLAN.md#execution-checkpoint--2026-12-11)
covers saved-start camera recognition and unresolved forward/yaw clearance.

`ROS1/tools/study_clearance_export.py` and `study_clearance_view.html` provide
recorded-data query JSON and standalone measured-cell slice inspection through
`analyze_study_capture.py --clearance-output`. See [study operation](sensor-study.md#measured-clearance-export).

The historical three-head configuration’s generic rear-box LiDAR housing has a confirmed modeling mismatch
with the user-discussed dome-above-case 360-degree arrangement. See [limitation](sensor-study.md#lidar-housing-model-limitation)
and [handoff](HANDOFF.md). An opt-in candidate correction is implemented; stationary, replay and live
comparison results are recorded. Active config promotion is blocked by live
inference freshness gaps; clearance queries also remain blocked. See
`Unity/Assets/Editor/StudyHousingVerification.cs` for the reusable ray fixture.
Existing shadows are simulation-specific, not verified hardware.

`ROS1/tools/study_unknown_diagnosis.py` builds the loaded per-cell inventory and
recorded-ray witnesses using the existing decoder/map/sweeps; its companion
`study_unknown_view.html` is the loaded slice inspector. Focused regressions live
in `ROS1/tests/test_study_unknown_diagnosis.py`. See [operation](sensor-study.md#loaded-unknown-cell-diagnosis)
and [measured limits](verification.md#loaded-unknown-clearance-inventory--2026-12-12).
These are evaluator tools with no motion authority. The camera raw-zero/mesh
disagreement was reproduced and traced to GPU scene synchronization in the Editor
capture path. The supported repair and fresh inventories are now implemented;
[repair verification](verification.md#camera-capture-synchronization-repair--2026-12-12)
records renderer/lifecycle passes and live freshness failures. The original
[diagnosis](DEBUG.md) and [probe evidence](verification.md#camera-depthgpu-scene-synchronization--2026-12-12)
remain historical records.

`Unity/Assets/Editor/StudyDensityVerification.cs` adds same-physics-pose density
pairs and lightweight rendered-frame observation through the existing warehouse
fixture. `ROS1/tools/analyze_study_density.py` compares frozen query sets, validates
first-hit witnesses and summarizes passive costs; `ROS1/tests/test_study_density.py`
protects mismatch/row/window failures. Separate experiment config
`warehouse-three-lidar-32-v1.json` remains unpromoted. See
[operation](sensor-study.md#vertical-lidar-density-comparison) and
[results](verification.md#vertical-lidar-density-study--2026-12-12).

# Project context

Compact source map for AI agents. Paths are repository-relative unless a table
states a shorter base directory. Documentation checked against the working tree
on 2026-12-05; latest recorded ROS/Unity runtime verification is from 2026-12-05.
This is a locator, not a replacement for applicable `AGENTS.md` instructions.
[README](../README.md) is the illustrated introduction and quick start.
[Operations](operations.md), [architecture](architecture.md) and
[verification](verification.md) own detailed instructions, contracts and evidence;
source and launch/configuration files define current behavior.

## Overview and workflow entry points

DroneSortingProject simulates a drone transporting packages between warehouse
zones. ROS 1 Noetic/Python owns mission decisions, navigation and movement commands.
Unity 6000.6.0f1/C# owns the physical scene, sensing, package mechanics and rendering.
ROS-TCP-Connector/Endpoint connects them on port 10000. Package detection runs as a
separate host YOLO service; ROS calls it over HTTP (default port 10001).

| Workflow | Launcher → launch/configuration | Scene and scope |
| --- | --- | --- |
| Original package delivery | `ROS1/scripts/run_demo.sh` → `ROS1/package/launch/demo.launch`, `ROS1/package/config/demo.yaml` | `Unity/Assets/Scenes/MainWarehouse.unity`: perception, pickup, carry and release |
| Course package pickup | Same launcher with `--course` → same launch, `ROS1/package/config/course.yaml` | `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`: currently `stop_after_pickup: true`; lift and hold |
| Combined course delivery | Same launcher with `--course-delivery` → `ROS1/package/launch/course_delivery.launch`, `ROS1/package/config/course_delivery{,_depth}.yaml` | TwoWarehouseDelivery: measured loaded geometry; two full autonomous deliveries passed in Editor Play Mode |
| Navigation only | `ROS1/scripts/run_navigation.sh` → `ROS1/package/launch/navigation_demo.launch` → `depth_mapping.launch`, `ROS1/package/config/depth_mapping.yaml` | TwoWarehouseDelivery: unloaded A-to-B depth navigation; no detector or package mission |

Combined pickup → depth navigation → dropoff is implemented in a separate launch
and passed two fresh full autonomous ROS/Unity deliveries. Measured carried-envelope configuration,
self-return filtering and complementary calibrated depth views are implemented.
Experimental `navigate_after_pickup` and `depth_after_pickup` default to false. The experimental
mission ends in `HOLD_AT_DROPOFF`, without dropoff. Historical navigation successes
do not establish repeatable collision-free operation after later changes. See
[current status](../README.md#current-status-and-limitations) and [verification](verification.md#checks).
The performance fixes passed two fresh final deliveries in 243.776 s and 259.409 s,
with zero coverage HOLD and unchanged speed/safety limits. The
[diagnosis and final evidence](FINDINGS.md#implementation-verification) explain the
coordinated scans, map optimizations and acquisition/planning overlap.
The [performance plan](plans/completed-delivery-performance.md) is complete;
[human-review.md](human-review.md) indexes changes.
Raw unloaded/attached bounds and Unity compilation were verified by physical
fixtures after license recovery. Loaded clearance is configured and exercised;
both required ROS/Unity acceptance runs passed in Editor Play Mode. A rebuilt
standalone player remains unverified.

An optional local browser dashboard now shows the course, physical position/trail
and flight metrics. Add `--dashboard` to combined delivery or `dashboard:=true`
to navigation; see [operations](operations.md#live-course-dashboard) for setup, data
contracts and limits. The [completed dashboard plan](plans/completed-course-dashboard.md)
records implementation and acceptance. [PLAN.md](PLAN.md) now plans the README
refactor, now implemented with actual Unity and live-dashboard illustrations.
The observer does not change flight ownership or supply geometry to navigation.
Its separate review index is in
[human-review.md](human-review.md#live-course-dashboard--separate-task-2026-12-05).
The dashboard task's full physical delivery passed in 243.090 s; the full Python
suite passed 394 tests before its final observer review, followed by 19 affected
dashboard tests and clean Pyright after the fixes. These checks are separate from
the older performance-task acceptance above; the completed dashboard plan records
remaining limits. The author reports a successful manual demo at the current
2.0 m/s setting; [verification](verification.md#readme-illustrations) separates that
report from the agent's screenshot attempts and historical timed acceptance.

The later course-atlas presentation is implemented in `web/dashboard/{index.html,
styles.css,map.js,app.js}` under `ROS1/package/`, with local fonts in `fonts/`.
It preserves the live observer and uses the same screen for recorded UI previews.
[The presentation review](human-review.md#course-map-presentation--latest-changes)
lists the changed functions and browser-only verification; [PRODUCT.md](PRODUCT.md)
and [DESIGN.md](DESIGN.md) are scoped to this web interface. Local `.impeccable/`
metadata is ignored by Git.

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
| Package mission transport, targets and actions | `mission/delivery.py` (`DeliveryMission`); entry `mission.py`, runtime name `camera_pickup` | `test_delivery_mission.py`, `test_control_loop.py` |
| Mission phase selection | `mission/delivery_guidance.py` (`DeliveryGuidance.update_command`) | `test_delivery_guidance.py`, `test_mission_phases.py` |
| Travel ascent, arrival and observation hover | `mission/travel_guidance.py`; experimental destination progress uses `navigation/guidance.py` | `test_delivery_guidance.py`, `test_navigation_guidance.py` |
| Package selection, alignment, descent and lift | `mission/pickup_guidance.py` | `test_pickup_guidance.py`, `test_mission_phases.py` |
| Lowering, release acknowledgement, settling and optional physical confirmation | `mission/dropoff_guidance.py` | `test_delivery_guidance.py`, `test_dropoff_guidance.py` |
| Navigation destination, arrival, progress and failure; startup reset | `navigation/guidance.py` (`NavigationGuidance`), `navigation/demo.py`; entry `navigation_demo.py` | `test_navigation_guidance.py`, `test_navigation_demo.py` |
| Movement coordination and ROS publishers | `control/motion_controller.py` (`MotionController._update_command`); entry `motion_controller.py` | `test_control_loop.py` |
| Controller parameter loading/validation | `control/motion_settings.py`; shared readers `interfaces/parameters.py` | `test_motion_settings.py`, `test_parameters.py`, `test_config.py` |
| Ordinary position steps and heuristic bypass | `control/position_navigation.py`, `control/heuristic_avoidance.py` | `test_position_navigation.py`, `test_heuristic_avoidance.py` |
| Coherent movement requests and movement-method changes | `interfaces/movement_request.py`; `control/motion_controller.py` waits for execution readiness without tracking pickup phases | `test_movement_request.py`, `test_control_loop.py` |
| Depth path requests and approved on-path steps | `control/depth_navigation.py` (`DepthNavigation.update`), `control/depth_follower.py` (`FollowDecision`, `PathApproval`) | `test_depth_navigation.py`, `test_depth_follower.py` |
| Unity STOP/restart, status validation, execution timing and message encoding | `control/trajectory_execution.py`, `control/approved_trajectory.py` | `test_trajectory_execution.py`, `test_approved_trajectory.py`, `test_control_loop.py` |
| Depth observation ingestion, voxel evidence, local planning and clearance | `mapping/live_mapping.py`, `depth_map.py`, `local_planner.py`, `local_goals.py`, `clearance.py` (all under `mapping/`); entry `depth_mapping.py` | `test_live_depth_mapping.py`, `test_local_depth_map.py`, `test_live_local_planner.py`, `test_local_planner.py`, `test_local_goals.py`, `test_clearance.py` |
| Package camera synchronization, localization and grasp selection | `perception/package_perception.py`, `camera_validation.py`, `camera_geometry.py`, `package_localization.py`, `package_grasp.py` (all under `perception/`); entry `perception.py`, runtime name `package_perception` | `test_package_perception.py`, `test_camera_geometry.py`, `test_package_localization.py`, `test_package_grasp.py` |
| Detector service and startup/process management | `ROS1/tools/detector.py` and `ROS1/scripts/` (repository-relative) | `test_detector.py`, `test_launcher.py`, `test_course_delivery_launch.py`, `test_processes.py` |
| Read-only course dashboard and metrics | `dashboard/{telemetry,metrics,observer,server}.py`; entry `dashboard.py`; assets `ROS1/package/web/dashboard/`, map `ROS1/package/config/course_maps/two_warehouse.json`; observational producer clocks `interfaces/run_observation.py` | `test_dashboard_metrics.py`, `test_dashboard_server.py`, `test_course_delivery_launch.py` |

## Unity components

Runtime paths below are relative to **`Unity/Assets/Scripts/`**.

| Responsibility | Files |
| --- | --- |
| Apply absolute positions or ordered trajectory segments; report STOP/position | `ROS/DroneCommandSubscriber.cs`; feedback also in `ROS/DroneStatePublisher.cs` |
| Camera messages, seven-distance readings and topic definitions | `ROS/DroneCameraPublisher.cs`, `ROS/DroneCameraMessages.cs`, `ROS/DroneObstacleSensorPublisher.cs`, `ROS/DroneRosTopics.cs` |
| Package RGB/depth capture; navigation forward/six-direction observations | `Sensors/DroneRgbCamera.cs`, `Sensors/RgbDepthCapture.cs`, `Sensors/RgbDepthFrame.cs`, `Sensors/ForwardObstacleCamera.cs`, `Sensors/PhysicsObstacleDepth.cs` |
| Package requests, acknowledgements, attachment and release | `ROS/PackageActionBridge.cs`; `Packages/PackageHandling.cs`, `Packages/GripperController.cs`, `Packages/DeliveryPackage.cs` |
| MainWarehouse runtime wiring; course reset, contact and delivery evaluation | `Warehouse/WarehouseBootstrap.cs`, `Warehouse/WarehouseSetup.cs`, `Warehouse/WarehouseCourse.cs` |
| Spectator views; separate offline flight demonstration | `Warehouse/SpectatorCamera.cs`, `Warehouse/WarehouseCourseViews.cs`, `Warehouse/HardcodedWarehouseFlight.cs` |
| Independent physical telemetry and display layout | `ROS/DroneTelemetryPublisher.cs`, shared coordinate helpers `ROS/DroneCameraMessages.cs`; generated resource at repository path `Unity/Assets/Resources/CourseMap.json` |

Editor code is in **`Unity/Assets/Editor/`**: `DemoLauncher.cs` opens/validates a
scene; `TwoWarehouseCourseBuilder.cs` prepares the saved course;
`TwoWarehouseCourseVerification.cs` contains course/executor checks;
`DepthEnvelopeAudit.cs` measures runtime clearance extents. Scene/prefab references
and runtime-added components matter alongside the C# source.
`CourseMapExporter.cs` exports/validates the saved scene for display;
`CourseDashboardVerification.cs` checks physical telemetry and bounded nearby ROS
navigation/reset separately. `CourseDeliveryVerification.cs` runs a read-only observer of the real ROS mission
in Play Mode, recording physical attachment, contacts, containment and completion.
`DepthScanCoverageVerification.cs` exports calibrated production depth observations
with a real attached package at fixed slow-section poses; `ROS1/tools/analyze_depth_coverage.py`
replays them for coverage and timing comparisons. These fixtures do not prove
autonomous delivery. See FINDINGS.md for current implementation/acceptance results.

## Task lookup

| Change or investigate | Start here, then inspect |
| --- | --- |
| Movement, drift, stopping or feedback loss | `MotionController._update_command` → `TrajectoryExecution` for trajectory state, or `PositionNavigation` for ordinary steps → `Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs` |
| Slow combined delivery | `docs/FINDINGS.md` and `docs/plans/completed-delivery-performance.md` → measured coverage holds, scan coordination, shared evidence grids and completed acceptance; use the component tables for capture/map/planner/controller/executor ownership |
| Live course dashboard | `docs/operations.md#live-course-dashboard`, `docs/plans/completed-course-dashboard.md` → `dashboard/metrics.py`, observer/server, map exporter and independent telemetry; browser renderer/style and presentation review for UI work; no movement authority |
| README refactor | `README.md`, `docs/PLAN.md` → illustrated quick start; `docs/operations.md`, `docs/architecture.md`, `docs/verification.md` own migrated detail; `docs/images/` contains selected actual captures |
| Obstacles, route holds or clearance | `DepthNavigation.update` → `DepthPathFollower.next_step` → `mapping/live_mapping.py` and planner/clearance modules → `config/depth_mapping.yaml` or combined `config/course_delivery_depth.yaml` and launch overrides |
| Pickup/carry/drop or combined integration | `DeliveryGuidance.update_command` → travel/pickup/dropoff handlers → `MotionController._update_command` → Unity package bridge/handling; combined `config/course_delivery{,_depth}.yaml` and `launch/course_delivery.launch`; pickup-only `config/course.yaml` and `launch/demo.launch` |
| Destination, heights, speeds or timeouts | Package profiles `config/demo.yaml`, `config/course.yaml`, `config/course_delivery.yaml`; navigation arguments in `launch/navigation_demo.launch`; loaders in mission/settings code |
| Topic or message change | Python `interfaces/ros_topics.py` ↔ Unity `ROS/DroneRosTopics.cs`, then both publishers/subscribers |
| Startup, scene selection or dependencies | `ROS1/scripts/run_demo.sh`, `ROS1/scripts/run_navigation.sh`, `ROS1/scripts/internal/`; `ROS1/package/package.xml`, `ROS1/package/CMakeLists.txt`, `ROS1/package/setup.py`; `Unity/Packages/manifest.json`, `Unity/ProjectSettings/ProjectVersion.txt` |

In the task table, `config/`, `launch/` and `interfaces/` use the ROS bases defined
above. Locate the relevant tests in the component table before broad repository searches.

## Data flow and essential contracts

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
- Navigation captures use calibrated centre and side mounts: 0.5 m below the root,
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
  → WAIT_FOR_DROP → COMPLETE`; package stages depend on Unity `PICKUP_DONE` or
  `DROP_DONE`. Internal guidance phases differ from public mission state. Existing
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

## Detailed references

- [README](../README.md): illustrated overview, component summary and quick start.
- [Operations](operations.md): workflows, tuning, dashboard and recording;
  [architecture](architecture.md): topics, data flow and sensing;
  [verification](verification.md): check commands, dated outcomes and image provenance;
  [setup/troubleshooting](setup-and-troubleshooting.md): environment and startup issues.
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

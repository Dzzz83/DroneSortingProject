# Drone Sorting Project

Warehouse delivery simulation: a drone finds a package with an RGB-depth camera,
picks it up, and delivers it to a sorting zone. **ROS owns the mission and movement;
Unity owns simulation, sensors, package physics, and rendering.**

For a compact component, source-file and test index, see the
[project context map](docs/project_context.md).

This branch also includes a ROS-controlled two-warehouse course. See the
[Unity course guide](Unity/TWO_WAREHOUSE.md) for scene controls and physical contracts,
and [the review guide](docs/human-review.md) for changed files and test evidence.
The ROS instructions below use the
original `MainWarehouse` delivery demo unless `--course` or `--course-delivery` is selected. For the
separate **A → obstacle course → B navigation-only workflow**, use the
[navigation command](#navigation-only-a-to-b-demo). The combined demo performs
travel to the package → physical pickup → obstacle-course navigation → confirmed
dropoff in B. The separate combined launch has passed full autonomous ROS/Unity
delivery trials in Editor Play Mode. An optional [local course dashboard](#live-course-dashboard)
shows the physical drone position/trail and flight metrics. See
[current status](#current-status).

## Run the demo

Use a **host terminal**, outside the ROS container, without `sudo`. Run the commands
from the **repository root**: the folder containing `README.md`, `ROS1/` and `Unity/`.

| When | Script to run |
| --- | --- |
| First setup or dependencies changed | `bash ROS1/scripts/setup_demo.sh` |
| Every run or restart | `bash ROS1/scripts/run_demo.sh` |
| Two-warehouse pickup, lift and hold | `bash ROS1/scripts/run_demo.sh --course` |
| Combined course delivery | `bash ROS1/scripts/run_demo.sh --course-delivery` |
| A-to-B navigation, no package handling | `bash ROS1/scripts/run_navigation.sh` |
| Combined delivery with local map/metrics | `bash ROS1/scripts/run_demo.sh --course-delivery --dashboard` |
| Navigation with local map/metrics | `bash ROS1/scripts/run_navigation.sh dashboard:=true` |

### First-time setup

Install the [requirements](#installation) first. The
[Setup and troubleshooting guide](docs/setup-and-troubleshooting.md) covers ROS/Distrobox
installation, custom Unity/Python paths, optional GPU inference and startup problems.

For a new checkout:

```bash
git lfs install
git clone https://github.com/Dzzz83/DroneSortingProject.git
cd DroneSortingProject
git lfs pull
bash ROS1/scripts/setup_demo.sh
```

For an existing checkout, enter its root and run `git lfs pull`, then
`bash ROS1/scripts/setup_demo.sh`.

Setup creates the detector environment, verifies the included model, and builds
the ROS workspace. It checks NumPy in ROS's `/usr/bin/python3` separately from the
host detector environment. The run commands also check it before starting the
demo. Install `python3-numpy` inside the selected ROS environment if requested;
see [ROS dependency installation](docs/setup-and-troubleshooting.md#ros-environment).
Setup does not install Unity or system packages.
Wait for `[OK] Setup complete`.
Rerun setup after dependencies change, with the demo stopped. No training is needed.

### Run or restart

Open a host terminal and enter your checkout (replace `/path/to/DroneSortingProject`
with its actual location). Save Unity edits first: the runner closes this project's
previous demo editor.

```bash
cd /path/to/DroneSortingProject
bash ROS1/scripts/run_demo.sh
```

The runner builds the ROS workspace, opens `MainWarehouse`, and starts ROS and
YOLO. You do not need to run individual nodes or scripts in `scripts/internal/`.
Wait for **`[READY]`**, then press **Play** in Unity. Keep the launcher terminal open
and the **Game** view available. The saved scene is `Unity/Assets/Scenes/MainWarehouse.unity`.

### Stop and retry

Stop Play in Unity, then press **Ctrl+C** in the launcher terminal to stop ROS and
YOLO. Unity stays open. Save any edits, then use the same run command above to
start a fresh attempt.

### Two-warehouse course

Use `bash ROS1/scripts/run_demo.sh --course` after setup. This opens
`TwoWarehouseDelivery` and loads `ROS1/package/config/course.yaml`; wait for
`[READY]`, then press Play. ROS owns movement and package actions. The saved scene
disables `HardcodedWarehouseFlight`; keep it disabled for ROS operation.

The course profile observes the package near ROS `(34, 55)` and enables
`camera_pickup.stop_after_pickup`: after Unity confirms pickup and the drone
reaches its lift height, it holds with the package in phase `VERIFIED`.
It does not report `COMPLETE` or request a drop. Physical pickup/lift was previously
confirmed before the mission-phase refactor; this behavior has not been reverified
live after that refactor. Setting the option to `false` selects the existing
delivery logic toward `(34, 119.5)`, using a 3 m drone-root cruising height for the
4.5 m entrances. The option defaults to `false` when omitted.
Changing these settings does not create a safe route for the package workflow.
The separate navigation-only command has completed the static course; the
original command and `demo.yaml` retain their existing behavior. See [course coordinates and controls](Unity/TWO_WAREHOUSE.md).

The experimental mission option `camera_pickup.navigate_after_pickup` defaults
to `false` and is disabled in both profiles. When enabled it completes pickup and
lift, then selects navigation to `(dropoff_x, dropoff_y, carry_height)`
with `carry_speed` and `travel_timeout`, ending in `HOLD_AT_DROPOFF` without a
drop or `COMPLETE`. It takes precedence over `stop_after_pickup`. Navigation
uses its existing 0.15 m arrival tolerance and 90 s stall limit. A collision,
failure, or mid-mission course reset stops the combined mission; restart it
after resetting the scene. Supported launchers enable the controller's
`use_movement_requests` option. The mission sends one coherent instruction with
movement method, target, speed, issue time, attached-package requirement and course
run. Travel uses the configured avoidance system on both legs; pickup uses precise
positioning. With trajectory execution enabled, movement-method changes discard
old paths and require Unity's matching,
fresh STOP acknowledgement before continuing, with a five-second change timeout.
When smooth trajectories are enabled, precise positioning also uses ordered,
expiring segments: Unity ignores point commands after entering trajectory mode.
Depth travel retains planner/observation deadlines; positioning uses the mission
request deadline and does not claim depth-path approval.

The old experimental `depth_after_pickup` controller flag remains a compatibility
input that enables movement requests and validates smooth depth/dynamic-speed
configuration. It no longer tracks pickup phases or selects a separate workflow.
The separate `--course-delivery` option selects `course_delivery.launch`,
`course_delivery.yaml` and `course_delivery_depth.yaml`. It composes one endpoint,
mapper, package perception node, ordinary delivery mission and movement controller.
It uses depth avoidance for approach and carry, with precise positioning for package
operations. It starts at 0.5 m/s access/carry speeds, a 1 m/s controller ceiling and
50 Hz ordered execution. The navigation-only mission is absent and the package
camera stays enabled. Existing commands and profiles retain their behavior.

This profile enables `camera_pickup.require_delivery_confirmation` (default false).
It waits for one second of continuously fresh position and clean course feedback
before starting, so initial Play/camera stalls cannot start an active mission. A loaded,
delivered or contacted initial trial requires a physical reset; an active mission
fails on stale/malformed course feedback, lost attachment, contact or a reset.
Both `PICKUP_DONE` and attachment are required before lifting. Attachment remains
required through lowering, until DROP is published. After `DROP_DONE`, completion
requires the minimum settling interval and fresh same-run detached/delivered feedback
received after release. `delivery_confirmation_timeout` defaults to 10 s from the
drop acknowledgement and must exceed `settle_time` when confirmation is required.
Both settings reject malformed types/nonfinite values. Confirmation cannot be
combined with the pickup-only or experimental hold-on-arrival options. The original
demo retains its acknowledgement-plus-timer completion.

The combined profile keeps 0.03 m travel/lowering precision and uses a separate
0.15 m `grasp_tolerance` for the final descent, inside Unity's 0.22 m gripper capture
radius. The physical fixture verifies attachment at that distance. Fresh package
imagery remains required; the change avoids waiting until the final close view is
lost. Original profiles retain 0.03 m grasp tolerance. The combined carry timeout
is 1800 s after sensing holds exceeded the initial 900 s budget.

The combined profile now configures measured unloaded/carried bounds with at least
0.25 m margins. Its attached-solid filter and calibrated centre/side depth views
preserve package occlusion while observing loaded clearance. See
[geometry and sensing details](docs/depth-motion.md#geometry-gate--required-before-allowing-movement).
The project endpoint preserves healthy ROS transports when Unity repeats identical
publisher/subscriber registrations; recreating them caused a live camera connection
to disappear at startup. Unity compilation, real pickup/lift and loaded planning
have run; two fresh full autonomous deliveries also passed. See
[the review guide](docs/human-review.md) for changed functions and physical evidence.

A historical ROS-TCP smoke test completed pickup, a known bypass and settled delivery
inside B with no reported contacts. That fixture checked transport and package
mechanics; the later detector-guided autonomous deliveries are recorded under
[current status](#current-status).
[Verification details](Unity/TWO_WAREHOUSE.md#repeatable-verification).

## Installation

| Requirement | Supported setup |
| --- | --- |
| Host | x86-64 native Linux with a working graphics driver |
| Unity | Activated Editor **6000.6.0f1** |
| ROS | **Noetic**, native on Ubuntu 20.04 or in Distrobox `ros-noetic` |
| Python | Host Python **3.11** with `venv`/`pip`, plus host `python3` |
| Tools | Git + Git LFS, Bash, `flock`, `realpath`, `sha256sum`; OpenCV GL/GLib libraries |
| Optional dashboard | `python3-aiohttp` in Noetic and a browser; [setup and usage](#live-course-dashboard) |

Unity and the detector run on the host. Noetic is end-of-life; Windows/WSL is not
supported by these launch scripts. See [Setup and troubleshooting](docs/setup-and-troubleshooting.md)
for ROS/container installation and executable overrides.

## Workflow

```mermaid
flowchart LR
    A[DroneStart] --> B[Ascend and fly to observation]
    B --> C[Find and align with package]
    C --> D[Pick up and confirm attachment]
    D --> E[Ascend and carry to destination]
    E --> F[Lower, release and settle]
```

Check that the package is physically carried and rests inside the destination.
`COMPLETE` alone does not prove correct placement or collision-free travel.
A mission performs one delivery; repeated cycles and automatic failure recovery
are not implemented.

| Spectator camera control | Action (click the Game view first) |
| --- | --- |
| Right mouse, held | Enter free flight and look around |
| WASD; Q/E | Move; move down/up while holding right mouse |
| Shift | Move faster while holding right mouse |
| Release right mouse / Esc | Release cursor; leave view in place |
| F | Return to drone-follow view |

Free flight can pass through geometry. It does not move the drone or its sensor camera.

## What to change and where

Edit the **source** files below, not copies under `ROS1/build/`. Restart the demo
after ROS configuration changes. Stop Play before editing Unity and save the scene.

| I want to… | Edit here | What to change |
| --- | --- | --- |
| Move the delivery destination | [config/demo.yaml](ROS1/package/config/demo.yaml), `camera_pickup` | `dropoff_x`, `dropoff_y`; `carry_height` and `release_height` refer to the **drone root** |
| Move the visible destination zone | `SortingZoneAVisual` and `SortingZoneA` in the Unity Hierarchy | Move both to match the ROS destination; changing YAML does not move these objects |
| Change the starting position | `DroneStart` in `MainWarehouse`, and the drone transform | `DroneStart` is a scene marker; the mission starts from the drone's reported position |
| Change drone speed | [Demo settings](#demo-settings), `camera_pickup` | Separate speeds for travel, approach, descent, lift and lowering; `motion_controller.speed` sets the ceiling |
| Change the observation point or flight heights | [config/demo.yaml](ROS1/package/config/demo.yaml), `camera_pickup` | `observation_x`, `observation_y`, `observation_height`, `carry_height`, `release_height` |
| Change the package search area | Same YAML, `package_perception` | `pickup_bounds`: `[min X, max X, min Y, max Y]`; `surface_height_range` filters package tops |
| Change obstacle avoidance and feedback limits | Same YAML, `motion_controller` | `enable_obstacle_avoidance`, speed, stale-feedback timeouts and `maximum_command_lead` (metres) |
| Change the warehouse viewing camera | Select **Player → CinemachineCamera**, then **SpectatorCamera** in the Inspector | Follow view position, distance, focus offset, smoothing and free-camera speed; implementation: [SpectatorCamera.cs](Unity/Assets/Scripts/Warehouse/SpectatorCamera.cs) |
| Change the drone's perception camera | [DroneRgbCamera.cs](Unity/Assets/Scripts/Sensors/DroneRgbCamera.cs) | Mount position/rotation and lens/resolution defaults; this camera is created under `PackageRgbCamera` at Play |
| Change pickup/drop mechanics | [PackageHandling.cs](Unity/Assets/Scripts/Packages/PackageHandling.cs), drone/package prefab Inspectors | Detection range, package mount, gripper and attachment/release behavior |
| Change package placement or warehouse geometry | `MainWarehouse` scene; prefabs under `Unity/Assets/Prefabs/` | Edit saved scene objects or prefab assets, preserving required component references |
| Change detector/model behavior | [detector.py](ROS1/tools/detector.py), [model notes](ROS1/models/README.md) | Inference settings; model override and GPU settings are in the advanced guide |

**Coordinates:** metres; Unity `(X, Y, Z)` becomes ROS `(X, Z, Y)`. Unity **Y** and
ROS **Z** are vertical. For example, ROS destination `(12, 55)` lies at Unity
horizontal `(X=12, Z=55)`. Changing flight targets does not generate a new safe route;
check warehouse obstacles and package clearance.

### Demo settings

[ROS1/package/config/demo.yaml](ROS1/package/config/demo.yaml) is the main file for
ROS demo tuning. Edit it directly; ordinary tuning does not require changing
Python code or rerunning setup. Its three sections control:

| YAML section | What you can change |
| --- | --- |
| `camera_pickup` | Mission: destination, observation point, heights, speeds, pickup tolerances and phase timeouts |
| `motion_controller` | Movement: maximum speed, obstacle avoidance, feedback timeouts and command-lead limit |
| `package_perception` | Vision: package search bounds, accepted surface heights and maximum observation age |

Mission numeric parameters must be finite numbers, not booleans or quoted strings.
`required_observations` must be a positive integer. Horizontal destination and
observation coordinates may be zero or negative; pickup limits remain positive.

All speeds below are **metres/second**, under `camera_pickup`:

| Parameter | Movement stage |
| --- | --- |
| `access_speed` | Ascend and fly to the observation point |
| `approach_speed` | Align above the selected package |
| `descent_speed` | Descend to pick it up |
| `lift_speed` | Lift immediately after attachment |
| `carry_speed` | Ascend to carry height and transport the package |
| `lowering_speed` | Lower at the destination before release |

For example, use **1 m/s** for the long flights by editing these existing values
(keep the rest of the YAML file):

```yaml
camera_pickup:
  access_speed: 1.0
  carry_speed: 1.0

motion_controller:
  speed: 1.0
```

`motion_controller.speed` is the **maximum allowed speed**, not a multiplier.
Every requested mission speed must be at or below it; higher requests are rejected
and stop movement. Keep `enable_dynamic_speed: true` so the mission selects each
stage's speed. Start by changing access/carry speeds while keeping pickup and
lowering slower.

`maximum_command_lead` is a distance limit, not a speed. If the controller logs
`WAIT_FOR_FEEDBACK`, it is waiting for Unity's reported position to catch up;
raising a requested speed alone may not increase actual movement speed.

To apply changes: stop Play, press **Ctrl+C** in the launcher, save Unity edits,
edit the YAML, then run `bash ROS1/scripts/run_demo.sh`. Wait for `[READY]` and
press Play. Verify obstacle avoidance, pickup and final placement at the new speeds.

## Project Structure

| Location | Responsibility |
| --- | --- |
| `ROS1/scripts/{setup_demo,run_demo,run_navigation}.sh` | Setup, package demos and navigation-only entry points |
| `ROS1/scripts/run_recording_demo.sh` | Separate standalone navigation build/recording workflow |
| `ROS1/scripts/internal/` | Environment selection, workspace build and ROS supervision |
| `ROS1/package/config/{demo,course}.yaml` | Original demo and two-warehouse mission/controller/perception settings |
| `ROS1/package/config/course_delivery{,_depth}.yaml` | Combined delivery mission and measured unloaded/carried depth-planning settings |
| `ROS1/package/config/dashboard.yaml`, `ROS1/package/config/course_maps/` | Observer bounds and generated course display geometry |
| `ROS1/package/launch/` | Start ROS nodes and TCP endpoint; load configuration |
| `ROS1/package/nodes/` | Thin ROS entry points; `monitor.py` prints terminal status |
| `ROS1/package/python/drone_sorting/` | Mission, control, perception, mapping, navigation and shared interfaces |
| `ROS1/package/web/dashboard/` | Buildless local SVG course map, trail and HTML metric panel |
| `ROS1/tools/` | Detector service, depth-map replay, scoped process cleanup and memory check |
| `ROS1/tests/` | Regression tests; keep these with the source |
| `ROS1/models/`, `requirements/` | Included checkpoint/provenance and detector dependencies |
| `Unity/Assets/Scenes/`, `Prefabs/` | Saved warehouse scene, drone and package |
| `Unity/Assets/Scripts/` | Unity code, grouped by responsibility below |
| `Unity/Assets/Editor/DemoLauncher.cs` | Opens and validates the saved scene; waits for editor readiness |
| `Unity/Assets/Editor/CourseMapExporter.cs`, `Unity/Assets/Editor/CourseDashboardVerification.cs` | Display-map export/validation and focused physical telemetry/navigation fixtures |
| `Unity/Assets/UnityWarehouseSceneHDRP/` | Imported warehouse models, materials, lighting and decorative shelf script |
| `Unity/Assets/{Settings,Materials,DroneDelivery,TextMesh Pro,Shaders,Resources}/` | Rendering settings/materials, text/depth shaders, ROS connection prefab and generated course display resource |
| `Unity/Packages/`, `ProjectSettings/` | Dependency versions and Unity project settings |
| `ROS1/build/`, `Unity/Library/` | Ignored generated dependencies/workspace/logs and Unity import cache |
| `docs/` | Project map/handoff, setup, planner/movement details and historical measurements; `plans/team-overview-plan.docx` retains team requirements |

The Catkin package is separate from `build/` to prevent ROS resource searches
following generated workspace symlinks back into the package.

## Main Components

| ROS module under `ROS1/package/python/drone_sorting/` | Responsibility |
| --- | --- |
| `mission/delivery.py` | ROS transport: read settings, receive feedback, publish targets/actions/state |
| `mission/delivery_guidance.py` | Mission coordinator: travel to pickup → pickup → travel to destination → existing dropoff or hold |
| `mission/travel_guidance.py` | Travel ascent, destination arrival and observation-point hover |
| `mission/dropoff_guidance.py` | Lower, release acknowledgement and settling |
| `mission/pickup_guidance.py` | Select/track a package, align, descend, request pickup and lift |
| `control/motion_controller.py` | ROS movement coordinator: feedback, reset, movement-method changes, safety gates and the sole position/trajectory publishers |
| `control/motion_settings.py` | Read and validate controller parameters; defaults and supported mode combinations |
| `control/position_navigation.py` | Select the next ordinary position step and heading, with optional heuristic avoidance; no ROS transport |
| `control/trajectory_execution.py` | Unity status validation, STOP retries/confirmation, restart and movement execution-time checks; produces messages without publishing |
| `control/approved_trajectory.py` | Encode ordered, expiring movement/STOP messages in the existing Unity protocol |
| `control/heuristic_avoidance.py` | ROS-independent wall-following decisions, bypass memory and obstacle-biased movement directions |
| `control/depth_navigation.py`, `depth_follower.py` | Request local paths and select steps on approved paths; each MOVE carries an immutable snapshot of its plan/observation times and course run |
| `perception/package_perception.py` | Synchronize camera inputs, call detector and publish candidates |
| `perception/camera_validation.py`, `camera_geometry.py` | Validate camera data and convert image/depth coordinates |
| `perception/package_localization.py`, `package_grasp.py` | Locate packages in the warehouse and estimate grasp readiness |
| `mapping/depth_map.py` | Local map: occupied, free-ray evidence and unknown space |
| `mapping/local_goals.py`, `mapping/clearance.py` | Reachable observed-space goals and full-envelope clearance queries |
| `navigation/guidance.py` | Reusable destination, physical arrival and failure decisions; no ROS publishing or scene startup |
| `navigation/demo.py`, `nodes/navigation_demo.py` | Standalone navigation ROS wiring, course reset, package-camera pause and target/status publishing |
| `mapping/live_mapping.py`, `nodes/depth_mapping.py` | Synchronize forward observations, update the map and publish map/status topics |
| `interfaces/movement_request.py` | Immutable, validated ROS-only movement instruction |
| `interfaces/ros_topics.py` | ROS topic names; keep shared topics aligned with Unity's `DroneRosTopics.cs` |
| `interfaces/run_observation.py` | Producer-owned observational run identity, milestones and frozen wall-clock durations |
| `dashboard/telemetry.py`, `metrics.py` | Validate dashboard inputs; accumulate physical motion/trail, correlate run feedback and retain delivery confirmation |
| `dashboard/observer.py`, `server.py`; entry `ROS1/package/nodes/dashboard.py` | Subscribe without command publishers; serve loopback HTTP/WebSocket and bounded recovery snapshots |

| Unity scripts under `Unity/Assets/Scripts/` | Responsibility |
| --- | --- |
| `Warehouse/WarehouseBootstrap.cs`, `WarehouseSetup.cs` | On Play, wire ROS/sensors, configure the saved spectator and make the drone kinematic |
| `Warehouse/SpectatorCamera.cs` | Human viewing camera: follow and free flight |
| `ROS/DroneCommandSubscriber.cs`, `DroneStatePublisher.cs` | Apply ROS movement commands and report position |
| `ROS/DroneTelemetryPublisher.cs`, `Warehouse/WarehouseCourse.cs` | Camera-independent stamped physical pose and course/session/reset observations |
| `ROS/DroneObstacleSensorPublisher.cs` | Seven distances: front, upper-front, lower-front, left, right, up, down; `-1` means clear within range |
| `Sensors/DroneRgbCamera.cs` | Drone sensor mount and lens |
| `Sensors/ForwardObstacleCamera.cs`, `PhysicsObstacleDepth.cs` | Opt-in forward RGB and sparse physics-depth sensor with ROS-controlled heading |
| `Sensors/RgbDepthCapture.cs`, `RgbDepthFrame.cs` | Capture synchronized RGB/metric depth and hold frame data |
| `ROS/DroneCameraPublisher.cs`, `DroneCameraMessages.cs` | Publish image, calibration, poses and transforms |
| `ROS/PackageActionBridge.cs`, `DroneRosTopics.cs` | Translate ROS package actions/confirmations; shared topic names |
| `Packages/PackageHandling.cs`, `GripperController.cs` | Detect nearby packages, move jaws and manage pickup/drop |
| `Packages/DeliveryPackage.cs`, `DeliveryRotor.cs` | Attachment/release physics and rotor visuals |

The warehouse is a **saved scene**, not generated by a scene-builder script.
Some components are installed when Play begins, so they appear only at runtime.

## Current Data Flow

```mermaid
flowchart LR
    Sensor[Unity RGB-depth sensor] --> Perception[ROS perception]
    Perception <--> Detector[YOLO detector service]
    Perception --> Mission[ROS mission]
    Mission --> Controller[ROS motion controller]
    Controller --> Drone[Unity drone]
    Drone -->|Position and obstacle feedback| Controller
    Drone -->|Position feedback| Mission
    Mission -->|PICKUP / DROP| Packages[Unity package mechanics]
    Packages -->|PICKUP_DONE / DROP_DONE| Mission
    Drone -->|Physical telemetry| Observer[Optional ROS dashboard observer]
    Mission -->|Run observations| Observer
    Layout[Static course display export] --> Observer
    Observer --> Browser[Local browser map and metrics]
```

| ROS topics | Data / purpose |
| --- | --- |
| `/drone/movement_request` | `String` JSON: authoritative ROS-only movement method, target, speed, issue time, package requirement and course run |
| `/drone/{current_position,target_position,command_position}` | `geometry_msgs/Point`: feedback → mission target → applied movement |
| `/drone/command_speed`, `/drone/travel_heading` | `Float32` speed and `Vector3` sensor heading |
| `/drone/obstacle_distances` | `Float32MultiArray`, ordered seven-sensor distances |
| `/drone/{package_action,package_action_status}` | `String` pickup/drop requests and physical-operation confirmations |
| `/drone/{mission_state,pickup_trial_status}` | `String` public mission state and detailed guidance JSON |
| `/drone/camera/{rgb/image_raw,depth/image_raw,camera_info,pose}` | RGB8, metric 32FC1 depth, calibration and camera pose |
| `/drone/current_pose`, `/tf`, `/drone/package_candidates` | Drone pose, transforms and perception JSON |
| `/drone/forward_camera/{rgb/image_raw,depth/image_raw,camera_info,pose,drone_pose}` | `Image` RGB8/32FC1 depth, `CameraInfo` calibration and `PoseStamped` camera/drone poses sharing a capture timestamp |
| `/drone/forward_camera/range_max` | `Float32`: maximum optical-axis depth, 15 m |
| `/drone/avoidance/{camera_enabled,camera_heading}` | `Bool` enable request and `Vector3` heading in ROS warehouse axes; XYZ supports six-direction sensing |
| `/drone/avoidance/depth_view_request` | `String` JSON: mapper session/start time, course reset, request number and view index 0–23; empty selects legacy heading control |
| `/drone/forward_camera/view_capture` | `String` JSON: echoed view request, producer capture sequence and acquisition seconds/nanoseconds; joined by exact timestamp with depth/calibration/poses |
| `/drone/local_map/{occupied,free}` | Separate `sensor_msgs/PointCloud2` voxel centres in ROS `warehouse`; unknown cells are absent |
| `/drone/local_map/status` | `String` JSON: observation age, processing time, cell counts, reset sequence and wait/rejection reason |
| `/drone/telemetry` | Camera-independent physical pose, source clocks and session/reset/layout identity; [dashboard contract](#live-course-dashboard) |
| `/drone/course/observations` | Physical attachment/delivery/contact and package position, with reset/session identity and acquisition time |

Runtime node names `camera_pickup` and `package_perception` match the YAML sections.
They are ROS identities; the readable entry points are `mission.py` and `perception.py`.

To read mission control, start at `DeliveryGuidance.update_command()`. It selects
the active travel, pickup or dropoff handler; those handlers own their internal steps. Initial
travel includes ascent and observation-point hover. Pickup owns selection, alignment,
descent, attachment acknowledgement and lift. After verified pickup, the coordinator
selects travel to the configured destination or the requested pickup-only hold.

For movement execution, start at `MotionController._update_command()`: handle a
course reset, accept the movement request, confirm execution readiness, check
feedback, then use configured avoidance for `TRAVEL` or direct steps for `POSITION`.
`HOLD` stops movement. The controller does not interpret pickup diagnostic phases.
`TrajectoryExecution` owns STOP identity, retries, confirmation and execution timing;
it produces messages and the controller alone publishes movement.

The launchers set `use_movement_requests: true`. `/drone/movement_request` carries
`mode` (`TRAVEL`, `POSITION`, `HOLD`), `target` (ROS X/Y horizontal, Z up, metres),
`speed` (m/s), `issued_time` (ROS seconds), `requires_package` and `reset_sequence`.
A request expires after 0.5 seconds; malformed requests stop movement, older issue
times cannot replace newer instructions, and depth execution rejects other course
runs. With trajectory execution enabled, method changes wait for confirmed stopping
before switching. Target/speed and pickup-status topics remain diagnostic outputs
for existing consumers; they
cannot override movement requests. Without this option, the controller retains
legacy target/speed input for standalone tools and configured travel avoidance.

The controller owns three distinct ROS warehouse positions: `target_position` is
the current mission destination, `current_position` is Unity's reported physical
position, and `command_position` is the last position ROS commanded. Ordinary
feedback never rewinds the command. Only a matching, fresh STOP acknowledgement
can reanchor it to Unity's confirmed stopped position. Trajectory execution owns
all pending STOP messages, retry times and command numbers; navigation owns bypass
or path progress. Movement-method changes discard old paths through `discard_previous_path()`.

A depth MOVE carries its own `PathApproval`; command preparation does not reread
mutable follower status. A short remaining approval window waits without cancelling
already valid queued motion. `local_goal_reached` also lets queued movement finish;
other depth HOLDs request STOP. Existing plan/observation limits, execution expiry,
course identities and command-lead limits are preserved.

## Verification

Latest recorded verification is from **2026-12-05**: the complete Noetic suite
passed **394 tests, no skips**, before the final dashboard observer review. All
**19 affected dashboard tests** passed after its three regression fixes; the
entire expanded suite was not rerun afterward. Pyright reported zero diagnostics.
Python parsing, shell/JavaScript syntax, Unity compilation/fixtures and two nearby
physical navigation arrivals/reset also passed. A full ROS/Unity delivery with
the dashboard passed in **243.090 s** before the final observer-only fixes. See
[dashboard acceptance and provenance](docs/PLAN.md#acceptance-criteria-and-results)
for time boundaries, measurements and remaining verification limits.

The later course-atlas UI was checked with recorded data at presentation and
narrow browser sizes. During the pre-push documentation check, all **19 dashboard
tests passed on host Python 3.14** after updating the HTTP page-identity assertion
for the new title. That is a metrics/transport check, not a new Noetic or physical
mission result. A fresh `run_typecheck.sh` attempt failed before Pyright started:
Distrobox could not enter Noetic because `newuidmap` reported `Could not set caps`.
The earlier Noetic results above remain historical; the full suite, Unity compile
and ROS/Unity mission were not rerun in this documentation check.

Earlier performance-task acceptance on 2026-12-04 passed **376 Noetic tests, no
skips**, zero type diagnostics, parsing of its 10 changed Python files, Unity
checks and two full source Editor Play Mode + ROS deliveries in **243.776 s** and
**259.409 s**.
[FINDINGS.md](docs/FINDINGS.md#implementation-verification) owns the final
performance evidence and verification limits.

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

### Depth-based sensor and local map

The forward camera is separate from the package camera: 320 × 240 RGB/depth at a
requested 6 Hz, with a 90-degree lens and calibrated centre/corner origins 0.5 m
below the drone root. Corner views sit 1.25 m behind and beside horizontal viewing
direction; vertical views use a positive ROS-X offset. Calibration uses optical axes
X right, Y down, Z forward; camera/drone poses use ROS `warehouse` coordinates
(X/Y horizontal, Z up). Depth is optical-axis metres in [0.2, 15]. Positive infinity
means no solid hit within the declared range; NaN means unsampled, invalid or too
near. Forward depth measures Unity physics surfaces at every eighth row and
column, shifting that measured grid by four pixels on alternate sweeps. ROS consumes
both grids at stride four; other pixels remain NaN. Invisible solid collision proxies
remain visible to sensing.
RGB still comes from the renderer. This avoids approving the empty-looking space
inside conservative forklift collision boxes. Triggers and the drone's own
colliders are excluded; an attached package remains an occluder. The package
camera retains its existing rendered depth, settings and NaN convention.

`WarehouseSetup` installs the forward sensor at runtime. It stays idle until a ROS
consumer requests capture. Consumers should repeat enable/heading requests until
frames arrive after startup or reconnection. Match bundles by acquisition timestamp,
not independent per-topic sequence counters. Drone body renderers are hidden only
during capture; carried-package geometry remains visible as a real occluder. Body
meshes use a per-renderer CPU fallback so HDRP applies that mask reliably; original
material properties are restored when the sensor is disabled.

The local map uses 0.25 m voxels in a window approximately 16 × 16 × 6 m centred
on the drone. Standalone mapping retains observations for 2 seconds; autonomous
navigation and combined delivery use 6 seconds. ROS samples at stride four to
consume both sparse measured ray grids. Finite returns mark occupied cells with a configurable 0.1 m
surface uncertainty band and contribute free-ray evidence before the surface.
Invalid samples, unseen regions and expired evidence remain unknown. Standalone
mapping does not clear no-hit rays; the autonomous launches enable bounded
positive-infinity no-hit evidence using the sensor's declared range.
Occupied evidence takes priority until it expires. A free-ray cell does not
certify clearance for the drone/package volume. Call `reset()` for a new trial.
These defaults are map parameters, not validated flight-clearance margins.

Autonomous volume scans now default to coordinated view requests. The mapper owns
the six directions × two calibrated mounts × two actual ray grids; extra captures
repeat the same requested view until integration advances it. Capture counters
remain independent of ROS transport header counters. The mapper validates request
identity, actual camera pose/direction and measured pixel grid. In coordinated
mode it requests the next acquisition after integration, overlapping capture with
planning while retaining only the newest matching bundle and enforcing the original
freshness limits. Heading-only mapping retains its separate compatible path.

Mapping diagnostics report wall and worker CPU integration/snapshot times. For a
bounded diagnostic run, `DEPTH_MAPPING_PROFILE=/absolute/path/to/output.pstats`
enables a worker CPU profile written on orderly ROS shutdown. Profiling adds
overhead; its elapsed times are not performance acceptance measurements.

Replay existing project forward-camera recordings from the repository root
(`python3` needs NumPy; choose a new output directory for every run):

```bash
PYTHONPATH="$PWD/ROS1/package/python:$PYTHONPATH" \
  python3 ROS1/tools/replay_depth_map.py \
  --input /path/to/forward-recordings --output ROS1/build/depth-map-replay
```

The reader supports the project's live `frame-*.npz` recordings and Unity
`.json`/`.depth.f32` capture pairs. It exports `cells.csv` and `summary.json`;
missing/expired cells are unknown. It does not load Unity obstacle geometry.
The replay tool runs offline. For live observations, use the separate mapping-only
launch below. Replay mode has no planner. The live mapping node also exposes a *passive*
local planner that publishes only proposed paths and hold reasons, not movement
commands. The standalone mapping configuration supplies an unloaded envelope with
provisional margins. The combined profile supplies measured unloaded/carried bounds
with at least 0.25 m margins. Missing required envelope configuration blocks planning.

After normal project setup, open a Noetic terminal (`distrobox enter ros-noetic`
when using the container). From the repository root:

```bash
source /opt/ros/noetic/setup.bash
cd ROS1/build/linux-camera-workspace
catkin_make -j2 -l2
source devel/setup.bash
roslaunch drone_sorting depth_mapping.launch
```

Open `Unity/Assets/Scenes/TwoWarehouseDelivery.unity` in Unity and press Play.
Use this launch instead of `run_demo.sh` for mapping-only work: it starts just the
ROS-TCP endpoint and map node, without detector, mission or controller nodes.
Stop Play, then use Ctrl+C in the launch terminal to stop ROS. The node releases
its camera-enable request on shutdown.

Edit `ROS1/package/config/depth_mapping.yaml` for resolution, horizontal/vertical
window radii, history age, uncertainty margin, pixel stride, accepted observation
age, update rate and camera heading (ROS horizontal X/Y). The default map loop is
4 Hz and accepts observations no older than 0.5 s. Camera requests repeat at 1 Hz
through startup/reconnection. Synchronization uses acquisition timestamps, not
per-topic sequence numbers. There is one replaceable pending bundle; newer complete
observations supersede pending work instead of creating a processing backlog.

Inspect `/drone/local_map/status` with `rostopic echo`. If RViz is available, set
Fixed Frame to `warehouse` and add PointCloud2 displays for the occupied/free
topics. Point positions are voxel centres. Clouds are evaluated at their header
stamp; status separately reports the last accepted observation's age. `ACTIVE`
means the input is being mapped, not that a route is safe. Free cells remain
sampled-ray evidence, not clearance for the drone/package volume.

When input stops, status becomes `WAITING` with `stale_observation`. Both clouds
continue publishing and become empty as evidence exceeds the configured history age.
A changed course `reset_sequence` clears the map and pending observations; captures
preceding the received reset are rejected. Recovery after an input gap longer
than the configured gap limit starts a fresh history (the evidence lifetime for
volume scans, otherwise the accepted observation age). Course observations
supply reset identity and attachment state. Attachment selects the unloaded or
carried planner envelope; package positions and course obstacle geometry are not
perception inputs for mapping or route selection.

A stationary live integration check accepted 27 observations with no rejected
frames, produced occupied/free clouds and emptied both after input stopped.
The separate position subscriber received no samples, so that run did not verify
zero drift. Nineteen focused map/adapter tests and the catkin build passed.
That initial passive check did not verify movement. Subsequent navigation-only
flight results are recorded below.

## Depth movement prototype

Milestone 2 adds an **opt-in** depth-only controller experiment. The default
workflow still uses heuristic avoidance. It holds when front and both sides are
blocked and rechecks a selected bypass side before moving. Before moving, measure
and configure the full drone envelope and read [depth-motion instructions](docs/depth-motion.md).
The navigation-only workflow below has now verified obstacle detours on the saved
static course. Planner status includes a compact `start_clearance` voxel breakdown
to diagnose initial HOLDs. Historical yaw-only tests found vertical blind spots;
the navigation launch now uses six-direction sensing. See the
[clearance diagnosis](docs/depth-planner.md#diagnosing-initial-clearance).
The ROS freshness delay has been corrected without increasing freshness limits;
[timing measurements and verification](docs/depth-motion.md#freshness-timing-and-the-ros-queue-fix)
record the result. The separate path-following oscillation and final-arrival reset
were also corrected; [short-flight verification](docs/depth-motion.md#path-continuity-and-arrival-fix)
covers repeated nearby arrivals and approval-expiry stopping.

## Navigation-only A-to-B demo

For teammates with the existing Linux/Noetic setup, pull the latest
`feat/depth-avoidance` branch in the same checkout. Open the Unity project with
Editor **6000.6.0f1**, let imports and compilation finish, then follow the command
below. No detector setup is needed for navigation. The existing prepared ROS
workspace must still be present; the launcher rebuilds it against the updated
sources. If Unity reports missing Git LFS assets, run `git lfs pull` first.

Open `Unity/Assets/Scenes/TwoWarehouseDelivery.unity` in Unity, then run:

```bash
bash ROS1/scripts/run_navigation.sh
```

You can invoke this script from any directory using its absolute path. Keep the
terminal open during the run. Use **Ctrl+C** to stop ROS, or Unity's **Reset physical
trial** button to replay without another terminal command. `--help` shows the
available launch overrides; for example `speed:=1.5`. The launcher refuses to
start alongside an existing ROS run, preserving one movement controller.

The command rebuilds the prepared Noetic workspace (native or Distrobox), starts
one TCP endpoint, depth mapper, shared motion controller and navigation coordinator.
It leaves the Unity editor open and starts no YOLO detector or package mission.
Press Play if stopped. The coordinator requests a physical trial reset, then
requests ROS destination `(34, 119.5, 3)` from the saved A start `(34, 50, 3)`.
There are no route waypoints or scene obstacle coordinates in the navigator.

Course camera controls (click the Game view first): **1** overview, **2** follow,
**3** yard, **F** reset default follow. Hold right mouse and use mouse/WASD/Q/E
to adjust the view; Shift accelerates movement. Follow mode keeps the adjusted
offset attached to the moving drone. Overview/yard allow free flight and keep the
view in place after release. Release right mouse or Esc to release the cursor.
These controls affect only the spectator camera.

The opt-in launch uses six-direction sensing, bounded no-hit range evidence,
six-second evidence history for the static course, 2.0 m/s requested speed and
the existing unloaded envelope. Plan/observation freshness limits remain 0.35/0.5 seconds.
The mapper selects reachable intermediate goals in observed free space, rechecks
their complete envelope paths and penalises recently completed goals to discourage
cycling. If no reachable goal is observed it holds and continues sensing.

`/drone/navigation/status` (`std_msgs/String`, JSON) reports `WAITING`, `NAVIGATING`,
`ARRIVED` or `FAILED`. Arrival requires fresh Unity position within 0.15 m of the
destination for one second, with no reported contacts. Contacts, 90 seconds without
0.5 m displacement, 10 seconds of lost feedback during a run, or the 900-second
mission limit stop target publication and report failure. The shared controller
also stops on stale targets, stale approval or contact telemetry. Resetting the
physical trial starts a new run. Ctrl+C stops ROS; Unity holds its last position.
The navigation node's `timeout`, `stall_timeout`, and `arrival_tolerance`
parameters require positive, finite numbers; booleans and strings are rejected.
The controller's `depth_maximum_observation_age` and `depth_goal_lookahead`
also reject booleans and strings, preserving their positive-age and 0.5–5 m lookahead limits.
The navigation node's `speed` must be finite, positive and at most 10 m/s, and is
passed consistently to the controller by the navigation launcher.
Motion-controller numeric settings (`speed`, `update_rate`, `maximum_command_lead`,
`position_timeout`, `target_timeout`, `speed_timeout`) likewise require numbers;
their existing range and finite-value checks still apply.
Controller flags `enable_dynamic_speed`, `enable_obstacle_avoidance`,
`depth_smooth_trajectory_enabled`, `use_movement_requests` and `depth_after_pickup`
require actual booleans.
The controller refactor tightens previously permissive flag loading: strings such
as `"false"` and integers are rejected, including flags for inactive modes. Existing
YAML booleans, parameter names, defaults and valid mode combinations are unchanged.

For a short diagnostic run, for example:

```bash
bash ROS1/scripts/run_navigation.sh 'destination:=[34.0,85.0,3.0]' speed:=0.3
```

Use `reset_on_start:=false` only to continue from the current physical position.
The node's `reset_on_start` parameter requires a boolean; strings and numbers are rejected.
Do not run this alongside another mission/controller. Existing delivery commands
retain their original behavior.

Two historical ROS/Unity runs at **2 m/s requested speed** reached B
with zero final reported position error and no reported contacts, in **152.1 s**
and **151.4 s**. Earlier 1 m/s runs took approximately 187–206 s and also verified
stopping and recovery when mapper approvals expired. Clearance, freshness and
command-lead limits are unchanged. Actual travel includes sensing holds and
detours, so requested speed is not the average speed. These results cover the saved static course and unloaded drone;
those navigation-only results do not establish loaded delivery. Current combined
delivery results are below; dynamic obstacles remain unverified.
[Detailed verification](docs/depth-motion.md#navigation-only-integration).

## Live course dashboard

The optional local dashboard shows a schematic top view of `TwoWarehouseDelivery`,
the real drone position/trail, measured speed, travel direction, altitude, motion
state, mission phase, travelled distance and navigation/delivery timers. It runs
offline in a browser and observes the existing ROS graph without publishing commands.

Install the optional server dependency in the selected **Noetic environment**:

```bash
sudo apt-get install python3-aiohttp
```

The implementation was tested with Ubuntu Focal's `python3-aiohttp`
`3.6.2-1ubuntu1` and ROS Python 3.8.10. Existing launches do not import this
dependency unless the dashboard is requested. Use one of these host commands:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --dashboard
bash ROS1/scripts/run_navigation.sh dashboard:=true
```

These are separate alternatives, not simultaneous workflows. Wait for READY,
press Play in the course scene, and open [Course Monitor](http://127.0.0.1:10002).
The service binds loopback; this was verified from the host with the existing
`ros-noetic` Distrobox. Browser closure does not stop flight. Ctrl+C stops the
launcher and its observer; a later observer failure does not shut down flight.
Missing dependencies, an invalid map or an occupied dashboard port fail the
explicit dashboard startup request before launching the mission.

Port 10002 is the default live service for these launches. The port-10003 page
used during presentation work was a temporary saved-flight preview, labelled
Recorded preview; it does not indicate a running Unity simulation. That adapter
is not included in the repository and is not required to monitor a live demo.

To attach only the observer to an existing supported graph, use a sourced,
prepared Noetic workspace and `roslaunch drone_sorting dashboard.launch`.
This launch starts no endpoint, mission or controller. `port:=10003` overrides
the standalone observer port. Two simultaneous browser viewers are supported.

Map controls include fit-route/whole-course, zoom, drag-to-pan and follow-drone.
With the map focused, arrow keys pan, `+`/`-` zoom and `0` fits the route.
ROS +X is right, +Y up and Z altitude; the map never rotates with travel direction.
Hatched structures are overhead obstacles with height ranges available on hover.
The map is presentation ground truth, not the sensor map or a clearance approval.
No obstacle layout is supplied to the navigation planner.

The course-atlas presentation gives the map most of the screen, with labelled
warehouses/loading yard, distinct pickup/dropoff symbols, a screen-sized drone
marker and a blue observed trail. Telemetry occupies a secondary rail on desktop
and follows the map on narrow screens. Source Sans 3 is bundled locally under
the dashboard's `fonts/` directory, including its open-font license; no font
service is needed at runtime. The visual system is recorded in [DESIGN.md](DESIGN.md).
If the browser denies full screen, the footer explains how to open the dashboard
in a standard browser.

The generated map is exported from the saved scene. After intended layout edits,
save the scene and select **Drone Delivery > Export Course Dashboard Map** in
Unity. The exporter does not rebuild the course. It writes identical generated
data to `ROS1/package/config/course_maps/two_warehouse.json` and
`Unity/Assets/Resources/CourseMap.json`; keep both and the Unity `.meta` file.
Once per Play session, an Editor-only check validates the layout revision.
A stale/unverified layout hides the course background and displays a warning.
Standalone player layout validation remains outside the accepted workflow.

Measurement rules:

- Speed uses sampled 3D physical displacement and source monotonic wall time,
  not commanded speed or Rigidbody velocity. Distance accumulates valid 3D
  increments independently of display smoothing and trail simplification.
- Travel direction is measured horizontal movement, clockwise from +Y toward
  +X; stationary/vertical-only motion has no horizontal direction. Altitude
  and ascending/descending are separate. Body orientation is transported but
  is not an additional first-release display arrow.
- Navigation time runs from the producer's navigation-stage start to arrival;
  in combined delivery this is `TRAVEL_TO_DROPOFF` through entry into `DROPOFF`,
  including ascent/holds. Delivery time covers accepted mission start through
  physically confirmed completion. Terminal durations remain frozen.
- The service retains active metrics across browser refresh/reconnection. Source
  gaps above 0.5 s, discontinuities and resets are never joined into artificial
  travel. Missing history is labelled partial; stale speed is unavailable, not
  zero. Service restart loses accumulated history and is shown as partial.
- Fresh physical delivery confirmation is retained when feedback arrives, even
  if no browser is connected. After a source gap, motion shows awaiting motion
  until fresh consecutive samples provide a measurement.
- A physical reset creates a new dashboard trial. Navigation can repeat through
  its existing reset procedure; the combined mission still requires restarting
  after a mid-mission reset. A new Play session has a separate identity even
  when its reset count returns to zero.

Additional observational contracts:

| Topic | Payload |
| --- | --- |
| `/drone/telemetry` | `std_msgs/String` JSON, version 1: `frame_id=warehouse`, Unity session/reset/sample identity, layout ID/revision, acquisition `stamp_utc_s`, monotonic `session_elapsed_s`, `simulation_time_s`, root `position` and body `orientation`; nominal 20 Hz, no catch-up bursts |
| `/drone/course/observations` | Existing fields plus `unity_session_id` and acquisition `stamp_utc_s` |
| `/drone/pickup_trial_status`, `/drone/navigation/status` | Existing fields plus structured `run`: producer/session/reset identity, workflow/stage, final destination, accepted start stamp, wall durations and terminal flag; navigation status also adds `stamp` |

The observer subscribes only to telemetry, structured workflow/course feedback
and planner status. It does not subscribe to images or voxel clouds. Same-origin
HTTP serves the map/assets and snapshots; WebSocket updates run at at most 10 Hz
with bounded snapshot/delta recovery. Display history is limited to 5,000 vertices
without changing accumulated distance; older omitted history is labelled.

Dashboard verification on 2026-12-05 included a fresh full combined ROS/Unity
physical pass in **243.09 s** with real attachment, contained/settled detached
delivery and no reported contact. Its dashboard mission clock was **239.74 s**
(a different start boundary), carry navigation **204.55 s**, and sampled distance
**90.72 m**, explicitly partial after a startup telemetry gap. Observed HTTP
snapshot source-age p95 was **0.111 s**; this is not browser paint latency.
The complete Noetic suite passed **394 tests with no skips** before the final
observer review; all **19 affected dashboard tests** passed after its three
regression fixes. Pyright reported zero diagnostics, and shell/JavaScript syntax
checks passed. Two nearby physical
navigation arrivals with a reset and frozen timing also passed.
Focused Unity checks covered coordinates, camera independence, layout and reset.
The 15-minute synthetic 20 Hz metrics fixture held at 4,999 display vertices,
measured 0.019 ms p95 sample processing and produced a 67,526-byte final snapshot.
These are fixture/observer measurements, not a controlled GPU or mission speedup
comparison. Final evidence and verification limits are indexed in
[PLAN.md](docs/PLAN.md#acceptance-criteria-and-results); raw local evidence is under
ignored `ROS1/build/dashboard-verification/`.

The subsequent presentation redesign was checked in the browser at 1920×1080,
1280×720 and narrow widths, using the existing recorded delivery preview.
Map controls and empty/stale/layout-mismatch/long-status fixtures were checked;
JavaScript syntax passed. Successful browser full-screen entry and a new live
ROS/Unity flight were not verified by this UI-only work.

## Current Status

The implemented combined demo performs one ROS-controlled course delivery: travel to the package,
pick it up, navigate the obstacle course, then release it at the designated position
in B and confirm physical placement. The launchers expose the existing separate
workflows plus `--course-delivery`, with optional dashboard flags for combined
delivery and navigation. Its ROS graph and physical confirmation logic
are implemented, with measured loaded geometry and live loaded route approvals.
Two pre-performance-fix autonomous ROS/Unity deliveries passed on 2026-12-04, in
21 min 42 s and 24 min 9 s. Both recorded real pickup, final release inside B,
a detached stationary package and no reported collision. These runs used source
Editor Play Mode; a rebuilt standalone player has not been verified. See
[physical evidence](docs/human-review.md#physical-testing-on-2026-12-04).
The new mission requires Unity's `delivered` feedback; the original demo keeps
timer-based settling.

**Performance fixes passed acceptance:** two fresh full deliveries now take
**4 min 4 s** and **4 min 19 s** at the same 0.5 m/s requested speed. Both verified
real pickup, contained/delivered release in B, a detached stationary package and
no reported contact. Start-envelope coverage HOLD was zero in both runs; expired
READY time was 0.65%/1.05%, and scan p95 was 3.79/3.68 s. Coordinated views,
batched/bounded map integration, shared evidence grids and capture/planning overlap
remove the major waits while preserving safety limits. See
[findings and evidence](docs/FINDINGS.md#implementation-verification),
[review files/functions](docs/human-review.md) and
[completed plan](docs/plans/completed-delivery-performance.md).
Performance-task verification on 2026-12-04 passed 376 Noetic tests, zero type diagnostics, Python parsing,
Unity compilation/focused checks and both physical acceptance runs.

The dashboard is implemented and has a separate file/function review section in
[the review guide](docs/human-review.md#live-course-dashboard--separate-task-2026-12-05).
Its 2026-12-05 full physical delivery passed in 243.090 s; that run was not a
controlled dashboard-on/off overhead comparison. Later observer fixes passed
targeted tests, as described in [verification](#verification).

The warehouse delivery profiles and navigation-only workflow share one motion
controller. The course defaults to ROS control; spectator
cutaways affect only the viewing camera, preserving sensor geometry and colliders.
General route planning, repeated deliveries and automatic recovery are unfinished.
This branch includes the forward depth sensor and a live local-map node.
The opt-in navigation-only launch uses six-direction physics-depth observations,
full-envelope clearance and three-dimensional observed-space goal selection.
Clearance checks cover every change in voxel overlap along a segment, including
brief diagonal corner crossings; occupied and unknown cells remain blocked.
Historical A-to-B runs passed with different obstacle detours, accurate final
arrival and no reported contacts. Those runs excluded package detection,
pickup and dropoff and preceded the latest controller/mission refactors.
The [2026-10-28 regression checks](docs/navigation-smoothness.md#review-fixes-verification-2026-10-28)
include another exact rendered A-to-B arrival and a headless trial stopped by
a contact near B. The headless contact remains unexplained; these results do not
establish repeatable collision-free navigation.
Earlier original MainWarehouse ROS/Unity runs completed physical pickup, carry,
release and settling inside the destination zone at a carry speed of **0.5 m/s**. Carry took
about 110 seconds in each run, within the 120-second limit. Those checks cover the
saved route at that speed.

A later [laptop AI feasibility probe](docs/avoidance-feasibility.md) completed one
existing delivery at 1 m/s with GPU package inference and a temporary forward
camera/inference load stage. The package was recorded released and stationary
inside the destination. This qualifies a lightweight perception prototype in the
original MainWarehouse scene; it does not validate obstacle avoidance or the later
larger course. The probe did not change the saved scene or supported demo configuration.

The controller retains its command trajectory between feedback updates and waits
if commands would lead Unity's reported position by more than `maximum_command_lead`.

| Symptom | Check |
| --- | --- |
| Missing camera data before Play | Expected; press Play. If it persists, check Game view and Unity Console |
| Mission fails or holds | Read terminal guidance reason, `monitor.log`, ROS logs and Unity Console; stop Play and restart |
| Unity/Python missing, occupied ports, slow startup | [Setup and troubleshooting](docs/setup-and-troubleshooting.md) |

Each run prints `ROS1/build/camera-demo-*/`. Logs separate Unity (`unity.log`),
inference (`detector.log`), mission (`monitor.log`), build (`build.log`) and ROS
(`ros-logs/`). The next launch removes completed runs, preserves live logs, and
moves Unity recovery scenes to `Unity/UserSettings/SceneBackups/`. Keep
`Unity/Library/` to avoid full reimports. Save intentional edits before restarting.

### Navigation demo: smoother ROS-approved motion (opt-in)

Run `bash ROS1/scripts/run_navigation.sh`, then open `TwoWarehouseDelivery` and press Play.
This supported navigation launcher opts into `/drone/approved_trajectory` (short
ordered segments, reset identity, expiry and STOP). Unity acknowledges stopped motion and its
actual ROS position on `/drone/trajectory_status` before each restart. Legacy
point commands and package actions keep their existing interfaces. Pending STOP
packets are retried every 0.25 s with the same sequence number until a fresh,
matching acknowledgement arrives; no movement is issued while waiting.
The controller can also use the same executor for precise package positioning
when smooth depth execution is configured; the default package launcher does not
enable that configuration. The separate combined profile passed two full physical
deliveries in Editor Play Mode, as recorded in the current status above.
Navigation pauses the unused package camera through
`/drone/camera/enabled` (`std_msgs/Bool`) and uses physics-only forward depth,
with no synthetic RGB;
Navigation requests approvals at 50 Hz; legacy control remains at 20 Hz.
Unity reports applied pose after movement, nominally every 0.05 s, retaining
fractional frame time instead of discarding it. See
[`docs/navigation-smoothness.md`](docs/navigation-smoothness.md) for safety and verification.

Historical smoothness verification: all 224 Python tests passed, and the user confirmed
Unity compiled the follow-up changes. That full A-to-B run arrived in 112.5 s with zero
reported final error and no reported contacts, versus 184 s in the previous review
run. Later rendered/headless outcomes are recorded in the 2026-10-28 section of
the linked report. These results do not verify the latest refactor, continuous
2 m/s or fully smooth rendering.

### Standalone recording test workflow (recording slowdown unresolved)

Use the same ROS navigation in a standalone course window:

```bash
bash ROS1/scripts/run_recording_demo.sh
```

The first run builds only `TwoWarehouseDelivery`. If Unity is open, stop Play and
press Ctrl+R; the build helper handles the pending request automatically. Save any
intentional scene edits first, then close the Editor before running the player;
keeping both open exhausted this machine's GPU memory budget. With Unity closed,
the launcher builds through the
installed Unity editor. Subsequent runs reuse the built player; use `--rebuild`
after changing scripts or the scene. Build output is ignored under
`Unity/Builds/CourseRecording/`.

The player requests a 1280×720 window, caps rendering at 30 FPS, and keeps running
when recorder controls take focus. The compositor may tile/scale the window.
It uses XWayland on this machine because the native Wayland player exited with
a compositor FIFO error. Spectator-only HDRP overrides disable ambient occlusion,
screen-space global illumination and volumetric fog, with lightweight FXAA. Camera controls are unchanged. Record this window;
do not press Play in the Editor as well. Ctrl+C stops ROS and the launched player.
The speed remains 2 m/s, and sensing, navigation and safety limits are unchanged.

Unity documents [Editor focus throttling down to roughly 5–10 FPS](https://issuetracker.unity.com/issues/3601/low-fps-in-the-game-view-when-the-editor-window-loses-focus),
including during Play, and recommends a standalone player when background
execution is needed. `Application.runInBackground` addresses player focus loss;
it does not remove that Editor limitation.

**Recording slowdown remains unresolved.** The final matched 10 m trial took
17.9 s without recording and 32.3 s with `wf-recorder` capped at 30 FPS using
NVIDIA H.264 encoding. Both arrived with zero reported error and no reported
contacts, but recording still increased travel time substantially. No full-course
recording success is claimed. The user's Super+Shift+R script was inspected but
left unchanged; the hardware recorder settings were tested as separate commands.
See `docs/navigation-smoothness.md` for the complete comparison.

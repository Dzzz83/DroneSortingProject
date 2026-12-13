# Demo operations and configuration

Use the [README](../README.md) for a quick start. This reference retains the
detailed workflow variants, tuning and dashboard operations. All source paths
in code spans and shell commands are relative to the repository root.

## Ideal occupancy navigation — planned

The [active plan](PLAN.md) first targets loaded A-to-B obstacle avoidance with a
real package attached by fixture setup, without pickup/drop-off. Unity will report
local collider occupancy (initially 8 × 8 × 6 m, 0.25 m cells, requested 10 Hz).
ROS will map, plan and command; no obstacle camera or YOLO is needed for this first
milestone. Later pickup uses the downward RGB-D/YOLO path from a known area hover.

**No launcher/profile for this workflow exists yet.** Commands below still run
existing workflows; `kinematic_surround.launch` is the historical eight-camera
unloaded experiment. Do not use it as an occupancy or loaded navigation launcher.
New operation instructions must be added after both sides of the interface and
the loaded fixture are implemented and verified.

Before a future trial: validate loaded startup clearance, select the matching
Unity/ROS profile, use one endpoint and command publisher, choose a new ignored
evidence directory and record grid configuration, goal, geometry, timing and
physical outcomes. Stop competing profiles first. Fixture attachment is not a
successful autonomous pickup. Preserve existing launchers and evidence.

For force-driven flight, use the separate [reference physics bench](physics-flight.md#selection-and-operation).
Select its Unity profile before Play and launch `physics_demo.launch` in Noetic;
the normal demo launchers continue to select legacy movement. The bench starts
no mapper/detector/mission and cannot authorize autonomous obstacle avoidance.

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
| Heuristic full delivery with local map/metrics | `bash ROS1/scripts/run_demo.sh --course-delivery --avoidance heuristic --dashboard` |
| Navigation with local map/metrics | `bash ROS1/scripts/run_navigation.sh dashboard:=true` |

### First-time setup

Use [README setup](../README.md#first-time-setup) for Git LFS and
`setup_demo.sh`. Environment/package installation and executable overrides are
in [setup and troubleshooting](setup-and-troubleshooting.md). Wait for
`[OK] Setup complete`; no training or manual detector-venv activation is needed.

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

The saved scene now uses the revised S-detour layout. See [Plan A results](verification.md#plan-a-scene-integration--2026-12-11)
for validated scene/package wiring and the evaluator-only route. A root-height
band of 2.7–2.8 m is a geometric proposal for later navigation work; supported
mission parameters still specify 3 m. Do not infer autonomous height enforcement
or route clearance from the existing launcher defaults.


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
original command and `demo.yaml` retain their existing behavior. See [course coordinates and controls](../Unity/TWO_WAREHOUSE.md).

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
The separate `--course-delivery` option selects `course_delivery.launch` and
`course_delivery.yaml`. It composes one endpoint, package perception node, ordinary
delivery mission and movement controller. Depth avoidance is the default; explicit
`--avoidance depth` retains it and starts the mapper with `course_delivery_depth.yaml`.
That profile now selects `fixed_lidar_rgbd`: one fixed top LiDAR and calibrated
package-camera depth, with no moving-view fallback. Its coverage gate has not
passed; see [limitations](LIMITATIONS.md). Previous depth delivery results describe
the former camera arrangement, not this experimental profile.
`--avoidance heuristic` selects the existing seven-distance rule-based system
without starting a mapper. The option is supported only for full course delivery;
unknown modes are rejected. Both modes use avoidance for travel and precise
positioning for package operations, with the same targets, physical delivery
confirmation and 2 m/s access/carry speeds, 2 m/s controller ceiling and 50 Hz
controller updates. Depth uses ordered trajectories; heuristic uses the existing
immediate point commands. The project author reports a successful manual depth demo at
2 m/s; earlier recorded physical acceptance used 0.5 m/s. See
[verification](verification.md#readme-illustrations) for provenance. The navigation-only
mission is absent and the package camera stays enabled. Commands retain their
syntax; the combined depth profile's sensing source has changed.

One heuristic full delivery with preference recovery has passed physical validation
on this scene; see [recorded results](verification.md#heuristic-recovery-physical-trial--2026-12-06).
The controller requires fresh course feedback (0.5 s), matching reset identity,
no reported contact and attachment whenever the mission requires a carried load.
During heuristic travel it also requires valid seven-distance readings no older
than 0.5 s; missing, stale or malformed readings hold movement. These checks do
not turn the narrow horizontal probes into a full loaded-envelope planner. The
existing heuristic uses front/left/right readings, a 2.5 m avoidance threshold
and a 4 m distance along an opening before leaving a bypass; the latter is not a
certified passage width. Precise package positioning bypasses heuristic decisions.
Heuristic travel now alternates right/left bypass preference after 30 seconds
without a credited 0.5 m improvement in physical horizontal distance to the goal.
Returning over old ground does not count as progress. Fresh obstacle-induced
holds count toward recovery; inactive phases, stale feedback and observation gaps
over 0.5 s pause timing. Each switch clears the bypass latch and retains the best
credited distance. During recovery, a blocked preferred side and blocked front
cause a hold rather than an immediate return to the previous side. A new travel
leg/target or course reset restores the initial right preference. Switch events
are logged with elapsed time, distances and physical position. In one rendered
trial, a right-to-left switch preceded successful doorway passage and delivery.
This establishes feasibility, not repeatability or superiority over depth.
Start a fresh launcher and Play session when changing modes: Unity ignores point
commands after entering depth trajectory mode. After failure/reset, restart the
mission rather than trying to resume it. The run directory records the selection
in `avoidance-mode.txt`; the dashboard trial label and snapshot workflow also
identify it. Shared metrics remain available without a mapper, while depth
planner diagnostics are unavailable in heuristic mode.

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

The demo launcher keeps normal-view inference and adds a 2× padded RGB view for
close packages, with the same 0.25 confidence threshold and original camera
calibration. Missing visual observations still stop descent and eventually fail
with `lost_locked_package`; neither padding nor grasp tolerance permits blind
pickup. Failures publish `FAILED` on `/drone/mission_state`, with the reason in
`/drone/pickup_trial_status`. Restart the demo for a fresh attempt after failure.

The combined profile configures measured unloaded/carried bounds with at least
0.25 m margins, including the added sensor housing. LiDAR and camera self returns
terminate at the vehicle/load; suppressing their endpoints never clears shadows.
The older calibrated centre/side views remain a separate camera workflow. See
[geometry and sensing details](depth-motion.md#geometry-gate--required-before-allowing-movement).
The project endpoint preserves healthy ROS transports when Unity repeats identical
publisher/subscriber registrations; recreating them caused a live camera connection
to disappear at startup. Unity compilation, real pickup/lift and loaded planning
have run; two fresh full autonomous deliveries also passed. See
[the review guide](human-review.md) for changed functions and physical evidence.

A historical ROS-TCP smoke test completed pickup, a known bypass and settled delivery
inside B with no reported contacts. That fixture checked transport and package
mechanics; the later detector-guided autonomous deliveries are recorded under
[current status](../README.md#current-status-and-limitations).
[Verification details](../Unity/TWO_WAREHOUSE.md#repeatable-verification).

## Kinematic surround trials

The experimental profile starts the combined mission at the saved course pose.
The default trial holds for sensor and planning measurements. A separate bounded
trial permits 10 cm toward the observation goal. The longer options below
also stop before pickup. Unity and ROS both select eight-camera v10 and
check setup identity. Leave the other demo, physics and study launchers
stopped. Use a fresh ROS graph and Play session per run. The configured
Catkin workspace must include
the native ray traversal module.

Start the detector from the repository root on the host.

```bash
OMP_NUM_THREADS=4 MKL_NUM_THREADS=4 ROS1/build/detector-venv/bin/python ROS1/tools/detector.py \
  --weights ROS1/models/package_detector.pt --device cpu --confidence 0.25 --image-size 320 --context-scale 1.0
```

In Noetic, from the same checkout, run the following.

```bash
source /opt/ros/noetic/setup.bash
source ROS1/build/linux-camera-workspace/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
roslaunch drone_sorting kinematic_surround.launch
```

Start the rendered editor from another host terminal. Save any previous
`Unity/Library/ros-delivery-verification.jsonl` before running. The verifier
replaces it, enters Play for up to 30 seconds and exits this editor.

```bash
DRONE_FLIGHT_PROFILE=kinematic_surround COURSE_CHECK_EXIT=1 \
  "$HOME/Unity/Hub/Editor/6000.6.0f1/Editor/Unity" -projectPath "$PWD/Unity" \
  -executeMethod CourseDeliveryVerification.BeginProfile -logFile "$PWD/Unity/Library/surround.log"
```

For the first stop, append `first_stop:=true` to roslaunch and set
`DRONE_FLIGHT_PROFILE=kinematic_first_stop` on the editor command.
Choose at most one extension in addition to those first-stop settings.

| Trial | Extra roslaunch argument | Extra Unity environment setting | Verifier method |
| --- | --- | --- | --- |
| Second 10 cm after seven seconds stopped | `second_stop:=true` | `DRONE_SECOND_STOP=1` | `CourseDeliveryVerification.BeginProfile` |
| Rolling 10 cm approvals toward observation, up to 5 m | `observation_access:=true` | `DRONE_OBSERVATION_ACCESS=1` | `CourseDeliveryVerification.BeginBounded` (120 s) |

Optional `snapshot_dir:=/absolute/new/directory` records immutable grids,
setup, pose, feedback and screening status in timestamped NPZ files plus
`events.jsonl` for commands, feedback and detections. Use a new directory
under ignored `ROS1/build/warehouse-mission/`. Grid recording pauses when
no integrated camera observation is fresh within 0.5 seconds. Event recording
continues independently. Stop the graph after Play.

For repeated runs with Unity Pipeline, launch the editor with the profile
environment above, omitting `COURSE_CHECK_EXIT` and `-executeMethod`. From
the root, use `unity status --project-path Unity --until-ready` and
`unity command --project-path Unity script eval 'CourseDeliveryVerification.BeginProfile();'`
(or `BeginBounded` for access). Archive each physical trace before the next
run. Check `editor status` and `console status` through the same CLI.

Inspect `/drone/study/status`, `/drone/package_candidates`, `/drone/approved_trajectory`
and `/drone/trajectory_status` alongside the physical trace. Bounded exit alone
does not establish a successful stop. Check the session, matching STOP sequence,
applied distance, empty queue, position and contacts. A physical reset ends
the active mission and invalidates the pinned sensor setup. Stop ROS and YOLO
with Ctrl+C after the trial. See [results](verification.md#kinematic-surround-trials).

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
The table describes the original MainWarehouse profile; for combined delivery,
use `course_delivery.yaml` and the corresponding TwoWarehouseDelivery objects.

| I want to… | Edit here | What to change |
| --- | --- | --- |
| Move the delivery destination | [config/demo.yaml](../ROS1/package/config/demo.yaml), `camera_pickup` | `dropoff_x`, `dropoff_y`; `carry_height` and `release_height` refer to the **drone root** |
| Move the visible destination zone | `SortingZoneAVisual` and `SortingZoneA` in the Unity Hierarchy | Move both to match the ROS destination; changing YAML does not move these objects |
| Change the starting position | `DroneStart` in `MainWarehouse`, and the drone transform | `DroneStart` is a scene marker; the mission starts from the drone's reported position |
| Change drone speed | [Demo settings](#demo-settings), `camera_pickup` | Separate speeds for travel, approach, descent, lift and lowering; `motion_controller.speed` sets the ceiling |
| Change the observation point or flight heights | [config/demo.yaml](../ROS1/package/config/demo.yaml), `camera_pickup` | `observation_x`, `observation_y`, `observation_height`, `carry_height`, `release_height` |
| Change the package search area | Same YAML, `package_perception` | `pickup_bounds`: `[min X, max X, min Y, max Y]`; `surface_height_range` filters package tops |
| Change obstacle avoidance and feedback limits | Same YAML, `motion_controller` | `enable_obstacle_avoidance`, speed, stale-feedback timeouts and `maximum_command_lead` (metres) |
| Change the warehouse viewing camera | Select **Player → CinemachineCamera**, then **SpectatorCamera** in the Inspector | Follow view position, distance, focus offset, smoothing and free-camera speed; implementation: [SpectatorCamera.cs](../Unity/Assets/Scripts/Warehouse/SpectatorCamera.cs) |
| Change the drone's perception camera | [DroneRgbCamera.cs](../Unity/Assets/Scripts/Sensors/DroneRgbCamera.cs) | Mount position/rotation and lens/resolution defaults; this camera is created under `PackageRgbCamera` at Play |
| Change pickup/drop mechanics | [PackageHandling.cs](../Unity/Assets/Scripts/Packages/PackageHandling.cs), drone/package prefab Inspectors | Detection range, package mount, gripper and attachment/release behavior |
| Change package placement or warehouse geometry | `MainWarehouse` scene; prefabs under `Unity/Assets/Prefabs/` | Edit saved scene objects or prefab assets, preserving required component references |
| Change detector/model behavior | [detector.py](../ROS1/tools/detector.py), [model notes](../ROS1/models/README.md) | Inference settings; model override and GPU settings are in the advanced guide |

**Coordinates:** metres; Unity `(X, Y, Z)` becomes ROS `(X, Z, Y)`. Unity **Y** and
ROS **Z** are vertical. For example, ROS destination `(12, 55)` lies at Unity
horizontal `(X=12, Z=55)`. Changing flight targets does not generate a new safe route;
check warehouse obstacles and package clearance.

### Demo settings

Choose the source YAML for the workflow you launch:
[course_delivery.yaml](../ROS1/package/config/course_delivery.yaml) for combined
delivery, [course.yaml](../ROS1/package/config/course.yaml) for course pickup/hold,
or [demo.yaml](../ROS1/package/config/demo.yaml) for the original MainWarehouse demo.
Ordinary tuning does not require changing Python or rerunning setup. Each profile
has these three sections:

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
edit the YAML, then restart the same workflow. For combined delivery with the map,
use `bash ROS1/scripts/run_demo.sh --course-delivery --dashboard`. Wait for `[READY]`
and press Play. Verify avoidance, pickup and final placement after tuning.

## Navigation-only A-to-B demo

Use the prepared Linux/Noetic workspace and Unity Editor **6000.6.0f1**. Let
imports and compilation finish before Play. No detector is needed for navigation;
the launcher rebuilds the existing ROS workspace against the current sources.
If Unity reports missing Git LFS assets, run `git lfs pull` first.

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

For a short diagnostic run, for example:

```bash
bash ROS1/scripts/run_navigation.sh 'destination:=[34.0,85.0,3.0]' speed:=0.3
```

Use `reset_on_start:=false` only to continue from the current physical position.
The node's `reset_on_start` parameter requires a boolean; strings and numbers are rejected.
Do not run this alongside another mission/controller. Existing delivery commands
retain their original behavior.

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

The visual system and locally bundled fonts are documented in [DESIGN.md](DESIGN.md).
If full screen is denied, open the dashboard in a standard browser.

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

For payload fields, transport bounds and recovery behavior, see
[dashboard telemetry and transport](architecture.md#dashboard-telemetry-and-transport).

## Mapping-only and offline replay

### Fixed LiDAR and package-camera checks

The moving front-sensor prototype is a separate custom Editor workflow. Save and
close Unity and stop normal demo launchers first. With a fresh evidence name, run:

```bash
FRONT_MATRIX_NAME=placement-study-new bash ROS1/tools/run_front_trial_matrix.sh
```

It sequentially starts Unity 6000.6.0f1 and a Noetic Python controller, bounds
actions/trial duration, and stops only its own processes. Normal ROS motion is
disabled in this fixture. Data go under
`ROS1/build/fixed-sensor-verification/20261206/<FRONT_MATRIX_NAME>/`; the runner
refuses existing per-trial directories. `FRONT_MATRIX_CASES` optionally selects a
text case list with columns `name layout scenario loaded fixed_head warehouse memory`;
the final memory column defaults to 1. Layouts: `nose`, `high`, `low`, `camera`,
`pair`, `triple`. Scenarios: `barrier`, `overhang`, `low`, `thin`. Booleans use 0/1.
The static-memory mode is conditional on static scenes; it is not a production
ROS configuration. These geometric sensor models do not validate hardware.

`analyze_front_trial_results.py --root <matrix-directory> --output <report.json>`
verifies recorded goal positions, contact/exec completion and attachment.
Repeat `--root` for several matrices or use `--trial <single-directory>` for a
follow-up. Optional `--plot <figure.png>` needs an existing Matplotlib environment;
the JSON-only report uses the standard library. Read
[results and limits](verification.md#front-only-closed-loop-placement-experiments)
before interpreting passes. This command does not run the normal package mission.

Earlier static front-camera captures remain available separately; they do not
change the live launch profiles below. With Unity closed, set
`FRONT_SENSOR_OUTPUT` to a new absolute directory and invoke Unity 6000.6.0f1 with
`-batchmode -projectPath <absolute-Unity-directory> -executeMethod
FrontSensorCoverageVerification.Begin -logFile <absolute-log-path>`. The fixture
controls completion; do not add `-quit` or `-nographics` to rendered captures.
It creates runtime-only front geometry, captures both cameras at 48 static
pose/headings and exits without publishing movement. Save Editor changes first.

In Noetic with both ROS and the Catkin workspace sourced and
`ROS1/package/python` on `PYTHONPATH`, run:

```bash
/usr/bin/python3 ROS1/tools/analyze_front_sensor_coverage.py --input <capture-directory> --output <summary.json>
```

Replay compares static renderer boxes and includes clearly labeled assumed
starting priors. These are not surveyed free-space inputs or permission to fly.
See [historical front-sensor study](plans/front-sensor-direct-executor-study.md) and [recorded results](verification.md#front-sensor-offline-clearance-experiment--2026-12-06)
for the incomplete acceptance gates.

The combined profile is experimental and currently fails its full-envelope
coverage gate. To inspect sensing without starting a mission, detector or motion
controller, use a terminal with Noetic and the project Catkin workspace sourced:

```bash
roslaunch drone_sorting depth_mapping.launch \
  config:="$(rospack find drone_sorting)/config/course_delivery_depth.yaml" \
  update_rate:=8.0 evidence_lifetime:=6.0 allow_vertical:=true clear_range_evidence:=true
```

Open the saved course and enter Play. The mapper enables the fixed LiDAR and
package depth; stop Play and Ctrl+C to end the check. The LiDAR housing is created
only when this source is enabled, so a fresh heuristic/camera-only Play session
retains its previous geometry. Changing sensing modes requires a fresh session.

For reproducible offline captures, invoke the Editor's
`FixedSensorCoverageVerification.Begin` execute method with `FIXED_SENSOR_OUTPUT`
set to a new absolute directory. `BeginGeometry` checks a known wall, self shadow
and too-near return. `BeginLiveSmoke` instead runs a 35-second stationary Play
session against the passive mapper; it must not be paired with a mission/controller.
`BeginYawStudy` captures eight headings at the initial pose, pickup and yard,
unloaded/attached. It teleports fixture poses and waits at least 1.5 s between
45° changes to evaluate a provisional 30°/s observation budget. This is not safe
autonomous rotation. Replay with the analyzer's `--yaw-study` flag; normally aged
results and an explicitly optimistic unaged union are reported separately.
These are custom Editor runtime fixtures, not Unity Test Framework suites.

`ROS1/tools/analyze_fixed_sensor_coverage.py --input <capture-directory>
--config ROS1/package/config/course_delivery_depth.yaml --output <summary.json>`
replays measured scans through production decoders and separate/combined maps.
Run it in Noetic with `ROS1/package/python` on `PYTHONPATH`.
`ROS1/tools/observe_fixed_sensors.py --output <new-file.jsonl> --seconds 75`
records source receipt/capture timing, map/planner diagnostics and perception
outputs without publishing movement commands.

For a stationary check with the normal package-perception workload, start the
host detector with the documented detector settings, then use
`roslaunch drone_sorting fixed_sensor_benchmark.launch` instead of mapping alone.
This launch starts endpoint, mapper and perception only. Pair it with
`BeginLiveSmoke`, and stop ROS/detector afterwards. Do not run replay/profiling or
tests concurrently with a timing acceptance check.

To identify outgoing drops, stop Unity and run
`python3 ROS1/tools/connector_diagnostics.py install`. It embeds an ignored copy
of the pinned connector with a small, reproducible, rate-limited diagnostic patch;
`CONNECTOR_DROP` logs include topic, cumulative dropped ROS bytes/messages,
publish count and elapsed seconds. No queue limits change. Offline/disconnected
publishing can also overflow; assess only the connected acquisition interval.
After stopping Unity, run `python3 ROS1/tools/connector_diagnostics.py remove` to
restore the original pinned lock entry; Unity then resolves its unchanged Git dependency. Do not commit the temporary
embedded dependency or its generated lock-file change.
See [LIMITATIONS.md](LIMITATIONS.md) for results and the pending placement decision.

### Existing camera recordings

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

## Standalone recording test workflow (recording slowdown unresolved)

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

**Recording slowdown remains unresolved.** The measured comparisons and their
limits are retained in [navigation smoothness](navigation-smoothness.md#recording-investigation-result-not-fully-fixed).
No full-course recording success is claimed.

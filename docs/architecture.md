# Architecture and data contracts

ROS owns mission decisions and movement; Unity owns physical execution, sensing
and package mechanics. The optional dashboard has no movement authority. Source
paths in code spans are relative to the repository root.

## Component ownership

See the [project context index](project_context.md#ros-components-and-tests) for
ROS modules, Unity components and their tests. The warehouse is a saved scene;
some sensor and bridge components are installed when Play begins.
`DeliveryRotor.cs` supplies rotor visuals, separate from movement execution.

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
| `/drone/telemetry` | Camera-independent physical pose, source clocks and session/reset/layout identity; [dashboard contract](operations.md#live-course-dashboard) |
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

## Depth-based sensor and local map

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
flight results are recorded in [verification](verification.md#navigation-only-recorded-results).

## Depth movement prototype

Milestone 2 adds an **opt-in** depth-only controller experiment. The default
workflow still uses heuristic avoidance. It holds when front and both sides are
blocked and rechecks a selected bypass side before moving. Before moving, measure
and configure the full drone envelope and read [depth-motion instructions](depth-motion.md).
The navigation-only workflow below has now verified obstacle detours on the saved
static course. Planner status includes a compact `start_clearance` voxel breakdown
to diagnose initial HOLDs. Historical yaw-only tests found vertical blind spots;
the navigation launch now uses six-direction sensing. See the
[clearance diagnosis](depth-planner.md#diagnosing-initial-clearance).
The ROS freshness delay has been corrected without increasing freshness limits;
[timing measurements and verification](depth-motion.md#freshness-timing-and-the-ros-queue-fix)
record the result. The separate path-following oscillation and final-arrival reset
were also corrected; [short-flight verification](depth-motion.md#path-continuity-and-arrival-fix)
covers repeated nearby arrivals and approval-expiry stopping.

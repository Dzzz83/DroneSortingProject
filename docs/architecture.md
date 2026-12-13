# Architecture and data contracts

ROS owns mission decisions and movement; Unity owns physical execution, sensing
and package mechanics. The optional dashboard has no movement authority. Source
paths in code spans are relative to the repository root.

## Ideal local occupancy profile — proposed

**Agreed direction, 2026-12-13; not implemented.** This opt-in profile replaces
obstacle sensing with collider-derived local occupancy. Unity produces obstacle
observations and independently checks physical execution. ROS owns map updates,
route search, full-envelope clearance, mission logic and commands. The existing
workflow contracts below continue to describe their named profiles.

The initial snapshot covers 8 m X × 8 m Y × 6 m Z with 0.25 m cells
(32 × 32 × 24), requested at 10 Hz. Use ROS warehouse coordinates
`(Unity x, Unity z, Unity y)` metres, Z up. Keep a fixed world lattice with a
snapped rolling window near the drone, publishing exact origin and dimensions.
A cell intersecting obstacle geometry is occupied; the complete remaining local
volume is explicitly free, including behind walls. Exclude owned aircraft/gripper
and the actually attached package only. Resting/released packages remain obstacles;
nonphysical triggers and markings are excluded. This is ideal simulated occupancy,
not camera or LiDAR visibility. Conservative collider overlap must account for
thin surfaces, mesh interiors and boundaries.

The proposed complete snapshot needs frame, lattice origin, resolution, dimensions,
state encoding/index order, acquisition timestamp, sequence, session and reset.
Topic names, ROS message type and binary layout are not yet implemented; freeze
both sides in PLAN stage 1. Use the existing ROS-TCP connection. ROS derives
distances; a per-cell distance array and global scene export are unnecessary.
Unity never selects routes or supplies diagnostic waypoints. The dashboard map
remains display-only; this publisher is an explicit, separate navigation input.

ROS replaces states within a valid complete snapshot, retains session-local static
knowledge for search and authorizes only stopping sweeps covered by fresh free
occupancy. Outside the window is unknown. Reject stale, malformed, incomplete,
out-of-order or wrong-run input and hold on loss of usable evidence. Retained
map knowledge does not grant fresh motion approval. Preserve initial 0.5 s
observation/0.35 s plan limits, 0.25 m command lead and 200 ms maximum segment
lifetime, then measure achieved timing and stopping bounds without relaxing them.
Reset clears map/routes; load/geometry changes invalidate approvals. Direct
occupancy is not ray evidence: do not import depth endpoint reserves, camera
health gates or validated-current-clearance exemptions into its adapter.

First acceptance uses a real fixture-attached load and kinematic fixed-heading
axial travel from A to B; validate actual loaded rectangular geometry plus the
0.25 m margin and independent Unity sweeps. Later visual pickup keeps a downward
RGB-D camera and YOLO. ROS knows only the pickup-area goal, then derives the
package position from matched RGB/depth, calibration and acquisition pose.
Occupancy supports approach clearance; it does not replace grasp-depth measurement.
Attachment/release remain actual package operations with same-run feedback.
Scoped intended-contact handling is required for grasp/support/placement phases.

See [PLAN](PLAN.md) for implementation sequence and failure checks. The loaded
fixture, fixed-altitude feasibility, B goal, numeric tolerances and wire format
must be finalized before integrated acceptance. No new topic or command is
supported by this documentation change.

## Component ownership

See the [project context index](project_context.md#ros-components-and-tests) for
ROS modules, Unity components and their tests. The warehouse is a saved scene;
some sensor and bridge components are installed when Play begins.
`DeliveryRotor.cs` supplies rotor visuals, separate from movement execution.

The opt-in [physics bench](physics-flight.md#bench-protocol) adds a separate
motion-node execution profile: bench intent → expiring flight command →
Unity Rigidbody/controller, with camera-independent physical flight state.
`Scripts/Flight/` owns motor dynamics, force allocation, control and contact checks;
the package remains a separate dynamic Rigidbody connected by a FixedJoint.
`FlightSettings.inertia` contains principal moments; `inertiaRotation` locates
their axes in the body frame. Default reference axes remain identity. The rate
controller and gyroscopic term use the full body tensor, and force allocation
uses the configured COM. Study initialization composes an unsaved settings clone
from assumed sensor/housing masses through `StudyMassProperties`; it does not
fold the separate package into aircraft mass. `ConfigureStudyModel` permits that
change only during unloaded trial initialization and rebuilds allocation/state.
The legacy trajectory/position contracts below retain their existing semantics.
ROS world angular velocity uses the negative Y/Z swap because it is an axial
vector. Position and linear velocity retain the existing ordinary swap.

`physics_demo.py` validates numeric/vector parameters and the full request contract
before publication. The optional `start_intent:=false` bench launch lets
`ROS1/tools/check_physics_bench.py` be the sole intent source for live checks;
`control/motion_node.py` selects `PhysicsRos` as the sole flight-command publisher;
legacy selection constructs a complete `MotionController` instead. The Editor fixture
`PhysicsFlightRosChecks.cs` observes physical outcomes independently and never
injects flight packets. Its warm-up and optional load placement are fixture setup,
not sensor-guided mission behavior.

The physical controller generates yaw rate from measured heading and braking
distance, accounting for available torque, motor lag and the joint-system yaw
inertia. It limits rate error using motor torque room, damps world yaw rate during
HOLD braking and captures the settled physical heading. Unity alone integrates
momentum. A changed physical stop identity forces a new ROS HOLD handshake even
if ROS missed the local braking interval. Completed runs and remaining readiness
gates are recorded in [verification](verification.md#plan-execution-checkpoint--2026-12-10)
and the [bench reference](physics-flight.md).

## Current Data Flow

```mermaid
flowchart LR
    Sensor[Unity RGB-depth sensor] --> Perception[ROS perception]
    Perception <--> Detector[YOLO detector service]
    Perception --> Mission[ROS mission]
    Mission --> Controller[ROS motion controller]
    Depth[Unity selected depth source and acquisition poses] --> Mapper[ROS local map and planner]
    Mapper -->|Approved paths| Controller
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

Combined depth delivery selects fixed top LiDAR plus package-camera depth.
Navigation-only retains its separate moving-camera source. Heuristic delivery
uses seven-distance probes and starts no depth mapper. These are distinct sensing
workflows; their physical results are recorded separately in [verification](verification.md).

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
| `/drone/lidar/{enabled,points,capture}` | `Bool` enable, `PointCloud2` range sector and `String` acquisition metadata; combined fixed-sensor profile |
| `/drone/camera/clearance_enabled`, `/drone/camera/clearance_capture` | `Bool` navigation-depth enable and `String` acquisition/self-geometry metadata |
| `/drone/camera/clearance/{depth,info,pose,drone_pose}` | Sampled `Image` depth, `CameraInfo` and calibrated camera/root `PoseStamped`; same fixed package camera |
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
Delivery failures publish terminal `FAILED` on `/drone/mission_state`; the detailed
guidance JSON supplies the cause. The dashboard prioritizes that cause over
planner hold diagnostics when the mission has failed.

To read mission control, start at `DeliveryGuidance.update_command()`. It selects
the active travel, pickup or dropoff handler; those handlers own their internal steps. Initial
travel includes ascent and observation-point hover. Pickup owns selection, alignment,
descent, attachment acknowledgement and lift. After verified pickup, the coordinator
selects travel to the configured destination or the requested pickup-only hold.

`mission/physical_delivery.py` owns physical startup readiness, same-run feedback,
attachment and action-confirmation safeguards using explicit event times and a
`DeliveryPhase` snapshot. It has no ROS dependency and never selects phases.
`DeliveryMission` decodes feedback, applies returned failures/acknowledgements to
`DeliveryGuidance`, and keeps command selection, action publication and recording
of its publication time under the mission lock. Parameter composition lives in
`mission/mission_settings.py`; domain validation and defaults remain unchanged.

The motion entry point selects its coordinator before creating publishers.
For legacy movement execution, start at `MotionController._update_command()`: handle a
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
runs. Full heuristic delivery enables `require_course_feedback`: its controller
also rejects other runs, contact, missing required attachment and course feedback
older than 0.5 s. `obstacle_timeout: 0.5` gates heuristic travel on valid, fresh
seven-distance readings; precise positioning does not use that gate. Both options
default to disabled for legacy workflows. Heuristic execution uses immediate point
commands, with no depth mapper or trajectory queue. With trajectory execution enabled,
method changes wait for confirmed stopping
before switching. Target/speed and pickup-status topics remain diagnostic outputs
for existing consumers; they
cannot override movement requests. Without this option, the controller retains
legacy target/speed input for standalone tools and configured travel avoidance.

For heuristic recovery, the controller passes fresh physical pose and monotonic
seconds through `PositionNavigation.observe_progress` to `HeuristicAvoidance`.
The latter owns the credited best horizontal distance, eligible no-progress time
and preferred side. A 0.5 m improvement credits progress; 30 seconds without it
alternates the preference. Bypass-local clearing retains this travel-leg history;
target/method/course resets clear it. Invalid/inactive intervals pause observation,
while valid clearance holds still count. Command lead limits remain enforced after
progress observation, so a stuck command frontier does not disable stall recovery.
The command position remains the origin for movement stepping. Depth approval and
precise positioning do not use this recovery rule.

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

### Fixed LiDAR and package-camera input

Known assembly ownership includes a separately jointed held package as well as
child objects. Camera self-geometry metadata includes its actual renderer bounds;
LiDAR classifies its first return as self. Release retires that ownership. This
suppresses own endpoints without extending free rays behind the load. Existing
world-axis carried-volume/envelope assumptions remain separate and do not validate
arbitrary-attitude autonomous flight.

The combined course profile selects `sensor_profile: fixed_lidar_rgbd`. Runtime
course wiring adds `FixedLidar`; `fixed_sensors.py` owns subscriptions, bounded live inboxes, source decoding and
committed source order. `DepthMappingNode.process_fixed_sensors` owns integration
into `LocalDepthMap`, aggregate processing state and publication. It takes one live
slot at a time and commits source order only after successful integration. The
mapping lock owns map/goal/run state; the adapter's acquisition lock owns inboxes
and arrival counters. Reset/session changes are applied under the mapping lock;
subscriber callbacks never integrate. Diagnostic snapshots hide acquisition locks
and dictionaries. The ROS-independent `mapping/observations.py` supplies rays and
coordinate calculations to both mapping and offline studies. The planner
and controller retain their existing ownership and safety limits. The camera
workflow described below remains the separate legacy/navigation-only source.

`/drone/lidar/enabled` (`Bool`) enables a rigid mount at Unity-local
`(0, 0.85, 0)`. `/drone/lidar/points` (`PointCloud2`) carries 32 × 128 beams per
sector in `lidar_link`, with 16-byte records: float32 x/y/z at offsets 0/4/8 and
uint8 `return_state` at 12. Axes are forward/left/up, aligned with `drone_base`;
the world mapping remains ROS `(Unity x, Unity z, Unity y)`. States are invalid
(0), surface (1), explicitly measured clear-to-range (2), and self return (3).
Self rays terminate without an external occupied endpoint; they never see through
the body/load. Explicit clear-range evidence requires the mapper's opt-in.

`/drone/lidar/capture` (`String` JSON) supplies session/reset identity, producer
sequence, acquisition seconds/nanoseconds, sector/profile, sensor/root positions
and body/sensor orientations. Exact acquisition timestamps join metadata to the
cloud; ROS transport sequence counters are independent. Sectors are instantaneous
acquisitions, not retrospective full revolutions. The source is capped at 10
sectors/s (2.5 complete revolutions/s) to bound mapping work. It retains every
beam direction and does not invent missed measurements. This is a simulation
scheduling rate, not a hardware scanner timing model.

`/drone/camera/clearance_enabled` (`Bool`) enables a separate navigation-depth
schedule at up to 5 Hz from the same fixed package camera. Dedicated topics
`/drone/camera/clearance/{depth,info,pose,drone_pose}` carry `Image` (`32FC1`),
`CameraInfo`, and two `PoseStamped` messages. These join by acquisition timestamp
with `/drone/camera/clearance_capture` (`String` JSON), carrying session/reset,
known renderer bounds and capture time. Navigation transmits exactly the original
pixels at rows/columns 0,4,8,…: 200 × 150 values from the 800 × 600 render. Focal
lengths and principal points are divided by four, including the pixel-zero offset;
this is selection, not averaging/resizing. Invalid pixels and measured thin
surfaces remain unchanged. No additional navigation RGB is sent/read back.

Original package perception retains its unmasked full-resolution RGB/depth at
its independent 2 Hz schedule and enable control. When schedules coincide, both
streams share one physical acquisition. Camera optical-axis depth is deprojected
separately from LiDAR Euclidean ranges. Self bounding boxes suppress endpoints
only; they never certify interior free space.

The bounded inbox holds one capture per LiDAR sector and one camera capture.
The worker selects from live slots, alternating ready sources while preserving
LiDAR timestamp order, and yields between integrations after 100 ms or five
captures. Integrations are atomic and can exceed that processing budget; fresh
age checks remain authoritative. Waiting slots remain replaceable and signalled.
Per-source timestamps reject replay; older arrivals from one source cannot rewind
another source's voxel evidence. Both sources must have fresh accepted input;
one cannot refresh the other's age. A course/session reset clears the inbox,
source clocks, prior goal and map. Camera and LiDAR evidence share occupied-wins semantics;
unknown space remains blocked. The old moving camera is disabled for this profile.
`local_map/status` includes per-source bundle receipt age, synchronization wait,
worker wait, decode/self-filter/integration durations, acquisition intervals and
age after integration. Camera-part arrivals, completed bundles, evicted incomplete
bundles, invalid metadata and superseded inbox entries are separate counters;
supersession is not a transport drop. Planner diagnostics retain age at publication.
LiDAR synchronization wait is unmeasured and reported as null; the camera value
measures the interval from its first received bundle part to completion.

Measured coverage gaps and simulation assumptions are in [LIMITATIONS.md](LIMITATIONS.md).

The opt-in [configurable sensor study](sensor-study.md) uses separate file and live
capture contracts. `StudySensorRig` owns declared body mounts and actual camera/ray
acquisitions; its physics-compatible Editor fixture owns the small test area and
physical traces. Optional loaded low-post, body-height-bar and overhang fixtures
exercise ideal geometric visibility. Initialized phase poses additionally record evaluator-only target
bounds in the physical trace. `analyze_study_visibility.py` matches their capture
frame and counts only measured ray/endpoint samples and finite map states; no
known target geometry enters the observation decoder or supplies navigation.
`analyze_study_live.py` relates recorded status publications to retained source
sequences/acquisition stamps and the physical trace. It reports sampled passive
freshness and natural source shutdown; it cannot grant movement admission.
`mapping/study_capture.py` validates each source against the
frozen configuration, transforms rays with the actual sensor pose and preserves
invalid/clear/self-return semantics. Per-source acquisition ages remain separate.
The replay analyzer checks known wall/floor geometry outside mapping and fuses
only declared sensor rays into the finite-history map. `StudyCaptureMessages` and
`StudyCapturePublisher` send native sampled images and metadata through the existing
ROS-TCP connection. `mapping/study_transport.py` pairs exact source frame/stamp
identities into bounded per-head slots. ROS rewrites Image header sequences;
source ordering comes from capture metadata. In passive mode, `nodes/study_mapping.py`
defaults to 0.1 m resolution and records its declared local window (horizontal radius
parameter default 8 m, vertical radius 3 m) in status. Changing window size
changes available evidence and requires separate coverage/timing evaluation.
Its opt-in `accelerated_rays` backend calls the Catkin-built
`src/depth_raytrace.c` CPython helper to union exactly the same traversed voxels.
The NumPy path remains default and handles outside-window origins. Backend
identity is recorded; requesting an unavailable native helper fails startup. It
validates the setup/configuration hash, pins one run/attachment shape, integrates
each head fairly and publishes capture readiness on `/drone/study/status`.
A changed setup latches unready and requires a fresh node/map. This path has no
movement publisher or admission authority. An opt-in same-camera RGB stream and
`nodes/study_detection.py` add read-only detector inference. `StudyRgbTransport`
requires exact RGB/depth/metadata acquisition identity, retaining original source
sequence/stamp independently of ROS topic counters. Pixel boxes are bounded and
rechecked for freshness at publication; source expiry/setup changes hold health.
Passive `study_mapping.launch` publishes no package candidates or navigation plans.
Production fixed-mount decoders retain their existing validation.

`StudyGeometryAudit` exports conservative body-relative collider boxes, including
rotor regions, gripper, housings and the jointed load. Replay's `AssemblyShape`
converts Unity-local coordinates to ROS FLU and encloses intermediate poses with
bounded translation/SLERP sampling error and oriented projection checks. Unknown
and occupied evidence block a sweep. A separately surveyed static startup sphere
can cover required solids inside its original bounds; occupied measurements still
win, reset/configuration mismatch invalidates it, and no outside voxel is marked
free. Sensor-only and prior-assisted results are reported separately.

The Editor's `BeginYaw` and `BeginResponse` use independently surveyed clear
geometry for physical diagnostics, not sensor-authorized autonomous travel.
The response observer checks peak braking excursion against physical traces,
including speed, timing, settling and joint error. Live study topic/payload details
are in the study document. The live setup carries own assembly geometry; the
surveyed bay is still confined to diagnostic replay. No study
navigation graph is implemented.

### Camera input used by earlier depth workflows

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

For fixed input, `FixedSensorInput.oldest_source_stamp()` returns the older of
the latest successfully integrated camera and LiDAR stream timestamps.
`DepthMappingNode` uses that aggregate acquisition time for freshness reporting
and approval. The mapper checks age again after planning/diagnostics; the path
follower checks observation age separately from the 0.35 s plan-age limit, and
`ApprovedTrajectoryStream` bounds execution by both deadlines. The existing
observation cap is 0.5 s. This aggregate does not bound the age of every LiDAR
sector or every map cell used by a route; finite map history is a separate policy.
Neither a fresh aggregate nor a physics-bench command alone establishes a
sensor-approved stopping corridor. The
[freshness research](research/sensing-freshness-budget.md) discusses that limit's
unresolved safety basis; [PLAN](PLAN.md) owns proposed admission work.

Autonomous volume scans now default to coordinated view requests. The mapper owns
the six directions × two calibrated mounts × two actual ray grids; extra captures
repeat the same requested view until integration advances it. Capture counters
remain independent of ROS transport header counters. The mapper validates request
identity, actual camera pose/direction and measured pixel grid. In coordinated
mode it requests the next acquisition after integration, overlapping capture with
planning while retaining only the newest matching bundle and enforcing the original
freshness limits. Heading-only mapping retains its separate compatible path.

For mapping-only launch, offline replay and profiling commands, see
[mapping tools](operations.md#mapping-only-and-offline-replay).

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

### Kinematic surround trial

The [opt-in course launch](operations.md#kinematic-surround-trials) runs the
combined mission and controller with one endpoint. Unity `KinematicSurround`
disables legacy sensor publishers and local flight, installs rotor, fitting,
gripper and camera geometry, and publishes the unloaded setup and captures.
The setup pins the configuration hash, session, reset and load state.
The course detection node uses `StudyRgbTransport.take_rgbd` and scales boxes
and intrinsics to the sampled depth grid. It publishes visible surfaces and
grasp estimates on `/drone/package_candidates` separately from pixel diagnostics.

By default the controller requests STOP and publishes the mission goal for
screening. With `first_stop:=true`, the mapper can publish a warehouse-frame
path and status on `/drone/local_planner/{path,status}`. It uses fresh session and reset-matched
`/drone/trajectory_status` positions to track the confirmed envelope.
Unity checks initial physical overlap and each applied displacement.
ROS requires observed margins initially. It then subtracts the current
validated boxes from the continuous stopping sweep before testing unknown
cells. Occupied cells anywhere in the sweep block. The record belongs to
one static, unloaded setup. No free cells are written into the map.

The controller consumes one axial leg at a time. Only `MotionController`
publishes commands. Unity requires a matching session, a STOP before restart,
an exact connector and unchanged axis and sign in a chain. ROS waits for
matching stopped feedback with an empty queue. The 0.1 m/s cap, 2 cm queue
and command expiry apply to all movement variants. See the
[trial limits](operations.md#kinematic-surround-trials). The live approach
does not execute detours, precise positioning or loaded motion.

## Dashboard telemetry and transport

The observer subscribes to physical telemetry, structured workflow/course feedback
and planner status, not images or voxel clouds. It never publishes commands.

| Payload | Current contract |
| --- | --- |
| `/drone/telemetry` (`std_msgs/String`) | Version 1 JSON; `frame_id=warehouse`; Unity session/reset/sample identity; layout ID/revision; UTC acquisition `stamp_utc_s`; monotonic `session_elapsed_s`; `simulation_time_s`; physical root `position` and body `orientation` in the ROS basis. |
| `/drone/course/observations` | Physical package/contact/delivery observations with `unity_session_id`, `reset_sequence` and acquisition `stamp_utc_s`. |
| `/drone/pickup_trial_status`, `/drone/navigation/status` | Existing diagnostics plus structured `run`: producer/session/reset identity, workflow/stage, final destination, accepted-start stamp, monotonic wall durations and terminal flag. Navigation also supplies `stamp`. |

Unity nominally publishes telemetry every 0.05 s using unscaled time, with one
current sample per frame and no catch-up burst after a stall. New Play sessions
and physical resets have separate identities. Validation rejects unsupported
versions, nonfinite values, invalid orientation, duplicate/out-of-order samples,
old sessions/resets and regressing source clocks. Reconnection alone is not a
new physical trial.

ROS producers record start, navigation-stage and terminal milestones when their
existing state machines change, independently of browser polling. Terminal
durations freeze; late subscribers can recover milestones, but not unobserved
distance. Matching physical delivery confirmation is retained even without a
viewer. A dashboard reset does not restart a failed combined mission.

The same-origin loopback server exposes `/`, `/assets/`, `/api/course`,
`/api/snapshot` and `/ws`, with no command/reset API. It accepts at most two
WebSocket clients, validates supplied origins, sends at most 10 updates/s and
limits encoded snapshots to 2 MiB. A send exceeding one second disconnects that
client without blocking ROS callbacks.

Each socket begins with a full snapshot at revision 0. Later messages carry
consecutive per-connection revisions, service/trial/layout identities and either
a full trail or an append delta with segment/offset checks. Trial changes or
non-appendable history send a replacement trail. The browser reconnects after
missing revisions, a changed service or an invalid delta and receives fresh
state. Active metrics live in the service, not the browser; restarting the
service loses accumulated history and marks distance partial. Only the active
trial and one previous summary are retained.

Delivery run observations optionally carry `avoidance_mode` (`depth`, `heuristic`
or `none`); absent/null remains compatible with older producers. The dashboard
validates and preserves it in workflow snapshots and the trial label. Heuristic
runs suppress depth planner diagnostics; physical telemetry and mission timing
remain independent of the mapper.

Distance accumulates accepted consecutive 3D physical displacements. Speed is
the displacement sum over up to 12 recent source intervals; smoothing and trail
simplification never change distance. Intervals above 0.5 s or jumps above
`maximum_physical_speed × interval + 0.02 m` start a new segment and mark history
partial. The configured 10 m/s plausibility bound is not a movement command or
controller ceiling. After a gap, motion waits for a new measurement.

Motion becomes moving above 0.05 m/s, or stationary after 0.3 s below 0.02 m/s.
Horizontal direction is clockwise from +Y toward +X and is unavailable below
0.02 m/s horizontal motion. Altitude is root ROS Z. Stale physical telemetry
(after 0.5 s) dims the marker and makes derived motion unavailable. Display trail
history is bounded to 5,000 vertices with segment breaks and omitted-history
warnings. See [measurement rules](operations.md#live-course-dashboard) for
navigation/delivery timer boundaries and operator-visible warnings.

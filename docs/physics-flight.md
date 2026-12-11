# Reference physics flight bench

The opt-in `physics_bench` profile replaces direct drone translation with rotor
forces, reaction torques, gravity, motor response and local feedback control.
It is an isolated prerequisite for future sensing experiments. Existing package,
heuristic and depth demos retain their kinematic default. Autonomous avoidance
has not been connected to this executor.

The isolated live ROS bench passes repeated unloaded/loaded runs, including
settled yaw, source/command loss and moving reset. All six refactored physical
benches pass, but one sensing publication exceeds the unchanged 0.5 s cap.
Earlier six-run freshness passes belong to the pre-refactoring revision. One
later legacy delivery passes; historical route variability/repair remains
deferred. Attitude-aware autonomous sensing and clearance are separate work.
See [DEBUG](DEBUG.md) and the
[current checkpoint](verification.md#refactoring-checkpoint--2026-12-10).

## Selection and operation

Open `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`. Before Play, select
**Drone Delivery → Flight Profile → Physics Bench (next Play)**. The selection
lasts for this Editor session until **Legacy (next Play)** is selected. Alternatively
start Unity with `DRONE_FLIGHT_PROFILE=physics_bench` in its environment.
Restart Play to change profiles; do not mix the front-trial executor or hardcoded
flight with physics mode.

At initialization the actual saved aircraft moves once into a clear bench at
Unity `(-200,10,-200)`, ROS `(-200,-200,10)`. A temporary 80 m square floor at
Unity Y=0 supports the free package. The package starts four metres ahead on the
floor. The spectator selects follow view. Scene/prefab files are not rewritten.
The aircraft stabilizes locally without ROS; silence never cuts airborne motors.
Reset returns to this bench start, synchronously removes the load joint before
teleporting either body, clears motion/controller state and invalidates commands.

Use the existing Noetic workspace described in [operations](operations.md).
From a host terminal, enter Bash explicitly; a container opening fish does not
automatically load the Bash ROS environment:

```bash
distrobox enter --name ros-noetic -- bash
```

The following ROS commands require that environment. Container entry now works
after host-side Podman initialization; see [recovery evidence](verification.md#plan-execution-checkpoint--2026-12-10):

```bash
cd /home/dzzz83/Documents/code/DroneSortingProject
source /opt/ros/noetic/setup.bash
catkin_make -C ROS1/build/linux-camera-workspace
source ROS1/build/linux-camera-workspace/devel/setup.bash
roslaunch drone_sorting physics_demo.launch
```

Default bench intent is HOLD. For a bounded lateral run:

```bash
roslaunch drone_sorting physics_demo.launch mode:=VELOCITY \
  velocity:='[0.5,0.0,0.0]' duration:=5.0
```

The demo issues intent for the chosen duration (at most 30 wall seconds), then
continues HOLD. Stop this launch before starting another request source. There is
one endpoint, one selected motion coordinator and one request source; no mapper, detector or
mission is started. Velocity is ROS world metres/second. Heading is a horizontal
ROS unit vector; initial calibrated forward is `[0,-1,0]`. POSITION uses the
configured 0.5 m/s position speed. YAW requires stopped translation and preserves
its existing position anchor. Setpoints are bench tests, not obstacle clearance.
Targets are within 20 m of the initialized root; travel beyond 25 m faults. A
larger reserved region is necessary for braking; do not interpret a valid target
as proof that every requested maneuver has adequate stopping space.

The node validates finite numeric parameters and the complete `FlightRequest`
contract before creating its publisher. Booleans, malformed vectors, invalid
headings/speeds and durations outside `(0,30]` are rejected before any request.

## Reference model and provenance

Settings live in
`Unity/Assets/Settings/Flight/Resources/ReferenceFlight.asset` and are loaded by
resource name `ReferenceFlight`. Settings are validated before dynamic movement.
The Resources subdirectory makes the same asset available in a player without an
Editor-only asset lookup.

| Parameter | Reference value / origin |
| --- | --- |
| Aircraft mass | 4 kg, project assumption; original prefab's 1 kg is not a measurement |
| Package mass | 1 kg, reference assumption matching the saved package default |
| Aircraft COM | Root origin; reference assumption |
| Principal inertia | Unity local `(1.6,2.4,1.6)` kg m², aligned with root axes; reference assumption |
| Rotor mounts | Saved propeller centres: X/Z = ±0.91 m, Y=0.23 m |
| Reaction signs | `+,-,+,-` in settings order; opposite the saved visual spin directions |
| Thrust | `0.00003 * omega²` newtons, omega in rad/s, range 0–1000 rad/s; reference assumption |
| Reaction torque / thrust | 0.06 m, reference assumption |
| Motor lag | 0.05 s exponential response of RPM; assumed time constant, Flightmare calculation |
| Body drag | Linear 0.15 N/(m/s), angular 0.05 Nm/(rad/s); project assumptions |
| Limits | 2 m/s horizontal, 0.5 m/s vertical, position speed 0.5 m/s, acceleration setpoints 1/0.5 m/s², tilt 15°, yaw 45°/s, heading acceleration setpoint 90°/s² |
| Timing | Physics step 0.005 s, time scale 1; legacy step restored on destruction |

Maximum collective thrust is 120 N, giving loaded thrust-to-weight about 2.45.
The aircraft Rigidbody contains only aircraft mass. A separate dynamic package
acts through a FixedJoint; feedforward uses the combined weight without adding
package mass to the aircraft Rigidbody. Grasp uses the accepted actual pose and
existing 0.22 m capture reach after jaw closure. It does not parent/snap the load.
Drop removes the joint and preserves measured package velocity/angular motion.
This represents a rigid gripper, not a suspended load or deformable package.

[Flightmare's pinned public source](https://github.com/uzh-rpg/flightmare/tree/d4218aedac18cbe9364a0a0df10ab992c4b65e4f)
provides the adapted exponential RPM lag, quadratic thrust inversion, allocation
and inertia/body-rate control calculation. The MIT notice and adaptation record
are in `Unity/Assets/ThirdParty/Flightmare/`. Unity alone integrates rigid bodies
and contacts. The outer position/velocity and attitude loops, drag, transport,
contact checks and collective-priority torque desaturation are project code.
Torque is reduced when infeasible so motor clipping cannot introduce an
uncommanded collective climb. Yaw-rate commands reserve 10% headroom for lag;
physical speed limits are checked independently.

Yaw rate targets use measured heading error and braking distance, accounting for
available torque, motor/rate-loop lag and the joint-system yaw inertia. The
package remains a separate body: its rotated inertia and parallel-axis contribution
are used only in the braking prediction. This replaces the moving heading
reference that exceeded available angular acceleration and caused overshoot.

The body-rate controller also limits yaw acceleration to available motor
authority at the requested collective thrust. It uses the allocation inverse to
find torque room in both signs, reserves 20% for roll/pitch corrections and keeps
the configured heading acceleration as an upper bound. This is a reference-model
control limit, not a measured stopping guarantee; final allocation and the
one-second sustained-saturation fault remain active. Physical-observer traces
record when the yaw acceleration limiter is active.

During HOLD braking, zero desired world yaw rate damps measured angular momentum
through motor torque. Once the existing measured stop settles, the controller
holds the resulting physical heading. It does not continue an interrupted turn
or snap actual rotation/angular velocity. A completed YAW maneuver requires both
heading and angular-rate settling; angle arrival alone is insufficient.

The force-free off-axis fixture establishes that this PhysX configuration does
not supply the Euler gyroscopic term. The model applies `-omega × J omega` once;
the adapted rate controller includes the corresponding compensation. No position
correction, velocity snap or yaw-based momentum redirection is used in flight.
Initialization/reset are the only pose and velocity assignment exceptions.

Body forward is local Unity -Z and thrust is +Y. Positions/linear velocities use
ROS `(X,Y,Z) = Unity (x,z,y)`, Z up. World angular velocity is an axial vector and
uses the **negative** of that swap. Body attitude uses the established basis
conversion in `DroneCameraMessages`, not quaternion-component swapping.

Conservative rotor contact boxes cover full spinning regions, independent of
visual animation. Physics-only fitting boxes cover battery/GPS/radio/sensor and
landing-rail/foot solids absent from the legacy plate. A conservative open-jaw
gripper proxy covers the assembly; only intended package capture contacts within
the normal reach are suppressed. A grasp intersecting other aircraft solids is
rejected. The checked load starts 0.15 m below the mount, with no lateral offset;
other accepted capture offsets need their own response measurements.
Translation/rotation sweeps use actual Rigidbody poses and
inflate by the corner/centre arc bound between physics steps. These checks can
report conservative conflicts; a conflict fails a trial. Released-package floor
support is allowed. An attached load touching an external object fails flight.
The attitude audit samples geometry; it is not a certified planner envelope.

`DroneRosFrames.cs` owns world-vector, axial-vector and body-basis conversion;
sensor message formatting stays in `DroneCameraMessages`. `FlightGeometry.cs`
constructs profile-local rotor/fitting/gripper contacts and matches visual rotor
mounts. `PhysicsFlightController` retains Rigidbody properties, restoration after
collider construction, global timing, forces and execution state. Existing scene
scripts, dimensions, mount offsets and dynamic-load ownership are unchanged.

## Bench protocol

`physics_demo.py` → ROS-only `/drone/flight_request` → the motion node's selected
`PhysicsRos`/`PhysicsExecution` → `/drone/flight_command` → Unity local controller.
`/drone/flight_state` returns physical feedback independently of camera capture.
All three topics are `std_msgs/String` JSON, schema version 1.
The stable endpoint dynamically registers String transport; no endpoint-specific
registration change is needed.

Requests contain `mode`, `issued_utc_s`, and `target`, `velocity`, `heading` as
`{x,y,z}` objects. Mode is POSITION, VELOCITY, YAW or HOLD. Requests expire after
0.5 wall seconds. Commands contain these vectors as exactly three-element arrays
in ROS axes, plus `unity_session_id`, `reset_sequence`, increasing `sequence`,
`issued_utc_s`, `expires_utc_s`, `stop_sequence`, `restart_stop_sequence`.
Execution lifetime is at most 0.2 s; future issue tolerance is 0.05 s.

A repeated HOLD retains its explicit stop identity and latched braking target.
A new HOLD identifies a new stop, including recovery from expiry. Stopped feedback
requires measured speed ≤0.05 m/s and angular speed ≤2°/s for 0.5 simulation seconds.
Travel/restart requires fresh matching stopped feedback. The predicted stopping
anchor is a control target, not a certified stopping-distance estimate.
A five-wall-second stop timeout or collision/control fault latches FAULT until
physical reset. Stabilization continues in FAULT, and travel is rejected.

State contains identity, UTC acquisition and simulation time, accepted/stop
sequence, stopped flag, mode/state/reason, physical ROS position/orientation,
world linear/angular velocity, target and motor speeds. Feedback older than 0.5 s
cannot authorize commands. A ROS restart begins above the observed accepted
sequence and requests a new physical stop. Older identities/reordered commands
cannot cancel newer travel. Multiple intent sources or unexpected command
sequence advancement latch a ROS-side failure. Command expiry is checked before
each physics tick as well as in Update; a frame stall cannot extend authorization.

This protocol intentionally does not reuse `/drone/approved_trajectory` or relax
its TTL, evidence age or command-lead limits. Those contracts require later
attitude- and stopping-aware planner work.

## Verification and remaining gates

For a real ROS bench check, use a fresh report directory and start the isolated
graph in sourced Noetic, with the default intent source omitted:

```bash
roslaunch drone_sorting physics_demo.launch start_intent:=false
```

In a separate host terminal, start the normal Editor using an absolute existing
report directory. This custom fixture performs a bounded, command-free renderer
warm-up before opening a fresh physics session; networking is enabled only for
the measured session. Cold-start readiness is not established by this procedure.

```bash
env PHYSICS_CHECKS_EXIT=1 PHYSICS_OUTPUT=/absolute/path/to/fresh/report-directory \
  /home/dzzz83/Unity/Hub/Editor/6000.6.0f1/Editor/Unity \
  -projectPath /absolute/path/to/DroneSortingProject/Unity \
  -executeMethod PhysicsFlightRosChecks.Begin \
  -logFile /absolute/path/to/fresh/report-directory/unity.log
```

Use `PhysicsFlightRosChecks.BeginLoaded` for the same test with a physical load.
The fixture places the package at the calibrated capture pose only during setup,
uses the normal gripper workflow and waits for attachment/settling before marking
readiness. This is not sensor-guided pickup. During measured motion the observer
checks retained attachment, dynamic-body/joint state, joint error and contacts;
the moving reset intentionally detaches the load. Three loaded and three unloaded
live checks now pass with independent physical observation. Sensor publishers are disabled in these default checks.

For passive sensing/perception workload checks, start the normal host detector
(see [fixed sensing operations](operations.md#fixed-lidar-and-package-camera-checks)),
launch `physics_demo.launch start_intent:=false sensing_workload:=true`, and use
`PhysicsFlightRosChecks.BeginSensing` or `BeginLoadedSensing`. This composes one
endpoint and one physics controller with passive mapping/perception, without a
package mission. Run the same bench checker and
`observe_fixed_sensors.py --output <new-file.jsonl> --seconds 75` to retain source,
map/planner and perception timing. Do not run tests or profiling concurrently.
Three fresh runs per load state pass physical checks, loaded self-geometry audits
and the unchanged 0.5 s acquisition-age limit in the declared ready intervals.
Maximum publication age is 0.4206 s unloaded / 0.4083 s loaded. See verification
and DEBUG for final evidence, retained failures and timing limits.

The sensing observer also checks whether published package-camera self geometry
covers the separate physical load. It records that audit in the physical trace
and fails loaded sensing readiness if it is missing. This one check does not
validate all rotated masks, clearance or coverage. Existing world-axis package
masks/envelopes still do not authorize arbitrary-attitude autonomous navigation.

Run the companion tool in a sourced Noetic shell with the Catkin workspace loaded:

```bash
/usr/bin/python3 ROS1/tools/check_physics_bench.py \
  --output /absolute/path/to/fresh/report-directory
```

It waits for matching observer/ROS session readiness, checks exclusive command
ownership, then tests hover, position/yaw settling, intent loss, command expiry
and moving reset. After verified graph ownership, failed trials request/await
HOLD before signalling completion while retaining the original failure. Readiness
timeout aborts the checks. The command-loss check temporarily pauses only the isolated
bench controller and resumes it in a `finally` block. Run only in the reserved
bench with no other mission or intent source. Both `ros-checks.json` and
`unity-observer.txt`, with complete physical traces, are required to assess the
result. The tool never publishes `/drone/flight_command`. Stop this task's launch
afterward; do not clean up unrelated ROS processes.

`PhysicsVerificationSession.cs` shares profile/FPS/VSync/background restoration
and completion for the Play and ROS fixtures. Their scenarios, physical observers,
assertions and report schemas remain separate. Each run clears static execution
state even with domain reload disabled; manual cancellation records a failure and
restores settings. The ROS fixture's intentional warm-up-to-bench transition is
kept active through its intermediate return to Edit Mode. Initialization, report
and cleanup failures retain error logs and fail the process where exit is enabled.

Custom Editor fixtures are separate from Unity Test Framework tests:

```bash
/home/dzzz83/Unity/Hub/Editor/6000.6.0f1/Editor/Unity \
  -batchmode -nographics -projectPath /absolute/path/to/DroneSortingProject/Unity \
  -executeMethod PhysicsFlightVerification.Run -quit \
  -logFile /absolute/path/to/DroneSortingProject/ROS1/build/physics-verification/run/unity.log
```

Create the log directory first. Set `PHYSICS_OUTPUT` to a fresh absolute report
directory. The deterministic fixture checks model vectors, gravity/force signs,
actual saved geometry, hover, 0.5 m/s position tracking, 90° yaw, progressive
braking, dynamic payload/release, expiry/reset and collision-positive cases.
It repeats loaded/unloaded cases three times at 0.005/0.0025 s and checks stopping
convergence. Its simulation clock is manually stepped; it does not prove frame
throughput or ROS integration.

`PhysicsFlightPlayChecks.Begin` runs the real PlayerLoop/profile and normal
package workflow with direct fixture packets and network disabled. Omit `-quit`;
batch mode exits after saving `play-checks.txt` and `frame-measurements.json`.
The fixture now repeats each loaded/unloaded 30/60 FPS case three times at
0.5, 1.0 and 2.0 m/s (36 trials). It measures actual update rate, stopping distance,
settled position error and wall/simulation
duration, and compares paired stopping/error measurements within 5% or 0.01 m.
An achieved update rate outside 10% of its target fails the timing comparison.
The fixture enables background running while measured Play is active and restores
the previous background, frame-rate and VSync settings on completion or assertion
failure. Sensors remain disabled, so this does not check their workload.

For actual rendered frames, use the normal Editor, not `-batchmode` or
`-nographics`. `BeginRendered` opens the Game view and additionally requires an
active graphics device and a measured render-pipeline frame rate within 10% of
each target during every measured trial. Save scene edits and close other Editors
using this project first:

```bash
env PHYSICS_CHECKS_EXIT=1 PHYSICS_OUTPUT=/absolute/path/to/fresh/report-directory \
  /home/dzzz83/Unity/Hub/Editor/6000.6.0f1/Editor/Unity \
  -projectPath /absolute/path/to/DroneSortingProject/Unity \
  -executeMethod PhysicsFlightPlayChecks.BeginRendered \
  -logFile /absolute/path/to/fresh/report-directory/unity.log
```

Create the report directory first. `PHYSICS_CHECKS_EXIT=1` closes this fixture-owned
Editor after either result; omit it for an interactive check that leaves the
Editor open and stopped. Headless update rates are not rendered camera throughput.
Final results and remaining gaps are recorded in
[verification](verification.md#reference-flight-physics).

No target hardware measurements have been supplied. The refactored revision passes
500 Noetic tests without skips, clean type checking, 419 deterministic assertions,
the 36-trial rendered matrix and six real physical benches. One of 2,156 evaluated
map/publication pairs reaches 0.5442 s against 0.5 s; strict timing acceptance is
open. Historical 0.4206/0.4083 s publication maxima apply to the earlier revision.
One later physical legacy delivery passes, while the historical collision remains
unresolved. See [verification](verification.md#refactoring-checkpoint--2026-12-10)
and [DEBUG](DEBUG.md) for evidence and remaining limits. The user agreed to resume
[original-plan](https://github.com/Dzzz83/DroneSortingProject/blob/b73021d03c89b1c15eeaf442f1bdcd3e4380ea5e/docs/PLAN.md) capture/test-area development with this failure recorded.
The first [stationary study capture](sensor-study.md) increment now uses the
force controller and a fixture-only 3 m initialization, preserving the bench's
default spawn. Moving comparisons still require
freshness, geometry and measured stopping/admission gates. No threshold changed.

The subsequent [sensor-study continuation](sensor-study.md#mass-geometry-and-diagnostic-motion)
adds unsaved mass/COM/full-inertia composition and surveyed diagnostic yaw/response
checks. Default reference settings remain unchanged. Earlier braking tables and
custom checks report final displacement after settling; the new study observer
records peak excursion throughout braking. Use the
[dated response evidence](verification.md#sensor-mass-geometry-and-response--2026-12-11)
with its measured speeds and limits, not the smaller historical final displacement,
when developing a conservative stopping envelope. That envelope is not accepted
yet; implementation is paused at the user's request.

The later [static phase audit](verification.md#static-phase-visibility--2026-12-11)
checks independent initialized package/gripper/support views across mounts, not
performed pickup/drop transitions. New sensor assemblies need their own response
bounds before moving admission. Opt-in native traversal with a declared 4 m
window passed three passive depth/range timing checks before the recorder change,
while the original 8 m
cohort and added RGB/inference workload lack combined acceptance. The new
[RGB/recorder evidence](verification.md#same-camera-rgb-inference-and-block-recording--2026-12-11)
records these distinct workloads. [HANDOFF](HANDOFF.md) preserves the pause,
remaining geometry/response/perception gates and interrupted trial limits.

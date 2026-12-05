# Two-warehouse Unity handoff

Use [the project context map](../docs/project_context.md) for component ownership
and [the review guide](../docs/human-review.md) for changed files/functions and
verification. Current project status is maintained in
[current status](../README.md#current-status-and-limitations).

Open this folder (`Unity/`) with Unity **6000.6.0f1**, then open
`Assets/Scenes/TwoWarehouseDelivery.unity`. The original `MainWarehouse` scene
is preserved. The saved scene has local flight disabled. ROS owns
movement, pickup/drop commands, navigation and mission state. Algorithm-comparison
metrics remain future work.
Use `bash ROS1/scripts/run_demo.sh --course` from the repository root to select this
scene and `ROS1/package/config/course.yaml` together. Wait for `[READY]`, then press
Play. This course profile currently performs pickup, lift and hold, not full
delivery. The original command still selects MainWarehouse and demo.yaml.
Two historical navigation-only A-to-B runs
completed without reported contacts before the latest mission/controller refactor;
later checks also recorded a headless contact and unresolved feedback failures.
The navigation-only workflow
(no pickup, dropoff or YOLO) uses `bash ROS1/scripts/run_navigation.sh`; see the
[navigation guide](../docs/operations.md#navigation-only-a-to-b-demo).

The separate `run_demo.sh --course-delivery` composes the full ROS delivery graph
and requires physical delivery confirmation. Its measured loaded envelope is
configured, and two fresh autonomous ROS/Unity deliveries passed in source Editor
Play Mode on 2026-12-04, in 21 min 42 s and 24 min 9 s. Both recorded real pickup,
detached/contained/delivered packages, zero final package velocity and no reported
collision. Those are the pre-performance-fix baseline. Coordinated scans and map
snapshot optimizations passed two fresh full runs in 4 min 4 s and 4 min 19 s; acceptance results are in
[findings](../docs/FINDINGS.md) and the
[completed performance plan](../docs/plans/completed-delivery-performance.md).
A later dashboard-observed full delivery passed in 243.090 s on 2026-12-05;
[the dashboard acceptance record](../docs/plans/completed-course-dashboard.md#acceptance-criteria-and-results)
keeps that task's checks and limitations separate.
A rebuilt standalone player remains unverified.

To run full delivery yourself, use `bash ROS1/scripts/run_demo.sh --course-delivery`
in a host terminal from the repository root. Wait for `[READY]`, then press Play.
Stop Play and Ctrl+C in the terminal to end the run. Keep local flight disabled.

## Hardcoded flight demo

For an offline demonstration only, enable `HardcodedWarehouseFlight` on the drone
before Play. It then runs a local **A to B delivery automatically when Play starts**.
It ascends, aligns the real package mount, closes the gripper, flies the fixed
bypass at 3 m/s and Unity Y=3 m, lowers the package in B, releases it, waits for
settled delivery, then ascends and hovers. No ROS server is required in this mode.
The HUD shows flight status. Eight automatic-flight checks passed in Unity,
including zero obstacle contacts, replay and reset while carrying. Use **Reset physical trial** to stop and reset, and
**Start A to B flight** to replay. Keys 1, 2 and 3 still select camera views.

The enabled `HardcodedWarehouseFlight` component owns movement and package actions;
ROS command callbacks are blocked while it owns control. For ROS-driven operation,
stop Play, uncheck this component on the drone, and enter Play again. Leave it
disabled when saving the ROS course; the ROS launcher rejects an enabled local
controller. The local mode demonstrates the saved static layout; it does not
perform obstacle avoidance.
Select **Drone Delivery > Verify Hardcoded A to B Flight** for the actual smooth
flight, pickup, delivery, restart and reset checks. This fixture explicitly enables
local flight for its run. Ordinary course checks require the saved ROS default.

## Scene and controls

The scene reuses the warehouse structure, shelving, lighting, drone, gripper,
package, camera and ROS components. Warehouse B faces A across a stationary
loading yard. The yard uses the included parked forklift and pallet/cardboard
assets, plus a tall box obstacle. Doorways are 6 m wide and 4.5 m high. The new
scene replaces the original narrow shutters/perimeter collision mesh and opens
an interior passage in each warehouse. Each new visible wall has matching
collision geometry; original retained structure uses mesh colliders.

In the focused Game view: **1** shows the overall cutaway, **2** follows the drone,
and **3** shows the loading yard. Hold right mouse to look/orbit; WASD moves,
Q/E lowers/raises, and Shift moves faster. In follow view these controls adjust
the offset while continuing to track the drone; in overview/yard they enter free
flight and leave the view in place on release. **F** restores default follow.
Release right mouse or press Esc to release the cursor. Cutaway views exclude the
`CourseRoof` layer only from the spectator camera. Roof renderers stay enabled for RGB-depth sensors and
their colliders remain active. The HUD reports attachment, settled delivery and
whether any obstacle contact has occurred since reset. Its reset button restores
the saved drone/package poses and cancels pending gripper actions.

| Marker | Unity (X, height, Z), metres | ROS (X, Y, height), metres |
| --- | --- | --- |
| DroneStart | (34, 3, 50) | (34, 50, 3) |
| PickupPoint, package centre | (34, 0.45, 55) | (34, 55, 0.45) |
| WarehouseAExit | (34, 3, 67.1) | (34, 67.1, 3) |
| WarehouseBEntrance | (34, 3, 107.4) | (34, 107.4, 3) |
| DeliveryPoint, package centre | (34, 0.45, 119.5) | (34, 119.5, 0.45) |

Pickup/drop commands control the existing package handler. The package centre
marker is not the drone command position: account for its package mount offset
when positioning the drone. Both pads are 5 x 5 m. Their tops are at Unity Y=0.14.
The observation volume covers X=[31.5,36.5], Z=[117,122], Y=[0.1,1.7].

The pickup-only ROS course profile uses observation `(34,55,3)`, delivery horizontal
target
`(34,119.5)`, carry height 3 m and release height 1.6 m. Heights refer to the drone
root. Pickup bounds are `[31.5,36.5,52.5,57.5]`. The 240-second travel timeout
allows for detours at the configured 1 m/s ceiling; it is not evidence that the
existing heuristic can complete the course.
The destination settings are retained for integration; `stop_after_pickup: true`
prevents this profile from beginning delivery travel.

The separate combined profile uses the same target heights, access/carry speeds
of 0.5 m/s, a 1 m/s controller ceiling, a 1800 s carry timeout and a 0.15 m final
grasp tolerance. Its measured envelope and sensor contracts are documented in
[depth motion](../docs/depth-motion.md#geometry-gate--required-before-allowing-movement).

## Dashboard map and telemetry

The optional browser course dashboard is documented in
[dashboard operations](../docs/operations.md#live-course-dashboard). `WarehouseSetup` adds
`DroneTelemetryPublisher` only to a course drone; it samples the physical root
independently of RGB/depth acquisition. `WarehouseCourse` owns the per-Play
session ID and existing physical reset count. These observations never select
movement or change package handling.

After saving intended geometry edits, select **Drone Delivery > Export Course
Dashboard Map**. `CourseMapExporter` reads active solid colliders under Warehouse
A/B and Static loading yard, excludes floors/triggers, projects boxes and labels
other collider bounds as conservative approximations. Identical vertical
footprints share a height range. Lintels and high structures are hatched overhead;
the 6 m loading doorways remain distinguishable. Individual cargo and shelf
colliders are retained, rather than replacing aisles with a single bounding box.

The exporter writes the ROS display JSON and identical `Resources/CourseMap.json`
metadata without rebuilding or saving the course scene. A deterministic revision
ties both artifacts to display geometry/landmarks. An Editor-only check runs once
after scene load; an unverified revision suppresses the browser background and
does not stop ROS control. No per-frame geometry scans or new render camera are
used. Exported geometry is never input to the sensor mapper/planner.

`CourseDashboardVerification.Begin` is a bounded offline physical-transform,
camera independence, layout and reset fixture. `BeginNavigation` is a separate
real ROS observer fixture: run navigation with destination `[34,51,3]`, speed
0.5 and `reset_on_start:=false`; it verifies two nearby arrivals with one physical
reset and frozen terminal duration. Neither fixture establishes a full-course
autonomous delivery; that uses `CourseDeliveryVerification.Begin` with the real
combined ROS graph.

## Observations and reset

Existing position, RGB, metric depth, calibration, pose, transform, seven-distance
sensor and package-action topics keep their names and formats. Distance values
are front, upper-front, lower-front, left, right, up, down at 10 Hz. Probes
use a 0.35 m sphere radius, 0.8 m vertical offsets, a 5 m range, and -1 for no hit.
The existing calibrated RGB-depth camera remains 800 x 600 at 2 Hz, with a
110-degree vertical field of view and a 0.2-15 m metric-depth range. The distance
sensor now ignores the drone's own descendants rather than every object sharing
its root, so grouped warehouse obstacles are still sensed.

`/drone/course/observations` publishes `std_msgs/String` JSON at 10 Hz:

```json
{
  "unity_session_id": "example-play-session",
  "stamp_utc_s": 1796407609.0,
  "reset_sequence": 0,
  "package_attached": false,
  "delivered": false,
  "collision_observed": false,
  "contact": "",
  "package_position": {"x": 34, "y": 55, "z": 0.45}
}
```

`unity_session_id` changes each Play session; `stamp_utc_s` is source acquisition
wall time. These are additive dashboard metadata; existing mission safety checks
still use their established receipt freshness and reset protocol.
`package_position` uses ROS axes. `collision_observed` latches until reset and
`contact` identifies the last contacted collider; ROS determines counting and
failure rules. Drone contacts and non-support package contacts are observed.
Package contact with the designated pad/floor supports is permitted for settling.

`delivered` requires this same package to have been picked up, released, completely
inside B's observation volume, and still for at least 0.5 simulated seconds.
Linear speed must be below 0.05 m/s and angular speed below 0.1 rad/s. A release
acknowledgement alone never establishes successful placement. This is simulation
ground truth for evaluation, not perception input for the ROS planner.

To reset, pause ROS movement and package-action publishers, send the exact string
`RESET` on `/drone/course/reset` (`std_msgs/String`), and wait for a larger
`reset_sequence`. Resume with a fresh ROS mission. The reset restores the drone
and package poses, zeros package velocities, clears outcome flags, opens the
gripper, cancels any pending pickup and clears the package bridge's action latch.
ROS must discard stale mission commands; Unity does not restart ROS nodes. The
dashboard observes the new reset identity and begins a new trial's metrics.
Navigation supports its existing reset/repeat procedure; the combined mission
requires restart after a mid-mission reset.

The legacy position subscriber applies absolute ROS positions directly. Box
sweeps report collisions crossed between commands; they do not stop or reroute
the drone. A body/rotor box and separate landing-leg boxes leave the package mount
empty, preserving physical release. The package retains its own collider. Release
synchronizes transforms before enabling dynamic physics, so movement and drop
received in the same frame use the current mount pose.
Smooth navigation uses ordered, expiring `/drone/approved_trajectory` messages
with STOP/status acknowledgement. Once trajectory mode is entered, point commands
are ignored until the course resets. See
[the transport contract](../docs/navigation-smoothness.md#transport-and-safety-contract).

## Repeatable verification

Stop Play and select **Drone Delivery > Verify Two Warehouse Course** for the
static carried-envelope sweep. **Run Two Warehouse Play Checks** runs an offline
editor fixture through the same ROS position/action handlers, tests pickup,
bypass, settling, boundary rejection, reset during gripper closure, common-root
sensing, non-finite command rejection, thin-wall crossings and RGB-depth capture.
The fixture temporarily disables network connection for that Play session.
It is editor-only and is never an operational local planner.

Reports and 1280 x 720 view captures are written under `Unity/Library/`:
`course-verification.txt`, `course-play-checks.txt`, `course-view-0.png` (overview),
`course-view-1.png` (follow), and `course-view-2.png` (yard).

Historical ROS-default checks are retained as
[course assertions](Verification/ros-course-play-checks.txt),
[optional local-flight assertions](Verification/ros-local-flight-checks.txt) and
[the known-waypoint ROS smoke outcome](Verification/ros-live-smoke.json).
The waypoint smoke checked transport and physical handling, not autonomous avoidance.
Original Windows verification on 25 October 2026: all 26 Play checks passed, including a physical
release that settled at Unity (34, 0.44, 119.5). All three views were captured
and visually reviewed. The original Unity branch was `codex/two-warehouse-flight`,
based on `c572044`; that evidence covers the initial implementation. Saved results:
[26 course assertions](Verification/course-play-checks.txt),
[eight local-flight assertions](Verification/hardcoded-flight-checks.txt), and
[clearance sweep](Verification/course-verification.txt). The local-flight fixture
uses 4x simulation time; it is separate from the later autonomous ROS runs.
The current source-backed physical fixture passed 38 assertions; current results
and the two autonomous delivery outcomes are recorded in the review guide.

The clearance fixture uses a 3 x 2 x 2.8 m carried envelope and a route via Unity
positions (34,3,55), (34,3,71), (25,3,71), (25,3,87), (43,3,87), (43,3,103),
(34,3,103), (34,3,119.5). This proves that a spacious bypass exists, not that a
ROS avoidance algorithm can find it. Run each algorithm with the same saved
scene and reset conditions, and retain failed attempts in the ROS comparison.

The current combined workflow uses live TCP and sensor-guided depth navigation;
the fixed bypass fixture alone does not establish either. Algorithm comparisons,
dynamic obstacles, general reliability and hardware flight remain outside the
verified scope.

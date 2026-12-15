# Project context

Start with [HANDOFF](HANDOFF.md), [PLAN](PLAN.md) and [CLEANUP_PLAN](CLEANUP_PLAN.md).
Source defines behavior; [verification](verification.md) defines measured results.
The [latest manual comparison](planning-comparison.md#latest-manual-comparison--2026-12-14)
found D* Lite used 7.54% less total planning time than A* (715.588/773.943 ms),
with fewer calls but a slower average call. Both logged ARRIVED; this is manual
log evidence without independent physical acceptance or a repeatability claim.
The yard now uses three staggered cargo groups plus unused forklift/pallet cargo
relocated to the right corridor. Dashboard maps match this final layout. Only
the first staggered arrangement received Edit-mode loaded-clearance checks;
the later right-side edit initially awaited manual testing. The subsequent
[longer-leg heuristic trial](verification.md#longer-safe-heuristic-legs--2026-12-14)
passed on this final layout (167.494 s, 1.643 m/s peak, no contacts/detachment).
See [current layout status](verification.md#right-side-cargo-relocation--2026-12-14).
The earlier physical and timing results below refer to the original layout.
The [initial planning-time comparison](planning-comparison.md#initial-accepted-results--2026-12-14) used the current
warehouse before these scene edits and matching runtime sources: both algorithms made 53 calls; A* used
742.1 ms total and D* Lite 735.3 ms. Both physical runs passed. The 0.92% difference
does not establish a reliable speed advantage; no further comparison is active.
Separate loaded A-to-B runs passed with A* and heuristic. Cleanup and algorithm
integration are complete locally. D* Lite startup integration and ROS checks are
complete. After repairing rounded STOP-feedback route reuse, one D* Lite ROS/Unity
trial passed; repeatability and comparative efficiency remain unproven. See
[verification](verification.md#recorded-runtime-comparison--2026-12-14) for the
recorded three-algorithm times and their comparison limits.
The supported runtime is one loaded warehouse navigation workflow, with optional
physical dashboard. Force flight and obstacle-sensor studies are retired.

[Obstacle avoidance algorithm research](research/obstacle-avoidance-algorithm-selection.md)
compares candidates. [The D* Lite implementation plan](PLAN.md#next-implementation--d-lite-planned-2026-12-13)
records D* Lite as the third startup mode, with one accepted physical run after repair.
The [next speed plan](PLAN.md#next-implementation--smooth-movement-up-to-2-ms-planned-2026-12-14)
covers smooth travel up to a 2 m/s ceiling and one accepted run per algorithm
with the dashboard. All three final physical/smoothness runs passed on the same
runtime source. See [verification](verification.md#smooth-speed-ceiling--implemented-and-accepted-2026-12-14)
for results and the lower speeds imposed by short planner legs.
Heuristic forward legs now extend up to 4 m within observed loaded clearance;
lateral bypasses retain short decisions. See the longer-leg verification above.

## Entry points and ownership

| Responsibility | Source |
| --- | --- |
| Launch/build | `ROS1/scripts/run_warehouse.sh`, `scripts/internal/build_workspace.sh`, `package/launch/warehouse.launch` |
| TCP endpoint | `ROS1/package/nodes/unity_endpoint.py`, `python/drone_sorting/interfaces/endpoint.py` |
| Occupancy decode/memory | `ROS1/package/python/drone_sorting/mapping/occupancy.py` |
| Clearance/search/goals | `mapping/clearance.py`, `local_planner.py`, `local_goals.py` |
| Incremental grid route search | `mapping/dstar_lite.py`; shared connectors in `mapping/grid_geometry.py`, same local-goal wrapper as A* |
| Occupancy heuristic | `mapping/heuristic_planner.py`; axial corridor/bypass decisions without A* |
| Sole command owner | `control/motion_controller.py`; entry `ROS1/package/nodes/motion_controller.py` |
| Speed ramps | `control/speed_profile.py`; exact short acceleration/cruise/braking pieces, executed by Unity |
| Trajectory protocol | `control/approved_trajectory.py`, `trajectory_execution.py`, `path_approval.py`, `axial_motion.py` |
| Unity occupancy/fixture | `Unity/Assets/Scripts/Sensors/LocalOccupancyPublisher.cs` |
| Unity startup/geometry | `Warehouse/WarehouseSetup.cs`, `VehicleGeometry.cs` |
| Execution/feedback | `ROS/DroneCommandSubscriber.cs`, `DroneStatePublisher.cs`, `DroneTelemetryPublisher.cs`, `Warehouse/WarehouseCourse.cs` |
| Package RGB-D | `Sensors/DroneRgbCamera.cs`, `RgbDepthCapture.cs`, `RenderedCaptureScheduler.cs`, `ROS/DroneCameraPublisher.cs`, `DroneCameraMessages.cs` |
| Actual package operations | `Packages/PackageHandling.cs`, `DeliveryPackage.cs`, `GripperController.cs`, `ROS/PackageActionBridge.cs` |
| Later visual pickup | ROS `perception/`, `mission/`, `ROS1/tools/detector.py`; retained, not started in loaded navigation |
| Observer/dashboard | ROS `dashboard/`, `package/web/dashboard/`, Unity `Editor/CourseMapExporter.cs` |
| Speed acceptance tooling | `ROS1/tools/run_speed_trial.py`, `observe_speed_trial.py`, `analyze_speed_trial.py` |
| Planning-time summary | `ROS1/tools/analyze_planning_trial.py`; checks per-call ROS logs against cumulative controller totals |
| Independent physical recorder | `Unity/Assets/Editor/WarehouseVerification.cs`, `ROS1/tools/verify_warehouse.py` |

ROS module paths above use `ROS1/package/python/drone_sorting/`. Unity abbreviated
paths use `Unity/Assets/Scripts/`. Scene: `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.

## Data flow and essential contracts

- ROS owns mapping, planning, mission requests and the sole movement publisher.
  Unity owns ideal local collider observations, physical execution and packages.
- ROS `(X,Y,Z) = Unity (X,Z,Y)` metres; ROS Z is up. Fixed heading and axial legs
  are enforced; turn/reversal requires confirmed stopping.
- Ideal grid: 32 × 32 × 24 at .25 m, snapped world origin, requested 10 Hz.
  Explicit occupancy includes behind walls. Memory aids search; only fresh local
  free evidence authorizes the entire loaded stopping sweep. See [architecture](architecture.md).
- Preserve session/reset/order/expiry/STOP handshakes, physical collision checking,
  rectangular loaded geometry and movement margin. Camera availability does not
  gate obstacle navigation. Retired ray reserves/clearance exemptions are absent.
- Real package acknowledgements and same-run attachment/delivery observations are
  distinct from ROS decisions. Fixture attachment is not autonomous pickup.
- Dashboard geometry remains presentation-only. No static full-scene route or
  diagnostic waypoint enters the planner.

## Checks and environment

Use sourced Noetic and its `/usr/bin/python3` with NumPy for buffered tests.
`ROS1/tests/test_occupancy.py` and `test_occupancy_controller.py` cover the new input
and command boundary; retained clearance/planner/trajectory/mission/camera tests
protect reusable behavior. Required Python typecheck is
`bash ROS1/scripts/run_typecheck.sh`. Compile C# in Unity 6000.6.0f1 and validate
scene references. Physical acceptance requires ROS/Unity together.

Generated output belongs under ignored `ROS1/build/` and Unity Library/Temp.
Never edit generated workspace sources instead of the source package. See
[operations](operations.md) and [setup](setup-and-troubleshooting.md).

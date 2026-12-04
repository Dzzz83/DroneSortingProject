# Combined course delivery: human review

Updated 2026-12-05; runtime acceptance recorded 2026-12-04. This guide covers the combined delivery implementation,
physical debugging and current performance fixes after commit `96adbaf`. The two
21–24 minute deliveries below are the pre-performance-fix baseline. Current
scan/map changes passed bounded loaded sensing and two fresh full deliveries in
243.776 s and 259.409 s, meeting all physical and timing criteria. See [FINDINGS.md](FINDINGS.md#implementation-verification)
for results/failed attempts and [PLAN.md](PLAN.md) for acceptance criteria.

## Performance fix files and functions

| File | Review responsibility |
| --- | --- |
| `ROS1/package/python/drone_sorting/interfaces/depth_scan.py` | `DepthViewRequest`: bounded session/run/request/view identity and actual pose/grid validation. `DepthViewCapture.decode`: acquisition-stamped metadata for exact synchronization. |
| `ROS1/package/python/drone_sorting/mapping/live_mapping.py` | `receive_view_capture`, `receive_bundle`, `request_next_view`, `process_once`: match acquisitions, discard obsolete responses, advance only after integration and overlap next capture with planning. `publish_plan` labels the accepted view; all original freshness checks remain. |
| `ROS1/package/python/drone_sorting/mapping/depth_map.py`, `clearance.py` | `_occupied_cells` batches duplicate surface boxes; `_free_ray_cells` ends at the window boundary; `_refresh_cells` avoids unused defaults. `EvidenceGrid`, `grid_evidence` and `ObservedClearance` share a fresh read-only bitmap instead of rebuilding state dictionaries. Independent evidence ages, self shadows and occupied priority are preserved. |
| `Unity/Assets/Scripts/Sensors/ForwardObstacleCamera.cs` | `ApplyViewRequest`, `CaptureObservation`: stable requested mount/grid across extra captures, ordered session/run requests and actual acquisition metadata. Legacy heading mode remains available. |
| `ROS1/package/python/drone_sorting/interfaces/ros_topics.py`, `Unity/Assets/Scripts/ROS/DroneRosTopics.cs`, `Unity/Assets/Scripts/ROS/DroneCameraMessages.cs` | Two matching String JSON topics and optional capture metadata in navigation bundles. Existing image/pose topic types are unchanged. |
| `Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs` | `TrajectoryStatusJson`, `StopTrajectory`, `AdvanceTrajectory`: bounded queue/applied-distance/simulation-time and stop-cause diagnostics. Safety/execution decisions are unchanged by these diagnostics. |
| `ROS1/package/nodes/depth_mapping.py` | Optional `DEPTH_MAPPING_PROFILE` worker CPU profile; default execution remains unprofiled. |
| `Unity/Assets/Editor/DepthScanCoverageVerification.cs`, `ROS1/tools/analyze_depth_coverage.py` | Real attached-package, calibrated fixed-pose captures and offline coverage/timing comparison. These do not command autonomous routes or establish delivery acceptance. |
| `Unity/Assets/Editor/TwoWarehouseCourseVerification.cs`, `CourseDeliveryVerification.cs` | Repeated/disposable view-request regression and read-only bounded/full mission observation. A bounded capture is explicitly distinct from physical delivery success. |
| `ROS1/tests/test_live_depth_mapping.py`, `ROS1/tests/test_local_depth_map.py`, `test_clearance.py` | Request/order/reset/expiry/pipeline regressions; independent reference geometry for batched surfaces and window-bounded rays. |

## Behavior to review

`bash ROS1/scripts/run_demo.sh --course-delivery` selects the separate combined
profile: depth approach → camera pickup → confirmed attachment/lift → depth carry
→ lowering/release → confirmed settled placement → COMPLETE/hold. The default
command, `--course` pickup hold and navigation-only command remain available.

The new profile uses ordinary delivery sequencing with `stop_after_pickup: false`
and `navigate_after_pickup: false`. Depth avoidance is selected in the controller.
One mission publishes coherent movement requests; one controller publishes movement.
The standalone navigation mission is absent. Six-direction mapping/planning and
package perception share one endpoint, with the package camera kept enabled.

Initial speeds are 0.5 m/s for access/carry, with a 1 m/s controller ceiling and
50 Hz execution. ROS X/Y are horizontal, Z is up; heights refer to the drone root.
The existing command-lead, freshness, expiry, STOP and unknown-space limits remain.

## Files and functions, in reading order

Paths below are relative to the repository root. Each row describes changes from
the combined-delivery implementation and physical integration fixes.

| File | Functions or configuration to inspect | Review focus |
| --- | --- | --- |
| [course_delivery.launch](../ROS1/package/launch/course_delivery.launch) | Launch composition | One mapping endpoint; included demo disables its endpoint; no navigation mission. |
| [course_delivery.yaml](../ROS1/package/config/course_delivery.yaml) | `camera_pickup`, `motion_controller`, `package_perception` | Full sequence, physical confirmation, conservative speeds/timeouts, depth and precise positioning. |
| [demo.yaml](../ROS1/package/config/demo.yaml), [course.yaml](../ROS1/package/config/course.yaml) | `grasp_tolerance` | Explicitly retain the original 0.03 m grasp precision in the older workflows. |
| [depth_mapping.yaml](../ROS1/package/config/depth_mapping.yaml) | `pixel_stride` | Consume both measured ray grids in the existing navigation workflow too. |
| [course_delivery_depth.yaml](../ROS1/package/config/course_delivery_depth.yaml) | Mapping/planning settings | Measured unloaded/carried envelopes with 0.25 m margins; exact solid package box; both measured sparse ray grids consumed. |
| [endpoint.py](../ROS1/package/python/drone_sorting/interfaces/endpoint.py), [unity_endpoint.launch](../ROS1/package/launch/unity_endpoint.launch) | `StableRegistrations.publish()`, `subscribe()`, `main()` | Preserve identical ROS registrations instead of tearing down live transports; changed settings still replace transports. |
| [unity_endpoint.py](../ROS1/package/nodes/unity_endpoint.py), [CMakeLists.txt](../ROS1/package/CMakeLists.txt), [package.xml](../ROS1/package/package.xml), [pyrightconfig.json](../pyrightconfig.json) | Node installation and dependency/source paths | Use the pinned endpoint library through a project-owned entry point; no generated dependency source patches. |
| [live_mapping.py](../ROS1/package/python/drone_sorting/mapping/live_mapping.py) | `decode_observation()`, `DepthMappingNode.__init__()`, `process_once()` | Validate centre/side camera mounts and measured attached-solid settings; transform only known self geometry using the captured drone pose. |
| [depth_map.py](../ROS1/package/python/drone_sorting/mapping/depth_map.py) | `LocalDepthMap.integrate()` | Filter self returns without extending their rays; occupied evidence wins; unknown shadow and external space stay blocked. |
| [ForwardObstacleCamera.cs](../Unity/Assets/Scripts/Sensors/ForwardObstacleCamera.cs) | `CaptureObservation()` | Complementary calibrated views and actual shifted ray sampling; no route or destination supplied to sensing. |
| [PhysicsObstacleDepth.cs](../Unity/Assets/Scripts/Sensors/PhysicsObstacleDepth.cs) | `Measure()` | Preserve package occlusion; reject origins inside solids; retain NaN for unmeasured pixels. |
| [DroneCommandSubscriber.cs](../Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs) | `AdvanceTrajectory()` | Return once a partial segment consumes the frame; full-segment iteration remains bounded by queue length. |
| [CourseDeliveryVerification.cs](../Unity/Assets/Editor/CourseDeliveryVerification.cs) | `Begin()`, `Tick()` | Observe real ROS mission and physical results; never issue movement/package commands. |
| [pickup_guidance.py](../ROS1/package/python/drone_sorting/mission/pickup_guidance.py) | `PickupSettings`, `PickupGuidance.update_command()` | Separate final grasp tolerance from travel/lift/drop precision; continue requiring fresh package imagery. |
| [TMP Settings.asset](../Unity/Assets/TextMesh%20Pro/Resources/TMP%20Settings.asset) and its leading/following character resources | Default font and line-breaking references | Restore the missing TextMeshPro settings using the bundled package resources and existing font; remove the standalone player's startup null references. |
| [demo.launch](../ROS1/package/launch/demo.launch), [perception.launch](../ROS1/package/launch/perception.launch), [depth_mapping.launch](../ROS1/package/launch/depth_mapping.launch) | `start_endpoint` argument | Defaults preserve the separate workflows; combined composition selects one endpoint. |
| [run_demo.sh](../ROS1/scripts/run_demo.sh) | `check_dependencies()`, ROS supervisor invocation | New option selects the scene/profile/launch without bypassing existing detector/startup/cleanup behavior. |
| [config.sh](../ROS1/scripts/internal/config.sh) | `configure_demo_profile()` | New `course-delivery` profile and `DEMO_LAUNCH`; old profiles still select `demo.launch`. |
| [start_ros.sh](../ROS1/scripts/internal/start_ros.sh) | Launch selection, `required_nodes`, existing readiness/health loops | Optional fifth argument defaults to `demo.launch`; combined runs supervise `/depth_mapping` too. |
| [delivery.py](../ROS1/package/python/drone_sorting/mission/delivery.py) | `DeliveryMission.__init__()` | Strict opt-in boolean, confirmation timeout, incompatible hold-option rejection and physical-feedback/request state. |
| Same file | `receive_course()` | Strict boolean fields and run identity, receipt freshness, collision/reset/package-loss latching, rejection of dirty startup trials and post-release confirmation. |
| Same file | `receive_status()` | Accept acknowledgements only after the matching requested phase with fresh same-run course data; pickup acknowledgement waits for attachment. |
| Same file | `select_command()`, `_select_confirmed_delivery_command()`, `_requires_attachment()` | Clean startup wait; 0.5 s freshness; bounded attachment synchronization; attachment through lowering; expected post-release detach; preserve first failure/completion. |
| Same file | `publish_command()`, `run()` | Record actual action publication times; hold the existing lock across command selection/publication and request timestamps so callbacks cannot split a DROP/reset boundary. |
| [delivery_guidance.py](../ROS1/package/python/drone_sorting/mission/delivery_guidance.py) | `DeliveryGuidance.__init__()`, `update_command()`, `_pick_up()`, `_drop_off()` | Pass validated confirmation to dropoff; require package for confirmed-profile lift/lowering; ordinary and experimental stage ownership preserved. |
| [dropoff_guidance.py](../ROS1/package/python/drone_sorting/mission/dropoff_guidance.py) | `DropoffGuidance.__init__()`, `update_command()` | Existing LOWER/WAIT_FOR_DROP/SETTLE sequence; minimum settling plus opt-in confirmation; bounded timeout from accepted DROP_DONE. |
| [monitor.py](../ROS1/package/nodes/monitor.py) | `DemoMonitor._check_result()` | Completion wording attributes placement criteria to the selected mission; acknowledgements alone cannot claim success. |
| [TwoWarehouseCourseVerification.cs](../Unity/Assets/Editor/TwoWarehouseCourseVerification.cs) | `Check()` | Two added calls to existing `DepthEnvelopeAudit.Report()`: unloaded and after real gripper attachment. No runtime evaluator change. |

## Feedback boundaries to inspect closely

- A fresh mission waits for valid clean physical feedback. A dirty initial run
  stays rejected until physical reset changes its run identity, even if its flags
  later become clean. An active mission never automatically resumes after reset.
- PICKUP_DONE and attachment may arrive in either order. Both must arrive within
  the pickup acknowledgement budget before lift. Premature acknowledgements are
  ignored; loaded movement requests require attachment.
- Lowering still requires attachment. After the mission publishes DROP, detachment
  is expected. Feedback and DROP_DONE may arrive in either order.
- COMPLETE requires DROP_DONE, minimum settling and fresh same-run detached/
  delivered feedback received after release. Timer-only settling remains the
  default for the original demo. Missing placement fails with
  `delivery_confirmation_timeout` (10 s by default from DROP_DONE).
- Course JSON has no acquisition timestamp, and action acknowledgements are bare
  Strings without a run ID. Validation uses receipt freshness, run/phase prerequisites
  and current physical state; it cannot prove the source timestamp of a delayed
  bare acknowledgement. These package/course feedback formats were unchanged;
  the new depth-view request/capture contract is listed above.

## Tests to review

| Test file | Relevant coverage |
| --- | --- |
| [test_course_delivery_launch.py](../ROS1/tests/test_course_delivery_launch.py) | Resolves real launch XML; node uniqueness, endpoint defaults, profile settings/speeds and old graphs. |
| [test_launcher.py](../ROS1/tests/test_launcher.py), [test_config.py](../ROS1/tests/test_config.py) | New option/profile mapping; selected launch propagation; mapper readiness/health supervision and preserved supervisor lifecycle. |
| [test_delivery_mission.py](../ROS1/tests/test_delivery_mission.py) | Confirmation parameter types, clean startup/reset, callback orders, attachment wait/loss, stale/malformed feedback, terminal latching, lowering and complete delivery sequence. |
| [test_dropoff_guidance.py](../ROS1/tests/test_dropoff_guidance.py) | Required confirmation, settling and timeout boundaries, invalid timeouts and legacy timer completion. |
| [test_live_local_planner.py](../ROS1/tests/test_live_local_planner.py) | Loaded envelope switches; newly required unknown/occupied clearance blocks, observed free clearance permits planning, detach restores unloaded clearance. |
| [test_monitor.py](../ROS1/tests/test_monitor.py) | Acknowledgements without mission COMPLETE cannot claim success. |
| [test_endpoint.py](../ROS1/tests/test_endpoint.py) | Duplicate registration stability, changed settings and rejected-registration retries. |
| [test_local_depth_map.py](../ROS1/tests/test_local_depth_map.py), [test_live_depth_mapping.py](../ROS1/tests/test_live_depth_mapping.py) | Self-return/shadow/occupied boundaries, calibrated mounts, attachment-only bounds, request-time acquisition barriers and unchanged-data/stale planning. |
| [test_pickup_guidance.py](../ROS1/tests/test_pickup_guidance.py) | Independent grasp tolerance; fresh image requirement still blocks pickup after image loss. |

Existing controller, trajectory, movement-request, depth-navigation and clearance
tests remain the regression coverage for STOP/readiness, run/attachment-matched
approvals, expiry, command lead and occupied/unknown blocking. The executor's
partial-frame handling changed as listed above.

## Verification

- Latest full Noetic suite: **376 tests passed**, no skips (20.195 s); required
  type checking reported zero diagnostics. All **10** Python files changed by the
  performance task parsed in Noetic's Python 3.8. Commands are in
  [README verification](../README.md#verification).
- Source-linked Catkin workspace rebuilt successfully with the existing helper.
  `/usr/bin/python3` inside Noetic reported NumPy 1.17.4.
- Launch resolution and shell syntax checks passed during implementation.
- Unity compiled; focused checks passed for subnormal/partial frame budgets,
  shifted calibrated rays, origins inside solids and package occlusion. The
  **38-assertion physical fixture** passed with real pickup at 0.15 m grasp tolerance.
  That fixed-route fixture is separate from autonomous acceptance below.
- The earlier license error 198 was resolved; diagnosis and recovery are maintained
  in [setup troubleshooting](setup-and-troubleshooting.md#unity-editor), and raw
  unloaded/loaded measurements in
  [depth geometry](depth-motion.md#geometry-gate--required-before-allowing-movement).

## Physical testing on 2026-12-04

Earlier integration testing fixed startup feedback, duplicate endpoint registrations,
partial-frame execution, loaded self returns, view/grid gaps and close-range grasp
image loss. Trials 17/18 then completed real deliveries in 21–24 minutes; these
are the pre-performance-fix baseline. Their observer traces and development logs
remain under ignored `ROS1/build/course-delivery-verification/`.

The subsequent performance changes passed two fresh full autonomous deliveries
in 243.776 s and 259.409 s with real attachment, contained/settled placement in B
and no reported contact. [FINDINGS.md](FINDINGS.md#implementation-verification)
records the measured baseline, failed performance attempts, final results and limits.

## Documentation cleanup

`HANDOFF.md` is the starting point for a new chat; `PLAN.md` retains completed
steps and acceptance criteria. Repeated refactor histories and development narration
were removed from README and this guide. The obsolete Unity branch handoff and
ROS control-fix report were retired; their retained fixture evidence is linked
from the [Unity course guide](../Unity/TWO_WAREHOUSE.md#repeatable-verification).

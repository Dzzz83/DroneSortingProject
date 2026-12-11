# Human review guide

Updated 2026-12-07. Review the tasks separately:

- [Fixed sensing, timing and yaw evaluation](#fixed-sensing-timing-and-yaw-evaluation):
  production failure gates and the separate moving front-sensor study; production
  ROS turning remains unimplemented.
- [Heuristic delivery and recovery](#heuristic-delivery-and-recovery): selectable
  full delivery, physical-progress recovery and the observed successful run.

- [README refactor](#readme-refactor): the illustrated entry page and relocated
  operations, architecture and verification references.
- [Course map presentation](#course-map-presentation--latest-changes): the
  redesigned browser interface and its focused verification.
- [Live course dashboard](#live-course-dashboard--separate-task-2026-12-05): the
  observer, telemetry, export and launch implementation, including its final fixes.
- [Combined delivery and performance](#combined-delivery-and-performance--previous-task):
  the earlier mission/integration/performance work and its historical acceptance.

The tables identify source files, functions and concrete behavior to inspect.
README provides the quick start; operations, architecture and verification own
details. Completed plans and FINDINGS retain historical evidence.

The committed dashboard/presentation is `6ff3313`; speed tuning and README refactor
are `8feaa3d`. Documentation consolidation is a separate follow-up. The older
runtime review used `ddc59ee` as its base; its delivery/performance section is
historical context. Local skills, ignored evidence and unrelated generated HDRP
settings edits are excluded.

## Fixed sensing, timing and yaw evaluation

The initial front-camera coverage work is offline only:
`Unity/Assets/Editor/FrontSensorCoverageVerification.cs`,
`ROS1/tools/analyze_front_sensor_coverage.py` and
`ROS1/tests/test_front_sensor_coverage.py`. Inspect the static component versus
enclosing sweep, explicit assumed-start priors, occupied-evidence precedence and
the distinction between fixture headings and safe executed yaw. [Historical front-sensor study](plans/front-sensor-direct-executor-study.md)
and the front-sensor verification section record the partial result and open gates.

The later moving study uses `Unity/Assets/Editor/FrontNavigationTrial.cs`,
`ROS1/tools/{run_front_navigation_trial,analyze_front_trial_results}.py`,
`ROS1/tools/run_front_trial_matrix.sh` and
`ROS1/tests/{test_front_navigation_trial,test_front_trial_results}.py`.
Review independent sensor origins/timestamps, finite-depth versus explicit clear
returns, surveyed-start scope, static observed/certified evidence with occupied
precedence, continuous swept approvals, head/body turns, expiring partial actions
and absolute interpolation from a fixed anchor. Lateral bypass permission must
not become permission to traverse unknown space. The result analyzer checks
contact vetoes, actual endpoint error and attachment, not just controller flags.
These are isolated custom fixtures, not the normal ROS mission or hardware tests.
The recorded study has nine destination passes in thirteen trials, including a
single fixed front head using body yaw without head tilt. All thirteen were free
of reported contact/collision veto, and loaded observations retained attachment.
The warehouse follow-up timed out after 540 s, 4.34 m short; it is not an arrival
pass. Review the [full results and limits](verification.md#front-only-closed-loop-placement-experiments),
including the 28 focused tests and report checks for configured load, starting
survey and failure precedence. The older 131-test result below belongs to the
production fixed-LiDAR work.

This work is local and uncommitted on top of `f052437`. Read the current Git
status before selecting changes. [LIMITATIONS.md](LIMITATIONS.md) explains the
failed coverage gate; [verification](verification.md#fixed-sensor-timing-and-yaw-gate--2026-12-06)
records the 131-test result, Unity fixtures, timing outlier and evidence locations.

| Responsibility | Files and behavior to inspect |
| --- | --- |
| Fixed range acquisition | `Unity/Assets/Scripts/Sensors/FixedLidar.cs`: one opt-in rigid mount, cached calibrated beam grid, honest hit/clear/self/invalid returns and actual sector timestamps; housing joins physical sweeps. |
| Independent camera consumers | `Unity/Assets/Scripts/ROS/DroneCameraPublisher.cs`, `ROS/DroneCameraMessages.cs`, `Sensors/RgbDepthCapture.cs`: original 2 Hz package RGB-D, separate 5 Hz navigation depth, exact pixel selection/calibration and no extra navigation RGB readback. |
| Mapping and freshness | `mapping/fixed_sensors.py`, `mapping/live_mapping.py`, `mapping/depth_map.py`: coherent bounded bundles, separate source ages, self endpoint filtering, reset handling, finished-ray compaction and occupied/unknown blocking. Topic definitions agree across Python and C#. |
| Coverage evaluation | `Unity/Assets/Editor/FixedSensorCoverageVerification.cs`, `ROS1/tools/analyze_fixed_sensor_coverage.py`: fixed-mount captures and diagnostic scene-ray labels, normal ageing versus optimistic unaged union. Fixture teleports and scene geometry never authorize production turns or free space. |
| Timing and drop diagnosis | `ROS1/package/launch/fixed_sensor_benchmark.launch`, `ROS1/tools/observe_fixed_sensors.py`, `connector_diagnostics.py`: passive workload, source/worker/planner timing, optional ignored connector patch and guarded restoration of its pinned dependency. |
| Focused regression protection | `ROS1/tests/test_fixed_sensors.py`, `test_connector_diagnostics.py` and existing mapping/controller tests: measured-pixel equivalence, missing bundles, shadows, independent expiry/reset, DDA equivalence and safe diagnostic cleanup. |

Mapping module paths use `ROS1/package/python/drone_sorting/`; shortened Unity,
tool and test paths use `Unity/Assets/Scripts/`, `ROS1/tools/` and `ROS1/tests/`.
There is no new yaw movement packet/controller. Translation-only execution and existing safety limits
remain in force; a successful capture fixture is not successful autonomous flight.

## Heuristic delivery and recovery

| Responsibility | Files and behavior to inspect |
| --- | --- |
| Select and start one graph | `ROS1/scripts/run_demo.sh`, `internal/start_ros.sh`, `package/launch/{course_delivery,demo}.launch`: validate depth/heuristic selection, retain depth default, one endpoint/controller and mapper readiness only for depth. |
| Detect stalled travel | `control/motion_controller.py` → `PositionNavigation.observe_progress()` → `HeuristicAvoidance.observe_progress()`: fresh physical pose and monotonic time, 0.5 m credited progress, 30 s eligible timeout and bidirectional preference switches. Command lead is still enforced. |
| Preserve clearance and state | `HeuristicAvoidance.clear_bypass()` versus `reset()`: retain recovery history through ordinary bypass transitions; clear it for a new leg. Newly preferred blocked side plus blocked front holds. Invalid/inactive intervals pause timing; valid clearance holds count. |
| Identify measured runs | `mission/delivery.py`, `interfaces/run_observation.py`, `dashboard/metrics.py`, `web/dashboard/app.js`: optional avoidance metadata, validated snapshots, visible mode and depth-diagnostic suppression for heuristic runs. |
| Regression coverage | `test_heuristic_avoidance.py`, `test_position_navigation.py`, `test_control_loop.py`, `test_course_delivery_launch.py`, `test_launcher.py`, `test_dashboard_metrics.py`, `test_dashboard_render.mjs`: thresholds, oscillation, stale feedback, resets, blocked sides, graph compatibility and display behavior. |

Control/module paths are under `ROS1/package/python/drone_sorting/`; test paths
are under `ROS1/tests/`. Latest focused checks and the successful 105.20 s physical
trial are in [verification](verification.md#heuristic-recovery-physical-trial--2026-12-06).
Sampled distance is partial. This is one successful recovery, not a matched
comparison or a general clearance/reliability guarantee. Unity scene and unrelated
render settings are excluded from this change.

## README refactor

The root README is about 900 words outside code blocks, with six main sections:
overview, structure/components, setup/commands, configuration/controls, status
and further documentation. Review the tree, component responsibilities, primary
`--course-delivery --dashboard` command and workflow-specific configuration links.

Detailed material moved to [operations](operations.md), [architecture](architecture.md)
and [verification](verification.md). The file/test index remains in
[project_context.md](project_context.md). Check repaired inbound anchors and
confirm unique commands, contracts and historical results remain accessible.

Images in `docs/images/` are genuine Unity and live port-10002 browser captures;
[provenance](verification.md#readme-illustrations) qualifies their contexts.
The author reports a successful manual 2.0 m/s demo. This task's capture attempts
are separate observations, not a speed regression diagnosis or timed acceptance.
No production ROS/Unity/dashboard source was changed. A disposable Editor helper
for Game-view framing was removed with its `.meta` file.

## Course map presentation — latest changes

The existing live dashboard now uses a map-first course-atlas presentation:
forest/mineral colors, a blue observed trail, an orange drone/pickup diamond and
a green dropoff square. Warehouse A, the loading yard and Warehouse B have readable
callouts separated from geometry. Telemetry is secondary on desktop and below the
map on narrow screens. The redesign changes browser presentation and view handling;
the observer, ROS/Unity movement and scene layout are unchanged by this later step.

| File | Functions / content | Review focus |
| --- | --- | --- |
| [map.js](../ROS1/package/web/dashboard/map.js) | `drawCourse()`, `applyView()`, `placeDrone()`, `placeDestination()`, `update()` | Geometry/trail stay in metres with screen Y inverted; symbols/text retain screen size. Check actual text-width clamping after local fonts load, narrow warehouse callouts, segmented trail underlays and hidden geometry/labels on layout mismatch. |
| Same file | `bindControls()`, `fit()`, `zoom()`, `setFollow()` | Fit route remains the default; whole course is optional. Pan, wheel/keyboard zoom and follow change only the view; panning or fitting cancels follow. Equal map scale is preserved. |
| [index.html](../ROS1/package/web/dashboard/index.html), [styles.css](../ROS1/package/web/dashboard/styles.css) | Semantic headings, map controls, markers/legend, responsive layout, local font faces | Check contrast and legibility at presentation sizes; distinct labelled checkpoint shapes; scrollable 720p telemetry; coordinate key below the mobile canvas so Start stays visible; keyboard focus and reduced-motion behavior. |
| [app.js](../ROS1/package/web/dashboard/app.js) | Full-screen handler and versioned map import; existing rendering | Await/catch denied or missing full-screen APIs and show a footer recovery message. Preserve measured units, missing values, clocks and partial-observation warnings. |
| [fonts/](../ROS1/package/web/dashboard/fonts/) | Source Sans 3 variable Latin/Latin Extended WOFF2, `OFL.txt` | Fonts are served locally, including through Catkin's recursive web install; no runtime font-service dependency. |
| [test_dashboard_server.py](../ROS1/tests/test_dashboard_server.py) | HTTP page-identity assertion | Verify the actual page title instead of the retired all-caps header; retain the existing origin, two-client, snapshot/delta and reconnect assertions. |
| [PRODUCT.md](PRODUCT.md), [DESIGN.md](DESIGN.md) | Dashboard context and implemented tokens/components | These describe the web dashboard, not Unity's visual system. Local Impeccable metadata, review/mocks and skill files are not shipping assets. |

Browser verification used the saved physical delivery preview at port 10003,
not a new simulation. The supported live dashboard remains port 10002 with
`--course-delivery --dashboard` or navigation's `dashboard:=true`.
Checks covered 1920×1080, 1280×720, 390px and the in-app browser width; fit/whole,
zoom, follow, keyboard pan/reset, drag and wheel controls; and disposable
empty/stale/layout-mismatch/long-status fixtures. Mobile fit and whole views were
checked after annotation fixes, and Source Sans 3 loaded locally. The finish
review scored all three fixes resolved. JavaScript syntax and DOM bindings passed.
Full-screen denial was handled visibly. That UI-only task did not verify successful
full-screen entry, a new live mission or controlled rendering/mission overhead;
later manual/capture observations are recorded separately in verification.

The pre-push documentation check reproduced the obsolete HTTP header assertion
and updated it to the page title. The new check results and Noetic environment
limit are recorded in [verification](verification.md#checks); they do
not replace the historical Noetic/physical evidence below.

## Combined delivery and performance — previous task

Updated 2026-12-05; runtime acceptance recorded 2026-12-04. This section covers the combined delivery implementation,
physical debugging and current performance fixes after commit `96adbaf`. The two
21–24 minute deliveries below are the pre-performance-fix baseline. Current
scan/map changes passed bounded loaded sensing and two fresh full deliveries in
243.776 s and 259.409 s, meeting all physical and timing criteria. See [FINDINGS.md](FINDINGS.md#implementation-verification)
for results/failed attempts and the [completed performance plan](plans/completed-delivery-performance.md)
for acceptance criteria.

### Performance fix files and functions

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

### Behavior to review

`bash ROS1/scripts/run_demo.sh --course-delivery` selects the separate combined
profile: depth approach → camera pickup → confirmed attachment/lift → depth carry
→ lowering/release → confirmed settled placement → COMPLETE/hold. The default
command, `--course` pickup hold and navigation-only command remain available.

The new profile uses ordinary delivery sequencing with `stop_after_pickup: false`
and `navigate_after_pickup: false`. Depth avoidance is selected in the controller.
One mission publishes coherent movement requests; one controller publishes movement.
The standalone navigation mission is absent. Six-direction mapping/planning and
package perception share one endpoint, with the package camera kept enabled.

Access/carry speeds are now 2 m/s, with a 2 m/s controller ceiling and
50 Hz execution. Recorded physical acceptance used 0.5 m/s; the author reports a
successful manual demo at 2 m/s. ROS X/Y are horizontal, Z is up; heights refer to the
drone root.
The existing command-lead, freshness, expiry, STOP and unknown-space limits remain.

### Files and functions, in reading order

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

### Feedback boundaries to inspect closely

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
- At this task's acceptance, course JSON had no acquisition timestamp and action
  acknowledgements were bare Strings without a run ID. Mission validation uses
  receipt freshness, run/phase prerequisites and current physical state; it cannot
  prove the source timestamp of a delayed bare acknowledgement. The later
  dashboard task adds course acquisition/session metadata for observation without
  changing those mission safety decisions or the bare action acknowledgements.

### Tests to review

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

### Verification

- Performance-task full Noetic suite (2026-12-04): **376 tests passed**, no skips (20.195 s); required
  type checking reported zero diagnostics. All **10** Python files changed by the
  performance task parsed in Noetic's Python 3.8. Commands are in
  [verification](verification.md#checks).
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

### Physical testing on 2026-12-04

Earlier integration testing fixed startup feedback, duplicate endpoint registrations,
partial-frame execution, loaded self returns, view/grid gaps and close-range grasp
image loss. Trials 17/18 then completed real deliveries in 21–24 minutes; these
are the pre-performance-fix baseline. Their observer traces and development logs
remain under ignored `ROS1/build/course-delivery-verification/`.

The subsequent performance changes passed two fresh full autonomous deliveries
in 243.776 s and 259.409 s with real attachment, contained/settled placement in B
and no reported contact. [FINDINGS.md](FINDINGS.md#implementation-verification)
records the measured baseline, failed performance attempts, final results and limits.

## Live course dashboard — separate task (2026-12-05)

This task adds an optional local browser course map, physical drone marker/trail
and flight metrics. It observes the existing workflows; it does not publish
commands, feed scene ground truth into planning or change flight safety limits.
The existing saved course layout was not changed.

Start with the metric/identity rules, then follow their producers, transport and
browser consumers. Review launch/install wiring last. Details and supported
commands are in [operations](operations.md#live-course-dashboard); acceptance/provenance
is in [the dashboard acceptance record](verification.md#acceptance-criteria-and-results).

### Metrics and observational run state

| File | Functions / symbols | What to inspect |
| --- | --- | --- |
| [metrics.py](../ROS1/package/python/drone_sorting/dashboard/metrics.py) | `FlightMetrics.accept()`, `_reset()`, `snapshot()` | Session/reset/sample ordering; reject retired sessions; sampled 3D distance and wall-time speed; horizontal direction versus vertical movement; hysteresis; source freshness; gap/jump segmentation; bounded display history independent of accumulated distance. Snapshots should only read accepted state. |
| Same file | `accept_workflow()`, `accept_course()`, `_record_delivery_confirmation()` | Validate before replacing state; normalize known run fields; correlate identity; freeze terminal duration; mark late collection partial. Record fresh same-run physical delivery confirmation on feedback, even without a viewer. Invalid metadata must leave the last accepted workflow intact. |
| Same file | `accept_diagnostic()` | Fresh reset-matched planner information is display-only; it must not select movement or imply that every stationary period is obstacle avoidance. |
| [telemetry.py](../ROS1/package/python/drone_sorting/dashboard/telemetry.py) | `Telemetry.decode()`, `identity`, `decode_object()`, `number()`, `integer()`, `text()`, `vector()`, `load_course()` | Bounded payloads; finite values and valid quaternion; explicit warehouse frame/units; integer identities; supported versions; validated map bounds, shapes and height ranges. |
| [run_observation.py](../ROS1/package/python/drone_sorting/interfaces/run_observation.py) | `RunObservation.__init__()`, `bind()`, `snapshot()` | Producer-owned monotonic clocks; accepted start, navigation stage and terminal milestones; frozen times; retain the originating mission run after a physical reset. These values must not affect movement decisions. |
| [delivery.py](../ROS1/package/python/drone_sorting/mission/delivery.py) | `DeliveryMission.__init__()`, `receive_course()`, `publish_command()` | Construct/bind observational state and add the structured `run` field to existing status. Preserve the existing clean-start, attachment, reset, failure and delivery-confirmation behavior. |
| [navigation/demo.py](../ROS1/package/python/drone_sorting/navigation/demo.py) | `NavigationDemo.__init__()`, `receive_course()`, `update()` | Bind/rebind the observational run on reset and add stamped run status without changing `NavigationGuidance`, target/movement requests or reset authority. |

### Unity physical observations and course export

| File | Functions / symbols | What to inspect |
| --- | --- | --- |
| [DroneTelemetryPublisher.cs](../Unity/Assets/Scripts/ROS/DroneTelemetryPublisher.cs) | `Awake()`, `Start()`, `Capture()`, `LateUpdate()`, `Sample`, `UtcSeconds()` | Independent physical transform samples; unscaled nominal 20 Hz cadence without catch-up duplicates; UTC versus source monotonic/simulation clocks; normalized body pose; shared session/reset identity; validated layout revision. No camera capture, scene traversal per frame or movement command. |
| [WarehouseSetup.cs](../Unity/Assets/Scripts/Warehouse/WarehouseSetup.cs) | `ConfigureDrone()` | Add telemetry only when the drone has `WarehouseCourse`; preserve existing sensor, controller and Rigidbody wiring. |
| [WarehouseCourse.cs](../Unity/Assets/Scripts/Warehouse/WarehouseCourse.cs) | `Awake()`, `Publish()`, `UnitySessionId`; existing `ResetTrial()` as context | Generate one identity per Play session and add source time/session metadata to observations. The existing reset count remains the physical trial boundary; package/contact/reset mechanics are unchanged. |
| [DroneCameraMessages.cs](../Unity/Assets/Scripts/ROS/DroneCameraMessages.cs) | `ToRosWorld()`, `ToRosBodyRotation()`, `BuildCore()` | Reuse the exact established reflected basis conversion for telemetry and camera body poses. ROS coordinates remain `(Unity X, Unity Z, Unity Y)`; avoid quaternion-component swapping. |
| [CourseMapExporter.cs](../Unity/Assets/Editor/CourseMapExporter.cs) | `Export()`, `Build()`, `ValidateLiveLayout()`, `Hull()`, `HierarchyPath()` | Read the saved scene without rebuilding/saving it; explicit root/collider selection; floor/trigger exclusions; box projection versus labelled conservative mesh bounds; vertical-footprint merging; overhead lintels/open doorways; deterministic revision and once-per-Play validation. Display geometry never reaches planning. |
| [two_warehouse.json](../ROS1/package/config/course_maps/two_warehouse.json), [CourseMap.json](../Unity/Assets/Resources/CourseMap.json) | Generated `shapes`, `landmarks`, `regions`, bounds and revision | Both files must be identical exporter outputs. Keep Unity `.meta` files with the new scripts/resource. Regenerate after intended scene edits rather than hand-editing coordinates or revision hashes. |
| [ROS topic constants](../ROS1/package/python/drone_sorting/interfaces/ros_topics.py), [Unity topic constants](../Unity/Assets/Scripts/ROS/DroneRosTopics.cs) | `TELEMETRY`, `Telemetry` | Both sides name `/drone/telemetry` and use `std_msgs/String`; existing movement/sensor topic contracts remain intact. |

### Observer service and browser presentation

| File | Functions / symbols | What to inspect |
| --- | --- | --- |
| [observer.py](../ROS1/package/python/drone_sorting/dashboard/observer.py) | `DashboardObserver.__init__()`, subscription callback, `close()` | Only telemetry, workflow, course and planner subscriptions; bounded queues and malformed-input handling. No images/clouds, command publishers or ROS service calls. |
| [server.py](../ROS1/package/python/drone_sorting/dashboard/server.py) | `DashboardServer.application()`, `websocket()`, `can_append()`, `shutdown()` | Same-origin read-only endpoints; reserve the two-client limit before awaiting handshakes; bounded snapshot/delta recovery with revisions; slow-client timeout; clean socket shutdown. Network clients must not block ROS callbacks. |
| Same file | `index()`, `course()`, `snapshot()`, `package_root()`, `preflight()`, `main()` | Fixed asset/map serving, standalone preview/preflight behavior and loopback binding. The standalone module serves an empty observer; it is not a supported recorded-run replay tool. |
| [nodes/dashboard.py](../ROS1/package/nodes/dashboard.py) | `serve()` and executable entry point | Compose the observer/server in the selected ROS environment; validate port/speed bounds; clean up subscribers and HTTP resources; report failures without owning flight lifecycle. |
| [connection.js](../ROS1/package/web/dashboard/connection.js) | `connect()`, its socket/reconnect handlers | Require an initial snapshot, validate revision/service/trial continuity, append trail deltas at matching offsets, reconnect/resynchronize on gaps, and keep browser connection state distinct from fresh physical telemetry. |
| [map.js](../ROS1/package/web/dashboard/map.js) | `CourseMap`, `drawCourse()`, `bindControls()`, `applyView()`, `update()` | See the presentation review above for the redesigned renderer and controls; layout identity, actual travel direction and segmented trails remain observational. |
| [app.js](../ROS1/package/web/dashboard/app.js) | `start()`, `render()`, `duration()`, stale-feed interval | Clear metric units and clock boundaries; measured speed versus requested speed; partial coverage and missing motion direction; retained physical completion; stale values unavailable rather than zero. The bounded DOM/SVG timing measurement excludes GPU paint. |
| [index.html](../ROS1/package/web/dashboard/index.html), [styles.css](../ROS1/package/web/dashboard/styles.css), [package.json](../ROS1/package/web/dashboard/package.json) | Semantic controls/panels, responsive rules and module declaration | Legible whole-course/trail view, contrast/legend, keyboard access, responsive stacking and 720p panel scrolling. No build or frontend dependency pipeline is introduced. |

### Launch and package wiring

| File | Functions / configuration | What to inspect |
| --- | --- | --- |
| [run_demo.sh](../ROS1/scripts/run_demo.sh) | `check_dependencies()`, dashboard argument propagation and READY URL | Accept `--dashboard` only with the combined profile; preflight before starting flight; preserve existing workflow arguments and scoped cleanup. |
| [run_navigation.sh](../ROS1/scripts/run_navigation.sh) | Top-level `dashboard:=true` preflight and launch argument forwarding | Preserve navigation defaults and one movement graph; optional display only. |
| [internal/config.sh](../ROS1/scripts/internal/config.sh), [internal/start_ros.sh](../ROS1/scripts/internal/start_ros.sh) | `check_dashboard_dependencies()`, `DASHBOARD`, `launch_arguments` | Check the map/dependency/port in Noetic and forward the flag. Do not make the observer a required node whose later failure terminates the mission. |
| [course_delivery.launch](../ROS1/package/launch/course_delivery.launch), [navigation_demo.launch](../ROS1/package/launch/navigation_demo.launch), [dashboard.launch](../ROS1/package/launch/dashboard.launch), [dashboard.yaml](../ROS1/package/config/dashboard.yaml) | `dashboard` default false; observer-only launch; port and measurement speed bound | No duplicate endpoint/controller or changes to flight safety parameters. The measurement plausibility bound is not a movement speed command. |
| [CMakeLists.txt](../ROS1/package/CMakeLists.txt), [setup.py](../ROS1/package/setup.py), [package.xml](../ROS1/package/package.xml) | `catkin_install_python()`, asset/config installation, Python package list, dependencies | Install the node/package/web assets/map for Catkin; use Noetic's `python3-aiohttp`/`python3-rospkg`, not the detector environment. |

### Tests, recorded checks and review limits

| File / fixture | Functions or coverage to inspect |
| --- | --- |
| [test_dashboard_metrics.py](../ROS1/tests/test_dashboard_metrics.py) | Known 3D path/speed/direction; vertical-only and stopped motion; stale/delayed samples; gaps/jumps/resets/new Play; run clocks; late collection; bounded trail and identical map resources. Prioritize `test_delivery_confirmation_is_recorded_without_a_viewer()`, `test_invalid_workflow_start_does_not_replace_valid_state()` and `test_motion_is_unknown_until_measured_again_after_a_gap()` from the final review. |
| [test_dashboard_server.py](../ROS1/tests/test_dashboard_server.py) | `test_http_websocket_recovery_origin_and_client_limit()` / `exercise_transport()`: real HTTP/WebSocket serving, initial snapshot/delta, origin checks, two-client limit and reconnect retention. This is not a slow-client saturation or crash-during-flight test. |
| [test_course_delivery_launch.py](../ROS1/tests/test_course_delivery_launch.py) | `test_dashboard_is_optional_nonfatal_and_does_not_change_movement_parameters()`, `test_standalone_dashboard_launch_has_no_flight_nodes()`; baseline launch checks remain. |
| [test_control_loop.py](../ROS1/tests/test_control_loop.py) | Existing public-state sequence/access tests gained concrete stage values in their guidance mocks for the new observational metadata; assertions and movement behavior were preserved. |
| [CourseDashboardVerification.cs](../Unity/Assets/Editor/CourseDashboardVerification.cs) | `Begin()` / `Tick()` validate real transform conversion, displacement, camera independence, layout and reset. `BeginNavigation()` / `TickNavigation()` separately observe two nearby ROS arrivals with a physical reset and frozen duration. |
| [CourseDeliveryVerification.cs](../Unity/Assets/Editor/CourseDeliveryVerification.cs) | Existing `Begin()` / `Tick()` observer reused unchanged for one full autonomous combined delivery; inspect attachment, containment, settled velocity and contacts, not COMPLETE alone. |

Recorded results on 2026-12-05: the complete Noetic suite passed **394 tests with
no skips before the final observer review**. After its three reproduced/fixed
cases, all **19 affected dashboard tests** passed; Pyright again reported zero
diagnostics and both review-modified Python files parsed. The expanded full suite
was not rerun after those final observer-only fixes. Earlier checks parsed all
14 affected Python files and passed shell/JavaScript syntax and Unity fixtures.

The dashboard-observed full physical delivery passed in **243.090 s**; the
accepted-mission timer was **239.742 s** and navigation **204.547 s**, with different
start boundaries. Real attachment and contained/settled detached delivery were
observed, with zero final package velocity and no reported contact. Sampled
distance **90.72 m** was explicitly partial after a startup telemetry gap. Two
nearby navigation arrivals/reset also passed. Later observer/display fixes were
checked separately; [the dashboard acceptance record](verification.md#acceptance-criteria-and-results) gives provenance.

Evidence is local and ignored under `ROS1/build/dashboard-verification/`, indexed
by `EVIDENCE.md`; it is not included in a Git clone. Performance/fault-injection
limits remain explicit: no controlled dashboard-on/off GPU/frame/scan comparison,
continuous source-to-paint p95, full-route paint benchmark, wall-clock 15-minute
browser soak, slow-client saturation, active-flight service crash or combined
mid-mission physical-reset injection was performed. Standalone player, dynamic
obstacles and general reliability remain unverified. These are not assigned next
tasks; the user will choose the next work in a new chat.

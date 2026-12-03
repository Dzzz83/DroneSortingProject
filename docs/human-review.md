# Combined course delivery: human review

Updated 2026-12-03. The ROS implementation is ready for review. Configuration of
loaded geometry and full ROS/Unity acceptance remain pending. Unity compilation
and the physical course fixture now pass after license recovery. Existing uncommitted
refactoring was preserved; the repository-wide Git diff includes earlier work.
No commit, branch switch, scene change or obstacle-layout change was made.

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
this implementation task, rather than the entire preceding uncommitted refactor.

| File | Functions or configuration to inspect | Review focus |
| --- | --- | --- |
| [course_delivery.launch](../ROS1/package/launch/course_delivery.launch) | Launch composition | One mapping endpoint; included demo disables its endpoint; no navigation mission. |
| [course_delivery.yaml](../ROS1/package/config/course_delivery.yaml) | `camera_pickup`, `motion_controller`, `package_perception` | Full sequence, physical confirmation, conservative speeds/timeouts, depth and precise positioning. |
| [course_delivery_depth.yaml](../ROS1/package/config/course_delivery_depth.yaml) | Mapping/planning settings | Unloaded envelope retained; carried envelope pending margin review and live clearance checks against newly measured bounds. |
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
  bare acknowledgement. No ROS/Unity wire format was changed.

## Tests to review

| Test file | Relevant coverage |
| --- | --- |
| [test_course_delivery_launch.py](../ROS1/tests/test_course_delivery_launch.py) | Resolves real launch XML; node uniqueness, endpoint defaults, profile settings/speeds and old graphs. |
| [test_launcher.py](../ROS1/tests/test_launcher.py), [test_config.py](../ROS1/tests/test_config.py) | New option/profile mapping; selected launch propagation; mapper readiness/health supervision and preserved supervisor lifecycle. |
| [test_delivery_mission.py](../ROS1/tests/test_delivery_mission.py) | Confirmation parameter types, clean startup/reset, callback orders, attachment wait/loss, stale/malformed feedback, terminal latching, lowering and complete delivery sequence. |
| [test_dropoff_guidance.py](../ROS1/tests/test_dropoff_guidance.py) | Required confirmation, settling and timeout boundaries, invalid timeouts and legacy timer completion. |
| [test_live_local_planner.py](../ROS1/tests/test_live_local_planner.py) | Loaded envelope switches; newly required unknown/occupied clearance blocks, observed free clearance permits planning, detach restores unloaded clearance. |
| [test_monitor.py](../ROS1/tests/test_monitor.py) | Acknowledgements without mission COMPLETE cannot claim success. |

Existing controller, trajectory, movement-request, depth-navigation and clearance
tests remain the regression coverage for STOP/readiness, run/attachment-matched
approvals, expiry, command lead and occupied/unknown blocking. Their runtime
implementation was not changed by this task.

## Verification

- Baseline: all 331 tests passed in the existing `ros-noetic` Distrobox; required
  type check reported zero errors/warnings.
- Affected checks: mission/dropoff, launch resolution, configuration, launcher,
  monitor and loaded-clearance fixtures were exercised during implementation.
- Source-linked Catkin workspace rebuilt successfully with the existing helper.
  `/usr/bin/python3` inside Noetic reported NumPy 1.17.4.
- Final Noetic suite: **353 tests passed** (19.913 s), with no skips reported.
- Final required type check: **zero errors, warnings or informational diagnostics**.
- ROS Python 3.8 parsed all **77** production/node/test Python files. `bash -n`
  passed for all three changed shell scripts. Real launch resolution passed in
  the suite. `git diff --check` passed; **99 local links/anchors across eight
  changed documents** resolved successfully.
- Same-agent self-review covered naming, ownership, callback/action publication,
  reset/run snapshots, first-failure preservation, startup rejection, loaded
  requirements and compatibility. Fixes were inspected before the final suite.
- Unity attempt: source project, Editor 6000.6.0f1,
  `-batchmode -executeMethod TwoWarehouseCourseVerification.Begin`, explicit log
  at `ROS1/build/course-delivery-verification/unity-envelope.log` (ignored output).
  Exit 198: no valid Editor license, before compilation or Play. The log reports
  no matching entitlements and missing `com.unity.editor.headless` entitlement.
  Follow-up diagnosis read the licensing-client log: the readable Personal license
  was rejected with `LicenseGroupOfflineValidityPeriodIsExpired`; its update
  deadline was November 28, 2026. The file contains the headless entitlement.
  Hub 3.21.0 reported no saved login tokens and subsequently failed to persist
  login metadata with `Provided value cannot be bound to SQLite parameter 4`.
  The current official portable Hub 4.0.2 renewed the local license through
  January 2, 2027; the installed system Hub was preserved. See
  [setup troubleshooting](setup-and-troubleshooting.md#unity-editor).
  This does not diagnose earlier player crashes or feedback loss.
- Licensed rerun: `unity-envelope-renewed.log` in the same ignored verification
  directory records Editor compilation and **38 passing physical fixture assertions**,
  exit 0. Real attachment, fixed-route carry, release/settling and RGB/depth checks
  passed. Raw unloaded/loaded bounds are recorded in
  [depth geometry](depth-motion.md#geometry-gate--required-before-allowing-movement).
  The fixture runs without ROS networking and follows its existing known route;
  it does not verify sensor-guided autonomous course delivery.

## Remaining physical work

1. Review the measured unloaded/attached bounds, mount state and justified
   margins; set `planner_carried_envelope` in the new profile.
   The loaded dimensions must contain the unloaded dimensions in every direction.
2. Inspect live loaded clearance, package occlusion, ground/door/gripper clearance
   and the proposed 1.6 m root release height. Unknown/occupied space must remain
   blocked. The current missing-envelope HOLD is deliberate.
3. Run the staged approach/pickup/carry/drop checks and two fresh full ROS/Unity
   trials. Record every failure and attempt, reset identity, acknowledgements,
   attachment/delivery state, final positions and latched contacts.

The new known-route physical fixture result is distinct from autonomous loaded
navigation. No complete ROS-controlled delivery or end-to-end success is claimed.
Steps 5 and 7 of [PLAN.md](PLAN.md) remain open.

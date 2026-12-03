# Combined course delivery implementation plan

Updated 2026-12-03. Status: ROS implementation complete; physical acceptance pending.
Read [HANDOFF.md](HANDOFF.md),
[project_context.md](project_context.md), and the applicable `AGENTS.md` instructions
before editing. Preserve the current branch and uncommitted work.

## Execution status

| Step | Outcome on 2026-12-03 |
| --- | --- |
| 1 — Baseline | Complete: 331 Noetic tests passed, zero type diagnostics; Noetic uses Distrobox, Unity 6000.6.0f1 is installed. |
| 2 — Entry point | Implemented and launch-resolved: `--course-delivery`, separate profiles and one endpoint/mission/controller/mapper/perception graph; mapper supervision tested. |
| 3 — Physical feedback | Implemented and fixture-tested: clean startup, callback ordering, loaded requirements, freshness, collision/reset and latched failure. |
| 4 — Delivery confirmation | Implemented and fixture-tested; legacy settling and experimental hold behavior preserved. |
| 5 — Loaded geometry | Raw unloaded/attached bounds measured after license recovery; margin configuration and live loaded planning still pending. Loaded planning holds until configured. |
| 6 — Checks | 353 Noetic tests passed; zero type diagnostics; syntax, shell, launch, build and link checks passed. Unity compiled; all 38 known-route physical fixture assertions passed, exit 0. See [human-review.md](human-review.md). |
| 7 — Physical acceptance | Pending: no full ROS/Unity delivery trial or end-to-end success. Requires Step 5 and two full ROS/Unity runs. |
| 8 — Review/docs | Review guide and current documentation updated; remaining physical work stays open. |

The sections below retain the intended sequence and exit criteria. Implemented
paths/commands in Step 2 now exist. Passing callback/clearance fixtures does not
satisfy Steps 5 or 7. See [human-review.md](human-review.md) for the function map,
verification results and remaining limitations.

## Goal and completion criteria

Produce one runnable ROS-controlled demo in `TwoWarehouseDelivery`:

```text
Travel from A's start to the pickup area using depth avoidance
→ observe and align with the real package
→ descend, request pickup, confirm attachment and lift
→ carry through the static obstacle course using depth avoidance
→ arrive at the designated position in B
→ lower, request release and confirm physical delivery
→ hold and report COMPLETE
```

The demo is complete only after running ROS and Unity together and observing:

- Exactly one mission movement-request publisher, one motion controller and one
  ROS-TCP endpoint. The standalone navigation mission is absent.
- Camera-guided pickup and Unity's `PICKUP_DONE`, followed by confirmed attachment
  and physical lift. No synthetic pickup acknowledgement or scripted bypass route.
- Package attachment throughout carry, loaded-envelope path approval, and no
  course-reported obstacle contact throughout the mission.
- `DROP_DONE`, detachment, and fresh same-run Unity `delivered: true`, indicating
  the package is fully inside B's volume and settled. A timer or acknowledgement
  alone must not produce combined-demo success.
- A second fresh trial with the same reset conditions also completes. Record all
  failures and attempts; two successful trials are a demo acceptance check, not
  a statistical reliability or general collision-avoidance claim.

Keep the original MainWarehouse demo, course pickup-only demo and unloaded
navigation demo available. Repeated autonomous delivery cycles, automatic recovery,
dynamic obstacles, obstacle-label model training, heuristic/AI comparisons and
recording-performance work are outside this task.

## Existing implementation and decisions

| Area | Current source and behavior | Decision for this task |
| --- | --- | --- |
| Mission sequence | `mission/delivery_guidance.py` already composes travel, pickup and dropoff. Its ordinary delivery path reaches `DROPOFF`. | Reuse that path; use `stop_after_pickup: false` and `navigate_after_pickup: false` in the new profile. |
| Experimental destination monitor | `navigate_after_pickup: true` creates `NavigationGuidance` and ends at `HOLD_AT_DROPOFF`. | Preserve this separate behavior and its tests. It is not needed to turn depth avoidance on. |
| Movement | `control/motion_controller.py` accepts `TRAVEL`, `POSITION`, `HOLD`. Depth is selected by controller configuration. | Use depth on both travel legs and precise positioning for package operations. Keep phase ownership in the mission. |
| Smooth execution | `control/trajectory_execution.py` supports depth and POSITION segments. Unity ignores point commands after trajectory mode starts. | Keep one ordered executor throughout; preserve STOP confirmation on method changes. |
| Loaded clearance | `mapping/live_mapping.py` switches envelopes using attachment feedback and holds without `planner_carried_envelope`. | Measure and configure the real loaded envelope; do not invent dimensions. |
| Delivery result | `mission/dropoff_guidance.py` currently uses `DROP_DONE` plus a settling timer. `WarehouseCourse.cs` independently publishes physical `delivered`. | Add opt-in physical delivery confirmation for the new profile, retaining the original demo's completion behavior. |
| Launch composition | `perception.launch` and `depth_mapping.launch` each include the endpoint. | Make endpoint inclusion selectable, keeping existing defaults, then compose one endpoint. |

Python module paths above are relative to `ROS1/package/python/drone_sorting/`.
Unity source paths below are relative to `Unity/Assets/` when indicated. New paths
in Step 2 are now implemented deliverables; loaded extents remain unconfigured.

Preserve these contracts throughout implementation:

- ROS owns decisions; Unity owns sensing, physical package mechanics and evaluation.
  Use package observations for pickup and depth evidence for navigation. Course
  package positions and scene obstacle coordinates must not supply routes.
- Coordinates: ROS X/Y horizontal, Z up, metres; Unity `(x, y, z)` maps to ROS
  `(x, z, y)`. Speed is m/s and mission timestamps are ROS seconds.
- `current_position`, `target_position`, and `command_position` retain their
  distinct meanings. Only matching fresh STOP feedback reanchors execution.
- Preserve the 0.25 m command lead, 0.35 s plan age, 0.5 s depth observation and
  movement-request limits, 0.2 s segment TTL cap, reset identity, ordering and
  restart handshake. Do not relax these to make the demo finish.
- Unknown/occupied space remains blocked. Keep measured loaded dimensions and
  clearance margins; do not shrink the vehicle to fit a route.
- Keep clear names and direct control flow. Reuse `update_command()` on mission
  handlers; do not restore pickup-phase tracking in the motion controller or add
  another mission/state-machine abstraction.

## Step 1 — Establish the source and runtime baseline

1. Inspect Git status, the handoff and the relevant code/tests. The tree already
   contains extensive uncommitted refactors and intentional sketch deletions.
   Do not reset, stash, overwrite or commit that work without a separate request.
2. Locate the configured Noetic environment, host detector environment, Unity
   6000.6.0f1 and current scene/player. Check for existing user-owned ROS/Unity
   processes before running a launcher; the package launcher can restart processes.
3. Run the existing Python suite and required type check in the configured
   environment before changing runtime code. Distinguish present failures from
   previously recorded results; inspect relevant failures before modifying code.
4. Prefer the Editor/source build for integration. The old standalone player has
   exited before feedback in recent attempts; another run lost Unity feedback.
   Those causes are unknown. Investigate fresh logs if the problem recurs rather
   than assuming the current source or a TextMeshPro exception is responsible.

Exit criterion: baseline outcomes and environment are recorded. If Unity cannot
run, continue with code and focused checks, but leave measurement/physical acceptance
explicitly incomplete. Do not fabricate measurements or claim a complete demo.

## Step 2 — Compose a separate full-delivery entry point

Files to inspect/change:

- `ROS1/package/launch/{demo,perception,depth_mapping}.launch`.
- New `ROS1/package/launch/course_delivery.launch`.
- New `ROS1/package/config/course_delivery.yaml` and
  `ROS1/package/config/course_delivery_depth.yaml`.
- `ROS1/scripts/run_demo.sh`, `ROS1/scripts/internal/config.sh`,
  `ROS1/scripts/internal/start_ros.sh`.
- `ROS1/tests/test_launcher.py`, `ROS1/tests/test_config.py`.

Implementation:

1. Add a boolean `start_endpoint` launch argument, default `true`, to perception
   and mapping launch files. Guard only the endpoint include. Expose/pass the
   argument through `demo.launch`, preserving current behavior when omitted.
2. Compose `course_delivery.launch` from mapping/planning and the existing demo
   mission/perception/controller graph. Let mapping start the endpoint and pass
   `start_endpoint=false` to the included demo/perception graph. Do not include
   `navigation_demo.launch` or start `navigation_demo.py`: it publishes its own
   mission requests, resets trials and disables the package camera.
3. Use a separate mission profile so `course.yaml` remains pickup-only and
   `demo.yaml` remains the original workflow. Proposed initial combined settings:

   | Parameter | Planned setting |
   | --- | --- |
   | Observation target | ROS `(34, 55, 3)` |
   | Destination / carry height | ROS `(34, 119.5, 3)` |
   | Drone-root release height | 1.6 m, pending physical placement verification |
   | `stop_after_pickup`, `navigate_after_pickup` | Both `false` |
   | `access_speed`, `carry_speed` | 0.5 m/s initially |
   | Controller speed ceiling | 1.0 m/s; all requested speeds must be at or below it |
   | `access_timeout`, `travel_timeout` | 120 s and 900 s initially, allowing sensing holds |
   | Package approach/descent/lift/lowering | Retain current slow course settings |
   | Movement request / avoidance / dynamic speed | `true` / `depth` / `true` |
   | Smooth trajectories / vertical travel / autonomous depth goals | All enabled |
   | Controller rate / command lead | 50 Hz / 0.25 m |
   | Position / target / speed feedback timeouts | 0.5 s each |

   These speed and phase-duration choices are starting configuration, not measured
   performance. Keep actual boolean values and finite numeric validation.
4. Mirror the navigation launch's six-direction sensing, vertical planning,
   observed-space local-goal selection, bounded no-hit evidence, 8 Hz mapping and
   six-second static evidence lifetime. Use the new depth profile for the measured
   carrying envelope. Keep missing loaded geometry blocked until Step 5.
5. Extend the existing host launcher with `--course-delivery`, selecting
   `TwoWarehouseDelivery`, the new mission profile and `course_delivery.launch`.
   Extend the profile mapping and ROS supervisor to pass the selected launch file
   (defaulting to `demo.launch` for current callers). Include `/depth_mapping` in
   combined-profile readiness and health checks. Preserve YOLO startup, monitoring,
   cleanup, manual Unity mode and existing launcher options.
6. Keep one host detector. Keep the package camera enabled during detection and
   pickup. Do not add camera-pausing optimization before a working combined run.

Exit criterion: resolved launch parameters select the intended profile and exactly
one endpoint, mission, mapper, perception node and controller. The existing three
workflows retain their graph/settings. A node-list readiness check is not evidence
of fresh sensors or a physical mission.

## Step 3 — Carry valid physical feedback through the mission

Main files: `mission/delivery.py`, `mission/delivery_guidance.py`, and only the
relevant movement checks in `control/motion_controller.py` if a demonstrated gap
requires them. Reuse current immutable `MovementRequest` and reset snapshots.

1. Add an opt-in mission parameter `require_delivery_confirmation`, default
   `false`, enabled only in the new combined profile. It selects the course
   feedback requirements and physical completion described here and in Step 4.
   Validate it as an actual boolean. Keep ROS messages/JSON parsing in `delivery.py`;
   pass validated values into the ROS-independent guidance.
2. Store valid course receipt time, reset sequence, collision latch, attachment
   state and delivery state together under the existing lock. Require actual
   boolean fields; missing/malformed data must not confirm attachment or delivery.
3. Wait without motion until the combined mission has initial fresh position and
   valid course feedback from a fresh physical trial: package unattached,
   `delivered: false`, and no latched contact. If a previous completed/loaded trial
   is present, require a physical reset and fresh mission rather than treating it
   as a new delivery. Do not send automatic reset requests after pickup.
   Once active, missing/stale required feedback, collision,
   or a changed course run must stop and fail the active mission with a concrete
   reason. Keep the existing 0.5 s course/position freshness boundary. Preserve the
   first failure reason and terminal results; reset requires a fresh mission run,
   not automatic resumption of an old pickup.
4. Handle `PICKUP_DONE` and `package_attached: true` arriving in either order.
   Require both before allowing loaded lift/carry; while synchronizing, hold with
   a bounded wait using the pickup acknowledgement time budget. An old or wrongly
   timed acknowledgement must not start loaded movement.
5. Require continued attachment through lift, carry and lowering until release
   has been requested. Set movement package requirements accordingly and validate
   the complete mission, not only the optional experimental navigator. A valid
   detach during `WAIT_FOR_DROP`/`SETTLE` is expected; it must not latch a false
   package-loss failure or prevent final confirmation.
6. Preserve method-change STOP/discard/readiness behavior in both directions.
   A HOLD request is not proof of a completed STOP handshake. No old map approval
   may authorize loaded movement after an attachment/envelope change.
7. Check cross-topic ordering at DROP and reset boundaries. Package actions and
   acknowledgements have no run identifier in their current String schema; enforce
   phase/run prerequisites and current physical feedback. Do not silently claim
   that bare acknowledgements are timestamped or reset-tagged. Change a ROS/Unity
   wire contract only if a focused reproduction establishes that it is necessary.

Exit criterion: the ordinary delivery route remains selected and callback-order,
package-loss, stale-feedback, collision and reset tests pass for the new profile.
Original MainWarehouse operation must not start requiring course telemetry.

## Step 4 — Confirm release and placement before reporting success

Files: `mission/dropoff_guidance.py`, `mission/delivery_guidance.py`,
`mission/delivery.py`, `ROS1/package/nodes/monitor.py`, and affected tests.

1. Reuse `LOWER → WAIT_FOR_DROP → SETTLE`. After lowering, request DROP once and
   wait for `DROP_DONE` as today. Preserve the existing drop acknowledgement timeout.
2. For the new confirmation-required profile, keep holding in SETTLE until the
   configured minimum settling interval has elapsed and fresh same-run feedback
   reports both `package_attached: false` and `delivered: true` after this mission's
   release request. Do not accept a pre-existing delivered flag from startup or
   another run. Support delivery feedback and `DROP_DONE` arriving in either order.
3. Add positive finite `delivery_confirmation_timeout`, proposed default 10 s,
   validated to exceed the minimum settling interval. Bound the wait from the
   accepted drop acknowledgement; false/missing delivery confirmation must fail
   with a clear reason, not hang or report COMPLETE.
4. Keep transport freshness/run validation in `delivery.py`; pass a validated
   confirmation value to the existing coordinator/dropoff handler. Keep the
   handler's phase/timer/completion decision in `DropoffGuidance`. A small optional
   argument is sufficient; no new generic event bus or feedback class is needed.
5. Preserve existing timer-based completion when confirmation is not required.
   Preserve the experimental navigator's hold-on-arrival behavior. Add tests for
   all three workflows instead of replacing existing expectations.
6. The combined mission must publish `COMPLETE` only after physical confirmation.
   Update monitor wording/visibility so its acknowledgement-only legacy message
   is not presented as independent proof of combined physical delivery. Use the
   validated mission result or fresh course feedback; do not create a second
   state machine with different completion criteria in the monitor.

Unity already evaluates full-package containment and settling in
`Assets/Scripts/Warehouse/WarehouseCourse.cs`; reuse `/drone/course/observations`.
Its `delivered` flag is evaluation feedback, not navigation perception. No new
Unity delivery evaluator or topic is currently needed.

Exit criterion: a timer-only drop cannot complete the new profile; fresh detached
and delivered feedback can. Original timer-only delivery still passes its tests.

## Step 5 — Measure and validate loaded geometry

Files: new `config/course_delivery_depth.yaml`, `mapping/live_mapping.py`,
`Unity/Assets/Editor/DepthEnvelopeAudit.cs`, and clearance/sensor fixtures as needed.

1. In the source-backed scene, establish a real pickup and stationary attached
   package, using the existing pickup-only workflow or a controlled physical Unity
   fixture. Keep `HardcodedWarehouseFlight` disabled during the ROS demo.
2. Use **Drone Delivery > Report Depth Planner Envelope** in Play Mode unloaded
   and loaded. The existing audit measures active child colliders and renderers;
   confirm the attached package is included. Record raw bounds, package/mount state,
   scene, tool/version and chosen margins in the existing geometry documentation.
3. Configure `planner_envelope` and `planner_carried_envelope` as
   `[ROS half_x, half_y, below_root, above_root]`. Loaded extents must contain the
   unloaded extents in every dimension. Do not use the old fixed-route clearance
   fixture's dimensions as a substitute for this measurement.
4. Verify attachment switches the planner envelope and invalidates prior route
   approval; detachment returns to the unloaded envelope. Missing loaded values,
   blocked or unknown clearance must continue to HOLD.
5. Check live `start_clearance` and loaded route approvals before carry. The depth
   sensor intentionally retains attached-package occlusion. Investigate whether
   self-observation, mount clearance, ground proximity or sparse coverage prevents
   loaded planning; this is a risk to test, not an established failure cause.
   Any necessary self-geometry fix needs a focused fixture and must preserve
   external obstacles and occlusion behind the package. Do not clear unknown
   space or remove package occlusion merely to obtain READY.
6. Check the configured carry/release heights against actual door, ground, gripper
   and package clearance. Keep saved obstacles/pads fixed; document a real geometric
   incompatibility rather than silently moving obstacles to make the run pass.

Exit criterion: actual loaded dimensions are recorded, loaded planning works on
observed valid space, and occupied/unknown/too-narrow cases remain blocked.

## Step 6 — Focused verification and regression checks

Extend existing tests where practical:

| Tests | Coverage to add or retain |
| --- | --- |
| `test_launcher.py`, `test_config.py` | New option/profile pairing, default compatibility, endpoint uniqueness, mapper supervision, no standalone navigation mission, speed limits and geometry validation. |
| `test_delivery_mission.py`, `test_mission_phases.py` | Complete sequence, callback ordering, course freshness/types, attachment through lowering, expected post-DROP detach, collision/reset, fresh run snapshot and default workflow compatibility. |
| `test_delivery_guidance.py` | Arrival starts existing dropoff; confirmation-required and timer-only completion, timeout validation/boundaries, pre-release/old confirmation rejection. Add `test_dropoff_guidance.py` only if isolating these cases improves coverage. |
| `test_control_loop.py`, `test_trajectory_execution.py`, `test_movement_request.py` | POSITION↔TRAVEL STOP acknowledgement, old run/path rejection, request expiry, loaded requirements, command lead and positioning segments without fabricated map approval. |
| `test_live_depth_mapping.py`, `test_live_local_planner.py`, `test_clearance.py`, `test_depth_navigation.py` | Loaded switch/invalidation, missing envelope HOLD, unknown/occupied blocking, attachment-matched approvals and any reproduced self-geometry issue. |
| `test_monitor.py` | Failure visibility and no success claim before combined mission physical confirmation. |

Run affected tests after each coherent code step. Before live acceptance, run the
full Noetic suite once after the final changes, the required type check, Python
syntax checks, launch XML/parameter resolution, and `bash -n` for changed scripts.
Compile in Unity and inspect compiler logs if C# changes. Inspect scene/prefab diffs
and `.meta` pairing if affected. Do not add duplicate tests for trivial wiring or
weaken rules/assertions to make checks pass.

From the repository root, use the sourced Noetic environment documented in README:

```bash
source /opt/ros/noetic/setup.bash
PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/tools:$PYTHONPATH" \
  /usr/bin/python3 -m unittest discover -s ROS1/tests -b
```

From the host, run the required type checker separately:

```bash
bash ROS1/scripts/run_typecheck.sh
```

For actual tool invocations, set the working directory in the terminal tool and
use standalone commands without shell chaining/pipes/redirection; supply the same
Noetic source paths via the runner/environment. Verify NumPy in ROS's system
interpreter. Host-only tests with ROS skips are not the acceptance result.
Rebuild the existing source-linked Catkin workspace using the established helper;
do not switch to generated source copies or clean caches without a reason.

## Step 7 — Run staged physical checks, then the complete demo

The intended new command, available only after Step 2, is:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery
```

Use manual Unity mode if an editor is already under the user's control. Preserve
user-owned processes and edits; keep this run's process cleanup scoped. Do not run
the standalone navigation launcher alongside the combined mission.

1. **Startup:** verify one endpoint/controller/mission graph, fresh position/course
   feedback, package camera detections and navigation depth bundles. READY node
   registration alone is insufficient. Inspect Unity and ROS logs on failure.
2. **Unloaded approach and pickup:** verify depth travel to `(34,55,3)`, confirmed
   stopping before precise positioning, stable camera observations, real gripper
   attachment and lift. Record no-contact status and attachment feedback.
3. **Loaded transition and carry:** verify the loaded envelope, fresh matching
   path approvals, STOP/restart after positioning, actual package transport and
   obstacle detours selected from sensors. No route waypoints or ground-truth
   package coordinates may be supplied to the navigator.
4. **Dropoff:** verify stopped travel-to-positioning transition, correct lowering,
   single DROP request, `DROP_DONE`, actual detachment and full-package settling
   inside B. Confirm fresh same-run `delivered: true` before mission COMPLETE.
5. **Failure checks:** with short controlled trials/fixtures, verify stale
   requests/feedback/approvals, missing loaded geometry, lost package, a reset
   while carrying, and absent delivery confirmation stop/fail without false
   success. Do not intentionally fly a real collision just to exercise a latch;
   use existing controlled collision fixtures where appropriate.
6. **Repeat:** reset physical state and start a fresh mission, completing a second
   full trial. Keep failures in the report. Increase travel speed only after
   successful conservative-speed runs and a separate measured check.

Record reset identity, phase times, pickup/drop acknowledgements, attachment
state, delivery state, final drone/package positions, latched contact state,
loaded geometry/configuration and relevant hold/failure reasons. Keep reusable
checks in tests and run logs under ignored build output. Summarize actual outcomes
in existing documentation; remove disposable observers and test processes.

## Step 8 — Self-review, documentation and handoff

Perform one focused same-agent review under the global/project instructions.
Fix concrete naming, ownership, control-flow and correctness issues within scope;
inspect fixes and rerun only checks they invalidate. Preserve legacy workflows
and keep implementation proportional to this one demo.

Update README supported commands, profile/settings, completion rules and measured
verification. Update the context map for new paths/ownership and the handoff for
actual outcomes and remaining work. Check local links and the final diff. No
commit, push, branch switch or unrelated cleanup is part of this plan.

Mark this plan's steps complete only when their exit criteria are satisfied.
Distinguish implemented code, passing fixtures and measured physical runs. If
Unity/loaded measurement remains unavailable, report the exact gap and leave
end-to-end completion pending rather than substituting synthetic telemetry.

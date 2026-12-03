# Chat handoff

Updated 2026-12-03. Recheck Git status before continuing; the previous refactor and
new combined-delivery changes remain uncommitted on `feat/depth-avoidance`.
The user authorized implementation of [PLAN.md](PLAN.md) without further questions
and requested [human-review.md](human-review.md), which maps the changed files/functions.
The separate `--course-delivery` ROS graph, physical feedback validation and bounded
delivery confirmation are implemented. The original three workflows are preserved.
Loaded geometry configuration and full ROS/Unity acceptance remain pending.
The initial Editor attempt exited 198: its readable Personal license's offline
validity ended November 28, 2026 (`LicenseGroupOfflineValidityPeriodIsExpired`).
Hub 3.21.0 also failed to persist login metadata with a SQLite parameter 4 error.
The official portable Hub 4.0.2 renewed the license through January 2, 2027.
The subsequent source-backed fixture compiled and exited 0 with 38 passing
physical assertions. It measured raw unloaded/attached geometry and exercised its
existing fixed route with ROS networking disabled. See
[setup troubleshooting](setup-and-troubleshooting.md#unity-editor) and
[depth geometry](depth-motion.md#geometry-gate--required-before-allowing-movement).

Current checks and exact limits are in [human-review.md](human-review.md).
The baseline passed all 331 Noetic tests; the final suite passed all 353 tests
with zero type diagnostics. All 77 Python files parsed, changed shell scripts and
99 documentation links/anchors across eight documents passed, and same-agent
self-review completed. The source-linked
Catkin workspace rebuilt successfully. ROS system NumPy is 1.17.4. The remaining
work is to review margins on the recorded unloaded/attached bounds,
configure the loaded envelope, investigate live clearance and
complete two fresh ROS/Unity trials. Earlier verification below is historical.

## Read first

1. Apply the global and project `AGENTS.md` instructions. The project instruction
   file was shortened to reference the context map; it remains Git-ignored locally.
2. Read [project_context.md](project_context.md) for the project overview, component
   and test locations, workflow entry points and architecture contracts.
3. Read [PLAN.md](PLAN.md), the implementation sequence, design decisions, file map,
   exit criteria and physical acceptance checks for the combined course demo.
4. Read the relevant source and tests below. Use [README](../README.md) for supported
   operations, configuration and verification details; avoid broad repository scans.

## User intent and working style

- Broader goal: warehouse A → physical pickup in A → obstacle navigation →
  warehouse B → physical dropoff in B. That combined workflow remains unfinished.
- Preserve clear ownership: the mission coordinator selects travel or pickup;
  travel uses configured avoidance and pickup owns its internal steps. The user
  found mixed responsibilities and naming difficult to understand.
- Explain purpose first, then concrete behavior with a small example. Distinguish
  the destination, last commanded position and Unity's reported position.
- Use descriptive domain names and explicit timestamp names. Earlier confusing
  names included `terminal`, `positive`, `incoming`, `observed`, and timestamps
  named only `received`. Do not treat another wave of small helper extractions as
  a substitute for giving state and behavior a clear owner.
- The user usually requests explanations in small steps. Mission methods were
  renamed from `tick()` through `update()` to `update_command()` during review;
  navigation methods retain `update()`. Keep this vocabulary consistent.
- The user authorized PLAN.md implementation. ROS changes and regression checks
  are in place; physical measurement and acceptance are still open. Keep those
  gaps explicit and use human-review.md to review the current implementation.

## Demo state

| Workflow | Current behavior |
| --- | --- |
| `run_demo.sh --course` | TwoWarehouseDelivery package pickup, lift and hold; `course.yaml` enables `stop_after_pickup`. The user previously confirmed physical pickup/lift in Unity before the latest refactor. |
| `run_navigation.sh` | Unloaded depth navigation A → B, without detector or package handling. Prior full-course successes and a contact failure are documented; repeatable collision-free navigation is not established. |
| `run_demo.sh` | Original MainWarehouse package-delivery workflow, separate from course navigation. |
| `run_demo.sh --course-delivery` | Separate combined launch/profile with ordinary sequencing and physical confirmation; carry planning holds until measured loaded dimensions are configured. No new physical run. |

Launchers are under `ROS1/scripts/`. Experimental `navigate_after_pickup` and
`depth_after_pickup` are disabled by default. The combined launch is wired, while
measured carried-envelope configuration is missing. The experimental combined mission
ends in `HOLD_AT_DROPOFF`; dropoff still needs integration. Do not describe
navigation-only as supporting pickup or the combined delivery as complete.

## Completed controller refactor

Paths in this table are relative to `ROS1/package/python/drone_sorting/control/`.

| File | Responsibility after refactoring |
| --- | --- |
| `motion_controller.py` | Atomic movement requests, method-change STOP coordination, feedback/command-lead checks and sole movement publishers. No pickup-stage interpretation. |
| `motion_settings.py` | `MotionSettings` and `load_motion_settings()`; shared parameter readers are reused. |
| `position_navigation.py` | Ordinary/heuristic travel or explicitly requested precise steps. No pickup phase-name matching or ROS publishing. |
| `heuristic_avoidance.py` | Wall-following actions, bypass memory, horizontal sensor selection and obstacle-biased directions. |
| `trajectory_execution.py` | `TrajectoryExecution` owns Unity status validation, pending STOP/retry state, readiness, confirmed stopped position and execution-time checks. It produces messages; the controller publishes them. |
| `approved_trajectory.py` | Shared ordered, expiring segment encoder. Depth travel uses plan/observation deadlines; positioning uses its explicit request deadline. Unity wire protocol unchanged. |
| `depth_follower.py` | Each MOVE now carries a frozen `PathApproval` containing plan/observation times and course run number. Sending no longer rereads mutable follower status. |
| `depth_navigation.py` | `discard_previous_path()` clears follower/goal state when the movement method changes. Timestamp names now include `course_received_time` and `last_goal_publish_time`. |

`PickupNavigationHandover` was removed. `mission/delivery_guidance.py` now owns
travel → pickup → travel → existing dropoff/hold, using composition rather than
inheriting from pickup. `mission/travel_guidance.py` owns ascent/arrival/hover;
`mission/pickup_guidance.py` owns pickup; `mission/dropoff_guidance.py` owns
lower/release/settle. `mission/delivery.py` remains ROS transport.

`interfaces/movement_request.py` defines the ROS-only `/drone/movement_request`
JSON payload: `mode` (`TRAVEL`, `POSITION`, `HOLD`), `target`, `speed`, `issued_time`
(ROS seconds), `requires_package`, `reset_sequence`. Launchers enable
`use_movement_requests`; target/speed/status remain diagnostic outputs and cannot
override this input. Legacy target/speed-only travel remains available without
the option. `depth_after_pickup` remains a validated compatibility input enabling
requests; it no longer selects stages. Standalone navigation publishes requests
and receives the same speed argument as its controller.

With trajectories enabled, pickup positioning also uses ordered, expiring
segments. Unity ignores point commands once trajectory mode starts, so switching
back to points would not work. Method changes discard old paths, wait for STOP
confirmation and reanchor to confirmed feedback before moving. Missing/stale
course telemetry also blocks positioning. No pickup status history is needed.

The controller's target/speed timestamps became `last_target_message_time` and
`last_speed_message_time`. Earlier accepted renames include `last_position_message_time`,
`last_detected_movement_time` and `current_course_run_number`.

Preserved distinctions: existing-command versus proposed-command lead checks;
short approval window waits without cancelling valid queued motion;
`local_goal_reached` lets queued segments finish; other depth HOLDs request STOP.
Movement position advances only after publication succeeds. The context map
contains the numeric safety limits and ROS/Unity protocol constraints.

Intentional validation change: controller flags now require actual booleans,
including flags for inactive modes. Strings such as `"false"` and integers are
rejected. Names, defaults and valid configurations remain supported; README
documents this tightening separately from the structural refactor.

## Working tree to preserve

Branch at handoff: `feat/depth-avoidance`. No commits were made in this chat.
The refactor and preceding readability work remain uncommitted, including untracked
production modules and tests. A fresh `git diff` includes earlier changes too.

- Modified: `README.md`; controller, depth follower and depth navigation modules;
  `ROS1/tests/test_control_loop.py`, `test_depth_follower.py`, `test_depth_navigation.py`.
- Untracked production modules: heuristic avoidance, settings, position navigation,
  and trajectory execution listed above, plus movement requests and travel/dropoff
  guidance. Matching new tests are under `ROS1/tests/`. The removed handover tests
  were migrated to `test_mission_phases.py` and the controller/transport tests.
- Additional modified files: mission transport/coordinator, navigation transport,
  ROS topic constants, trajectory encoder, both supported launch files and their
  affected tests. No Unity source or scene changes were needed.
- Documentation: `docs/project_context.md` and this handoff are new. The README
  links the context map and includes a controller reading guide.
- Intentional deletions: the obsolete, unreferenced
  `docs/plans/warehouse-course-sketch.png` and `warehouse-course-sketch.svg`.
  The old truck-layout sketch was superseded by the saved forklift course and
  its coordinate documentation. Other docs and the team plan were retained for
  their unique content. That earlier cleanup checked 44 local links without broken targets.

## Verification and unresolved issue

Documentation audit on 2026-12-03, before PLAN.md was added: 78 local Markdown links and heading anchors
across 12 files, and 128 distinct component-table source/configuration references,
resolved successfully. Final content and diff were reviewed. No runtime code was
changed or ROS/Unity mission run performed for this audit. No additional docs were
deleted: the remaining files retain unique requirements or technical evidence.

Recorded naming-only verification after the phase-separation work:

- Renaming `tick()` to `update()`: **130 affected tests passed**, zero type errors
  or warnings, syntax and diff checks passed.
- Refining the four mission handlers to `update_command()`: **103 affected tests
  passed**, zero type errors or warnings, syntax and diff checks passed. Navigation
  method names were left unchanged. No live Unity run was performed for the rename.

Phase-separation verification on 2026-11-21:

- Complete Noetic suite: **331 tests passed** before the final terminal-state fix;
  **93 affected mission/controller tests passed** after it. Late telemetry now
  preserves the first failure reason and completed mission results.
- `bash ROS1/scripts/run_typecheck.sh`: **zero errors/warnings**.
- All 75 production/node/test Python files parsed in Noetic's `/usr/bin/python3`;
  system NumPy 1.17.4 was verified there.
- Same-agent review covered stage ownership, names, command snapshot/run identity,
  configured avoidance, STOP transitions, expiry, failures and legacy inputs.
- A rendered-player executor smoke was attempted. The existing Unity player
  exited during startup before fresh Unity feedback was available. No movement
  transition, physical pickup/drop or obstacle travel was verified. The first
  temporary ROS invocation also lacked the installation prefix needed to locate
  `rosout`; a corrected invocation started the endpoint and controller normally.
  Temporary smoke processes and files were cleaned up.

Earlier controller-refactor checks, retained as historical evidence:

- Complete Noetic suite: **320 tests passed** during the refactor.
- One additional invalid-speed boundary test and timestamp naming changes followed;
  **71 affected tests passed** after those final changes. The complete suite was
  not rerun after that last addition.
- Final `bash ROS1/scripts/run_typecheck.sh`: **zero errors/warnings**.
- Focused same-agent self-review completed. No blanket ignores or weakened rules.
- The prepared ROS workspace rebuilt successfully using its source-package link.

A live smoke attempt used the existing rendered course player with destination
`[34.0,52.0,3.0]` and speed 0.3 m/s. It connected and executed depth-approved
movement, then navigation failed with `unity_feedback_lost`. Last reported ROS
position was approximately `(34.125,50.6014,3.125)`. Unity logged dropped-message
warnings; the cause of the feedback loss was **not established**. No controller
Python exception was found in that run's inspected logs. This does not verify
arrival, the complete obstacle course or pickup/dropoff after the refactor.

Headless player startup also crashed, and sandboxed rendered startup found no
supported renderer. Host-access rendering allowed the live attempt above. The
test ROS/player processes were stopped and temporary probes/logs removed. ROS's
run logs remain under `~/.ros/log/d23b1f12-e4d4-11f1-b061-c03c5952f70b/` if still
present. Do not assume the old player's result diagnoses the current source.

Use the configured Noetic environment for runtime tests; host Python may skip ROS
checks. Commands and type-check setup are in [README verification](../README.md#verification).
Earlier sandboxed Distrobox attempts produced misleading Podman runtime-directory
errors; host-access calls succeeded. Do not change Podman configuration based on
that sandbox error alone.

## Where to resume

- **Next action:** finish Steps 5 and 7 of [PLAN.md](PLAN.md) in a licensed Unity
  environment. `run_demo.sh --course-delivery` now exists and reuses ordinary
  delivery with depth avoidance (`stop_after_pickup: false`,
  `navigate_after_pickup: false`). Preserve the separate experimental hold behavior.
- The code-review walkthrough is complete. Its reading path remains
  `DeliveryGuidance.update_command()` → travel/pickup/dropoff → mission transport
  → `MotionController._update_command()` → `TrajectoryExecution`.
- For feedback-loss investigation: inspect current logs and reproduce with fresh
  source/build evidence before claiming a cause. Tests passing does not resolve it.
- For combined delivery, follow the remaining work in
  [README current status](../README.md#current-status): measure/configure loaded
  clearance and verify the implemented sequencing/confirmation in ROS/Unity.
  Endpoint inclusion is now selectable and the combined graph resolves one. Do
  not also run `navigation_demo.py`: it is a separate mission publisher, requests
  trial resets and disables the package camera. The mapper already supports
  unloaded/carried envelope switching; its loaded dimensions are missing.
- Original `DropoffGuidance` behavior uses `DROP_DONE` plus a settling timer. The
  combined profile additionally requires fresh same-run detached/`delivered` feedback
  after release; its timeout is bounded from DROP_DONE. Enabling the experimental navigator alone
  ends in `HOLD_AT_DROPOFF`, not delivery completion.
- Documentation audit: remaining docs retain unique setup, design, measurement
  or team-requirements content. Preserve the team plan and historical failure
  reports; the two obsolete course sketches were already deleted before this audit.

Relevant tests are indexed in `project_context.md`; current controller-specific
coverage includes `test_control_loop.py`, `test_motion_settings.py`,
`test_position_navigation.py`, `test_heuristic_avoidance.py`,
`test_trajectory_execution.py`, `test_approved_trajectory.py`,
`test_depth_follower.py`, `test_depth_navigation.py`, and
`test_mission_phases.py`, `test_movement_request.py` under `ROS1/tests/`.

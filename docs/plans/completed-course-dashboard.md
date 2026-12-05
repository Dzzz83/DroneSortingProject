# Live course map and flight dashboard implementation plan

Archived from `docs/PLAN.md` on 2026-12-05 to preserve the implementation and
acceptance record. The active documentation task is in [PLAN.md](../PLAN.md).

Updated 2026-12-05. **Status: implemented; functional verification passed.**
The selected approach is a local browser dashboard with a simplified 2D course
map, live drone marker/trail and measured flight metrics. This document defines
the implementation and acceptance record. The dashboard is available through the
optional launch flags documented in README. Controlled dashboard-on/off GPU and
mission overhead comparison remains unmeasured; the acceptance table states this
limit explicitly rather than treating all original performance targets as passed.

The previous performance task remains complete. Its plan is preserved in
[completed-delivery-performance.md](completed-delivery-performance.md);
[FINDINGS.md](../FINDINGS.md#final-acceptance-results) retains the measured results.
Do not restart that investigation or repeat its long baselines for this feature.

The later browser presentation redesign is also implemented. Its current visual
system is in [DESIGN.md](../DESIGN.md); review targets and separate UI verification
are in [human-review.md](../human-review.md#course-map-presentation--latest-changes).
The physical/timing results below belong to the earlier dashboard acceptance;
they were not rerun or remeasured for the redesign.

## Goal and baseline

Make the drone's progress through `TwoWarehouseDelivery` understandable at a
glance, including for an audience unfamiliar with ROS or the warehouse scene.
Show the whole course from above, the physical drone's current position and
travel direction, its actual trail, elapsed time, measured speed, motion status,
mission phase and distance travelled. Keep the display readable at presentation
size and inexpensive enough to run alongside Unity, ROS and the detector.

Pre-implementation baseline, checked against source on 2026-12-05:

- `WarehouseCourseViews.cs` supplies perspective overview/follow/yard cameras,
  but no schematic course map or accumulated flight trail.
- `DroneStatePublisher.cs` publishes `/drone/current_position` as an unstamped
  `geometry_msgs/Point`; the saved course uses a 0.05 s interval. This is physical
  position feedback, not a commanded target.
- `/drone/current_pose` is tied to package-camera acquisition in
  `DroneCameraPublisher.cs`, so it is not a reliable independent dashboard feed.
- The drone is kinematic and moves through applied transforms. Rigidbody velocity
  and requested `/drone/command_speed` must not be used as measured flight speed.
- Existing mission, navigation, planner, executor and course observations provide
  phases/reasons, destination, attachment, contact, physical delivery and reset
  information. Navigation status already includes elapsed time and straight-line
  distance, but no frozen terminal duration or accumulated travelled distance.
- The depth mapper publishes local, expiring sensor evidence, not a complete
  static course layout. Point-cloud publication also adds work when subscribed.
- The accepted combined deliveries took 243.776 s and 259.409 s. Those historical
  runs are context, not a controlled dashboard-on/off performance baseline.

## Scope and design decisions

### First release

- Support the saved `TwoWarehouseDelivery` course with navigation-only and
  combined-delivery workflows. Preserve original delivery and pickup/hold behavior;
  dashboard support for their other scenes is not required.
- Serve a local, offline-capable page: HTML/CSS, browser JavaScript modules and
  SVG map geometry. No frontend framework or build pipeline is needed initially.
- Run one optional ROS observer/service in the configured Noetic environment.
  Serve static files, map data and a read-only WebSocket from the same origin.
- Export simplified static course geometry through a Unity Editor tool. Load it
  once per layout; stream only compact telemetry/status and trail updates.
- Keep metrics and run history in the service so a browser refresh/reconnection
  does not restart timers or erase already collected movement.
- Provide fit-course, zoom/pan, optional follow-drone, full-screen-friendly layout,
  a legend and a concise end-of-run result. Default to the stable delivery-route
  view; offer whole-course fit separately.

### Deferred work

Saved-run replay/export, databases, cloud hosting, LAN viewers, user accounts,
video streaming, point-cloud overlays, algorithm comparisons, dynamic-layout
editing, standalone Unity player acceptance and a separate native desktop app
are outside the first release. Keep module boundaries suitable for later replay
without building a generic visualization platform now.

### Preserved constraints

- The dashboard never publishes movement, targets, package actions, camera/view
  requests or physical resets. Closing it must not affect flight.
- ROS remains the sole movement authority; Unity retains physical execution,
  sensors and package mechanics. Keep one existing mission/controller/endpoint.
- Scene geometry is presentation ground truth only. Neither the planner nor
  perception may consume the exported layout or dashboard-derived information.
- Preserve coordinates, topic/message contracts, calibrated sensing, package
  acknowledgements, envelopes, unknown/occupied blocking, speed limits,
  observation/plan expiry, command lead, STOP and reset behavior.
- Additive observational metadata must not become a prerequisite for existing
  mission/controller startup or alter their state transitions.

## Architecture and ownership

```text
Saved Unity scene --Editor export--> course layout JSON -----------+
                                                                 |
Unity physical transform --independent telemetry--> ROS observer  |
Existing ROS mission/navigation/planner status ----> adapters     |
                                                   |             |
                                      validated run metrics      |
                                                   |             |
                                      local HTTP/WebSocket service
                                                   |
                                      browser SVG map + HTML metrics
```

The Unity publisher samples the physical transform and source clocks. ROS
adapters validate topic data and normalize workflow milestones; pure metric
logic accumulates valid movement. The server owns client delivery and bounded
history. The browser owns presentation and interactions, not authoritative metrics.
ROS callbacks must never wait for network clients or browser rendering.

The service uses Focal's `python3-aiohttp` 3.6.2-1ubuntu1, installed and tested in
the existing Noetic Python 3.8.10 container. README documents optional setup. No
ROS interpreter upgrade, detector-environment reuse or handwritten WebSocket
protocol was needed.

### Implemented files and integration points

Paths are repository-relative; these components are now implemented.

| Location | Responsibility |
| --- | --- |
| `Unity/Assets/Scripts/ROS/DroneTelemetryPublisher.cs` | Camera-independent physical pose, source clocks and run identity; no scene scans or rendering |
| `Unity/Assets/Scripts/Warehouse/WarehouseCourse.cs` | Per-Play session identity, reset identity and additive observation metadata |
| `Unity/Assets/Scripts/ROS/DroneCameraMessages.cs` | Reuse/extract existing coordinate and body-orientation conversion without acquiring images |
| `Unity/Assets/Editor/CourseMapExporter.cs` | Read-only scene inspection, geometry classification, deterministic JSON export and validation report |
| `ROS1/package/config/course_maps/two_warehouse.json` | Versioned, tracked display geometry, height ranges, landmarks and layout identity |
| `ROS1/package/python/drone_sorting/dashboard/telemetry.py` | Schema validation and normalized immutable observations |
| `ROS1/package/python/drone_sorting/dashboard/metrics.py` | Run lifecycle, timing, distance, speed, direction and data-quality rules |
| `ROS1/package/python/drone_sorting/dashboard/observer.py` | ROS subscriptions, workflow adapters and bounded state updates |
| `ROS1/package/python/drone_sorting/dashboard/server.py` | Static/map endpoints, WebSocket snapshots/deltas, client limits and shutdown |
| `ROS1/package/nodes/dashboard.py` | Thin executable composition/entry point |
| `ROS1/package/web/dashboard/` | `index.html`, `styles.css`, `app.js`, `map.js` and `connection.js` |
| `ROS1/package/config/dashboard.yaml`, `launch/dashboard.launch` | Display/transport limits and standalone observer launch, without a mission or endpoint |
| `ROS1/tests/test_dashboard_*.py` | Meaningful protocol, metric, lifecycle and transport regression tests |
| `Unity/Assets/Editor/CourseDashboardVerification.cs` | Focused real-transform, session/reset, coordinate and export checks |

Also update topic constants on both sides, Unity runtime wiring and required
`.meta` files; `setup.py`, `CMakeLists.txt` and dependency declarations/install
steps; existing launchers and their tests; and affected documentation. Keep
modules small and purpose-driven; consolidate files if a proposed split adds
indirection without clarifying ownership.

## Data contracts

### Independent Unity telemetry

`/drone/telemetry` uses `std_msgs/String` containing versioned JSON to reuse
the existing endpoint/message generation. Define matching ROS and Unity constants.
Existing feedback topics remain intact.

| Field | Meaning |
| --- | --- |
| `schema_version`, `frame_id` | Initial schema version and ROS `warehouse` frame |
| `unity_session_id`, `reset_sequence`, `sample_sequence` | New identity each Play/session; physical reset count; increasing sample identity within the session |
| `layout_id`, `layout_revision` | Scene/layout identity matching the exported map manifest |
| `stamp_utc_s` | Acquisition wall-clock timestamp for correlation with ROS observations |
| `session_elapsed_s`, `simulation_time_s` | Source monotonic elapsed time and scaled simulation time, explicitly distinguished |
| `position`, `orientation` | Physical root position in metres and body quaternion in the existing ROS convention |

Sample at 20 Hz using unscaled cadence; publish one current sample after a slow
frame, without catch-up duplicates. Do not derive pose from commands, acquisition
cameras or Rigidbody velocity. Share a per-Play session identity with course
observations; include source timestamps/session metadata there additively.
Copy identity, pose and clock fields coherently on Unity's main thread.

Bound and validate payload sizes, versions, finite numbers, quaternion validity,
sequence order and clock progress. Reject old-session/reset data and duplicates.
Handle a new Play session even when its reset count returns to zero. A transport
reconnection within the same session is not itself a new run.

### Workflow timing and status

Extend the existing structured `pickup_trial_status` and `navigation/status`
outputs additively with observational run/session identity and stable lifecycle
milestones. Record milestones where the existing producer actually changes
state, not when the browser first notices a phase. Keep metadata collection
independent of movement selection and existing timeout clocks.

- Combined mission: accepted mission start after existing clean-start checks;
  start of `TRAVEL_TO_DROPOFF`; transition into `DROPOFF`; and terminal result.
- Navigation only: existing navigation start and confirmed `ARRIVED`/`FAILED`.
- Include producer identity, source event timestamps and durations from a
  producer-owned observational stopwatch using a monotonic clock. Freeze terminal
  durations. Repeated status publications carry the same milestones, allowing
  late subscribers to recover.
- Associate metadata with the originating run, not a newly observed reset.
  Unidentified legacy status may be shown as uncorrelated diagnostics, never
  used to complete or fail the current dashboard run.
- Planner/executor diagnostics must be fresh and reset-matched; add identity
  metadata only where needed for trustworthy correlation. Do not infer a current
  failure or HOLD from a stale previous-run message.

The dashboard consumes these lifecycle observations; it does not create a second
arrival/delivery state machine. A session/reset change starts a fresh dashboard
trial but must not imply that the combined mission automatically restarts. That
workflow still requires its existing restart procedure after a mid-mission reset.

### Browser protocol and recovery

- Same-origin endpoints: `GET /`, static assets, `GET /api/course`,
  `GET /api/snapshot` and WebSocket `/ws`. No command/reset API.
- Version messages and identify every snapshot/update with service instance,
  trial identity, monotonically increasing revision and layout revision.
- Subscribe atomically: send a bounded snapshot with a revision boundary, then
  newer deltas. Detect missing revisions and resynchronize; never silently omit
  trail segments or mix snapshot/delta data across resets.
- A snapshot includes current metrics, source ages, recent diagnostic state,
  simplified segmented trail and terminal summary if available. Late subscribers
  are told when collection began and whether distance/history is partial.
- Coalesce current-state updates, bound trail/event queues and disconnect a slow
  client with a reason if it cannot keep up. Reconnection requests a fresh snapshot.
- Keep only the active trial plus one previous summary in memory. Service restart
  is visible: recover producer milestones if available, but label lost accumulated
  distance/history as partial. Do not pretend in-memory data survived a restart.
- Bind loopback by default, with configurable port 10002 after a conflict check.
  Validate WebSocket origins and serve only the fixed asset/map directories.
  Report missing dependencies, invalid maps and occupied ports clearly.

## Metric definitions and edge cases

All displayed values include units. Keep measurement, mission state and diagnostic
reasons separate; requested speed is optional secondary information.

| Metric | Definition and display behavior |
| --- | --- |
| Trial distance | Sum accepted consecutive 3D physical-position increments since the trial's collection start; includes ascent/descent; label partial coverage explicitly |
| Measured speed | 3D increment divided by the source monotonic wall-time interval; short time-window smoothing for display only |
| Travel direction | Actual horizontal displacement over a short window; angle from ROS +Y toward +X, with axis-labelled arrow and degrees |
| Body orientation | Optional distinct outline/arrow using converted body axes; never confuse it with travel direction or sensor heading |
| Altitude/vertical motion | Physical root ROS Z; separate ascending/descending indicator, including pure vertical movement |
| Motion status | Moving/stationary from measured speed with hysteresis; initially propose moving above 0.05 m/s and stationary below 0.02 m/s for 0.3 s; tune with captured production poses |
| Mission phase | Fresh producer state, such as approaching pickup, picking up, carrying, lowering, complete or failed |
| Hold reason | Fresh planner/executor reason with age/source; do not equate all stationary periods with obstacle avoidance |
| Navigation time | Navigation-only: accepted navigation start to producer-confirmed arrival; combined: `TRAVEL_TO_DROPOFF` start to transition into `DROPOFF`, including carry ascent and holds |
| Delivery time | Combined accepted mission start to confirmed terminal completion, including pickup, travel, lowering/release and settling |
| Distance to destination | Straight-line 3D distance to the workflow's delivery/navigation destination; label it as straight-line, not remaining route length |

Further rules:

- Use monotonic wall durations for measured speed and elapsed timers; retain UTC
  timestamps for cross-component correlation. Do not change ROS or simulation
  clock configuration. Keep simulation time as labelled diagnostic data initially.
- Arrival is not physical package delivery. In the combined profile, show
  completion only from its existing physical-confirmation path with matching
  fresh same-run course evidence. Conflicting/stale evidence means unverified,
  not a green success. Contacts stay visible even after a terminal event.
- Freeze completed/failed durations at the producer event; failed runs retain a
  failure label rather than an arrival time. Holds count toward elapsed time.
- Start collection from the first valid sample of a trial. A dashboard attached
  mid-run may recover elapsed milestones but cannot recover unobserved distance.
- Initial maximum usable sample interval: 0.5 s. Do not bridge larger gaps,
  resets, clock regressions or implausible jumps with a straight line or distance
  increment. Start a new trail segment and retain a data-quality warning.
- Derive the jump allowance from configured physical speed limits and sample
  intervals with a documented numerical tolerance; reject/reset differences
  before applying that check. Do not hide real movement with arbitrary clipping.
- Stale after 0.5 s without a valid physical sample: mute the marker, show its age,
  and display speed/direction as unavailable. Never substitute zero speed.
- Browser-only disconnection preserves server collection; source loss creates
  an explicit data gap. Known active timers may continue with an unavailable-data
  label; never infer paused simulation or successful arrival from silence.
- When horizontal motion is negligible, travel direction is unavailable; an
  optional faded last-direction arrow must be labelled as historical.
- Calculate distance from accepted source samples, independently of display
  smoothing and trail simplification. It remains a sampled path estimate, not an
  exact integral of motion between samples.

## Map export and presentation

### Course geometry

1. Export from the actual saved scene with world transforms applied; never run
   the course builder to regenerate/overwrite the course for this feature.
2. Use an explicit selection/classification manifest for walls, obstacle groups,
   floor boundaries, doorways, low objects and overhead structures. Do not project
   every renderer/collider indiscriminately: floors, roofs, triggers, the drone,
   packages, duplicate collision proxies and decorative seams need exclusions
   or separate landmark semantics.
3. Export simplified footprints, stable object IDs, readable labels and vertical
   extents in ROS metres. Use transformed box corners where appropriate; audit
   compound/mesh objects individually and label conservative approximations.
   World-axis bounding rectangles alone can obscure rotated objects and openings.
4. Preserve visible 6 m loading openings and distinguish lintels/overhead geometry
   with hatching and height labels. A footprint must not imply an obstacle is
   impassable at every altitude. The display is not a collision-clearance approval.
5. Export A/B outlines, yard, start, pickup, delivery volume and delivery/navigation
   landmarks. Destination comes from the selected workflow configuration; a
   current intermediate target must not replace the final destination label.
6. Produce deterministic JSON with schema version, frame, bounds, source scene,
   layout ID and a revision hash over display-relevant geometry/metadata. Validate
   missing/duplicate objects and invalid geometry with a readable export report.
7. Validate the generated export against the saved scene before acceptance. Make
   live telemetry identify the validated layout revision; editor checks must catch
   geometry edits without regeneration. A mismatch disables the course background
   and shows an explicit warning rather than presenting stale geometry as current.
   No per-frame scene traversal or geometry hashing.

### Visual layout

- Main panel: neutral floor, dark walls, muted obstacle fills, clearly open
  doorways, labelled A/yard/B regions, bright drone marker and contrasting trail.
  Separate start/pickup/destination symbols; never rely on color alone.
- Side panel: elapsed navigation/delivery time, measured speed, trial distance,
  altitude, direction, motion state, mission phase and concise hold/failure reason.
  Keep numerical precision restrained: typically 0.01 m/s and 0.1 m.
- ROS +X points right and +Y points up, independent of camera orientation; invert
  browser screen Y explicitly. Preserve equal scale on both axes and a constant
  screen-size marker. The implemented map includes a subtle 5 m grid, axes and
  legend; it does not draw a separate scale bar.
- Default fit bounds include the route corridor and landmarks. Offer whole-scene
  fit when needed, keep margins, and avoid shrinking the drone into an unreadable
  point because of irrelevant distant scene geometry.
- Keep static geometry/labels stable. Append trail points without rebuilding the
  whole DOM; cap display complexity. Mark gaps with separate polylines. Accumulate
  metrics online rather than retaining every raw sample. Simplify display history
  incrementally; if the history budget requires dropping old segments, label the
  omitted portion without changing accumulated distance or joining across gaps.
- Fit, zoom/pan and follow mode are view controls only. Keyboard-accessible
  controls, readable text/contrast and labelled connection state are required.
- Verify a 1280×720 presentation view and 1920×1080 view. On narrower windows,
  stack metrics without distorting map scale; no overlapping critical labels.

## Implementation sequence

Steps 1–7 are implemented. Functional integration in step 8 passed; its controlled
overhead comparison is not claimed. Step 9's focused self-review corrected source
freshness validation, startup-hold coverage classification, concurrent client
reservation and lintel display classification. No movement decision or safety
limit was changed. The shared body-orientation conversion was extracted without
changing its calculation. See the acceptance results for the remaining limits.

| Step | Work | Exit evidence |
| --- | --- | --- |
| 1. Lock contracts and environment | Confirm scene wiring, lifecycle boundaries and source clocks; specify JSON examples/validation; probe a Python 3.8-compatible HTTP/WebSocket dependency and host access from Noetic/Distrobox; settle port and installation path | Minimal connection/schema spike, dependency/version recorded, no mission/control changes |
| 2. Export readable course geometry | Implement read-only exporter and explicit selection; generate validated map JSON and runtime revision metadata; verify major obstacles, transformed coordinates, openings and heights | Deterministic repeated export, Unity geometry checks and readable static SVG preview |
| 3. Add reliable observations | Implement independent telemetry and shared per-Play identity; extend course/status metadata and frozen milestones additively; preserve existing feedback/camera behavior | Unity compile, cadence/conversion/session/reset checks and existing producer regressions |
| 4. Implement run metrics | Build pure validation/metrics logic and ROS adapters; handle stale data, terminal freezing, gaps, reset and late attachment | Focused unit tests for numerical boundaries, failure paths and lifecycle correlation |
| 5. Serve the dashboard | Implement bounded HTTP/WebSocket service, snapshots/deltas, origin checks, reconnect and graceful shutdown; install assets/node/config through Catkin | Real local transport smoke test, slow-client/resync tests and Noetic type checks |
| 6. Build the live presentation | Render SVG course/trail/marker; HTML metric panel and status; implement view controls, data-quality labels and terminal summary | Fixture-driven browser checks, screenshots at required sizes and coordinate inspection |
| 7. Wire supported launches and docs | Add opt-in integration for navigation-only and combined delivery; print URL and validate optional dependencies/port; document setup, commands, topics and limitations | Launcher regressions; enabled/disabled startup and cleanup verified in native/container setup as available |
| 8. Accept physical behavior and cost | Run bounded failure/reset/disconnect checks, paired overhead capture and one full ROS/Unity combined delivery with dashboard | Acceptance table below completed with measurements, logs, screenshots and honest limits |
| 9. Review and hand off | Same-agent focused self-review, inspect fixes and rerun invalidated checks; remove disposable artifacts; update status/handoff | Reviewed diff, no unintended scene/settings changes, evidence index and remaining limitations |

### Supported launch behavior

- Default dashboard setting is disabled so existing commands preserve behavior.
- Supported combined command: `bash ROS1/scripts/run_demo.sh --course-delivery --dashboard`.
  Current strict argument parsing, supervisor argument propagation and
  port checking were extended for the optional observer.
- Supported navigation command: `bash ROS1/scripts/run_navigation.sh dashboard:=true`.
  The optional include adds no duplicate endpoint or movement controller.
- `dashboard.launch` also attaches to an already running supported graph;
  it starts only the observer/service and requires the matching course map.
- An explicit dashboard launch request with missing dependency, port conflict or
  invalid map fails clearly before flight startup. A later dashboard node failure
  is nonfatal to ROS flight: do not make it a required movement node or include
  it in supervisor checks that terminate the mission.
- Print the URL; do not force a browser window or close Unity. Verify loopback
  reachability from the host under the documented Distrobox configuration.
- Dashboard shutdown joins its own workers/sockets only. Browser closure sends no
  ROS commands, and the feature must not add broad process cleanup.

## Verification and acceptance

### Focused correctness checks

- Coordinates: known Unity `(x, y, z)` becomes ROS `(x, z, y)` and the correct SVG
  location; test asymmetric landmarks and cardinal/diagonal body/travel directions.
- Metrics: known 3D path, vertical-only movement, known speed with unequal sample
  spacing, stops and slow motion; display smoothing never changes total distance.
- Protocol/lifecycle: invalid/missing/nonfinite fields, bad orientation, duplicate
  and out-of-order samples, old sessions/resets, Play restarting at reset zero,
  regressing clocks, excessive gaps/jumps, and source loss/recovery.
- Timing/results: holds count; arrival and delivery remain distinct; terminal
  durations freeze; mid-run attachment and observer restart are marked partial;
  stale/previous-run COMPLETE/contact/diagnostic messages do not contaminate a run.
- Transport: real WebSocket handshake and bounded updates, atomic snapshot/delta
  boundary, browser refresh/reconnect, missing revisions, slow/closed client,
  invalid origin, port conflict and graceful shutdown.
- Geometry/UI: deterministic export, rotated obstacles, heights/openings, layout
  mismatch, map resizing/zoom alignment, segmented trails, readable labels and
  status displays. Use fake telemetry only as fixture evidence, never physical
  flight or package-placement evidence.
- Run ROS and Unity together for a bounded navigation-only fixture with a nearby
  configured destination. Confirm real movement, producer-confirmed arrival and
  frozen timing; this need not repeat the full default navigation course.

After Python changes, parse affected files, run affected buffered unittest tests
in sourced Noetic using `/usr/bin/python3`, and run
`bash ROS1/scripts/run_typecheck.sh`. Install/resolve the chosen server dependency
in the actual runtime and type-check environments. Use README's configured paths
and verify ROS system NumPy. Run relevant existing mission/navigation/launch
regressions, then the project suite once before final integration acceptance.
After shell changes run `bash -n`; compile C# with Unity 6000.6.0f1 and inspect
compiler logs plus changed scene/prefab references. Run checks as standalone tool
commands with the working directory set explicitly, following `AGENTS.md`.

### Acceptance criteria and results

The required column retains the original targets. Results below distinguish
completed checks, measurements, targeted later fixes and unmeasured targets.
This table predates the course-atlas presentation redesign; see its separate
[UI verification](../human-review.md#course-map-presentation--latest-changes).

| Area | Required evidence | Result |
| --- | --- | --- |
| Course fidelity | Scene-derived major obstacle footprints, open doors, heights and landmarks audited; layout mismatch visibly handled | 3,138 deterministic footprints; duplicate vertical projections merged, conservative mesh bounds labelled, both 4.5 m lintels classified overhead; matching generated Unity/ROS artifacts checked. Runtime layout validation passed. |
| Position/trail | Live real-transform marker and correctly aligned segmented trail; reset clears active trial; camera enable/disable has no effect | Unity fixture passed asymmetric coordinates, 0.5 m physical displacement, camera independence and reset. Live combined trail and nearby navigation/reset observed. |
| Numerical metrics | Analytic fixtures: distance within 0.01 m, unsmoothed speed within 0.01 m/s, nonzero travel heading within 1°; real-transform fixture within one source-sample boundary for timing | Analytic 3D distance/speed/direction and variable intervals passed; real transform and producer-frozen clocks verified. Exact cross-process event-to-sample timing error was not separately quantified. |
| Workflow timing | Producer-based start/arrival/completion; terminal values freeze; waits included; physical delivery distinguished from arrival; late collection visibly partial | Combined dashboard mission 239.742 s, navigation 204.547 s; physical observer 243.090 s uses a different start. Nearby navigation arrived twice after a reset and held its terminal duration. Startup-hold coverage regression added. |
| Failure visibility | Source loss shown within 1 s, with stale marker/unavailable speed; gaps and resets never add artificial travel; contacts/failure remain visible | Gap/jump/stale-source and prior-session tests passed; browser showed stale marker/unavailable speed after Unity stopped. Initial full-run gap was labelled partial rather than silently bridged. |
| Recovery/isolation | Browser refresh/reconnect restores service state; service loss/restart does not stop or command flight; repeated navigation reset and combined reset-failure procedure verified | Live refresh retained active mission/trail; real WebSocket recovery/client-limit/origin checks and launch isolation passed. Two physical navigation arrivals/reset passed. Service crash during active flight and combined mid-mission physical reset were not separately injected; existing mission reset regressions passed. |
| Readability | Reviewed screenshots at 1280×720 and 1920×1080; visible drone/trail, legible metrics, equal map scale, clear legend and no critical overlap | Both sizes inspected; fit/whole/zoom/follow and responsive layout checked. Labels/marker keep screen-space size; 720p side panel scrolls. No browser console errors observed. |
| Delivery freshness | Under nominal local load, p95 source-to-browser data age ≤250 ms using correlated host UTC clocks; distinguish source age, ROS receipt and client render time | HTTP snapshot source-age p95 0.1113 s in the full run. Live browser source ages observed; continuous source-to-paint p95 was not measured. |
| Service/browser cost | After warmup, p95 observer metric-update work <5 ms/sample; browser map rendering <16 ms/update at 720p on the test machine; no synchronous client work in ROS callbacks | Synthetic sample processing p95 0.0185 ms; 720p final navigation DOM/SVG update p95 7.2 ms. Browser measurement excludes GPU paint and is not a full-route render benchmark. |
| Bounds | 20 Hz source, ≤10 Hz browser delivery, ≤30 map renders/s; ≤5,000 displayed trail vertices with preserved segment breaks, 2 live clients, bounded queues and ≤2 MiB initial snapshot; active memory bounded through a 15-minute fixture/reconnect soak | 18,001-sample synthetic fixture retained ≤4,999 vertices, exact 720 m accumulated distance, final snapshot 67,526 bytes, process peak RSS 21,324 KiB. Client limit/reconnect tested separately; no wall-clock 15-minute browser soak or slow-client saturation run claimed. |
| Mission overhead | Paired ≥60 s matching loaded-route windows after warmup, dashboard off/on: target ≤5% increase in p95 Unity frame time and scan recurrence, no new stale-approval/HOLD pattern; record CPU/RSS/browser memory and noise | Not measured. Successful 243.09 s physical delivery with dashboard is not a controlled on/off comparison; no 5% GPU/frame-time or scan-recurrence claim. |
| End-to-end | One fresh full combined ROS + Unity delivery with live dashboard: real pickup/attached carry, detached settled/contained delivery in B, no reported contact; inspect course observations, not COMPLETE alone | Passed: real attachment, detached contained/settled delivery, zero final package velocity, no reported contact. Sampled dashboard distance 90.72 m was explicitly partial. |
| Compatibility | Existing disabled-dashboard launches/feedback contracts and relevant package, heuristic, mission/navigation regressions preserved; Python/type/C#/shell checks pass or limitations are explicit | Full Noetic suite, Pyright, shell syntax, JavaScript syntax, Unity compile/fixtures and optional launch graph checks run; exact final counts are in the handoff/evidence index. |

The full physical run preceded the final conservative dashboard freshness/
collection-coverage fixes, WebSocket slot reservation fix, lintel display
classification and equivalent orientation-helper extraction. Those later changes
were checked with affected tests and Unity/nav fixtures as applicable; no second
full delivery was run because flight control, geometry and safety behavior were
unchanged. The collection-start coverage correction after the navigation fixture
has a dedicated stationary-start regression test. A subsequent focused observer
review reproduced and fixed three additional cases: confirmation must be recorded
without a viewer, invalid workflow metadata must not replace accepted state, and
motion must be measured again after a gap. All 19 affected dashboard tests and
Pyright passed after those fixes; the earlier complete-suite result was 394 tests
with no skips. No flight-control/C# source changed in that review, and the full
physical run was not repeated. Standalone player, dynamic obstacles and general
reliability remain outside this acceptance.

Measure cost on the same machine/configuration and record hardware, browser,
source revision, scene/map revision, FPS/VSync, workflow, other load and capture
method. A short comparison is an overhead check, not proof of general reliability.
If natural run variation prevents a meaningful 5% comparison, report uncertainty
and use a bounded controlled fixture before considering further full runs.
Do not promise total browser RAM or frame-rate improvements without measurement.

Keep fixture recordings, screenshots, measurements and logs under ignored
`ROS1/build/dashboard-verification/` with a small evidence index. Retain reusable
tests and the canonical map; remove disposable scripts/logs from tracked paths.
Do not run a second full acceptance delivery unless a failure, changed code or
specific unresolved measurement justifies it.

## Documentation and completion

During implementation, update existing README setup/workflow/topics/verification
sections with supported commands and measured limitations. Add the new component
locations and observer ownership to `project_context.md`; update
`Unity/TWO_WAREHOUSE.md` for exporter/wiring details and `HANDOFF.md` for actual
progress. Keep historical performance evidence in its existing documents.

Before completion, review names, module responsibilities, source-clock/run
correlation, atomic snapshot recovery, no-control isolation, bounded memory and
UI clarity. Inspect final diffs for unintended Unity serialization/settings,
temporary files or changes to safety behavior. Record which acceptance rows
passed, failed or could not run. Mark this plan complete only after required
implementation and verification are finished.

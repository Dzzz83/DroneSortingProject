# Verification and recorded results

Source paths and shell commands are relative to the repository root. Recorded
results apply to their stated source, scene and speed; fixtures and screenshots
do not establish autonomous delivery.

Current acceptance: depth has recorded physical delivery passes, and one heuristic
delivery with preference recovery passed on 2026-12-06. The sections below are a
dated sequence: implementation-only and failed-trial entries retain their original
limits; the later [recovery trial](#heuristic-recovery-physical-trial--2026-12-06)
supersedes their pending physical-validation status. No matched comparison or
repeatability claim is established.

## README illustrations

Captured on 2026-12-05 from the actual project, based on commit `6ff3313` with the
2.0 m/s configuration subsequently committed in `8feaa3d`.

| Asset | Source and context |
| --- | --- |
| [Unity course overview](images/warehouse-delivery.png) | Actual Unity Game-view rendering of the saved TwoWarehouseDelivery scene, captured after stopping the capture trial. Window chrome was cropped; scene contents were not altered. This is an Editor overview, not an attached-package or completed-delivery frame. |
| [Course Monitor](images/course-monitor.jpg) | Actual live port-10002 browser capture at 1920×1080, trial session `4046c4a33d794d5d8b7cdb9b45502322`, reset 0. It shows the observed approach trail and Failed status after an approximately 20 s capture attempt. It is not the port-10003 recorded preview. |

The project author subsequently confirmed that the demo worked in a manual test
at **2.0 m/s**. That is user-reported verification, without a new timed physical
acceptance recording supplied here. The agent's two capture attempts separately
stopped at pickup with `phase_timeout`; perception reported `Sequence numbers
differ`. Neither reported a contact or attachment. No cause or speed regression
was established, and no runtime fix was attempted. These attempts do not override
the author's successful run.

The selected images illustrate the real interfaces at different moments; they
are not a synchronized pair or evidence of successful carried travel. A temporary
Editor helper only focused/maximized Game view, then was removed with its `.meta`.
The task's launcher was stopped and no production runtime source was changed.

The README refactor was checked in a browser at 1280×900 and 390×844: both
images, tables, tree and Mermaid diagram rendered; the narrow page did not
overflow horizontally. Link/anchor and diff checks passed. These are
documentation checks, separate from the physical results below.

## Pickup fix — 2026-12-06

On the working tree based on `d96e8af`, the launcher changed its second detector
view from 1.5× to 2× padding. The original failed camera image was recognized by
the live detector at confidence 0.362, above the unchanged 0.25 threshold.
Failures now publish public `FAILED`; the dashboard prioritizes the mission cause.

Verification passed 79 affected Noetic tests, clean Pyright, shell syntax and
four dashboard rendering cases. Two fresh, normal Unity Editor trials at the
observer's 30 FPS target completed real pickup, attached travel and detached,
settled/contained delivery without reported contact, in 145.00 s and 169.20 s.
Both used the unchanged scene and 2.0 m/s access/carry configuration. These checks
do not establish reliability at every Editor timing. Queue-overflow warnings still
occurred and remain a separate unresolved transport issue.

Local evidence is under
`ROS1/build/course-delivery-verification/pickup-fix-20261206/` (ignored by Git).
The user stopped further validation; the third startup was stopped before Unity
Play and is not counted as a trial. No further tests or demos were run.

## Selectable heuristic delivery — 2026-12-06

The full course launcher now accepts `--avoidance depth|heuristic`, retaining
depth as its default. Both graphs share mission settings and physical package
confirmation; heuristic runs start no depth mapper. The dashboard records the
selected mode and retains common metrics without planner diagnostics.

Verification covered **151 affected Noetic tests across focused runs**: the
97 launch, launcher, settings, mission, dashboard and navigation tests passed in
the combined invocation; all 54 controller tests passed in the final controller
rerun. Initial controller fixture errors came from the newly timestamped sensor
callback reading an uninitialized ROS clock; the fixtures now supply mocked time,
while retaining their behavior assertions. No tests were skipped in Noetic.
The final project type check passed with zero errors and warnings. Shell syntax,
five real-renderer Node cases and the final diff checks also passed.

The first container attempt failed during namespace initialization. A host-only
launcher test attempt was blocked by unavailable Noetic/container access and socket
permissions; it is not counted as a passing suite. Elevated container entry then
worked for the Noetic results above.

The checks include mode selection, invalid arguments, mapper-dependent readiness,
unchanged mission settings, precise positioning, stale/malformed obstacle readings,
course reset, contact and required attachment. Unity sensor source and saved scene
wiring were inspected: the mission publishes target-relative ROS X/Y heading;
Unity maps it to X/Z and publishes the seven readings in the documented order.
Attached packages become children of the drone mount and are excluded by the
sensor's child-collider filter. The heuristic still uses narrow horizontal probes,
not the depth planner's full carried envelope.

**No demo or Unity Editor run was performed.** Physical heuristic pickup, loaded
travel, doorway clearance, dropoff and comparison with depth remain unverified.
Switch systems only between fresh launcher/Play sessions; failure or reset requires
a fresh mission. Runtime evidence remains the next user-authorized step.

Supplementary renderer check from the repository root:

```bash
node ROS1/tests/test_dashboard_render.mjs
```

## Heuristic physical trial — 2026-12-06

One rendered Unity Editor trial used the current scene, CPU detector, heuristic
full-delivery profile and dashboard, with 2 m/s access/carry settings. Fresh session
`7524bfa29a424ceda3e674f04ddadfe5`, reset 0, confirmed real pickup and attached
travel through the yard. Outside Warehouse B, the drone repeatedly moved laterally
around ROS X 39–44, Y 104–105 at root height 3 m without sustained destination
progress. The physical observer reported no contact; the package stayed attached.
The attempt was stopped without completion, release or delivery confirmation.

The controller log records right-latched bypass actions during the oscillation.
This establishes the observed behavior, not that right preference alone caused it.
No algorithm fix or further trial was performed; the user requested stopping.
ROS/detector were stopped. The trial Editor exited after a termination request
with status 139; a subsequent force-stop attempt found it already gone. This
shutdown status is separate from the observed navigation stall. No scene edits
were made.
Logs, source diff, physical samples and dashboard snapshots are retained under
`ROS1/build/course-delivery-verification/heuristic-20261206/attempt-1/` (ignored).

## Heuristic progress recovery — 2026-12-06

Implemented a 30-second no-progress recovery for heuristic horizontal travel.
Progress is credited from fresh physical ROS X/Y feedback after a cumulative
0.5 m improvement over the last credited best distance. Timeout alternates the
preferred bypass direction, retaining that distance and clearing only the current
bypass. Recovery holds if the front and newly preferred side are blocked. Inactive
or invalid-feedback intervals pause the timer; valid clearance holds still count.

The initial affected Noetic invocation passed 121 tests without skips, covering
heuristic decisions, position navigation, controller integration, settings, package
mission and launch graphs. Following self-review, switch logging was adjusted to
report actual eligible elapsed time and stale-position coverage was added; the
71 affected heuristic/navigation/controller tests passed again without skips.
Final project Pyright passed with zero errors or warnings, and diff checks passed.
Tests use controlled monotonic time and physical feedback, including stationary
and oscillating traces, cumulative/exact-threshold progress, preference retention,
both switch directions, blocked sides, inactive/stale feedback and travel resets.

No demo or Unity Editor run was performed for this improvement. Whether recovery
resolves the recorded Warehouse B stall and completes physical delivery remains
unverified. The previous stopped attempt is evidence of the original behavior,
not a test of this change. Scene, speeds, detector and depth planner were unchanged.

## Heuristic recovery physical trial — 2026-12-06

One fresh rendered Unity Editor trial with the implemented recovery rule passed
the existing passive physical observer. Session `8428b188b44647ab9e2cf5cfa5b3d6e5`,
reset 0, used the current TwoWarehouseDelivery scene, CPU detector, dashboard,
2 m/s access/carry settings and the observer's 30 FPS target. No production code,
scene geometry, safety limits or speeds were changed during this trial.

Real pickup/attachment and retained loaded travel were observed. At ROS time
1796547178.290, the controller logged RIGHT → LEFT after 30.0 eligible seconds
without a credited 0.5 m improvement, at ROS position (38.945, 103.839, 3.000).
The credited best goal distance was 15.580 m; current distance was 16.423 m.
Subsequent physical samples show passage into B near X 34 and arrival at Y 119.5.
The package was released, detached, settled and contained in the delivery zone,
with final package velocity zero. All recorded physical samples reported no
contact; the final observer record has `passed: true`. Dashboard mission and
physical identities match and `delivery_confirmed` is true.

| Measurement | Result |
| --- | --- |
| Mission duration | 105.20 s |
| Loaded navigation duration | 78.30 s |
| Physical observer duration (different start boundary) | 107.91 s |
| Sampled 3D distance | 137.49 m — partial due to telemetry gaps |
| Preference switches | One, right to left |
| Final outcome | COMPLETE, physically delivered, no reported contact |

The route samples show the yard detour and doorway passage; they do not certify
continuous geometric clearance. The final dashboard snapshot is stale after Play
ended, while its terminal timings and previously observed delivery confirmation
remain frozen. The Unity log contained no `Queue full` warnings at evidence capture.
One pass establishes feasibility; it is not a repeatability study or a matched
comparison demonstrating either system is better.

ROS and detector were stopped after success. The observer exited Play and the
Editor was left open. No second trial was started. Local ignored evidence:
`ROS1/build/course-delivery-verification/heuristic-recovery-20261206/attempt-1/`,
including source revision/diff, archived ROS logs, Unity log, physical observer
JSONL, dashboard observations/final snapshot and `summary.json`.

## Package camera synchronization fix — 2026-12-07

The user's combined depth-delivery run in
`ROS1/build/camera-demo-20261207-170703-8uR2J3/` entered `OBSERVE` at 17:08:07.401
and failed at 17:08:22.451 with `phase_timeout`. Perception rejected captures with
`Sequence numbers differ`. Read-only diagnosis observed three exact-timestamp
camera bundles with RGB/depth/calibration/pose counters `[275,275,273,273]`,
`[276,276,274,274]` and `[277,277,275,275]`. Noetic overwrites top-level header
sequences with independent publisher counters; the image connections became ready
about one second before calibration/pose in this run.

Package camera validation now uses exact acquisition timestamps without requiring
cross-topic sequence equality. The existing freshness, frame, layout, calibration
and transform checks remain, as does detector request/response sequence matching.
A regression using Noetic's actual serialization/deserialization reproduced the
old rejection before the fix. After the fix, 25 buffered Noetic tests passed across
`test_camera_stream_contract`, `test_package_perception` and `test_pickup_guidance`,
with no skips. Coverage includes independent topic counters, one-nanosecond
timestamp mismatches in depth/calibration/pose, stale or invalid sensor data and
detector sequence mismatch. Both changed Python files parsed in Noetic Python,
and `bash ROS1/scripts/run_typecheck.sh` reported zero errors/warnings/informations.

A read-only attempt to validate live camera bundles with the updated code received
no synchronized bundles during its 10-second window. It made no movement or package
requests. The existing demo processes were left running; their imported Python
code does not reload automatically. The user's subsequent run
`camera-demo-20261207-171812-Uzb3ea` completed real pickup and lift with this fix,
then failed on doorway contact during carry. That confirms pickup progression,
not full delivery; the depth sensing diagnosis and repair limits follow below.

## Focused backface fix — 2026-12-07

The experimental 4 mm coverage gate, scan-density/resolution protocol and their
configuration changes were withdrawn. Established ROS mapping/planning, sparse
sampling and mission profiles are restored. The sensor retains per-query
backface detection, preserving its measured rays, nearest range, package shadows
and global flight physics settings. No collider lists or scene geometry enter
ROS navigation. Existing CI and camera-synchronization repairs are preserved.

The restored ROS code passed 207 buffered Noetic tests and clean Pyright. The
focused sensor compiled in an isolated Unity 6000.6.0f1 project and
`DepthSensorVerification.Verify` passed backface, nearest-occluder, restoration
and exact recorded-doorway-ray checks. Its unchanged sensor constants/package
component were minimal fixture dependencies; this is not full mission acceptance.

The combined ROS/detector/dashboard session
`camera-demo-20261207-182703-tJmoQM` and a fresh rendered batch Editor completed a
full delivery. The old project Editor was stopped first. The normal physical
RESET command cleared ROS's startup rejection of the previous failed trial
(reset sequence 0); the accepted trial used sequence 1. The existing passive
`CourseDeliveryVerification.Begin` observer supplied no routes or package actions.

At observer elapsed 158.68 seconds (including startup/reset wait), the mission
was COMPLETE and the physical observer reported PASS: real attachment occurred,
the package remained attached through the Warehouse B doorway, then was released
and settled inside the destination. Final package position was ROS
(34.0, 119.5, 0.44) m, with zero velocity. All observer samples reported no
collision; the final contact/failure fields were empty. The full project compiled
without C# errors and the batch Editor exited 0. This verifies one successful
trial, not a guarantee for every route or thin obstacle. Logs, dashboard snapshots,
physical observer JSONL and summary are retained in ignored
`ROS1/build/backface-full-demo-20261207-vje5op6_/`.

## Checks

Dashboard diagnostics checked on 2026-12-07: 69 focused Noetic tests passed
(30 dashboard, 22 launcher, 11 process/cleanup, 6 launch graph), with clean Pyright
and shell syntax checks. Real ROS-only smoke tests verified HTTP/map serving,
normal shutdown and logged occupied-port/missing-map failures. Fixtures verified
startup rejection, later observer loss without stopping flight and durable report
retention. No new Unity delivery run or reproduction on the collaborator's machine
was performed; their connection-refused root cause remains unknown. See
[troubleshooting](setup-and-troubleshooting.md#dashboard-connection-refused).

Historical Noetic verification on 2026-12-05 passed **394 tests without skips**
before the final dashboard observer fixes, then **19 affected dashboard tests**
and clean Pyright after those fixes. The complete expanded suite was not rerun.
Unity compilation/telemetry fixtures, shell/JavaScript syntax and two nearby
physical navigation arrivals/reset also passed at that stage.

The later pre-push check passed 19 dashboard tests on host Python 3.14 after
updating the page-title assertion. A type-check attempt then failed before
Pyright because container entry reported `newuidmap: Could not set caps`.
Noetic entry and dependency checks subsequently worked for the README capture
runs; that does not constitute a fresh full-suite or type-check result.

Earlier performance-task checks passed 376 Noetic tests, clean type checking,
Python parsing and Unity focused checks. Exact physical evidence and its limits
remain in [FINDINGS.md](FINDINGS.md#implementation-verification).

Run static type checking after Python changes, alongside the affected tests.
Install Node.js/npm on the host and `python3.8-venv` in Noetic, then run once:

```bash
bash ROS1/scripts/setup_typecheck.sh
```

Run from the host (it enters `ros-noetic` automatically), or a native Noetic shell:

```bash
bash ROS1/scripts/run_typecheck.sh
```

`pyrightconfig.json` covers `ROS1/package/python` and `ROS1/package/nodes` in
standard mode for Python 3.8/Linux. It resolves the actual Noetic message packages
and is also read by Pylance. Tests, host detector tools and generated builds have
separate runtime environments and are not part of this static-check target.
The npm lockfile pins Pyright. An isolated, system-site-packages development venv
under `ROS1/build/typecheck-venv` provides pinned NumPy 1.24.4 type information;
Noetic's system NumPy remains unchanged. Runtime tests below exercise the system
interpreter, so passing static analysis is not a substitute for those tests.
GitHub Actions runs the same static-check setup and command on pushes and PRs.
Its fresh Noetic container installs `python3-aiohttp` alongside the ROS message
dependencies and fetches ROS-TCP-Endpoint into `ROS1/build/ROS-TCP-Endpoint` at
`ENDPOINT_REVISION` from `ROS1/scripts/internal/config.sh`. The configured Pyright
search path requires this source even without building a Catkin workspace.
Declaring dependencies in `package.xml` alone does not install them in this job.
The workflow itself must execute remotely before its result can be claimed.

On 2026-12-07, the CI dependency repair passed a local reproduction in a disposable
`ros:noetic-ros-base-focal` container (local image `607ca0f02048`). A temporary
source copy started with no `ROS1/build` directory. The workflow parsed as YAML,
and all four extracted run blocks passed `bash -n`; those commands then ran in the
container with Node 22.23.5/npm 10.9.9 installed from the official Node archive
with its SHA-256 checked, in place of GitHub's `setup-node` action. Endpoint HEAD
matched `993d366b8900bf9f3d2da444fde64c0379b4dc7c`, the type-check interpreter
imported aiohttp 3.6.2, and `bash ROS1/scripts/run_typecheck.sh` exited 0 with
**0 errors, 0 warnings, 0 informations** using pinned Pyright 1.1.414. This
verifies fresh dependency preparation locally; no GitHub-hosted run or ROS/Unity
mission was performed for this repair.

For matching editor diagnostics, attach VS Code to `ros-noetic`, select
`ROS1/build/typecheck-venv/bin/python` with **Python: Select Interpreter**, and
restart the language server. Shared source/library paths live in
`pyrightconfig.json`; remove conflicting local `python.analysis.extraPaths`
overrides. Pylance and Pyright versions may still produce different diagnostics.
Fix diagnostics rather than suppressing rules; report any check that cannot run.

Stop the demo before tests; launcher tests bind demo ports. In a sourced Noetic shell
(enter `distrobox enter ros-noetic` first if needed), change to this checkout and run:

```bash
source /opt/ros/noetic/setup.bash
PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/tools:$PWD/ROS1/build/ROS-TCP-Endpoint/src:$PYTHONPATH" \
  /usr/bin/python3 -m unittest discover -s ROS1/tests -b
```

Host Python skips ROS-dependent checks. For Unity changes, compile in the editor,
then run ROS and Unity together and inspect physical pickup and placement.

## Teammate checkout readiness

On 2026-12-05, a fresh shallow clone of GitHub's `feat/depth-avoidance` at
`8feaa3d` downloaded all 900 tracked files, including both saved scenes, the
detector checkpoint and both LFS-hosted README images. No local build workspace,
Unity cache or untracked asset was copied into that checkout. The model checksum
passed; all 699 tracked Unity asset/metadata files were present, each asset had
its `.meta`, and the Unity/ROS display-map JSON files were identical.

The initial clone warned about 126 imported binaries stored directly in Git
while `.gitattributes` selected LFS for them; `git lfs fsck` reproduced that
pointer mismatch. Narrow storage exceptions for the warehouse binary extensions
and bundled TMP font fixed it without changing asset bytes or rewriting history.
In the disposable checkout, committing the corrected attributes and forcing a
full index checkout produced no pointer warnings, `git lfs fsck` passed and Git
status was clean. The documentation cleanup removes two completed plan files;
their retained evidence is indexed above and below.

Static asset-reference inspection found three existing unresolved GUIDs: two in
HDRP's obsolete diffusion-profile list and one in saved `_albedo2` entries in
imported materials. The project's corresponding shader graphs do not expose
that property. These references were left unchanged; no missing scene/script
asset GUID was identified after accounting for restored Unity packages. This is
a repository/dependency audit, not a new Unity import, compilation or rendering
test. No new setup installation or ROS/Unity mission was run.

Branch selection, member-specific setup and the later scene/map handoff are in
[team checkout and scene handoff](setup-and-troubleshooting.md#team-checkout-and-scene-handoff).
The original documentation consolidation retains all 13 dashboard acceptance
rows below. Local Markdown file/anchor checks and `git diff --check` passed.

## Dashboard acceptance

This is the historical 2026-12-05 dashboard acceptance record, consolidated from
the completed implementation plan. The original targets and measured/unmeasured
results are preserved. It predates the course-atlas presentation redesign; see
[UI review](human-review.md#course-map-presentation--latest-changes) for that
separate work. The physical delivery used 0.5 m/s access/carry.

### Acceptance criteria and results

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

The full physical delivery preceded the final freshness/collection-coverage,
WebSocket slot, lintel display and orientation-helper corrections. Affected tests
and Unity/navigation fixtures covered those changes. Later observer fixes ensured
delivery confirmation is retained without a viewer, invalid workflow metadata
cannot replace accepted state, and motion is measured again after a telemetry
gap. All 19 affected dashboard tests and Pyright passed afterward; no second full
delivery or complete expanded suite was run after those final fixes.

Raw dashboard evidence is indexed by
`ROS1/build/dashboard-verification/EVIDENCE.md`. The directory is ignored and is
not included in a Git clone. No controlled dashboard-on/off GPU/frame-time or
mission-overhead claim follows from the successful delivery.

## Historical runtime results

| Workflow / configuration | Recorded outcome | Detailed source |
| --- | --- | --- |
| Combined delivery, 0.5 m/s access/carry | Final physical passes in 243.776 s and 259.409 s; real attachment, contained/settled detached delivery, no reported contact | [Findings](FINDINGS.md#final-acceptance-results) and [completed performance record](plans/completed-delivery-performance.md) |
| Dashboard-observed combined delivery, 0.5 m/s | 243.090 s physical pass; dashboard mission 239.742 s and navigation 204.547 s have different start boundaries; distance 90.72 m was partial | [Dashboard acceptance](#dashboard-acceptance) |
| Original MainWarehouse delivery, 0.5 m/s carry | Physical pickup, carry, release and settled placement; carry approximately 110 s within its 120 s limit | [Unity historical fixtures](../Unity/TWO_WAREHOUSE.md#repeatable-verification) |
| Original MainWarehouse resource probe, 1 m/s | One existing delivery completed with GPU inference and a temporary extra camera/inference load; not a depth-avoidance or large-course validation | [Feasibility report](avoidance-feasibility.md) |

### Navigation-only recorded results

Two historical unloaded runs at 2 m/s requested speed arrived with zero final
reported error and no reported contacts in 152.1 s and 151.4 s; earlier 1 m/s
runs took approximately 187–206 s. [Depth-motion evidence](depth-motion.md#navigation-only-integration)
records the conditions. The later [smoothness report](navigation-smoothness.md)
retains its separate 112.5 s result, rendered/headless differences and unresolved
recording slowdown. These results do not establish loaded delivery or repeatable
collision-free operation after subsequent changes.

Current manual 2.0 m/s delivery success is the author's report documented under
[README illustrations](#readme-illustrations). Dynamic obstacles, other layouts,
repeated delivery cycles, automatic failure recovery and a rebuilt standalone
delivery player remain outside the recorded acceptance.

## Documentation maintenance

The 2026-12-05 documentation audit compared current speed settings, launcher
composition, observer/server behavior and sensor contracts with the source.
The completed README plan was removed; dashboard acceptance moved here and its
unneeded implementation-plan text was deleted. Current commands live in
[operations](operations.md), contracts in [architecture](architecture.md), and
source/test lookup in [project_context.md](project_context.md).
No production code or scene was changed and no new mission or runtime test was
run for this audit.
Local Markdown links/anchors and `git diff --check` passed. All 13 original
dashboard acceptance rows were retained unchanged during the merge.

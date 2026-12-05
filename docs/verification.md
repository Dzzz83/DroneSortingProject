# Verification and recorded results

This reference preserves dated checks and physical evidence moved from the
README. Historical results apply to their recorded source/configuration. The
project author's successful manual 2.0 m/s test is recorded separately below.
Source paths and shell commands are relative to the repository root.

## README illustrations

Captured on 2026-12-05 from the actual project, based on commit `6ff3313` with the
current working-tree configuration: 2.0 m/s access/carry and controller ceiling.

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

## Checks

Latest recorded verification is from **2026-12-05**: the complete Noetic suite
passed **394 tests, no skips**, before the final dashboard observer review. All
**19 affected dashboard tests** passed after its three regression fixes; the
entire expanded suite was not rerun afterward. Pyright reported zero diagnostics.
Python parsing, shell/JavaScript syntax, Unity compilation/fixtures and two nearby
physical navigation arrivals/reset also passed. A full ROS/Unity delivery with
the dashboard passed in **243.090 s** before the final observer-only fixes. See
[dashboard acceptance and provenance](plans/completed-course-dashboard.md#acceptance-criteria-and-results)
for time boundaries, measurements and remaining verification limits.

The later course-atlas UI was checked with recorded data at presentation and
narrow browser sizes. During the pre-push documentation check, all **19 dashboard
tests passed on host Python 3.14** after updating the HTTP page-identity assertion
for the new title. That is a metrics/transport check, not a new Noetic or physical
mission result. A fresh `run_typecheck.sh` attempt failed before Pyright started:
Distrobox could not enter Noetic because `newuidmap` reported `Could not set caps`.
The earlier Noetic results above remain historical; the full suite, Unity compile
and ROS/Unity mission were not rerun in this documentation check.

Earlier performance-task acceptance on 2026-12-04 passed **376 Noetic tests, no
skips**, zero type diagnostics, parsing of its 10 changed Python files, Unity
checks and two full source Editor Play Mode + ROS deliveries in **243.776 s** and
**259.409 s**.
[FINDINGS.md](FINDINGS.md#implementation-verification) owns the final
performance evidence and verification limits.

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
GitHub Actions runs the same static-check setup and command on pushes and PRs;
the workflow itself must execute remotely before its result can be claimed.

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

## Dashboard acceptance

Dashboard verification on 2026-12-05 included a fresh full combined ROS/Unity
physical pass in **243.09 s** with real attachment, contained/settled detached
delivery and no reported contact. Its dashboard mission clock was **239.74 s**
(a different start boundary), carry navigation **204.55 s**, and sampled distance
**90.72 m**, explicitly partial after a startup telemetry gap. Observed HTTP
snapshot source-age p95 was **0.111 s**; this is not browser paint latency.
The complete Noetic suite passed **394 tests with no skips** before the final
observer review; all **19 affected dashboard tests** passed after its three
regression fixes. Pyright reported zero diagnostics, and shell/JavaScript syntax
checks passed. Two nearby physical
navigation arrivals with a reset and frozen timing also passed.
Focused Unity checks covered coordinates, camera independence, layout and reset.
The 15-minute synthetic 20 Hz metrics fixture held at 4,999 display vertices,
measured 0.019 ms p95 sample processing and produced a 67,526-byte final snapshot.
These are fixture/observer measurements, not a controlled GPU or mission speedup
comparison. Final evidence and verification limits are indexed in
[dashboard acceptance record](plans/completed-course-dashboard.md#acceptance-criteria-and-results); raw local evidence is under
ignored `ROS1/build/dashboard-verification/`.

The subsequent presentation redesign was checked in the browser at 1920×1080,
1280×720 and narrow widths, using the existing recorded delivery preview.
Map controls and empty/stale/layout-mismatch/long-status fixtures were checked;
JavaScript syntax passed. Successful browser full-screen entry and a new live
ROS/Unity flight were not verified by this UI-only work.

## Historical runtime results

The implemented combined demo performs one ROS-controlled course delivery: travel to the package,
pick it up, navigate the obstacle course, then release it at the designated position
in B and confirm physical placement. The launchers expose the existing separate
workflows plus `--course-delivery`, with optional dashboard flags for combined
delivery and navigation. Its ROS graph and physical confirmation logic
are implemented, with measured loaded geometry and live loaded route approvals.
Two pre-performance-fix autonomous ROS/Unity deliveries passed on 2026-12-04, in
21 min 42 s and 24 min 9 s. Both recorded real pickup, final release inside B,
a detached stationary package and no reported collision. These runs used source
Editor Play Mode; a rebuilt standalone player has not been verified. See
[physical evidence](human-review.md#physical-testing-on-2026-12-04).
The new mission requires Unity's `delivered` feedback; the original demo keeps
timer-based settling.

**Performance fixes passed acceptance:** two fresh full deliveries now take
**4 min 4 s** and **4 min 19 s** at the same 0.5 m/s requested speed. Both verified
real pickup, contained/delivered release in B, a detached stationary package and
no reported contact. Start-envelope coverage HOLD was zero in both runs; expired
READY time was 0.65%/1.05%, and scan p95 was 3.79/3.68 s. Coordinated views,
batched/bounded map integration, shared evidence grids and capture/planning overlap
remove the major waits while preserving safety limits. See
[findings and evidence](FINDINGS.md#implementation-verification),
[review files/functions](human-review.md) and
[completed plan](plans/completed-delivery-performance.md).
Performance-task verification on 2026-12-04 passed 376 Noetic tests, zero type diagnostics, Python parsing,
Unity compilation/focused checks and both physical acceptance runs.

The dashboard is implemented and has a separate file/function review section in
[the review guide](human-review.md#live-course-dashboard--separate-task-2026-12-05).
Its 2026-12-05 full physical delivery passed in 243.090 s; that run was not a
controlled dashboard-on/off overhead comparison. Later observer fixes passed
targeted tests, as described in [verification](#checks).

The warehouse delivery profiles and navigation-only workflow share one motion
controller. The course defaults to ROS control; spectator
cutaways affect only the viewing camera, preserving sensor geometry and colliders.
General route planning, repeated deliveries and automatic recovery are unfinished.
This branch includes the forward depth sensor and a live local-map node.
The opt-in navigation-only launch uses six-direction physics-depth observations,
full-envelope clearance and three-dimensional observed-space goal selection.
Clearance checks cover every change in voxel overlap along a segment, including
brief diagonal corner crossings; occupied and unknown cells remain blocked.
Historical A-to-B runs passed with different obstacle detours, accurate final
arrival and no reported contacts. Those runs excluded package detection,
pickup and dropoff and preceded the latest controller/mission refactors.
The [2026-10-28 regression checks](navigation-smoothness.md#review-fixes-verification-2026-10-28)
include another exact rendered A-to-B arrival and a headless trial stopped by
a contact near B. The headless contact remains unexplained; these results do not
establish repeatable collision-free navigation.
Earlier original MainWarehouse ROS/Unity runs completed physical pickup, carry,
release and settling inside the destination zone at a carry speed of **0.5 m/s**. Carry took
about 110 seconds in each run, within the 120-second limit. Those checks cover the
saved route at that speed.

A later [laptop AI feasibility probe](avoidance-feasibility.md) completed one
existing delivery at 1 m/s with GPU package inference and a temporary forward
camera/inference load stage. The package was recorded released and stationary
inside the destination. This qualifies a lightweight perception prototype in the
original MainWarehouse scene; it does not validate obstacle avoidance or the later
larger course. The probe did not change the saved scene or supported demo configuration.

The controller retains its command trajectory between feedback updates and waits
if commands would lead Unity's reported position by more than `maximum_command_lead`.

| Symptom | Check |
| --- | --- |
| Missing camera data before Play | Expected; press Play. If it persists, check Game view and Unity Console |
| Mission fails or holds | Read terminal guidance reason, `monitor.log`, ROS logs and Unity Console; stop Play and restart |
| Unity/Python missing, occupied ports, slow startup | [Setup and troubleshooting](setup-and-troubleshooting.md) |

Each run prints `ROS1/build/camera-demo-*/`. Logs separate Unity (`unity.log`),
inference (`detector.log`), mission (`monitor.log`), build (`build.log`) and ROS
(`ros-logs/`). The next launch removes completed runs, preserves live logs, and
moves Unity recovery scenes to `Unity/UserSettings/SceneBackups/`. Keep
`Unity/Library/` to avoid full reimports. Save intentional edits before restarting.

## Navigation-only recorded results

Two historical ROS/Unity runs at **2 m/s requested speed** reached B
with zero final reported position error and no reported contacts, in **152.1 s**
and **151.4 s**. Earlier 1 m/s runs took approximately 187–206 s and also verified
stopping and recovery when mapper approvals expired. Clearance, freshness and
command-lead limits are unchanged. Actual travel includes sensing holds and
detours, so requested speed is not the average speed. These results cover the saved static course and unloaded drone;
those navigation-only results do not establish loaded delivery. Combined delivery
results are in [historical runtime results](#historical-runtime-results); dynamic
obstacles remain unverified.
[Detailed verification](depth-motion.md#navigation-only-integration).

## Navigation demo: smoother ROS-approved motion (opt-in)

Run `bash ROS1/scripts/run_navigation.sh`, then open `TwoWarehouseDelivery` and press Play.
This supported navigation launcher opts into `/drone/approved_trajectory` (short
ordered segments, reset identity, expiry and STOP). Unity acknowledges stopped motion and its
actual ROS position on `/drone/trajectory_status` before each restart. Legacy
point commands and package actions keep their existing interfaces. Pending STOP
packets are retried every 0.25 s with the same sequence number until a fresh,
matching acknowledgement arrives; no movement is issued while waiting.
The controller can also use the same executor for precise package positioning
when smooth depth execution is configured; the default package launcher does not
enable that configuration. The separate combined profile passed two full physical
deliveries in Editor Play Mode, as recorded in the current status above.
Navigation pauses the unused package camera through
`/drone/camera/enabled` (`std_msgs/Bool`) and uses physics-only forward depth,
with no synthetic RGB;
Navigation requests approvals at 50 Hz; legacy control remains at 20 Hz.
Unity reports applied pose after movement, nominally every 0.05 s, retaining
fractional frame time instead of discarding it. See
[`docs/navigation-smoothness.md`](navigation-smoothness.md) for safety and verification.

Historical smoothness verification: all 224 Python tests passed, and the user confirmed
Unity compiled the follow-up changes. That full A-to-B run arrived in 112.5 s with zero
reported final error and no reported contacts, versus 184 s in the previous review
run. Later rendered/headless outcomes are recorded in the 2026-10-28 section of
the linked report. These results do not verify the latest refactor, continuous
2 m/s or fully smooth rendering.

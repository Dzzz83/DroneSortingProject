# Combined delivery slowdown: measured findings

Historical moving-camera report: runtime results recorded 2026-12-04;
scope clarified on 2026-12-06. These passes used relocating camera viewpoints.
The current combined profile uses fixed LiDAR + package-camera depth and fails
its coverage gate; see [current limitations](LIMITATIONS.md) and
[latest checks](verification.md#fixed-sensor-timing-and-yaw-gate--2026-12-06).
**The performance plan is implemented and accepted.** Two
fresh final autonomous ROS/Unity deliveries took **243.776 s (4 min 4 s)** and
**259.409 s (4 min 19 s)**, compared with the original 21–24 minute baseline.
Both met all physical and timing criteria at unchanged 0.5 m/s requested speed,
measured envelopes and safety limits. See [implementation verification](#implementation-verification)
for the complete evidence, development failures and remaining scope limits.

## Pre-fix physical baseline

The pre-performance-fix `--course-delivery` demo passed two fresh autonomous ROS Noetic/Unity
6000.6.0f1 source Editor Play Mode runs. Both observed real pickup, attachment
through carry, release inside B, a detached stationary package and no reported
collision. Functional acceptance passed for that baseline; the final performance results are below.
These baseline runs do not verify the new performance changes, a rebuilt standalone player, dynamic obstacles, other
layouts or general reliability.

| Run | Whole mission | Carry window from recorded guidance |
| --- | --- | --- |
| Trial 17 | 1301.798 s (21 min 42 s) | 1252.357 s |
| Trial 18 | 1448.959 s (24 min 9 s) | 1401.700 s |

[human-review.md](human-review.md) lists the runtime fixes after commit `96adbaf`,
their functions, physical results and verification.

## Diagnosis on 2026-12-04

This section describes the pre-fix code and saved baseline recordings. Current
scan scheduling and map processing are described under
[implementation verification](#implementation-verification).

### 1. Coverage holds dominate; these are not occupied-obstacle holds

The following mutually exclusive categories use the latest received planner status,
its actual approval deadline and an explicit missing-telemetry category:

| Carry wall-time category | Trial 17 | Trial 18 |
| --- | ---: | ---: |
| HOLD: `start_envelope_not_observed_free` | 770.827 s (61.5%) | 928.349 s (66.2%) |
| Latest READY approval has expired | 83.188 s | 91.161 s |
| HOLD: `map_stale_observation` | 4.925 s | 7.482 s |
| Fresh READY approval available | 391.490 s | 372.240 s |
| No recent recorded planner status | 1.927 s | 2.468 s |
| Total | 1252.357 s | 1401.700 s |

All 2927/3439 start-envelope HOLD messages respectively report **zero occupied
cells and zero out-of-map cells** in that envelope. Their unknown-cell counts
have medians 28/30 and maxima 104/105, among roughly 1700–1800 envelope cells.
About 99% of their repeated unknown-cell observations are below the acquisition
camera. These are counts across messages, not distinct missing cells or percentages
of time. They localize the problem near the lower loaded volume without proving
that every hole is a package shadow. Zero occupied cells is not proof that the
surrounding unknown space is physically safe.

The code path is explicit: [`LocalGoalPlanner.plan`](../ROS1/package/python/drone_sorting/mapping/local_goals.py)
builds [`ObservedClearance`](../ROS1/package/python/drone_sorting/mapping/clearance.py),
checks `volume_free(start)` and returns this HOLD before route search when any
part of the full envelope lacks free evidence. `MotionController._update_depth_command`
requests STOP for that HOLD. In trial 18, 925.980 of its 928.349 coverage-HOLD
seconds overlap Unity reporting stopped. This supports a direct operational cause
for the long waits, rather than an inference from one-second position samples.

### 2. Independent capture/view counters can starve complementary coverage

The producer and consumer advance different state:

- [`ForwardObstacleCamera.CaptureObservation`](../Unity/Assets/Scripts/Sensors/ForwardObstacleCamera.cs) selects the mount with
  `(sequence / 6) % 2`, the pixel-grid offset with `(sequence / 12) % 2`, and
  increments `sequence` on **every capture**, including captures later discarded.
- [`DepthMappingNode.process_once`](../ROS1/package/python/drone_sorting/mapping/live_mapping.py) advances the six-direction heading only after
  integrating a view. After planning it clears captures queued during processing,
  installs the next acquisition barrier and requests the next heading.
- `ForwardObstacleCamera.ReceiveHeading` immediately allows capture when the
  heading changes, but the camera also takes another capture after 1/6 s if
  processing has not finished. That second capture consumes the variant counter
  even when ROS discards its data.

A 60 s deterministic scheduling reproduction varies only the processing interval.
At 0.125 s per accepted view, all six directions receive both mounts and both grids.
At 0.20, 0.25 or 0.30 s, two captures occur per accepted heading: accepted sequence
numbers advance by two. After six directions the sequence advances by twelve, so
**each direction repeatedly gets the same mount**, receiving only two of its four
mount/grid combinations. Arbitrarily many sweeps cannot recover the missing mount
under that fixed cadence. This is a scheduling counterexample, not a Unity mission
or a measurement of real ray coverage.

The actual recordings support this mechanism: accepted direction/mount pairs have
long recurrence gaps. In trial 18, their p95 gaps range from 9.23 to 12.91 s; the
longest is 59.66 s for the ROS Y+ corner mount. Trial 17 maxima reach 34.62 s.
These gaps exceed the **six-second** evidence lifetime. Recurrence is measured
from actual camera/root poses and acquisition stamps in planner diagnostics, not
requested headings. Different views can overlap, so a missing pair does not imply
that every cell it could see must expire. Raw pixel-grid identity was not recorded.

**Conclusion:** counter coupling is a demonstrated scheduling defect and a strong
explanation for intermittent incomplete loaded coverage. The recordings establish
coverage starvation, but cannot assign an exact fraction of HOLD time to this
counter defect versus genuine occlusion, sparse-ray holes or evidence expiry.

### 3. Processing cost limits scans and usable approval windows

Trial 18's recorded per-update wall-time measurements:

| Stage | Mean | p95 |
| --- | ---: | ---: |
| Camera acquisition stamp → synchronized ROS bundle | 3.98 ms | 8.67 ms |
| Pending inbox wait | 0.33 ms | 0.22 ms |
| Map integration | 121.52 ms | 249.32 ms |
| Evidence snapshot/counts | 52.54 ms | 85.40 ms |
| Local planning, including clearance construction | 39.96 ms | 62.63 ms |
| Clearance diagnostics | 2.88 ms | 4.18 ms |
| Observation age when approval/status publishes | 223.95 ms | 356.92 ms |
| Publication → bag receipt, estimated | 1.84 ms | 3.99 ms |

The mean pending wait exceeds p95 because of rare long outliers. Stage times are
nested inside the pipeline; they must not be added to HOLD seconds as independent
delays. Processing is serialized before the next heading request. Actual planner
publication gaps average 268 ms (about 3.73/s), versus configured 8 Hz; trial 17
averages 262 ms (3.82/s). This is a throughput shortfall, not evidence that the
parameter was ignored. Integration plus snapshot, planning and diagnostics average
about 217 ms in trial 18, already longer than the camera's 167 ms repeat interval.
That makes the two-captures-per-heading scheduling counterexample relevant.

All 1760 trial-18 READY messages were still fresh at recorded receipt, but the
latest READY approval was expired for about 91 s before its replacement. It was
fresh for only 372 s of carry. Current map/plan ages, transport allowance and queued
execution further constrain command admission; not every fresh READY instant can
produce movement. Repeating all 24 direction/mount/grid variants at 3.73 accepted
views/s would itself take about 6.4 s, so fixing the counters alone does not
establish sufficient refresh within the existing six-second history.

Trial 17 records 1076 distinct explicit STOP commands and 1075 restart movement
messages during carry. Trial 18 did not record the command topic; it shows 1295
separate stopped sequence identities in executor feedback. Those identities include
STOP acknowledgements and possible automatic rejection/expiry stops, not 1295
proven explicit STOP requests. While a READY approval was fresh, the executor
still reported stopped for 118.101/103.507 s in trials 17/18. This overlap is
**not fully attributed**: handshake latency, re-anchoring, route matching,
insufficient execution windows and rejected/empty queues require finer evidence.
`stopped: false` means restart is not required; it does not prove a nonempty queue.

### 4. Low requested speed contributes, but does not explain the waits

The carry guidance requests 0.5 m/s throughout both recordings, apart from one
zero-speed transition message per run. In the coherent-request depth path,
`MotionController._apply_movement_request` assigns that speed directly; the
`enable_dynamic_speed` flag does not invoke the separate heuristic speed logic.
There is no recorded sustained mission-request speed reduction below 0.5 m/s.

The sampled carry paths are 85.24/85.68 m, using roughly 20 Hz position feedback.
At uninterrupted 0.5 m/s those distances take about 170–171 s, compared with actual
1252–1402 s carry. This is a reference calculation, not a safely achievable route
or simulated-time measurement. Detours, short segment execution and necessary
stops remain. The fourfold lower request than historical 2 m/s navigation matters,
but cannot explain roughly 13–15.5 minutes of explicit coverage HOLD.

Package RGB/YOLO, rendering and host contention could affect processing cost, but
no controlled load comparison or frame/CPU/GPU recording exists. They are not
established root causes. Likewise, no matched current unloaded baseline was run.

## Recorded time breakdown and comparison limits

The earlier one-second observer analysis remains valid at its lower resolution:
trial 18 starts CARRY around 37.980 s, starts LOWER around 1439.343 s and finishes
at 1448.959 s. About 861 s of intervals ending in CARRY have less than 1 cm net
3D displacement. The whole-mission sampled polyline is about 94.3 m. These differ
from higher-rate carry-only distances and exact bag phase boundaries by design;
sampled stillness must not be relabelled as a particular planner/controller reason.

The recorded moving-view combined deliveries used unloaded/carried envelopes
`[1.55,1.55,1.26,0.772]` / `[1.55,1.55,1.51,0.772]`, package camera/YOLO, 0.5 m/s
travel and source Editor Play Mode with the verifier requesting 30 FPS/no VSync.
Envelope order is ROS X/Y half-extents, below root and above root in metres.
The separate navigation-only profile uses an unloaded envelope and pauses package-camera
capture; it runs no YOLO. Historical 112–152 s unloaded flights include different source/sensor/runtime
conditions and requested speeds up to 2 m/s. They are context, not a matched target.
The 1800 s carry timeout permits slow completion; it is not a performance fix.

## Evidence, reproduction and verification

Original local evidence is under ignored `ROS1/build/course-delivery-verification/`:
`trial17-stopped-status.jsonl`, `trial18-status.jsonl`, `unity-trial{17,18}.log`,
`launcher-trial{17,18}.log` and **both** `trial{17,18}.bag.active` files. Copies of
both bags were reindexed successfully; originals were not overwritten. Trial 18's
copy contains 101717 recovered messages spanning the full carry window. Trial 17's
copy contains 762475 messages and kept recording for over three hours; analysis
filters first CARRY → first later LOWER, excluding post-mission idle recording.
The last unfinished bag chunk can be lost in recovery; no claim of byte-complete
telemetry is made. Raw navigation depth images and Unity frame timing are absent.

Retained reproducible diagnostic artifacts in the same evidence directory:

- `slowdown-analysis/analyze_recording.py`: `read_streams`, `account_time`, `analyze`.
- `slowdown-analysis/trial17.json` and `trial18.json`: timing, clearance and scan summaries.
- `slowdown-analysis/reproduce_scan_schedule.py`: bounded counter-coupling reproduction.

In a Noetic shell, copy each original to a temporary `.bag` path. Recover the copy
with `rosbag.Bag(copy_path, 'a', allow_unindexed=True)`, exhaust `reindex()`, then
close it. Run `/usr/bin/python3` with `analyze_recording.py`, the recovered path and
an output JSON path. Run `reproduce_scan_schedule.py` with the same interpreter.
These are local evidence artifacts, not tracked runtime tools; a Git clone does
not include them or the recordings. The launcher removes completed `camera-demo-*`
run directories; preserve evidence before another launch.

Analysis uses bag receipt wall time; approval expiry is
`min(plan_stamp + 0.35, observation_stamp + 0.5)`. It holds the latest planner/
executor reports until the next report, caps their availability at 0.5 s, splits
at expiry/report boundaries and classifies each resulting interval by its midpoint.
The two state-accounting totals are asserted to equal the carry window. Transitions
are limited by publication/receipt latency; unobserved time stays explicit. These
measurements do not reconstruct Unity simulated time, controller decisions between
reports or exact continuous path length.

Both baseline bag analyses ran successfully in the configured Noetic interpreter;
accounting conservation assertions passed. The bounded scheduling reproduction
passed its fast/slow cadence assertions. No new full mission, Unity compile or
production test/typecheck was needed: runtime source/configuration was unchanged.
Previously recorded 367 Noetic tests, zero type diagnostics, focused Unity checks,
38 physical fixture assertions and two successful physical deliveries remain the
functional baseline, not new performance verification.

## Action selected after diagnosis (subsequently completed)

The diagnosis selected progression based on accepted mount/grid requests while
preserving acquisition timestamps, physical occlusion, measured envelopes and all
safety limits. The sequence was to check real loaded coverage in a short fixture,
profile processing if refresh still exceeded six seconds, then run regression
checks and two full physical deliveries under the
[acceptance criteria](plans/completed-delivery-performance.md#acceptance-criteria-and-results).

The diagnosis identified the dominant operational delay and a reproducible
scheduling defect. The completed implementation and verification follow below. Exact
attribution of every original hole and rendering/detector cost remain unresolved.

## Implementation verification

Implemented mapper-owned direction/mount/grid requests with session/reset identity
and exact-acquisition capture metadata. Unity repeats a requested view across extra
captures. ROS validates its pose/grid and advances after integration. Old responses
are discarded without revoking an existing fresh approval. With explicit identities,
the next capture can overlap planning while the bounded inbox retains only the
newest matching acquisition; age checks include the full pending wait.

Map integration now batches duplicate surface uncertainty voxels, stops free-ray
traversal at the existing map boundary and avoids temporary Python lists per voxel.
The worker now builds a fresh read-only `EvidenceGrid` once per query time and
shares its free mask with clearance. This avoids materializing a sparse state
dictionary and converting it straight back to a dense grid. Independent timestamp
checks, unknown/occupied priority, snapshot ownership and exact clearance prefixes
are compared against the existing sparse implementation in regression tests.
No envelope, sensor ray, evidence age, requested speed, timeout or motion-authority
limit was relaxed. Executor status adds queue length/distance, applied distance,
simulation time and the cause of a stopped state. Optional worker CPU profiling
is off by default; profile runs are not timing acceptance evidence.

Evidence under `ROS1/build/course-delivery-verification/`:

| Check/run | Result and limit |
| --- | --- |
| `unity-perf-focused.log`, `unity-perf-focused2.log` | Unity compiled; existing spectator, physical-depth and executor checks plus coordinated request checks passed. |
| `coverage-coordinated-1/`, `unity-perf-coverage.log` | Real gripper attachment; 384 calibrated captures at four saved slow-section poses. Coordinated scans had zero unknown/occupied envelope cells after each full cycle. Matched legacy scheduling retained 126, 83, 70 and 126 unknown cells respectively. Fixed sensing fixture, not autonomous delivery. |
| `coverage-before-optimization.json`, `coverage-bounded-rays.json`, `coverage-column-tuples.json` | At pose 2, offline coordinated integration mean fell from 47.10 ms to 25.27 ms after batching/bounded traversal, then 19.47 ms after removing temporary row lists. Live workload differs. |
| Reference comparison against the task-start mapper | Every cell's independent free/occupied timestamps, map bounds and expiry states matched across 192 real coordinated captures after the batching/boundary changes. |
| `perf-short1-status.jsonl`, `perf-short.bag`, `unity-perf-short.log` | Failed development capture: initially compared producer capture counter to ROS-assigned Header.seq. Valid views were rejected and travel held. Corrected to exact timestamps plus explicit metadata identity; independent-counter regression added. |
| `perf-short2.bag`, `perf-short2-status.jsonl`, `perf-short2-summary.json` | 120 s bounded autonomous capture: real pickup, attached/contact-free partial carry. Zero coverage HOLD in 73.844 s carry; 12.285 s expired READY and 4.692 s old-view mismatch HOLD. Scan recurrence mean/p95 6.30/7.20 s. No full delivery claim. |
| `perf-short3.bag`, `perf-short3-status.jsonl`, `perf-short3-summary.json` | After first optimizations: zero planner HOLD in 85.830 s carry; 9.773 s expired READY; 19.67 m sampled carry travel; scan recurrence mean/p95 5.58/6.13 s. Still missed timing targets, so full missions were deferred. |
| `unity-perf-profile.log`, `live-mapping-cpu.pstats` | 30 s worker CPU profile, with profiling overhead. Confirmed traversal/storage/evidence/clearance costs. No CPU quota or slow small-BLAS operation found in focused environment checks; other applications were left untouched. |
| `perf-short4.bag`, `perf-short4-status.jsonl`, `perf-short4-summary.json` | Final bounded pipeline: 83.171 s carry, 29.15 m sampled travel, zero coverage HOLD, 1.145 s expired READY (1.38%). Full scan recurrence mean/p95/max 3.53/4.01/4.19 s. Short timing gates passed, enabling full acceptance runs. |
| `perf-final1.bag`, `perf-final1-status.jsonl`, `perf-final1-summary.json` | Pre-grid development full run: physical pass in 343.710 s, real contained/settled delivery and no reported contact. Zero coverage HOLD, but expired READY was 7.28% and scan p95/max 4.90/7.07 s. Those timing gates failed; this is not final performance acceptance. Repeat setup was stopped before Play to fix snapshot cost. |
| `coverage-grid-evidence.json` | At the same recorded pose, clearance setup fell from about 15.48 ms to 1.18 ms using the shared grid; grid construction averaged 19.91 ms. No live timing claim from this replay. |

Bounded observer runs end with `bounded_capture_complete`, not COMPLETE or a
physical-delivery pass. Short-run analyses end at the last physical feedback,
excluding ROS messages produced after Unity exits. The final shared-grid short capture and both fresh full runs subsequently passed
all acceptance criteria, as recorded below.

Performance-task checks: 376 Noetic tests passed, zero type diagnostics. Reference geometry
tests cover surface margins, self returns, occupied priority, expiry, bounds and
outside-origin ray traversal. Request tests cover all 24 views, duplicates,
independent header counters, out-of-order timestamps, wrong poses/grids, resets,
delayed responses, expiry and a fresh next view arriving during planning.

### Final acceptance results

| Measure | grid-final1 | grid-final2 |
| --- | --- | --- |
| Whole delivery | 243.775571448 s | 259.408548193 s |
| Carry | 199.449937820 s | 214.749829292 s |
| Sampled carry path | 79.84 m | 81.14 m |
| Start-envelope coverage HOLD | 0 s | 0 s |
| Expired READY | 1.297 s (0.65%) | 2.261 s (1.05%) |
| Full scan recurrence mean / p95 / maximum | 3.19 / 3.79 / 4.07 s | 3.20 / 3.68 / 4.27 s |
| Physical result | COMPLETE, passed, detached, delivered/contained, zero package velocity, no reported contact | Same |

The final shared-grid short capture (`perf-grid-short*`) had zero coverage HOLD,
0.20% expired READY and scan p95/max 3.30/3.64 s. Only after those short gates
passed did `run_grid_acceptance.sh` execute the two fresh full runs. Its final
marker is `TWO_FINAL_DELIVERIES_ACCEPTED`; it checks all plan thresholds and
physical outcomes, retains recordings and verifies the source manifest.

Final artifacts under `ROS1/build/course-delivery-verification/` are
`perf-grid-final{1,2}.bag`, matching `-status.jsonl`, `-summary.json` and `-analysis.log`,
`unity-perf-grid-final{1,2}.log`, `launcher-perf-grid-final{1,2}.log`, and
`perf-grid-source.sha256`. Bags were finalized by orderly recorder shutdown.
`slowdown-analysis/analyze_performance_run.py` reproduces both full and bounded
summaries; `compare_map_implementations.py` and `perf-baseline-depth-map.py` retain
the map-equivalence reference. These are ignored local evidence, not clone contents.

Both final runs used Unity 6000.6.0f1 source Editor Play Mode, 30 FPS/no VSync,
ROS Noetic/Python 3.8/NumPy 1.17.4 and the same final settings. No speed, timeout,
clearance or freshness limit was increased. A rebuilt standalone player, dynamic
obstacles, other layouts and general reliability remain unverified. Background
applications were not controlled; historical timing differences are not a precise
per-component speedup experiment. The direct view/coverage fixtures and preserved
map equivalence establish the specific fixes independently of those comparisons.

Final verification: 376 Noetic tests passed with no skips, zero type diagnostics,
all 10 changed Python files parsed, and Unity compilation/focused checks passed.
Same-agent self-review covered protocol/reset/ordering, explicit ownership,
immutable snapshot data flow, duplication and scope. Corrected independent ROS
header-counter handling and misleading running-state stop diagnostics during
implementation. All task-owned services were confirmed stopped.

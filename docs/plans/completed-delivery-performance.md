# Combined-delivery performance plan — completed

Updated 2026-12-05; runtime acceptance recorded 2026-12-04.
**Status: implemented and accepted.** This archived plan was moved from
`docs/PLAN.md` on 2026-12-05; it is not a queue of unfinished tasks.
[FINDINGS.md](../FINDINGS.md) owns the diagnosis and measurements;
[human-review.md](../human-review.md) maps files/functions. Acceptance applies to
the former moving-camera sensing arrangement. The current fixed-sensor profile
has not passed delivery; see [LIMITATIONS.md](../LIMITATIONS.md).

## Goal and baseline

Reduce the 21–24 minute combined course delivery without increasing speed or
weakening safety. The pre-fix missions took 1301.798 s and 1448.959 s. Missing
free-space evidence around the carried envelope dominated the waits; skipped
complementary views and processing delays were demonstrated contributors.

## Completed implementation

| Step | Result | Implementation/evidence |
| --- | --- | --- |
| Coordinate accepted views | Mapper-owned 24-view requests; repeat captures keep the requested mount/grid. Exact timestamps and session/reset/request identity reject obsolete acquisitions. | `interfaces/depth_scan.py`, `mapping/live_mapping.py`, Unity `ForwardObstacleCamera.cs`; scheduling regressions and coordinated sensor checks. |
| Verify physical loaded coverage | Real attached-package captures at four recorded slow poses produced complete envelope coverage after each coordinated cycle. Legacy scheduling left 70–126 unknown cells. | Unity `DepthScanCoverageVerification.cs`, `ROS1/tools/analyze_depth_coverage.py`; fixed fixtures are separate from autonomous acceptance. |
| Reduce measured processing/waits | Batched surface voxels, bounded rays, fresh shared evidence grids, capture/planning overlap and obsolete-response handling. Reference comparisons preserve evidence/clearance behavior. | `mapping/{depth_map,clearance,live_mapping}.py`; tests and preserved real-capture replay. |
| Accept the full workflow | Focused checks, type checking, Unity compilation/fixtures and two fresh autonomous deliveries passed. | [Final acceptance results](../FINDINGS.md#final-acceptance-results). |

Python module paths in the table are under
`ROS1/package/python/drone_sorting/`; full Unity paths and function responsibilities
are in the review guide.

## Preserved constraints

- Same saved course, real pickup/dropoff, one ROS mission/controller/endpoint and
  independent original package/navigation workflows.
- ROS coordinates: X/Y horizontal, Z up; metres and seconds. Navigation consumes
  sensor measurements, not course obstacle/package ground truth.
- Measured unloaded/carried envelopes, physical package occlusion, occupied
  priority and unknown/expired space blocking. Complete coverage means evidence
  for the full envelope and proposed swept movement, not just all camera angles.
- Six-second evidence lifetime; 0.5 s observation/request freshness; 0.35 s plan
  age; 0.25 m command lead; 0.2 s maximum segment TTL; reset-matched ordered
  execution and fresh STOP acknowledgement before restart.
- 0.5 m/s access/carry requests, controller ceiling and mission timeouts unchanged
  during performance comparisons. No additional sensor or replacement planner.

## Acceptance criteria and results

| Measure | Required | grid-final1 | grid-final2 |
| --- | --- | --- | --- |
| Whole autonomous delivery | ≤360 s each | 243.776 s (4 min 4 s) | 259.409 s (4 min 19 s) |
| Carry coverage HOLD | ≤10% | 0% | 0% |
| Carry expired READY | ≤5% | 0.65% | 1.05% |
| Full scan recurrence p95 | ≤4.5 s | 3.79 s | 3.68 s |
| Maximum full scan recurrence | <6 s | 4.07 s | 4.27 s |
| Physical outcome | Real pickup, attached carry, contained/delivered release in B, detached settled package, no observed contact | Passed | Passed |

Both runs used identical final source/configuration, Unity 6000.6.0f1 source
Editor Play Mode (30 FPS/no VSync), and ROS Noetic. Verification passed 376 Noetic
tests without skips, zero type diagnostics, Python parsing, Unity compilation and
focused physical/sensor/executor checks. Same-agent self-review was completed.

## Handoff and limits

Implementation is complete. Raw recordings, failed attempts and comparison limits
are indexed in FINDINGS.md; ignored evidence is not included in Git.
Standalone-player rebuilding, dynamic obstacles, other layouts and general
reliability were outside this acceptance. Future work requires a new task.
For another investigation, start with saved evidence and a bounded reproduction;
do not repeat long baseline missions without a specific missing measurement.

# Refactoring implementation and remaining acceptance

Status: **structural implementation and focused review complete; strict sensing
acceptance remains open**. The user agreed on 2026-12-10 to resume the original
plan without treating the single freshness failure as a block on all development.
This document is the refactoring completion record, not the active implementation
queue. [PLAN.md](PLAN.md) now owns the three-sensor warehouse delivery experiment; the
original-plan continuation below is historical.

## Relationship to the original plan

Original-plan development has resumed at configurable body-mounted capture and the
small physical test area (sensor-study step 2), with its first stationary
[capture/replay increment](sensor-study.md) implemented. Calibration, geometry, measured
response delays and stopping/admission gates must precede moving readiness.
The outstanding 0.5442 s sample against 0.5 s remains a failed timing check; it
has not been waived, repaired or superseded by a passing retry.

The user subsequently authorized original-plan implementation. Continue its
unfinished capture/phase/geometry work from PLAN; this record does not become a
new refactoring queue. The deferred heuristic navigation repair remains
separate; no autonomous force-driven warehouse mission is established.

## Implemented work and verification

The planned extractions below are implemented. Their former implementation
instructions are consolidated here; [architecture](architecture.md) explains the
resulting ownership and [project context](project_context.md) locates callers/tests.
Recorded results apply to the tested revision; none was rerun for this cleanup.

| Step | Implementation and evidence |
| --- | --- |
| 0 | Dirty source/configuration snapshot, HEAD, patch and file hashes saved under ignored `ROS1/build/refactor-verification/20261210-185543/`. Baseline: 495 Noetic tests pass without skips; configured type check has zero diagnostics; Unity baseline passes 414 deterministic assertions. |
| 1 | Shared numeric readers reused; mission setting composition extracted with original defaults, fallback and error contracts. Existing parameter/profile tests pass. |
| 2 | Pure `mapping/observations.py`; offline consumers migrated. New subprocess import check proves no ROS modules load. |
| 3 | Input no longer receives a node. Mapping worker owns integration/publication; input exposes live selection, decoding, commit and diagnostic methods. Existing scheduling tests plus failed-integration/order check pass. Six physical benches ran; one publication-age violation leaves strict freshness acceptance open. |
| 4 | Pure `PhysicalDelivery` and typed feedback/phase boundary; adapter retains locking and guidance calls. Existing transport cases plus pure same-tick release and pickup event-order checks pass. One real legacy delivery passes with physical attachment/release/containment and no collision. |
| 5 | `control/motion_node.py` selects `MotionController` or `PhysicsRos` before constructing transport. Invalid profile creates no graph. All six real ownership/expiry/reset benches pass. |
| 6 | `DroneRosFrames` and `FlightGeometry` extracted; existing MonoBehaviours/metas preserved. Unity compiles; 419 deterministic assertions pass, including five independent frame/basis checks. Baseline/final saved geometry reports are identical. Existing deprecation and lighting warnings remain. |
| 7 | `PhysicsVerificationSession` shares completion/restoration; fixture state reset, cancellation and setup/report failure paths are explicit. All 36 rendered trials and successive cancellation/assertion/report-failure cleanup probes pass. |
| 8 | Tested Python revision: 500 Noetic tests pass without skips; configured type check: zero errors/warnings. Ownership documentation is updated. A focused code review found and fixed typing and cleanup/report-order issues; task-only source diff review found no further concrete issue. Strict sensing timing remains unaccepted. Python 3.8 parsing, diff and cleanup checks completed; task-owned services and Editor were stopped at that checkpoint. |

## Preserved contracts

The restructuring preserved the following contracts. A later feature or safety
policy change needs its own implementation and verification; this record does
not authorize tuning, new navigation policies or a protocol migration.

- One selected motion coordinator owns command publication; execution state
  machines produce decisions/messages. Unity Rigidbody/PhysX alone integrates
  physics flight. Legacy immediate positions and approved trajectories retain
  their separate protocols and defaults.
- ROS linear `(X,Y,Z) = Unity (x,z,y)`, Z up; angular vectors use the negative
  swap. Attitude uses the established basis conversion, not component swapping.
- Existing topic names, message types, schemas, frame names, package actions and
  public mission-state sequence. Keep STOP/HOLD identities, reset/session identity,
  acknowledgement ordering, request expiry and ownership checks unchanged.
- Observation age 0.5 s, plan age 0.35 s and trajectory command lead 0.25 m.
  Keep physics command lifetime, wall-time expiry, simulation-time settling and
  five-wall-second stop limits as defined in the existing bench protocol.
- Unknown space blocks movement. Preserve measured ray endpoints, invalid/clear/
  self-return distinctions, package shadows and occupied evidence. Keep sampling,
  source-specific acquisition stamps and publication-age checks unchanged.
- Fixed input keeps five replaceable live slots, fair camera/LiDAR service,
  timestamp ordering within LiDAR, and publication opportunities after five
  captures or 100 ms between atomic integrations. No detached processing batch.
- Package attachment remains a separate dynamic body/joint in physics mode.
  Reset removes that joint before teleporting either body; release retains
  physical motion. Intended capture contacts remain narrowly scoped.


## Outstanding timing acceptance

The original timing requirement remains: three fresh loaded and three unloaded
final-version sensing benches, with the normal detector, all evaluated map and
publication ages within 0.5 s after five ready seconds and before intentional
reset; all four LiDAR sectors, no new rejected captures in those windows, and
passing loaded self-geometry/attachment checks.

Six physical benches pass. Five of six sensing runs meet the age requirement;
one unloaded publication reaches **0.5442 s** among **2,156 evaluated pairs**.
All sectors and loaded audits pass, with no new accepted-window rejections.
Two baseline-mapper comparisons pass at 0.3613/0.4491 s but do not explain the
outlier or settle regression attribution. Evaluation ends at the checker's last
velocity sample before RESET publication. Keep the failed run and its identity.
[Verification](verification.md#refactoring-checkpoint--2026-12-10) owns the full
result table and the unresolved outlier investigation.

The [freshness-budget research](research/sensing-freshness-budget.md) recommends
retaining 500 ms provisionally while deriving the eventual limit from regional
coverage, speed, clear space and measured response/stopping bounds. Research did
not validate a replacement value. No threshold or performance algorithm changed.
Development of capture/calibration can proceed, but a profile with unresolved
freshness or stopping/clearance evidence cannot claim moving readiness. The
existing timing failure must remain visible when comparing later revisions.

## Evidence, reproduction and recovery

Use the established Noetic commands in [verification](verification.md#checks)
and the [physics bench fixture commands](physics-flight.md#verification-and-remaining-gates).
For timing runs, keep one endpoint, one selected motion coordinator and one
intent source; run the normal sensor/detector workload without concurrent tests
or profiling. Record source/configuration identity, load, clocks, FPS, warm-up,
traces and failures. Reuse results only while their relevant conditions match.

Ignored `ROS1/build/refactor-verification/` retains:

- `20261210-185543/`: recoverable dirty starting tree, HEAD, patch and file hashes.
- `unity-baseline/`, `unity-frames/`, `unity-final/`: compile, deterministic and
  geometry evidence; baseline/final geometry is identical.
- `rendered-final/`: initial native GPU crash after low-memory warnings. Competing
  GPU load was observed; the root cause was not proved. `rendered-resume/` retains
  the subsequent passing 36-trial matrix.
- `lifecycle-resume/`: successive cancellation and injected assertion/report
  failure probes with state/settings restoration.
- `live-resume2/`: physical/sensing benches and the passing legacy delivery;
  `baseline-comparison/` retains the two mapper comparisons.
- Source identities, task patches and orchestration evidence. These are local
  ignored artifacts and will not accompany a clone.

The successful legacy delivery does not resolve historical route variability.
Earlier setup/permission failures and the initial crash are retained, not counted
as passing checks. Task-only source review and disposable-probe cleanup were
completed. Runtime process/settings cleanup was last verified at that checkpoint;
recheck mutable state before another run.

Recover relative to the dirty starting tree, never by restoring the checkout to
HEAD or deleting untracked physics work. Preserve Unity metadata, Flightmare
attribution, unrelated edits and stashes. Restore only task-owned changes after
checking for concurrent edits; stop only task-owned runtime processes.

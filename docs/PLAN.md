# Dynamic speed integration and overnight comparison

Planned only. **Merge all code before running any builds, tests, dry runs or
flights.** Keep the existing models and paused [training work](PLAN_A.md).
The comparison measures the effect of speed control on the combined system.
Both profiles use the same sensing, traffic and emergency recovery.

## 1. Prepare one integration PR

- Recheck branch tips and local changes. Create `feat/dynamic_speed` from
  `milestone3` (currently `de090ee`), which already includes the updated
  pedestrian timing and forklift speed recheck. Leave the detached worktree
  untouched. Open one draft PR targeting `feat/dynamic_speed` with the
  `origin/exp/PPO` changes (currently `ff9cdff`). Use a temporary head branch
  based on that tip for the additional benchmark work to preserve the original.
- Review the combined diff against the [contracts](ARCHITECTURE.md#data-flow-and-essential-contracts).
  Preserve the updated Unity scene and traffic scripts, occlusion, shared
  motion protocol, dynamic speed, emergency escape and Transformer fixes.
  Keep controller ownership, fresh loaded clearance, acknowledged STOP,
  intentional Wait and physical package checks. Reconcile both handoffs and
  plans, preserving the experimental recovery findings and this active plan.
- In `ROS1/tools/`, extend `run_benchmark.py` and `run_speed_trial.py` to
  schedule and explicitly launch both profiles. Include profile in trial
  names, IDs, frozen manifest, resume checks and settings. Verify the observed
  profile against the requested one. Keep existing constant-only usage working.
- Update `analyze_speed_trial.py` for shared dynamic segments, distinct from
  legacy `linear_speed_v1`. Check actual vector speed against the ceiling,
  allow valid slowing and holds, and retain constant-speed checks. Review
  `observe_speed_trial.py`, `verify_warehouse.py` and Unity's
  `WarehouseVerification.Begin` for assumptions and missing evidence.
  Group `analyze_benchmark.py` results by algorithm, profile and speed.
  Include regression tests and document the batch command and recovery steps.
- Review and merge into the integration branch. Record the merged SHA. Leave
  promotion to `milestone3` for a separate decision after results review.

## 2. Verify the merged revision

From the repository root, use the [supported setup](../README.md) and an
isolated Unity project copied from the merged revision. Refresh any copied
ROS runtime. Confirm Noetic, NumPy, ONNX dependencies, all model files,
available ports, disk space and a host that can stay awake overnight.

- Run affected buffered unittests with sourced Noetic `/usr/bin/python3 -m
  unittest -b` and `bash ROS1/scripts/run_typecheck.sh`. Cover occupancy,
  speed selection, stop/restart, escape, Transformer turns, launch wiring,
  profile mismatches, overspeed, grouping and interrupted runs. Run
  `bash -n` on changed shell scripts. Compile in the configured Unity Editor,
  inspect compiler logs and run affected sensing, trajectory and crossing checks.
- Dry-run the matrix and verify 30 unique slots, matching settings and
  distinct output paths. Stop on setup or validation failure. Merge any
  required corrections before rerunning affected checks and freezing inputs.

## 3. Run one unattended coupled batch

Use `TwoWarehouseDelivery`, the same loaded start and destination, occluded
visibility, updated traffic and shared recovery. Use 2.0 m/s as the constant
request and the dynamic ceiling. Keep Round 7 and Transformer weights fixed.

- Run A*, D* Lite, Heuristic, PPO and Transformer in both profiles for three
  repetitions each. Pair profiles per algorithm, alternate which runs first
  and rotate algorithm order. Run sequentially with fresh ROS and Unity
  processes. The first ten flights count as repetition one. Automatically
  proceed when recording, profile verification and cleanup are healthy.
- Launch with a persistent host job and a new ignored
  `ROS1/build/dynamic-speed-<timestamp>/` directory. Save the manifest,
  process identity, progress, per-flight logs and observations. Confirm
  persistence, correct first launch and active evidence capture before
  handing back. No overnight polling or duplicate launches.
- Retain the 600 s mission limit and 740 s trial timeout. Allow up to
  6 h 10 min for 30 full trial timeouts plus startup, cleanup and analysis.
  Record navigation failures, collisions and timeouts as outcomes. Continue
  after confirmed cleanup. Stop on broken instrumentation, mismatched
  profiles, changed inputs or unconfirmed shutdown. Preserve partial evidence
  and resume only untouched slots under identical conditions.

## 4. Review the next morning

Account for every slot, separating missing evidence from flight failures.
Verify stopped arrival, empty queue, final pose, continuous attachment and
contacts using Unity observations alongside ROS records. Check which movers
actually crossed, especially after forklift speed adjustments. No encounter
means no evidence of recovery for that case.

Report counts per algorithm and profile, including timeouts, contact, load
loss, rejection and starvation. Compare matched successful pairs on simulated
travel time, distance, speed, stationary time and emergency recovery. Report
available separation and planning latency, flag missing metrics and link
outliers to logs. Treat three repetitions as descriptive. Recommend follow-up
fixes or promotion based on safety first, then performance.

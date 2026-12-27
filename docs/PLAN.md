# Dynamic speed integration and overnight comparison

**Merge all code before running any builds, tests, dry runs or
flights.** Keep the existing models and paused [training work](PLAN_A.md).
The comparison measures the effect of speed control on the combined system.
Both profiles use the same sensing, traffic and emergency recovery.

## 1. Integration

Merge the combined experimental changes and benchmark tools through one PR
into `feat/dynamic_speed` based on `milestone3` at `de090ee`. Keep the
[recovery evidence](DEBUG.md) separate. Record the merged SHA in the
[benchmark](../README.md#paired-speed-benchmark) manifest. Leave promotion
to milestone3 for a separate decision after the comparison.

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

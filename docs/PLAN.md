# Reproduce and fix command starvation

## Current progress

The four-planner benchmark stopped after six accepted attempts and one rejected
PPO flight. Preserve the batch and keep it paused. Both failures below showed
a long ROS feedback lock wait while Unity drained six queued segments.
The original blocking operation remains uncertain. The controller now skips
unused search memory for learned policies. See [diagnosis](DEBUG.md#loaded-command-starvation).
Continue at [coupled verification](#3-fix-and-verify).

| Evidence under `ROS1/build/` | Simulation time | Last movement sequence | Peak feedback lock wait |
| --- | ---: | ---: | ---: |
| `yard-split-20261228/batch/2.0mps-001-ppo-dynamic/` | 24.06 s | 1329 | 160.5 ms |
| `ppo-clear-doorway-20261228-v2/constant-B-1/` | 30.09 s | 1640 | 137.7 ms |

At 2 m/s the 0.24 m lead allows at most 120 ms of travel. Preserve this cap,
command expiry, fresh loaded clearance, STOP acknowledgement and the
[ROS–Unity contracts](ARCHITECTURE.md#data-flow-and-essential-contracts).

## 1. Reproduce

- Align `observations.jsonl`, `physical.jsonl` and `ros.log` by sequence and
  timestamp. Compare both failures with `yard-split-20261228/smoke-ppo/`.
- From the repository root use `ROS1/tools/run_speed_trial.py` on the Noetic
  host with the closed `ROS1/build/yard-split-20261228/Unity` copy. Match the
  failed configuration: frozen Round 7 PPO, dynamic 2 m/s ceiling, loaded
  fixture, occluded 48-cell sensing and approach wait disabled.
- Use bounded diagnostic runs with fresh outputs. Capture the first unexpected
  queue drain, Unity `command_starvation` and the surrounding feedback and
  refill timeline. Preserve failures separately from scored attempts.

## 2. Identify the cause

Instrument `motion_controller.py` with bounded, in-memory timing around lock
acquisition and release, occupancy ingestion, safety checks, planning handoff
and command publication. Record queue time remaining, thread CPU time,
monotonic elapsed time and garbage collection events. Flush outside the lock.

Trace the missed refill through `trajectory_execution.py` and Unity’s
`DroneCommandSubscriber.cs`. Distinguish expensive work from scheduling
delays or contention. Confirm the suspected cause with a controlled replay
or targeted experiment. If the stall remains unexplained, refine the trace
before changing controller behavior.

## 3. Fix and verify

1. Capture the confirmed mechanism in a regression test that fails before
   the fix. Make the smallest correction and remove temporary probes.
2. Run affected buffered Noetic tests and `bash ROS1/scripts/run_typecheck.sh`
   from the repository root. Verify stale feedback, STOP, reset and clearance
   protections still hold.
3. Repeat the reproducer and run three coupled PPO flights per profile
   (constant and dynamic) plus a non-PPO control. Compare refill timing with
   baseline. Require zero starvation, executor rejections, observer gaps,
   contact or load loss, passing speed checks and loaded arrival stopped
   with an empty queue.
4. Report residual uncertainty. After a source change, use a fresh
   [benchmark](../README.md#paired-speed-benchmark) for A*, D* Lite, heuristic
   and PPO. Keep the interrupted results separate.

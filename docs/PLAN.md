# Prevent command starvation during loaded navigation

**2026-12-20 · Implemented and verified.** Worker decoupling and
feedback wakeups are implemented with focused regression coverage. All seven
final-source coupled trials passed; see [verification](verification.md#command-starvation-repair).
For context, see [handoff](HANDOFF.md), [timing evidence](DEBUG.md) and the
[previous twelve checkpoints](CHECKPOINTS.md).

## Goal and working agreement

Keep the drone moving at its requested constant speed while a planner works
and while feedback varies within the available movement budget. When safe
motion runs out, stop and recover through the existing protocol. Arbitrarily
long pauses cannot be covered by a finite queue.

Implement in order. First decouple route planning from movement execution.
Then reduce the delay between useful feedback and a safe refill. Measure
both changes before considering a larger queue. Continue through the steps
unless the user requests a pause. Report any remaining starvation honestly.

## Why movement stopped

At 50 Hz the controller normally checks for work every 20 ms. A command
expires within 200 ms. Reserving 80 ms for transport leaves at most 120 ms
of movement, or three full 40 ms pieces. To add a fourth full piece the
controller needs evidence that at most 80 ms remains. It counts unfinished
and in-transit pieces from the last measured position.

- At 1.2 m/s, planning call 17 occupied the controller for 82.84 ms. The
  controller holds the same lock that feedback callbacks need. Unity ran
  out of motion at sequence 706 before it could apply the next commands.
- At 0.6 and 1.2 m/s, sequences 225 and 1134 exhausted the queue during
  long Unity steps with gaps in feedback. Neither involved a new plan.
  Faster ROS processing alone cannot supply missing Unity observations.

The source of those timing spikes and the effect of diagnostics remain open.
Use [DEBUG.md](DEBUG.md) for trial paths and the passing comparisons.

## Safety constraints

Preserve [ownership and data flow](project_context.md#data-flow-and-essential-contracts)
and [movement contracts](architecture.md#planning-and-movement). ROS alone
approves and publishes movement. Unity executes, observes contact and owns
the package. Keep ROS Z up, separate vertical chains, the attached load,
the 0.25 m margin and fresh sweeps through every queued bend and extension.
Use the same local occupancy and planner inputs. Preserve session, reset,
sequence, expiry, STOP acknowledgment, measured restart and final arrival.

Keep the 200 ms lifetime, 80 ms reserve, 0.24 m lead, eight-piece limit,
speed settings and verifier thresholds unchanged. Never infer progress
from elapsed wall time or let Unity continue after authorization ends.
Leave planner policies, model weights, scene and dashboard features alone.

## 1. Decouple planning from movement execution

- [x] Capture the existing behavior in focused controller fixtures. Use
  a controllable planner and clock to hold a call across several updates.
  Record feedback receipt and application, planning start/end, refill
  eligibility, command issue and Unity acceptance where observable.
  Distinguish simulation time from wall time and observer receipt from
  controller receipt. Keep measurement overhead low.
- [x] In `control/motion_controller.py`, keep one movement owner. Give
  expensive planning to a single worker with bounded work and a latest
  pending request. Never wait for planning inside the movement loop.
  Start with the grid planners. Cover heuristic and PPO under the same
  nonblocking contract while preserving their state and decision cadence.
  Measure Python thread contention before assuming a worker thread suffices.
- [x] Give the worker a consistent snapshot of the permitted map evidence,
  geometry, goal, session, reset, route endpoint and planner inputs. Keep
  mutable planner state under one owner. Preserve D* Lite memory, heuristic
  observations and PPO simulation-time decisions. Invalidate obsolete
  results and state on reset or cancellation. Handle worker errors and
  shutdown without leaving movement active or accumulating requests.
- [x] Request the next route while a usable route remains. For grid modes,
  plan from the expected join point. For reactive modes respect the current
  decision boundary and measured pose. Continue only along still-valid
  segments. Accept results only for the current request, goal and matching
  anchor. Recheck fresh occupancy, feedback, queued deadlines and loaded
  clearance before issuing movement. Reject stale or blocked proposals.
  If continuation is unsafe or unavailable at the boundary, use the
  existing safe hold and restart. Never mask a pause as successful travel.

**Verify before tuning refill.** While the worker is deliberately blocked,
show feedback advances and the controller can issue an eligible safe piece
on the existing route. Show that STOP, reset and newly blocked motion take
effect without waiting for the worker. Exercise late results after restart,
planner failure, changed targets, short routes and clean shutdown. Preserve
planner call counts and timing semantics in status and diagnostics.

## 2. Replenish the queue promptly

- [x] Trace `TrajectoryExecution.check_readiness`, `_retire_completed`,
  `prepare_movement` and `ApprovedTrajectoryStream` in
  `control/trajectory_execution.py` and `control/approved_trajectory.py`.
  Separate waits for confirmation, insufficient lifetime, capacity and
  pending planning. Measure time from eligible feedback to command issue.
- [x] Wake the movement owner on useful feedback, retaining periodic checks
  for deadlines, STOP and missing inputs. Coalesce redundant wakeups. Keep
  publishing serialized, bounded and responsive to callbacks. Reuse the
  existing multi-piece refill and fresh safety checks. Avoid polling loops,
  duplicate commands and an increased status or diagnostic publication rate.
- [x] Compare with step 1 under identical simulated timing. Cover delayed,
  repeated, missing and out-of-order feedback, near-expiry commands, queue
  limits, corners, altitude changes and final dwell. Verify prompt refill
  when eligible and no unauthorized extension when feedback stalls. Exercise
  the recorded timing patterns and a pause longer than the safe budget.
  Confirm STOP, rejection of late continuations and measured recovery.

**Decision point.** If starvation persists, identify whether the delay is
in planning, callback scheduling, transport or Unity frames. Report residual
failures and evidence before proposing any capacity or safety change.
A larger buffer requires separate safety review and user agreement.

## Verification procedures

Paths under `control/` are relative to `ROS1/package/python/drone_sorting/`.
Review `Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs` alongside ROS.
Follow AGENTS.md and inspect helper scripts before running them. From the
repository root in the [configured Noetic environment](setup-and-troubleshooting.md),
start with the affected suites and add the planner cases touched by the change.

```bash
source /opt/ros/noetic/setup.bash
source ROS1/build/linux-camera-workspace/devel/setup.bash
export PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/build/ROS-TCP-Endpoint/src:$PYTHONPATH"
/usr/bin/python3 -c 'import numpy; print(numpy.__version__)'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_occupancy_controller.py'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_trajectory_execution.py'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_approved_trajectory.py'
```

Parse changed Python, verify test discovery and run
`bash ROS1/scripts/run_typecheck.sh` from the host root. Check affected
planner, diagnostics and trial analysis tests. Compile any C# edits in Unity
and inspect compiler logs.

- [x] Run [coupled trials](operations.md#automated-speed-trials) on the saved
  TwoWarehouseDelivery scene. Repeat D* Lite at 0.6 and 1.2 m/s, including
  the original diagnostics settings. Compare diagnostics on and off at the
  same speed. Smoke-test A*, heuristic and PPO at 0.6 m/s. Use unique ignored
  folders and preserve failed attempts. Example host command for a fresh path:

```bash
python3 ROS1/tools/run_speed_trial.py dstar_lite ROS1/build/starvation-check/dstar06-on-01 --speed 0.6 --diagnostics
```

- [x] Require physical and speed checks to pass together. Inspect Unity
  observations for continuous attachment, no contact, authorized movement,
  correct arrival, stopped dwell and an empty queue. Require zero starvation,
  unexpected rejection or extra recovery stops in normal runs. Compare
  refill latency, feedback gaps, stopped time and applied speed against
  baseline. Report attempts and failures per configuration. Passing a few
  runs cannot establish reliability under every scheduling delay.
- [x] Record commands, versions, evidence paths and remaining uncertainty in
  [verification](verification.md), [diagnosis](DEBUG.md) and [handoff](HANDOFF.md).
  Update README, architecture and project context for implemented changes.

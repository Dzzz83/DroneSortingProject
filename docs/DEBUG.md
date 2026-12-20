# D* Lite command starvation

## Problem and scope

Earlier loaded D* Lite runs reached the destination but failed constant-speed
verification when Unity exhausted unfinished motion. The worker/refill repair is
implemented; fresh acceptance evidence is in [verification](verification.md#command-starvation-repair).

## Reproduction

The failure is intermittent. See [integration](verification.md#checkpoints-10-to-12-dashboard-integration)
and [pilot](verification.md#checkpoint-8-benchmark-pilot). Under `ROS1/build`,
inspect `integration-check/dstar_lite` and `benchmark-check/pilot/1.2mps-002-dstar_lite`.
Align `observations.jsonl` with `physical.jsonl` and `ros.log` using trajectory
sequence and timestamps. Keep Unity simulation time separate from wall time.

## Evidence and investigation

Before repair, the shared ROS controller checked at 50 Hz. In
`control/motion_controller.py`, `update` held the feedback lock across planning
and refill. In `control/trajectory_execution.py`, `prepare_movement` still
counts motion from
the last reported position through all outstanding endpoints. The 200 ms
limit in `control/approved_trajectory.py` includes 80 ms for transport.
That leaves at most 120 ms of travel. Adding a full 40 ms piece requires
at most 80 ms outstanding. Old feedback can therefore prevent refill
even while Unity consumes the queue.

| Speed | Unity time | Last sequence | Evidence |
| --- | --- | --- | --- |
| 0.6 m/s | 9.819 s | 225 | Call count stayed at 3. Feedback stamps jumped 83 ms from 224 to 225. At 224, 58 ms remained plus 40 ms sent. ROS reported four queue waits. At 225, 79.98 ms remained before an 83.35 ms simulation step. |
| 1.2 m/s | 28.494 s | 706 | Call 17 took 82.84 ms immediately after 706. Feedback continued during planning. Commands 707 and 708 were issued 106 and 107 ms after 706, only about 5 and 4 ms before starvation. Unity reported 708 as invalid_chain after stopping. |
| 1.2 m/s | 45.360 s | 1134 | Call count stayed at 27. Feedback stamps jumped 107 ms with 89.6 ms initially queued. ROS issued STOP 1135 before starvation. Unity advanced 60.55 ms with about 35 ms left and acknowledged STOP later. |

In `Unity/Assets/Scripts/ROS/DroneCommandSubscriber.cs`, `AdvanceTrajectory`
stops unfinished movement on exhaustion. `StopTrajectory` clears the chain
direction, so late continuations fail validation until STOP and restart.

## Current conclusion

Two failures followed gaps in Unity status production and large simulation
steps. The third involved synchronous planning blocking feedback processing
and leaving too little time for refill. The exact callback schedule and
cause of the Unity timing spikes are unknown. The pilot predates controller
diagnostics. Their contribution to the integration result is unmeasured.

## Repair

Planning now runs on one bounded worker with consistent immutable evidence
snapshots and worker-owned planner state. Grid routes are prefetched from their
exact join point. Movement continues only on the existing checked route while
planning runs; reactive decisions freeze the approved tip at their boundary.
Cancellation, changed identity and expired proposals cannot extend movement.
Useful feedback wakes the sole movement owner; periodic checks and status remain
50 Hz. Command expiry, fresh loaded sweeps, queue limits, STOP acknowledgements
and measured recovery are unchanged. See [architecture](architecture.md#planning-and-movement).

A controlled pre-repair fixture held planning and observed feedback blocked for
at least 50 ms until planning was released. Its replacement proves feedback and
STOP remain responsive during blocked planning, and grid modes refill an eligible
piece on their existing route. A separate CPU-bound Python planner fixture checks
that the callback returns while planning is still active; this does not establish
thread scheduling under every load. Deterministic wakeup fixtures issue eligible
movement before the next periodic tick without publishing another status.
Missing-feedback fixtures never infer motion or create refill budget.

During coupled verification, `heuristic06-01` made little net progress near the
last obstacle and was stopped. The worker had observed the float32-pinned route
goal while controller observations used the original mission target. A focused
test confirmed this difference reset latched side/recovery state (recoveries
2 → 0). Requests now carry the mission target separately, matching the original
observation contract. A second focused check found blocked-side holds paused
the recovery clock; the original exception for `heuristic_sides_blocked` is now
preserved. Keep the interrupted trace; final-source attempts and
remaining uncertainty are reported in verification.

## Verification and continuation

Reviewed five integration traces and four D* Lite pilot traces. Maximum
moving status stamp gaps were 38–55 ms in the seven passing runs. The
passing 1.2 m/s D* Lite run included a 79.48 ms plan. Timing relative to
the queue matters. Source hashes matched the current executor, authorization
and Unity subscriber. The pilot controller matched 90ba2fd and differs
from 215e0e5 only in optional diagnostics.

Fresh trials ran in unique ignored folders under `ROS1/build/starvation-check/`.
All seven final-source trials passed physical and speed checks with zero starvation
and no extra recovery stops. Thirteen of fourteen retained attempts passed; the
interrupted heuristic attempt exposed the repaired observation-state regression.
See verification for source versions, timing comparisons and the retained traces.
Planning logs record ROS request time and worker start/end on the monotonic
performance clock. Navigation metrics distinguish callback lock wait,
feedback-to-next-command wall latency and queue/planning waits. Existing observer
receipt times and Unity simulation/UTC samples remain separate observations;
they do not directly measure controller receipt or command transport. Compare
matched diagnostics-on/off attempts before attributing residual timing spikes.
No safety or queue-capacity increase is part of this repair.

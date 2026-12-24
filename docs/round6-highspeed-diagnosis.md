# Round 6 on the extended yard at 2 m/s

## Problem and scope

Initial diagnosis, followed by an authorized refill/reporting repair, 2026-12-21.
Run deployed Round 6 on teammate commit `064ef12` and inspect the outcome.
The model and safety limits remain unchanged. The separate curriculum trainer
remains independent of this work.
Published on `feat/milestone2`: training tools `5fffe71` and the repair/reporting
changes `aa831fe`, both after teammate scene `064ef12`. The Round 6 model weights
and the original Round 6 training path remain present and unchanged by this repair.

## Reproduction

From the repository root, after stopping the manual ROS/Play session:

```bash
python3 ROS1/tools/run_speed_trial.py ppo ROS1/build/round6-highspeed-20261221-01/trial-2mps --speed 2.0 --project ROS1/build/round6-highspeed-20261221-01/unity --diagnostics
```

The isolated project copied Assets, Packages and ProjectSettings from the updated
checkout. The trial compiled and ran ROS and Unity together. Scene SHA-256:
`fd236dc9131a45364e30cc4c8cf99038aa827a739efd0ea4faf1ef1db4ab63c1`.
Round 6 SHA-256:
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.

## Evidence and investigation

One attempt reached ROS `(34,143.5,2.8)` with zero recorded contact or detachment,
2.008 seconds of stopped dwell and an empty queue. Both forklifts triggered and
completed. Physical recording lasted 61.706 wall seconds, including final dwell;
applied travel was 116.838 m. Peak reported speed was 2.0 m/s, peak sampled speed
2.00135 m/s. There were no profile violations or executor rejections. Unity exited 0.

The combined acceptance gate **failed**: one command starvation occurred at
simulation time 40.430645 s, near ROS `(44.39325,110.02377,2.8)`. STOP was
acknowledged and movement restarted from the measured pose before arrival.

The relevant queue timeline is retained in `starvation-window.json`:

- Feedback stamped 1797859920514 reported sequence 1205 and two remaining pieces.
  Reconstructing their path from the recorded float32 position gives
  0.160000807 m outstanding. Adding the next 0.08 m piece exceeds the 0.24 m
  lead cap by about 0.807 micrometres. `TrajectoryExecution.prepare_movement`
  uses a 1e-9 m tolerance and therefore withholds that entire piece.
- A focused offline invocation of the production method with the recorded
  position/endpoints reproduced `InsufficientTrajectoryTime` with reason
  `wait for confirmed motion before extending the queue`. Evidence:
  `lead-boundary-reproduction.json`. This was a replay, not another mission.
- The next recorded feedback arrived 56.786 ms later. It reported only
  0.034002 m remaining, about 17 ms at 2 m/s, and advanced the policy decision
  clock. Planning call 570 took 12.774 ms; its result was logged at
  1797859920.593677, after Unity's first starvation feedback stamp of
  1797859920.589. No continuation was issued between sequences 1205 and STOP 1206.

These observations establish a refill boundary rejection followed by insufficient
remaining time for feedback, planning and delivery. They do not establish why the
feedback gap occurred or that removing the rounding contribution alone prevents
starvation. Unity background asset indexing and the separate curriculum were
active; their individual timing effects were not isolated.

There is also a reporting defect: `ROS1/tools/verify_warehouse.py` still measures
arrival against `(34,119.5,2.8)`, producing a false 24 m goal error. The Unity
recorder and ROS destination correctly use Y=143.5. Raw analyzer reports are
preserved. `summary-reviewed.json` checks the current destination: physical
arrival criteria pass, but combined acceptance remains false due to starvation.

## Current conclusion

The refill boundary and destination-reporting bugs are repaired. Three subsequent
1.2 m/s trials passed; the separate 1.6 and 2.0 m/s contact failures leave those
speeds unsuitable for the demo. The original 2 m/s arrival demonstrated the queue
defect but did not establish repeatable avoidance. None of these attempts reproduced
the historical circling failure.

Round 6 still clamps its normalized speed input at 0.6 m/s and does not consume
obstacle velocity. These are confirmed implementation limits, not demonstrated
causes of the original queue failure. The later contacts show that stopping on
current clearance alone does not protect against a moving obstacle hitting the
stopped drone. Three successful runs do not establish safety across traffic timings.
The observations also do not prove a sharp failure threshold above 1.2 m/s:
1.6 and 2.0 m/s each have one failed post-fix attempt, and intermediate speeds
were not tested. Higher speed changes encounter timing and turning distance;
their individual causal contributions have not been isolated.

## Repair and continuation

The controller now sizes each continuation to the remaining permitted lead,
including queued bends, rather than rejecting a whole piece at this boundary.
It avoids negligible refill pieces when the allowance is exhausted. The existing
lead, lifetime, sweep, queue-count and STOP checks remain in force.
The physical analyzer now reads the same-session/reset goal from adjacent observer
records, rejecting changed or mismatched goals. Traces without a recorded goal
retain the historical destination. Reanalysis of the original trace gives the
correct near-zero goal error but still rejects its starvation event.

The first fixed-source 2 m/s trial had zero starvation but failed on contact with
`Longitudinal forklift collision`, at ROS `(32.2548,107.9867,2.8)`. It stopped
for fresh blocked clearance; physical samples then show the same position for
0.230 simulation seconds before contact. The moving forklift hit a stopped drone.
This exposes the documented lack of predictive avoidance/emergency escape; it is
not evidence that the refill repair failed. The three-run 2 m/s series stopped at
this failure. Do not recommend 2 m/s as repeatable based on the original arrival.
Evidence: `ROS1/build/round6-demo-fix-20261221-01/trial-2mps-01/`, including
`contact-diagnosis.json`. The 1.6 m/s trial also failed with the same forklift
hitting the stopped drone, after 0.166 stationary simulation seconds.

Three fresh **1.2 m/s** trials passed physical and speed acceptance with both
forklifts starting and completing, stopped arrival at `(34,143.5,2.8)`, empty
queues, and zero contact, detachment, starvation, executor rejection or profile
violation. All five post-fix trials used identical runtime source/model/scene
hashes, also checked against the final working sources. Unity scene validation
passed in every attempt, with no C# compiler errors.

| Trial | Speed | Recorded duration | Result |
| --- | --- | --- | --- |
| `trial-2mps-01` | 2.0 m/s | 40.60 s | Contact, no starvation |
| `trial-1p6mps-01` | 1.6 m/s | 47.43 s | Contact, no starvation |
| `trial-1p2mps-01` | 1.2 m/s | 107.25 s | Accepted |
| `trial-1p2mps-02` | 1.2 m/s | 108.44 s | Accepted |
| `trial-1p2mps-03` | 1.2 m/s | 107.97 s | Accepted |

Durations are physical recording wall time, including final dwell on successful
runs. Applied distances in the accepted trials were 126.01–127.47 m. The two
higher-speed series stopped at their first failure; they are not three-run sets.
Keep every attempt and `verification-summary.json` under
`ROS1/build/round6-demo-fix-20261221-01/`.

**Demo recommendation: 1.2 m/s**, twice the earlier common comparison speed.
Three headless successes on this saved course do not prove general dynamic safety
or visible-Editor repeatability. Rehearse the same configuration in the visible
Editor before the demo. Do not use the isolated successful pre-fix 2 m/s arrival
to override the later contact evidence. Predictive avoidance and emergency escape
remain unimplemented; a moving obstacle can still hit a stopped drone.

Focused verification passed: 167 Noetic tests across trajectory execution,
occupancy controllers, Move/Wait integration, physical/speed analysis and run
records; required typecheck reported zero errors/warnings. Six changed Python
files parsed with Python 3.8 grammar. The first test invocation omitted the
sourced ROS Python path, causing two import errors; the corrected invocation
passed both affected suites. The existing self-review checked bounded issuance,
queued bends, unchanged deadlines/STOP, goal identity and historical compatibility.

## Verification and retained artifacts

Evidence root: `ROS1/build/round6-highspeed-20261221-01/trial-2mps/`.
Keep configuration/source hashes, source snapshot, ROS/Unity logs, physical and
observer traces, dashboard diagnostics, raw reports, reviewed summary and boundary
reproduction. The original diagnosis includes one coupled mission and one offline
boundary replay; repair verification adds the five coupled attempts above.
No model training was started by this task. Both disposable Unity projects were
removed after their Editors exited and scene consistency checks passed. Preserve
every trial's evidence and the independent training projects.

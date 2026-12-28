# Navigation investigations

## Transformer stationary turn — 2026-12-27

In `ROS1/build/recovery-20261227/transformer-constant-pair2/ros.log`,
planning call 1224 failed looking up `(0.5, False)`. The planner had
remembered a moving steering magnitude as the stationary turn direction.
Stationary turns support only ±1. Store the sign so the heading search
and returned action use the same increment. Moving steering is unchanged.

The mirrored regression in `test_transformer.py` reproduced both invalid
lookups before the fix. The fixed planner returned action 7 using the
last recorded pose and heading, grid 869 and controlled policy scores in
`ROS1/build/steering-20261227/case.py`. The failed call did not log its
scores. Review the isolated rerun separately for physical arrival.

## Recovery replay — 2026-12-27

Local probes in `ROS1/build/recovery-20261227/` use the previous
[follow-up batch](#follow-up-flights--2026-12-27) at `/batch` and the tested
ROS package on PYTHONPATH in the Noetic image.

- `replay.py` reconstructs odd-decision trail positions and repeats a
  stationary view at 2 m/s. Constant pair 1 grid 869 scored Wait 12.81
  above both turns (10.98 and 10.40). This remains Wait. The original
  live scores were unavailable. Inspect sampled `turn_review.preferred`
  and `selected` in the new run before attributing a live stall to policy.
- Constant pair 2 grid 905 and Wait grid 5480 preferred turn 5. The
  opposite spin was masked and its moving counterpart blocked. The first
  reversal gate returned Wait even when other headings were available.
  With the fallback applied before as well as after reversal, pair 2
  continued its spin four times then proposed straight travel. The Wait
  replay proposed straight travel immediately. Neither replay establishes
  physical progress or a complete route.
- In `transformer-dynamic-wait`, each of 90 unsafe queue log entries
  matched a distinct STOP within 1 ms. All had stopped, empty feedback
  before the next command. The initial escape moved. The following 89
  restarts showed under 1 mm net displacement each before stopping.
  `escape.py` uses the adjacent navigation sample for response delay and
  occupancy identity. For 88 restarts from command 170 onward, predicted
  intersection began at zero time. The revised search withheld all 88.
  Restart 165 had a clear first piece in replay. New observations or
  additional queued motion can still require a STOP.
- The controller now checks the entire proposed escape queue before
  issuing each piece, retaining the independent check on committed
  motion. Verify actual separation, stop frequency, altitude recovery
  and resumption in the new crossings. A silent queue alone is insufficient.

## Follow-up flights — 2026-12-27

`ROS1/build/followup-20261227/progress.log` finished at 19:06:02 UTC+7.
All 13 grid archives decoded through EOF. The observer reported no issues,
command or grid sequence gaps, starvation or rejection. Unity recorded no
contact or load loss during travel, peak speed 2 m/s and empty stopped
queues at the end. Ten arrivals reached the goal. Three flights timed out.

### Transformer still stalls

Both dynamic pairs arrived (185.51 and 138.28 m) without a turn intervention.
Neither demonstrates recovery. Both constant pairs timed out near ROS
Y=80.2–80.3 m. Inspect `ros.log` planning calls and corresponding grids.

- Pair 1 selected turn 7 then move 3 at the two interventions. After call
  763 it waited 4,980 times at the end of the run near X=25.17. The final
  heading was −174°. Capture scores even when the filter does not intervene
  to distinguish a raw Wait from suppression of another action.
- Pair 2 waited 4,922 times after call 810 near X=25.45. All 2,453 logged
  interventions selected Wait. On grid 5625 all forward moves were masked,
  and turn 5 scored 11.94 against Wait 3.90. Reproduce the first reversal
  gate when a turn needs several increments before a forward step clears.

### Controlled crossings

The safe A* run arrived without emergency motion. Queued A* acknowledged
STOP 75 with an empty queue, escaped on 76–392, stopped and resumed at 394,
then arrived. The Wait fixture requested Wait until simulation time 7 s.
Emergency motion began at command 6 after stopped status 5. ROS logged
90 unsafe_escape_queue transitions. After emergency command 344, altitude
recovery began at 346. The drone later stalled at (28.28, 47.28, 2.8) m
with 4,535 consecutive waits. Grid 5480 left three moves unmasked yet
selected Wait. Investigate the repeated STOPs separately from the final
planner stall. Approximate minimum horizontal gaps to the first forklift
were 3.93, 2.64 and 0.50 m respectively using rounded Unity TRIAL_SAMPLE
positions and box extents. These samples cannot prove continuous clearance.

### Round 7 traffic timing

All six flights arrived without emergency commands or overshoot beyond
Y=143.5. First forklift triggers were 7.08–7.20 s early, 9.58–9.64 s at
baseline and 10.58–10.66 s late. Constant / dynamic distances were
125.08 / 124.96 m early, 124.71 / 123.75 m baseline and 129.50 / 129.15 m
late. Both late routes diverged east around Y=80 and reached X=46.1 at
Y=110 versus 43.0 at baseline. Only late constant and baseline dynamic
logged predicted crossing holds. The large prior detour did not recur
in this small sample.

## Follow-up probes — 2026-12-27

Local probes in `ROS1/build/followup-20261227/` use the Noetic image,
the reviewed retest mounted at `/batch` and the follow-up package on
PYTHONPATH. Preserve the original traces.

- `probe.py` reconstructed the [timeout](#transformer-timeouts) trails with
  stationary history at 2 m/s. On constant grid 836 at 138° and dynamic
  grid 1214 at −174°, masking the preferred reverse turn produced Wait.
  With the changed planner, constant proposed action 0. Dynamic proposed
  stationary turn 5 and then action 0 at −150°. These are proposals on
  frozen grids. Check live `turn_review` fields for actual inputs.
- `executed.py` matches reported Unity speeds to commands within 300 ms,
  then to navigation targets within 45 ms and the referenced occupancy
  grid. It excludes the fixed bend cap and unmatched samples. Replaying
  the issued heading with delay inferred from the visibility cap tests
  whether the exact 2 m/s probe distance was clear between probe sizes.
  The full intended route and queue delay were not recorded. The last
  column below estimates possible savings on matched samples only.

| Dynamic route | Moving loss (s) | Matched visibility loss (s) | Full-speed probe clear (s) |
| --- | --- | --- | --- |
| A* 1 / 2 | 7.09 / 6.12 | 4.53 / 3.43 | 0.33 / 0.31 |
| D* Lite 1 / 2 | 7.38 / 8.06 | 4.27 / 4.51 | 0.36 / 0.33 |
| Heuristic 1 / 2 | 6.75 / 9.13 | 4.13 / 6.12 | 0.26 / 0.44 |

Most matched slow segments lacked full-speed visibility. The focused speed
tests cover delay, blocked corners and restoration on clear straights.
Keep existing limits. Before tuning, capture the planned bend sequence and
actual latency at authorization. Compare [stationary time and distance](#warehouse-retest--2026-12-27)
separately, especially the heuristic's extra 13.36 m in pair 2.

## Warehouse retest — 2026-12-27

The two pairs in `ROS1/build/movement-repair-20261227/` finished at 17:29 UTC+7.
The [original batch](#shared-movement-trials--2026-12-27) ran once per profile.
Pair 1 ran dynamic first, pair 2 constant first. All used occluded sensing,
a 2 m/s ceiling and the same ROS start (34, 50, 3) m. First motion varied
by about 0.13 s. Forklift triggers differed with the route. For example, the
second forklift started at 32.52 s for original dynamic PPO and 28.18 and
27.92 s on retest. Treat the differences as observations across these runs.

Each arrival shows **distance (m) / travel (s) / stationary (s) / speed loss (s)**.
Use Unity trajectory simulation time from the sample before first progress
to first attainment of final applied distance. Sum intervals with unchanged
distance for stationary time. Speed loss is moving time minus distance / 2.
Exclude setup and final verification. Timeout distances are partial.

| Flight | Original | Pair 1 | Pair 2 |
| --- | --- | --- | --- |
| astar-constant | 114.11 / 60.59 / 3.48 / 0.05 | 115.2 / 61.16 / 3.52 / 0.04 | 114.14 / 60.78 / 3.68 / 0.03 |
| astar-dynamic | 115.11 / 79.14 / 0.55 / 21.04 | 114.73 / 66.21 / 1.75 / 7.09 | 114.54 / 65.32 / 1.93 / 6.12 |
| dstar_lite-constant | 115.65 / 61.23 / 3.38 / 0.02 | 115.28 / 61.25 / 3.57 / 0.04 | 115.08 / 61.2 / 3.65 / 0.01 |
| dstar_lite-dynamic | 115.43 / 79.3 / 0.17 / 21.41 | 114.95 / 66.41 / 1.55 / 7.38 | 114.81 / 66.62 / 1.16 / 8.06 |
| heuristic-constant | 118.97 / 59.55 / 0.05 / 0.02 | 118.7 / 59.44 / 0.07 / 0.02 | 119.3 / 59.75 / 0.07 / 0.03 |
| heuristic-dynamic | 148.02 / 88.13 / 0.07 / 14.06 | 122.56 / 68.09 / 0.07 / 6.75 | 132.66 / 75.49 / 0.03 / 9.13 |
| ppo-constant | 125.41 / 62.81 / 0.08 / 0.02 | 124.42 / 62.3 / 0.07 / 0.02 | 124.31 / 62.27 / 0.1 / 0.01 |
| ppo-dynamic | 276.77 / 142.52 / 1.64 / 2.49 | 124.6 / 62.49 / 0.08 / 0.11 | 124.16 / 62.2 / 0.08 / 0.04 |
| transformer-constant | timeout at 46.82 m | timeout at 67.11 m | 119.82 / 63.87 / 3.92 / 0.03 |
| transformer-dynamic | 137.48 / 107.02 / 31.45 / 6.83 | 151.17 / 88.87 / 3.69 / 9.59 | timeout at 97.13 m |

### Physical checks and performance

- All 18 arrivals stopped at ROS (34, 143.5, 2.8) m with empty queues.
  Both timeouts also stopped with empty queues. Unity physical and course
  traces recorded no contact or load loss from movement onward. This checks
  loaded travel only. Maximum reported speed was 2 m/s.
- Across loaded grids, minimum sampled distance from the combined load and
  drone bounding box to an observed occupied voxel was about 0.251 m
  (dynamic Transformer 1). For voxels with valid nonzero velocity it was
  0.466 m (constant Transformer 1). These use positions interpolated at grid
  stamps and cannot establish continuous clearance from unseen geometry.
- No observed starvation, invalid chain or other execution rejection in
  either pair. Seven planner proposal expiries occurred across dynamic A*
  and D* Lite. Moving status samples had occupancy ages up to 145 ms.
  Required traces were present, with no observed command or grid sequence
  gaps. Observer logs reported no overflow, but final observer-issues.json
  files were absent. ROS disconnect errors and course-invalid messages
  followed the recorded outcomes.
- Dynamic A* and D* Lite cut moving speed loss from about 21 s to 6–8 s,
  mostly associated with visibility in preceding navigation samples.
  Predicted crossing holds clustered around 18–21 s in both profiles.
  Constant heuristic was fastest in both pairs. Its dynamic variant still
  varied by 10.1 m between runs.
- Round 7 PPO stayed within 124.16–124.60 m across all four flights.
  Neither the original dynamic overshoot to Y=193.04 nor the nine escape
  stops recurred. No retest issued emergency movement, so live escape
  recovery remains untested.

### Transformer timeouts

Both failures ended about 64 m short. In the frozen ROS package,
`mapping/transformer.py` allows one spin reversal at a spot. Intentional waits
suspend the progress timer. The live ROS planning logs show the reversal
fired, followed by continued waits through navigation timeout.

- Constant 1 stopped near (25.67, 80.24) after 66.13 s of travel.
  After call 960 there were 4,965 consecutive transformer_wait calls.
  Call 973 selected action 7 over filtered Wait. Heading settled at 138°.
- Dynamic 2 stopped near (25.27, 80.17) after 105.38 s of travel.
  After call 1079 there were 4,594 consecutive transformer_wait calls.
  Call 1092 selected action 5 over filtered Wait. Heading settled at −174°.
  Earlier reversals occurred at calls 483 and 986.

Using the frozen package and models in the Noetic image, sample the last
grid before every 100th planning request starting 80 calls after the last
non-wait. No sampled stationary threat appeared over 1.33 s. Both heading
checks in `futile` passed for three of five moving choices on all 49 constant
samples and zero on all 46 dynamic samples. The first sampled grid in each
case allowed a 1 m sweep toward ROS +X. A local exit does not prove a route.

Reconstructing odd-decision trail positions and repeating the final sampled
view for 65 policy evaluations at 2 m/s reproduced filtered Wait in both.
Constant preferred a masked turn (13.58) over Wait (4.95) and the best
clear move (3.05). Dynamic preferred a masked turn (10.04) over Wait (8.01).
Changing the replay input to 1.4 m/s changed both choices. Exact live
scores after reversal and grid receipt order remain unknown. Next capture
the post-reversal scores, mask, speed and grid sequence, then test renewed
turn selection when a clear exit exists while preserving safe traffic waits.

## Shared movement repairs — 2026-12-27

Before retesting, replayed the [original flights](#shared-movement-trials--2026-12-27).
Local probes in `ROS1/build/movement-repair-20261227/` use the original batch
as /batch and the repaired ROS package on PYTHONPATH.

- A* report 776 left 44 ms, so adding 777 left about 36 ms available
  after transport. The old full 40 ms refill did not fit. The last 777
  report showed 11 ms remaining at a stamp already 14 ms old. Unity starved,
  rejected continuations 778–779 and accepted STOP 780 before restart 781.
  Allow partial refills and reserve a controller cycle for STOP if continuity
  becomes uncertain. The cause of the feedback gap remains unknown.
  Transformer 1171 collapsed at float32. Check Unity distance before consuming
  a sequence and split earlier on the same leg to preserve tiny corners.
- `repair.py` samples every tenth command with a 210 ms latency assumption
  and reconstructs bends from the subsequent commanded path. Extra padding
  limited 69 samples per grid planner. After removing it, probing the route
  instead of the initial heading increased cruise samples from 234 to 240
  for A* and 236 to 249 for D* Lite. Relative hysteresis held one A* sample
  and zero D* Lite samples versus 20 and 19 with the old settings.
  These are sensitivity checks. Future commands can differ from the route
  available at the time.
- `returns.py` checks individual recorded pieces against preceding captures
  with 80 ms delay. In both PPO clusters, safe escape tips were followed by
  normal tips with predicted hits beyond the old 250 ms hold. For example,
  near X=35.4 and X=22.1, predictions were about 0.52 and 0.77 s.
  Some vertical corrections remained clear. Use the full 1.25 s horizon
  for normal tips and include response delay on escape release. This replay
  does not reconstruct all queued timing or establish live recovery.
- `review.py` reconstructs the stalled Transformer trail. One permitted
  change of spin on a clear heading yielded seven stationary turns then
  Move on the fixed grid. Log scores and mask on intervention. Preserve
  explicit Wait and reject a reversal toward a blocked exit.

306 affected Noetic tests passed, Pyright clean. Isolated Unity
`visibility-check/motion02.log` recorded WAREHOUSE_CONSTANT_MOTION_VALIDATED,
including collapsed and representable tiny legs and interrupted mixed speeds.
See the [warehouse retest](#warehouse-retest--2026-12-27) for live comparisons.

## Shared movement trials — 2026-12-27

Evidence in ignored `ROS1/build/movement-20261227/` includes the frozen ROS
package, one occluded warehouse flight per algorithm and mode at a 2 m/s
ceiling, and local probes `timing.py`, `replay.py` and `trail.py`. Each run
has Unity `physical.jsonl`, ROS `events.jsonl`, `ros.log` and `grids.jsonl.gz`.
Run the timing probe there with Python 3. Grid and policy probes need Noetic
NumPy and ONNX Runtime with the frozen package's Python directory first on
PYTHONPATH. Grid probes use the last capture before the planning request,
which may differ from the last received grid. Nine arrivals, no observed
contact or load loss. One pair cannot establish repeatability.

### Travel time

Compare Unity elapsed time between first and last movement against distance
divided by 2 m/s. Attribute moving time above this minimum approximately by
the preceding navigation status. Sampled reasons can lag the executed piece.

- Dynamic A* and D* Lite spent about 22 extra seconds each on their own
  paths. About 14 s each coincided with the clearance cap. In
  `movement_safety.normal_speed`, a failed extra 15 cm horizontal padding
  check caps speed at 1 m/s even on straight legs. The visibility probe also
  extends beyond the waypoint along the incoming heading. Check upcoming
  route segments at bends before retuning. Preserve the full loaded sweep.
- Dynamic heuristic added 29 m (about 14.5 s at full speed) and lost
  another 14 s to reduced speed, mainly visibility and hysteresis.
- Dynamic Round 7 added 151.36 m, accounting for 75.68 of the 79.71 extra
  seconds. It spent about 136 s at 2 m/s. Nine escape stops clustered at
  51.7–52.9 and 59.1–60.6 simulation seconds near ROS Y=126.7. The
  supervisor repeatedly released control and re-entered escape. Check
  whether the next normal proposal returns to the predicted hazard.
  The later detour was normal steering. Near X=20 the drone continued to
  Y=193.04 before returning toward the goal (34, 143.5). At 81–90 s several
  sampled grids allowed 4 m toward the goal while PPO kept heading away.
  This does not prove a complete shortcut. Compare matched starts and
  mover phases to isolate what led PPO into that aisle.

### Two distinct queue failures

- Dynamic A* had an 80 ms gap between feedback receipts while the TTL
  budget prevented refill. Unity drained 777 before applying 778, then
  rejected continuations without a restart. STOP 780 recovered. Replay
  delayed feedback against the refill budget. The source of the gap is unknown.
- Dynamic Transformer command 1171 was only 0.64 micrometres long.
  Its endpoints become identical in float32. ROS allows lengths above
  1e-9 m while Unity rejects lengths below 1e-6 m. Command 1172 then
  reported invalid_chain. STOP 1173 recovered. Test representable endpoint
  progress before serialization, preserving exact joins and corners.

### Fixed Transformer wait

After call 365 the planner returned 5,325 consecutive waits until mission
timeout. In 53 sampled grids all five immediate 0.25 m headings were clear
and no stationary collision was predicted. The first turn after moving set
negative spin. After one second `TransformerPlanner.futile` suppressed
opposite turn-in-place actions. A stationary replay using reconstructed
odd-decision trail positions and the grid near call 401 scored opposite
turn 4.97, plain Wait 0.97 and best Move 0.83. The mask left Wait first.
With blank trail or a 1.4 m/s input, Move won. This reproduces a mechanism,
not the exact live logits. The stall clock excludes intentional waits.
Log raw and masked scores on recurrence and test reconsidering a clear
alternative without imposing a deadline on safe traffic waits.

## Experiment 0 — raw learning traces, 2026-12-23

**PPO reinforced right turns that restored motion even when the drone
later circled until timeout.** Of 442 sampled Moves that restored translation
after a sustained block, 438 turned right. Of those 442, **282 occurred in
timeouts**. Successful releases had positive mean normalized advantages in
both chunks. Even in failed flights, releases received positive mean credit
in the first chunk. The parent already preferred right turns on loop inputs.
Stage 2 extended that preference to essentially every first response.
The critic overestimated the remaining return at all 27 sampled timeout
responses. Its buffer error materially changed the local learning signal,
but these traces cannot attribute the steering bias to that error.

### Evidence and scope

Use `ROS1/build/recovery-campaign/control-0-cpu-load-02/`, local to this
checkout. Resolve the historical paths in `state.json` by attempt name.
A and B below mean the two successive **control chunks**, seeds 21 and 22,
from the same 200,019 parent. Both `train/learning/complete.json` records
say `correct_value_key=false`. Counts agree with the numbered files.

| Attempt | End step | Rollouts / rows | Updates / row visits | Rows visited 0 / 1 / 2 / 3 times |
| --- | ---: | ---: | ---: | ---: |
| A, 000 | 300,034 | 1,621 / 100,015 | 4,521 / 289,344 | 94 / 755 / 8,909 / 90,257 |
| B, 001 | 400,030 | 1,623 / 99,996 | 4,533 / 290,112 | 196 / 670 / 7,948 / 91,182 |

Follow the trace format in the [observer](../Training/ppo_avoidance/diagnostics/trace_ppo.py). Join NPZ
`row` to zero-based CSV data row **per launch**. Rollouts were contiguous.
Turn, branch, terminal flag and summed reward matched Unity within the
observer tolerances. All short segments ended at a terminal, all terminal
bootstraps were zero and no partial files remained. A had one extra CSV
row. Exclude it and the unfinished 320 / 64 processed decisions from
trajectory comparisons. Include every actual minibatch in the loss audit,
including 256 distinct unfinished A rows used by the optimizer. Shuffling
and taking whole 64-row batches can omit rows in any epoch.

Keep the 27 / 29 Stage 1 rehearsal goals separate. Completed stochastic
Stage 2 had 54 / 69 unblocked goals, 45 / 29 blocked goals and 13 / 14
timeouts. Long failures account for 39,013 / 42,014 decisions. Row means
weight these flights heavily. Neither repeat visits nor adjacent actions
are independent trials. The deterministic panels below have different starts
from training.

### Where the right turn developed

For each completed Stage 2 episode take the first occurrence of each
condition below. Feed the same rollout grid, vector and mask to all three
CPU ONNX exports, output `deterministic_continuous_actions` × 12°.
SHA-256 matched the parent and both attempt entries in state. Positive is
clockwise about Unity +Y. Cells give right counts and median signed turn.

| Fixed training input | n | Parent | 300,034 | 400,030 |
| --- | ---: | ---: | ---: | ---: |
| Decision following first rejected tick | 101 | 57 / +0.25° | 99 / +2.43° | 101 / +4.04° |
| After ten consecutive five-tick denials | 83 | 45 / +0.18° | 81 / +2.67° | 83 / +4.06° |
| First translation after such a run | 66 | 49 / +1.84° | 65 / +3.98° | 66 / +5.33° |
| First negative loop reward | 44 | 44 / +6.88° | 44 / +7.73° | 44 / +8.45° |

This controls for changing state mix. The observations came from sampled
flights, so the parent need never have visited them. The earlier Stage 1
evidence and these probes place the late
asymmetry before Experiment 0. Its original cause remains unknown.

### What the actor reinforced

A stall sample follows at least ten consecutive fully rejected decisions
in the same episode. Release means positive displacement on that sample,
even if only one tick moved. Wait means branch 0. Loop means a recorded
charge, which misses rotations while stationary. Groups overlap. In
`MoveWaitEpisode.Advance` a full decision costs 0.001 plus 0.005 for
full denial or 0.002 for fully charged motion. Only new best route progress
earns 0.05 per metre. Wait can rotate for the time cost alone. No term
selects a side.

Means below use unique decisions for reward components, segment-end
bootstrap B and raw advantage A. Reward columns give progress, rejection
and loop in thousandths. Mean time was about −1 thousandth throughout.
Terminal rewards were zero except on stall, charged and Wait rows
(mean respectively −0.30/0, −0.63/−0.62 and −0.66/−0.46 thousandths
in A/B). Each pair of rows is in chronological order.

| Event | Decisions | Progress / rejection / loop × 1000 | B | Raw A | Visits | Normalized A | Δmean / Δlog p × 1000 |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| First rejection A | 58 | .63 / −3.09 / 0 | .737 | −.090 | 165 | −.625 | −3.55 / −2.21 |
| First rejection B | 43 | .51 / −3.14 / 0 | .570 | −.032 | 122 | −.201 | 2.76 / .14 |
| Next decision A | 58 | 0 / −4.79 / 0 | .737 | −.087 | 162 | −.600 | 1.04 / −1.68 |
| Next decision B | 43 | 0 / −4.47 / 0 | .570 | −.033 | 127 | −.228 | 4.65 / −.10 |
| Stall A | 19,998 | .01 / −4.89 / ≈0 | .451 | −.090 | 58,673 | −.122 | −.36 / −.11 |
| Stall B | 1,418 | .04 / −4.50 / −.02 | .394 | −.061 | 4,143 | −.329 | 4.61 / −.23 |
| Release A | 325 | .44 / −2.94 / −.22 | .421 | −.028 | 946 | .260 | 3.23 / .56 |
| Release B | 117 | .43 / −2.76 / −.26 | .200 | −.034 | 343 | −.082 | 2.82 / .49 |
| First loop charge A | 16 | 0 / −.87 / −1.15 | .567 | −.100 | 48 | −.250 | −1.96 / −.83 |
| First loop charge B | 28 | .12 / 0 / −1.17 | .419 | −.037 | 81 | −.122 | 1.50 / .45 |
| All charged A | 3,183 | .02 / −.37 / −1.50 | .541 | −.072 | 9,430 | −.002 | .68 / −.46 |
| All charged B | 9,745 | .02 / −.25 / −1.56 | −.103 | −.045 | 28,754 | −.058 | −.01 / .06 |
| Wait A | 9,030 | 0 / 0 / 0 | .325 | −.052 | 26,529 | −.030 | .92 / .21 |
| Wait B | 17,557 | 0 / 0 / 0 | .003 | −.028 | 51,715 | −.004 | −.05 / −.10 |

Visit means use actual normalized advantages and after minus before on
each minibatch. Δmean is raw Gaussian mean × 4° before saturation.
Δlog p sums steering log density and branch log probability for the
sampled action. PPO clips the two ratios separately. Positive normalized
advantage favors a sample until clipping. Changes include the whole
minibatch and optimizer history. A positive change cannot identify which
row caused it.

**Direction and size.** Among stall Moves, split at 4° absolute applied
turn. Each cell gives releases / decisions and mean normalized advantage
over their visits, including Moves that remained stuck.

| Chunk | Small left | Small right | ≥4° left | ≥4° right |
| --- | --- | --- | --- | --- |
| A | 1/5,951, −.168 | 48/6,987, −.142 | 3/2,291, −.185 | 273/4,446, −.017 |
| B | 0/233, −.516 | 11/465, −.379 | 0/51, −.553 | 106/579, −.245 |

Large right Moves were relatively less discouraged. Restricting to visits
with pre-update mean within 2° of straight reduces the large-turn gap
(left/right −.189/−.173 on 6,472/7,992 visits in A, −.565/−.379 on
106/244 in B). Geometry and prior heading still differ. A rightward
sequence can leave only the last right step needed to clear an obstacle.
This comparison cannot rank alternative detours from identical states.

For the response after first denial, large left/right samples numbered
7/17 then 0/25. On charged steps they numbered 8/2,746 then 1/9,033,
and on Wait 55/7,743 then 44/15,472. There is almost no late evidence
about reversing direction. Wait had zero displacement and rejection.
Mean Move probability changed by only +.00002/−.00005 on Wait visits.

**Release versus recovery.** On eventual goals the 117/43 releases
averaged +.494/+.276 normalized advantage. On timeouts the 208/74
releases averaged +.131/−.283. Stall Moves without release averaged
−.133/−.377 overall. Even on failed releases the mean steering log
density rose .00091/.00039 per visit. On charged timeout visits,
51.4%/50.0% had positive normalized advantages and 33.9%/22.8% went
from negative raw to positive normalized. The trainer centers and scales
over each update buffer. A locally less costly action can get positive
credit during a bad flight. There was no consistent positive signal for
circling itself.

To isolate the steering incentive, estimate the derivative of the PPO
surrogate being maximized with respect to the raw Gaussian mean before
each update. Use `r × normalized_advantage × (raw_turn − mean) / std²`,
where r is exp(pre-update steering log density − rollout log density).
Set it to zero when the clipped branch wins. This ignores numerical
stabilizers and precedes minibatch averaging. Positive favors increasing
the rightward mean. On releases in goals it averaged **+.386/+.267**,
on releases in failures **+.152/−.177**. On charged failure samples it
was near zero (+.005/−.011). The second chunk therefore already pushed
back on some failed maneuvers despite the persistent deterministic bias.

### How the critic affected credit

At the decision after first rejection, compare rollout value V with the
actual remaining sum of trainer rewards discounted from that decision at
0.997. These are sampled returns under a changing policy. Grouping by
eventual outcome measures retrospective separation, not calibration of
the expected value for all possible continuations.

| Chunk and outcome | n | Mean V | Mean realized return | Mean bootstrap | Mean raw advantage |
| --- | ---: | ---: | ---: | ---: | ---: |
| A blocked goal | 45 | .702 | .121 | .763 | −.082 |
| A timeout | 13 | .633 | −1.413 | .646 | −.105 |
| B blocked goal | 29 | .563 | .374 | .682 | −.023 |
| B timeout | 14 | .332 | −.744 | .340 | −.053 |

Recomputing generalized advantage backward within each rollout as
`reward + .997 × next_V − V + .997 × .95 × next_advantage`, starting
with saved bootstrap and zero next advantage, matched within 0.000002.
High current V lowers credit. High future predictions offset it. With k
steps to the segment end, the bootstrap contributes
`.997 × (.997 × .95)^(k−1) × bootstrap`. Its mean contribution at
timeout responses was +.128/+.099. Holding other terms fixed, removing
just that term would change the raw advantage from positive to nonpositive
in one of 13 and two of 14 timeout responses.

No blocked response shared a rollout with the terminal reward or first
loop charge. First charges followed responses by 92–1,870 decisions in A.
In B one preceded rejection and 27 followed responses by 11–2,120 decisions. Short
lags can still cross a segment boundary. On charged timeout decisions
V improved from +.538 to −.261 against realized −1.199 and −1.044.
The estimates captured some deterioration while missing much of its
scale. A state value cannot directly prefer one steering direction.

### Did the critic buffer matter?

**Yes for the local objective and gradients.** Every saved
`loss_old_value` equalled `loss_target`. Targets matched rollout targets
within 1.2 × 10⁻⁷. In the pinned ML-Agents
`ModelUtils.trust_region_value_loss`, use prediction p = `before_value`,
target t, old estimate v and per-update `Policy/Epsilon` e. Compute

    max((t − p)², (t − (v + clip(p − v, −e, e)))²)

With v = t the clipped term cannot win. Mean squared error reproduced
every logged value loss within 4.3 × 10⁻⁸. Substitute rollout V for v
on the same float32 inputs, leaving predictions and targets fixed.
Distinguish exceeding the interval from the clipped term strictly winning.

| Chunk | Epsilon range | Outside with V | Clipped term wins | Affected batches | Mean loss actual → separate |
| --- | --- | ---: | ---: | ---: | ---: |
| A | .10002–.13315 | 31,877 | 12,645 (4.37%) | 1,249/4,521 | .014108 → .015296 (+8.42%) |
| B | .10004–.12485 | 15,820 | 6,320 (2.18%) | 806/4,533 | .010525 → .011112 (+5.57%) |

On those wins the separate-key prediction derivative would be zero in
place of 2(p−t) before averaging and weighting. These visits accounted
for 25.1%/20.1% of summed squared prediction derivatives. This does
not measure parameter gradient norms or Adam steps. On blocked goals
the term won on 4.16%/2.73% of 94,287/74,536 visits, adding .00056/.00031
mean loss. On failures it won on 5.93%/1.36% of 115,092/123,993 visits,
adding .00199/.00083. Fewer affected rows can have larger errors.
The overwrite occurred after GAE. It did not replace the baseline used
for those advantages. Future predictions and hence future actor credit
could change. Higher clipped loss alone predicts no navigation benefit.

### Deterministic trajectory review

Across all eight 100-episode CSVs, outcomes and rejected ticks matched
the reports. Start X/Z, goal X/Z and speed were identical between i9
checkpoints by stage, seed and episode. Decision-zero observation hashes
also matched the transferred 400,069 `actions.jsonl` for all panels
(includes speed). All 92 available historical blocked replay starts
matched X/Z within 0.000002 m. Historical absolute starts elsewhere
are supported by identical inputs and seeded generation only.

Stage 2 improved from 178 to 188 goals (13 rescues, three regressions
101/65, 74, 94). Rejected ticks fell from 222,630 to 94,585 while
episodes with ≥2 net rotations rose from 84 to 89. Recovery was 76/98
then 85/97. At the final checkpoint **all 97** responded right.
Subsequently, including that response, 47,991/52,175 decisions were
right on blocked goals and 34,133/34,163 on timeouts. Median longest
full denial was 1.90 s on blocked goals and 1.75 s on failures. Neither
panel had a 100 s continuous stall or Wait (maxima 26.1 and 1.7 s).
Count consecutive five-tick denials and branch-zero decisions separately.

Using the final 1,000 decisions, sum turn/30 for rotations and progress
reward × 20 for new best metres. The [persistent failure screen](PLAN_A.md#recovery-review-before-stage-3)
flagged 21/22 then 11/12 timeouts. The exceptions were 102/36 (+3.55 m,
later rescued) and **102/50** (+10.60 m at 0.31 m/s, still 4.44 route
metres left). The latter rotated 49 times overall and was still making
progress at timeout. The other 11 final failures each turned 23–29 times
in the last window and returned 2–28 times within 0.15 m of its first
X/Z after leaving a 0.35 m radius. This checks actual revisits separately
from net turn. No final goal met the persistent failure screen.

Against 400,069, eight timeouts persisted (101/74, 86, 94 and 102/1,
32, 62, 75, 80). New failures 101/48, 65 and 102/44 returned 26, 23
and 24 times. The fourth was 102/50 above. Rescues 101/40, 77 and
102/49 arrived after 16.1, 3.0 and 33.9 rotations. 102/74 avoided
rejection entirely. Even 101/3 arrived after 53 rotations and 252 s.
Rotation alone does not distinguish a slow detour from a trapped flight.

Stage 1 retained 200 goals at both reviews. Two then four exceeded two
net turns. The final four (101/73 and 102/29, 60, 94) ran at 0.34–0.51
m/s with no rejection or Wait. They accumulated 1.97–3.01 right turns
in the first 20 s and only 0.04–0.11 in the last 10 s. This is early
steering drift even in open space.

### Experiment 0 interpretation

The measured loss and derivative differences support a possible
[isolated critic comparison](PLAN_A.md#isolated-experiments).
Compare prediction errors, relative release credit, repeated returns and
paired arrivals from the same parent. The control cannot establish that
clipping improves prediction or removes a bias inherited from Stage 1.
The final 95/93 gate still fails. Remain at Stage 2, review required.
No training, treatment, holdout evaluation or deployment was performed.

## Offline critic treatment checks — 2026-12-27

Three focused tests passed in the pinned pilot Python environment on the i9.
From `Training/ppo_avoidance/diagnostics/`, the local compatibility library
was supplied through `LD_LIBRARY_PATH`.

```bash
LD_LIBRARY_PATH=../../../ROS1/build/cpu-benchmark-setup/compat/usr/lib \
  ../../../ROS1/build/ppo-pilot-venv/bin/python -B -m unittest -b \
  test_control.ControlTests.test_value_clipping_difference_without_updates \
  test_control.CompleteStageTests.test_generated_cpu_profile_has_import_and_critic_wiring \
  test_trace.TraceTest.test_distinct_old_key_preserves_gae_actor_and_truncated_bootstrap
```

The numerical fixture confirmed the loss and derivative difference.
The generated runner contained the treatment wiring. With optimizer steps
stubbed, separate keys preserved the rollout estimates, bootstrap, advantages,
targets and sampled action log probabilities. No treatment training or
navigation improvement was verified.

## Steering after blockage — 2026-12-27

**Stage 2 learned a strong clockwise response to the loaded-clearance
channel.** The response persisted when the only nearby opening was left.
The tested projections agreed. The evidence does not explain why training
favored clockwise steering or establish that it caused each timeout.

### Physical fixtures and replay

Unity 6000.6.0f1 ran an isolated physics scene using the project's
`LocalVoxelCapture`, `LocalGridProjection`, `SafetyBox`, `TrailMemory` and
`RecoveryMemory`. All 12 static projections matched ROS
`project_loaded_grid` exactly. A velocity fixture mapped Unity (−0.5, 0, 0.75)
to horizontal channels (−0.5, 0.75). On two mirrored 31-sample paths,
the Unity observation formulas and history matched `navigation_vector`
within 0.000001. This checks encoding, not live transport or timing.

Reflecting X by flipping grid columns was exact with the drone on a voxel
boundary. At a 0.125 m offset the two wall distances differed by 11 and 16
tensor entries because the grid origin uses floor. Use physical mirrors.

For each side place a 9.9 × 0.4 m wall across the route, centered 4 m
laterally toward a rail at 7 m that closes that side. Aim straight ahead
12 m. Test four cardinal headings, offsets 0 and 0.125 m on both axes
and speeds 0.4, 1, 1.6 and 2 m/s. For the denied case advance in 1 mm
steps until the current box is clear but 8 mm forward is blocked. Supply
one stationary 0.1 s Move in history. All models requested Move throughout.

| Right turns in 64 probes | 200,019 | 300,034 | 400,030 |
| --- | ---: | ---: | ---: |
| Open view, wall 10 m ahead | 0 | 32 | 12 |
| Wall 4 m ahead | 16 | 50 | 50 |
| Wall 2.04 m ahead | 24 | 64 | 64 |
| Forward movement denied | 30 | 64 | 64 |

These are deterministic decisions on fixtures, not independent flights.
At 400,030, replacing only the restriction channel of an open grid with
the denied one reproduced 64 right turns (median +3.99° versus +4.37°
with the full denied grid). Replacing only raw occupancy gave 40 (+0.26°).

On the 101 recorded first responses above, hold the blocked vector fixed
and swap channels with each episode's starting grid. Starting grid alone
gave 59 right turns (+0.79°), adding blocked raw occupancy gave 70 (+1.05°),
adding blocked restriction instead gave 101 (+3.64°), and both gave 101
(+4.04°). Mixed grids isolate sensitivity and can be physically inconsistent.
Keep clearance checks intact.

### What happened after the turn

In final deterministic evaluation, all 97 blocked flights turned right
initially, yet 85 arrived. Match the 11 persistent timeouts by ascending
speed to the nearest unused blocked success within 0.1 m/s. Median net
rotations after first rejection were 77.88 versus 6.90. Median new best
route progress over the next 100 decisions was 0.48 versus 1.78 m.
Compare timeout 101/65 with success 102/77 at 1.47 m/s (0 versus 4.24 m).
Layouts differ. The first turn alone cannot predict failure.

Stage 2 samples 6–18 random boxes without balancing detour direction.
Among 74 blocked training successes, 50 first traveled 1 m left of their
post-rejection heading line, 23 right and one reached neither threshold.
This measures displacement, not which route was feasible.

Using the same matching rule on stochastic training yielded 21 persistent
timeout/success pairs. At first response, mean critic predictions were
+0.485/+0.580 versus discounted realized returns −0.943/−0.099. Raw
advantages were much closer (−0.074/−0.062). Over the next 100 decisions
mean summed rewards were −0.300/−0.115. The reward distinguishes outcomes
in aggregate, but immediate credit separates them weakly. Outcome grouping
cannot prove that the critic bug caused the bias.

### Does correcting the first turn rescue the flight?

Replayed the final policy for up to 300 s per trip in an offline,
axis-aligned simulation. Start facing Unity +Z at X/Z (0, 0.17) with the
2.04 m wall and a goal 12 m ahead. Both initial grids matched the Unity
denial captures. Subsequent positions used analytical voxel-aligned box
checks, ROS projection and history, five 20 ms ticks per decision and
80 ms Move/Wait transitions. These are synthetic trajectories. Unity
physics and the live controller have not verified them.

| Opening | Unmodified arrivals | First turn set to 12° toward opening | Unmodified net clockwise turns |
| --- | ---: | ---: | ---: |
| Left | 4/4 | 4/4 | 4–29 |
| Right | 0/4 | 0/4 | 83–89 |

At each of the four speeds, both variants cleared the left detour and
neither crossed the right-hand passage. At 1.6 m/s the unmodified policy
arrived in 30.2 s on the left and timed out after 87 turns on the right.
One steering correction was insufficient. Turning right initially does
not imply the drone travels around the right side.

**Recommendation:** Preserve these cases as regression tests. Before
choosing a training change, reproduce the 1.6 m/s pair in the Unity
training arena and compare heading, displacement along the wall and
route progress over successive turns. If the asymmetry persists, prioritize
training on paired detours and measuring sustained progress on each side.
The critic fix remains a separate hypothesis. Keep Stage 3 paused.

Local evidence is in `ROS1/build/ppo-steering-review-20261227/` (ignored).
From `ROS1/build/recovery-campaign/control-0-cpu-load-02/` run
`env LD_LIBRARY_PATH=../../cpu-benchmark-setup/compat/usr/lib ../../ppo-pilot-venv/bin/python -B ../../ppo-steering-review-20261227/replay.py`.
The probe sources, Editor log and captured tensors are alongside the replay.
Run the same command with `detour.py` for the 16 simulated trips.

## Mirrored Unity detours and training exposure — 2026-12-27

**The drone drifted left along both walls while steering clockwise.**
This carried it past a left opening and away from a right opening.
Training included nearby routes on both sides, but few examples forced
a particular side across the whole arena. The evidence supports testing
sustained recovery on paired detours. It does not establish what originally
caused the bias.

### Unity reproduction

Ran the [offline pair](#does-correcting-the-first-turn-rescue-the-flight)
at 1.6 m/s in an isolated Unity 6000.6.0f1 Editor project. Used the training
arena geometry, loaded SafetyBox queries, voxel projection, route field,
history and Move/Wait logic. A diagnostic driver supplied the matched
start, prior Move and five 20 ms ticks per decision, calling the frozen
400,030 ONNX model on CPU. No learner, ML-Agents scheduling, ROS controller
or warehouse traffic participated.

| Nearby opening | Unity outcome | Net clockwise turns | Denied ticks | Offline turns / denied ticks |
| --- | --- | ---: | ---: | ---: |
| Left | Arrival at decision 302 | 5.07 | 437 | 5.07 / 437 |
| Right | Timeout at 300 s | 87.17 | 1,217 | 87.19 / 1,222 |

Both initial grids matched offline exactly. At 10 s, Unity X was −1.53 m
on the left-opening run and −1.11 m on the right-opening run, within
0.001 m of offline. Both headings had completed about two clockwise turns.
Best remaining route distances fell from 16.34 m to 14.75 and 15.43 m.
The right-opening run never improved that best again. Its maximum X was
1.10 m, short of the 2.58 m needed to clear the wall. The left-opening
run reached X = −4.32 m. On the timeout, Unity and offline position first
differed by over 1 cm at decision 1,776, well after the drift began.

### Feasible routes versus observed crossings

Regenerated all 224 completed Stage 2 training episodes from seeds 21/22
using the original generator, retries and route acceptance. Start, goal
and speed agreed within 0.000001. All 448 grids matched exactly at start
and after the first rejection, or after the midpoint decision if unblocked.

Sample the direct line every 0.025 m on a 0.25 m Unity loaded-clearance
grid. Across the first blocked span, draw a perpendicular line at its
midpoint. Count sides where a free edge joins four-connected paths from
start and goal on their respective halves. Moving the cut to either
quartile preserved the labels. Record the first actual crossing separately.
This measures a single crossing on a discretized map. Longer paths can
leave the corridor or cross repeatedly. Four cases were ambiguous.

Across the full arena, 124 direct lines were clear, 91 allowed either
side, two only left, three only right, zero neither and four unknown.
The only left-only arrival was 21/70. All three right-only cases timed
out below 1 m/s (21/136, 22/29, 22/72). These counts are too small for
a comparison of sides.

The mirror fixtures themselves allow a long way around the far rail end.
To measure nearby alternatives, repeat with paths limited to 6 m either
side of the direct line. This is a diagnostic choice, not a sensor model.
At 6, 9 and 12 m the numbers requiring left/right were 22/27, 4/10 and
2/5. Right-side examples were present. The conclusion depends on detour
distance.

| Within 6 m | Speed (m/s) | Trips | First crossing L / R / none | Arrivals / timeouts |
| --- | --- | ---: | --- | --- |
| Left only | <1 | 9 | 6 / 0 / 3 | 6 / 3 |
| Left only | 1 to <1.5 | 6 | 6 / 0 / 0 | 6 / 0 |
| Left only | ≥1.5 | 7 | 5 / 1 / 1 | 5 / 2 |
| Right only | <1 | 9 | 1 / 5 / 3 | 6 / 3 |
| Right only | 1 to <1.5 | 9 | 2 / 6 / 1 | 7 / 2 |
| Right only | ≥1.5 | 9 | 0 / 7 / 2 | 7 / 2 |
| Either | <1 | 20 | 10 / 5 / 5 | 15 / 5 |
| Either | 1 to <1.5 | 15 | 8 / 4 / 3 | 10 / 5 |
| Either | ≥1.5 | 10 | 5 / 5 / 0 | 9 / 1 |
| Neither | <1 | 2 | 0 / 0 / 2 | 0 / 2 |

Clear-line arrivals by ascending speed band were 43/43, 39/39 and 41/42.
Unknown cases had 1/1, 2/3 and 0/0 arrivals. The policy was free to leave
the corridor. These are stochastic training outcomes across changing
weights, not a score for the final deterministic policy.

### Did circling pay?

Among the 91 full-arena either-side trips, split arrivals at two absolute
net rotations. This proxy can miss alternating turns. Means use recorded
reward components and realized return discounted at 0.997 from the start.

| Outcome | n | Progress | Time | Rejection | Loop | Terminal | Discounted return |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Lower-turn arrival | 16 | 1.35 | −0.36 | −0.21 | 0 | 2 | 1.35 |
| Circling arrival | 54 | 1.46 | −0.91 | −1.13 | −0.07 | 2 | 0.35 |
| Timeout | 21 | 0.61 | −3.00 | −5.10 | −0.75 | −2 | −0.45 |

Match nearest pairs without replacement per comparison, scaling differences
by the limits of 0.2 m/s speed, 10 m initial route, 3 m blocked span and
10 m distance to the cut. Lower-turn arrivals earned higher discounted
returns in 8/10 pairs against circling arrivals and 6/6 against timeouts.
Circling arrivals beat timeouts in 14/15. Layouts and policies still differ.

Mean critic estimate / realized remaining return / raw advantage by event
appear below. Release is first translation immediately after five denied
ticks. Revisit is first return within 0.2 m of the initial blockage after
leaving 0.4 m. Each episode contributes at most once per event.

| Event | Lower-turn arrival | Circling arrival | Timeout |
| --- | --- | --- | --- |
| After first denial | 1.05 / 0.45 / −0.16 (5) | 0.59 / −0.03 / −0.06 (49) | 0.53 / −1.02 / −0.09 (21) |
| Release | 0.90 / 1.10 / 0.11 (5) | 0.63 / 0.19 / 0.03 (46) | 0.49 / −0.92 / −0.03 (21) |
| Revisit | No cases | 0.48 / −0.40 / −0.04 (11) | 0.46 / −0.94 / −0.07 (10) |

The full return generally favored efficient arrivals. At failed releases
6/21 raw advantages were positive. None of the 21 first revisits incurred
a loop charge on that decision. Local credit can therefore be weak when
the eventual cost is large. Outcome-conditioned comparisons cannot isolate
the critic bug or establish that stronger penalties would help.

**Review recommendation.** Keep the current observation and safety contracts.
For the next controlled comparison, pair mirrored layouts with one nearby
escape and verify both sides at each speed. Track displacement toward the
opening, time to clear, repeated visits, arrival and contacts. Compare
against unchanged training with the same parent and budget. Keep critic
correction separate. No training or Stage 3 advancement is authorized.

Local evidence in `ROS1/build/ppo-detours-20261227/` is ignored by Git.
It includes the Unity driver, logs, inputs, flights, layouts and per-episode
`exposure.csv` and `corridor.csv`. From the control directory above use the
same pilot Python and library path with `../../ppo-detours-20261227/`
followed by `verify.py`, `checks.py`, `detours.py`, `stability.py`,
`corridor.py`, `credit.py` or `compare.py`. The last script also needs the
earlier local offline replay. The Unity adapter uses machine-local paths.

## Navigation efficiency review

**Prioritize recovery after blockage.** Open flight was usually efficient.
The Stage 1 parent never accumulated a full turn on the open panel. After
Stage 2 training, 11/200 final open flights did, including four with ≥2 turns.
Keep open steering as a regression check. The dominant loss was repeated
turning after movement resumed.

### Evidence and definitions

Matched stage, seed, episode, initial observation hash, endpoints and speed
across the 300,034 and 400,030 deterministic evaluations (101/102, 800
completed flights). Excluded seven unfinished tails. Verified action,
position/displacement, rejection, outcome and elapsed records against
the traces and reports. Matched the 200,019 parent’s 200 open starts by
observation hash, including speed. Its reports support time and turning
only. Never mix these panels with stochastic training.

Rebuilt 200 static layouts in isolated Unity. All starts, goals and speeds
matched. Across both stages, 77 of 454,004 route samples differed by
>0.0001 m replaying decision endpoints. Replaying intervening movement
ticks resolved all 77 (300k, 101/40 and 101/88). The field retains its
last finite distance through tight spots.

Reference ends within 1 m of the goal. Use straight distance minus 1 m
for open flight and 118 static routes clear at 1 cm sampling. For the
other 82, use eight-neighbor A* on the 0.25 m loaded SafetyBox grid,
connecting the start to nearby free corners and disallowing diagonal
corner cuts. Divide by commanded speed for an ideal time estimate.
Neither reference models steering or restart delay. Three arrivals beat
the grid estimate by up to 5.7%, so treat ratios as estimates. Using
the training field minus 1 m instead changed the final blocked median
path ratio from 1.71 to 1.72.

### Arrival efficiency

Each entry is median / 90th percentile among arrivals. Ratios are actual
divided by reference. Turns sum absolute steering degrees divided by 360.
Progress is the percent of moving decisions improving the best recorded
route distance by >0.00001 m. A valid detour can temporarily lose ground.

| Panel | Arrived / trips | Path ratio | Time ratio | Turns | Turns per 10 m | Progress % |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Open 200k | 200/200 | — | 1.05/1.09 | 0.22/0.29 | — | — |
| Open 300k | 200/200 | 1.01/1.17 | 1.01/1.17 | 0.13/0.93 | 0.03/0.19 | 100/100 |
| Open 400k | 200/200 | 1.02/1.05 | 1.02/1.05 | 0.18/0.36 | 0.04/0.08 | 100/100 |
| Static 300k, never denied | 102/102 | 1.01/1.38 | 1.02/1.42 | 0.11/1.08 | 0.06/0.49 | 100/100 |
| Static 400k, never denied | 103/103 | 1.03/1.37 | 1.03/1.37 | 0.14/1.88 | 0.07/0.53 | 100/100 |
| Static 300k, denied | 76/98 | 1.53/2.23 | 2.13/3.53 | 4.16/14.08 | 1.04/3.46 | 72/88 |
| Static 400k, denied | 85/97 | 1.71/3.48 | 2.17/4.81 | 5.91/30.77 | 1.38/4.50 | 63/88 |

Final blocked arrivals traveled 20.73/54.95 extra metres and accumulated
5.88/30.57 signed net turns clockwise. Median excess time was 27.2 s.
50/85 took at least twice the estimated time. At 300k, six open flights
had denials. Neither the parent nor the final open panel had any.

| Static blocked speed (m/s) | 300k arrivals | 300k time ratio | 400k arrivals | 400k time ratio | 400k turns |
| --- | ---: | ---: | ---: | ---: | ---: |
| <1 | 33/43 | 2.15/3.25 | 40/43 | 2.30/4.03 | 13.72/34.20 |
| 1 to <1.5 | 15/22 | 1.68/2.24 | 19/24 | 1.72/4.92 | 3.18/16.56 |
| ≥1.5 | 28/33 | 2.69/3.84 | 26/30 | 2.28/4.96 | 4.60/14.64 |

### Recovery and paired outcomes

Measure from the end of the first decision with denied ticks. Release
is the next decision with translation. Recovery requires improving the
pre-denial best by 0.5 m. Times below exclude unresolved events.

| Static group | Release seconds | Recovery seconds | Unresolved recovery | Returned to blockage |
| --- | ---: | ---: | ---: | ---: |
| 300k arrivals | 2.15/12.65 | 5.70/18.94 | 1/76 | 11/76 |
| 400k arrivals | 0.90/3.86 | 5.30/19.22 | 0/85 | 19/85 |
| 300k timeouts | 1.35/7.09 | 8.10/28.92 | 7/22 | 11/22 |
| 400k timeouts | 1.05/9.32 | 4.05/16.99 | 4/12 | 5/12 |

Every blocked flight resumed translation, including every timeout. At
400k, 8/12 timeouts also improved by 0.5 m. Median denied time was
9.92 s on blocked arrivals and 45.98 s on timeouts. Only one trip in
each group chose Wait. The usual 0.08 s stationary transition counts
separately. The 12 timeouts traveled a median 341 m in 300 s.

Of 175 paired static arrivals, 69 were denied in both runs, 96 in neither,
and 10 changed status. On those 69, median paired changes were −1.6 s
to release, −1.78 s total time, +0.116 path ratio and +0.98 absolute
turns. Only 23 paths shortened. The 90th percentile path ratio rose
from 2.29 to 2.92. New rescues alone do not explain the long paths.

No contacts were reported. Static outcomes from 300k to 400k by seed/episode:

- Rescued (13) — 101/3, 8, 10, 31, 40, 50, 55, 64 and 102/27, 30, 36, 73, 90.
- Regressed (3) — 101/65, 74, 94.
- Timed out twice (9) — 101/48, 86 and 102/1, 32, 44, 50, 62, 75, 80.

A revisit means returning within 0.2 m after leaving 0.4 m. Scanning
anchors every ten decisions found revisits in 74/83 final static arrivals
with ≥2 absolute turns. For example, 101/88 never revisited the initial
blockage but returned six times near a later anchor. It resumed in 0.7 s,
needed 79.2 s for 0.5 m progress and traveled 162.36 m against 26.03 m.
By contrast 101/21 traveled 33.40 m against 30.84 m and recovered in 2.7 s.
As in the mirrored trials, turning can restore motion without sustained
progress. These traces alone cannot establish the learning cause.

### Proposed review criteria

Keep existing safety and per-seed arrival gates. On the same starting
panel report all failures separately and compare common arrivals. Target
lower median and p90 path and time ratios on paired blocked trips without
increasing persistent loops. Check both nearby opening directions and
each speed band. Keep open p90 time ratio ≤1.10 and investigate every
open trip with a full turn. These are proposals for review.

Local evidence is ignored under `ROS1/build/ppo-efficiency-20261227/`.
`trips.csv` contains per-trip results and `summary.csv` groups arrivals
by checkpoint, stage, blockage and speed. From the Experiment 0 control
directory use the pilot Python with the library path above to run
`../../ppo-efficiency-20261227/routes.py`, then `measure.py`,
`summarize.py`, `paired.py`, `details.py` and `loops.py`. Saved Unity
reference and validation data are required. No holdouts were used.

## Frozen PPO with local goals

**Keep the existing navigation configuration.** On six selected static
trips, 1 m handoffs rescued one timeout and lost one arrival. The right
opening still failed even when PPO reached the corner. The tighter 0.15 m
handoff also caused circling in open space.

### Protocol

Used the [isolated Unity arena](#unity-reproduction) and frozen 400,030
Move/Wait v2 checkpoint. [LocalGoalPlanner](../ROS1/package/python/drone_sorting/mapping/local_goals.py)
with LocalPlanner searched the current observed 48 × 48 × 24 grid within
4 m. Only the target bearing and range changed in the policy input.
Kept heading, measured history and final-goal progress across handoffs.
PPO retained steering and Move/Wait. SafetyBox checked each movement tick.

This adapter selected a new target on reaching the previous one, without
continuous replanning or ROS map memory. The final arrival radius stayed
1 m with a 300 s limit. The six cases were chosen for diagnosis from
previous evaluations. All unguided outcomes matched, within 0.02 s and
0.21 m of recorded time and path length. No training or holdouts.

### Short targets and paired trips

At 1.6 m/s in open space, tested distances 2, 3 and 4 m at eight bearings
45° apart with a fixed initial heading. All 24 came within 1 m (median
3.45 s), but only 5 came within 0.15 m in 30 s. These probes continued
past 1 m to measure precision.

| Trip | Direct seconds | Local 0.15 m | Local 1 m |
| --- | ---: | ---: | ---: |
| Open 12 m | 7.08 | Timeout | 6.98 |
| Left opening | 30.18 | Timeout | 25.42 |
| Right opening | Timeout | Timeout | Timeout |
| 101/21 | 58.22 | Timeout | 57.02 |
| 102/77 | 22.58 | 32.90 | 32.80 |
| 101/3 | 252.40 | 222.68 | 199.22 |
| 101/88 | 119.40 | Timeout | Timeout |
| 101/65 | Timeout | Timeout | 33.68 |
| 102/32 | Timeout | Timeout | Timeout |

The selector placed mirrored endpoints at Unity X/Z (±2.625, 3.125) m.
The right target was reachable around the wall. PPO came no closer than
3.54 m to it. Two additional paired probes supplied the first bend of
the smoothed search path. The left opening took 25.16 s with a 1 m
handoff and 26.96 s when also requiring a clear loaded sweep to the
next point. Both right trips timed out. With the sweep check, the drone
reached X = 2.624 m before switching, enough to clear the corner, but
never advanced beyond Z = 0.171 m. It accumulated 83 turns.

**Interpretation.** A usable target radius matters, and reaching a bend
does not establish that PPO can follow the next leg. Test paired turns
and sustained progress through successive targets before considering
deployment. This small static experiment cannot rank retrained policies
or establish dynamic warehouse performance.

Local evidence in `ROS1/build/ppo-local-goals-20261227/` includes
`comparison.csv`, the 51 primary traces in `guided/`, four follow-ups in
`bends/` and `gated/`, isolated drivers and Editor logs. Run `check.py`
there with the pilot Python to compare with the local efficiency results.
The temporary drivers use machine-local paths. These files are Git-ignored.

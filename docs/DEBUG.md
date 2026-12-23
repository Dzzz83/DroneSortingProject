# Checkpoint 5 — Stage 2 timeouts

Separate warehouse investigation: [Round 6 at 2 m/s on the extended yard](round6-highspeed-diagnosis.md).
The refill/reporting repair passed three subsequent 1.2 m/s trials; 1.6 and 2.0 m/s
remain unsuitable for the demo after moving-forklift contacts. The curriculum
investigation below is preserved.

## Revised reward experiment — 2026-12-22

The runner stopped at `review_required` before Stage 3. Use the completed
evaluation directories indexed by `completed_chunks` in
`ROS1/build/curriculum-results/cp5-reward-v1-20261221-01/state.json`.
Both final Stage 2 reports use the `-retry-1` directories. Exclude the
interrupted partial attempts. The final export report confirms optimizer
restoration, matching actions and byte-identical exports at 500,067 steps.

Stage 1 passed 200/200 at both checkpoints. Stage 2 improved from 85/84
to 95/89 goals on seeds 101/102. All 16 remaining failures were timeouts.
Seed 102 missed the 95/100 target by six. No contact was recorded.
On the 200 matched Stage 2 starts, 167 succeeded twice, 17 recovered,
14 failed twice and two regressed (seed 102 episodes 49 and 75).
Stage 2 action digests matched for both checkpoints. All 154,264 and
118,139 decisions selected Move. The 0.08 s of waiting per episode was
the startup transition. Rejected physics ticks fell from 318,330 to 85,883.
On the 167 paired successes median time fell from 25.8 to 25.4 seconds.
The original 400,115 model achieved 139/200. On the only 33 comparable
original 500,085 starts, goals rose from 15 to 31 with the revised model.
These results do not establish that any one reward change caused the gains.

### Failure mechanism

All 16 timeouts involved sustained left turns. After the first rejected
movement, 13 never issued another right turn. Across all 16, 45,576 of
45,729 decisions from first rejection onward turned left. Net heading change
was 35–88 full rotations per episode. In 13 cases the last 100 seconds
fit inside a bounding box with diagonal under 5 m. The closest sampled
approach among failures was 5.28 m away (arrival radius 1 m).

Both successful and unsuccessful trajectories turn left when blocked.
Every decision containing a rejected tick turned left, including 6,726
such decisions in 66 successful episodes. The failures repeatedly returned
to blocked positions. Rejections consumed 28–116 seconds per timeout.
Rejection means the safety check prevented translation, not physical contact.
`DronePolicyPilotAgent.DynamicAction` still updates heading while blocked.

| Blocked stretches on direct route | Episodes | Timeouts at 400,082 | Timeouts at 500,067 |
| --- | ---: | ---: | ---: |
| None | 118 | 1 | 0 |
| One | 63 | 20 | 8 |
| Two or more | 19 | 10 | 8 |

Using the generated arena, sample `SafetyBox.Blocked` at 2 cm intervals
from start to the edge of the goal radius. Count contiguous blocked stretches,
which can include several objects. This describes the layout, not the
actual flown path. Seed 102 had 44 obstructed routes versus 38 for seed 101,
including 11 versus 8 with multiple obstructions. Both regressions had one
obstruction. The 5 versus 11 failures alone give weak evidence of a seed
effect (two-sided Fisher exact p ≈ 0.19, treating layouts as independent).

### Focused controls and limits

- At the 11,572 decisions with rejected motion in the failures, test nine
  turns from −12° to +12° in 3° increments from the pre-decision state.
  In 1,251 cases at least one sampled turn cleared all five physics ticks.
  The rest may need earlier steering or additional turning time. A clear
  next step does not establish a route to the goal.
- At decisions 2100, 2400, 2700 and 3000 in each failure, deterministic
  inference exactly reproduced all 64 turns. All turned left, including 38
  with the goal to the right. A synthetic X reflection of the grid, heading,
  velocity, relative bearing, previous turn and trail directions still gave
  64 left turns. Clearing trail values alone retained all 64. This supports
  a learned directional bias in these states. It does not identify its
  training cause or prove that turning right would succeed.
- Reconstructed all 200 final episodes and the same 16 layouts at 400,082
  in disposable Unity Edit mode using the evaluation seeds, episode indices,
  saved turns, initial 80 ms transition, runtime timestep and loaded safety
  box. All outcomes and rejection counts matched. All 2,357 sampled input
  hashes matched, covering starts, periodic timeout observations and samples
  after blocked movement. This was recorded-action replay, not new training
  or a coupled warehouse trial.

Local evidence in `ROS1/build/reward-experiment-check/` includes
`stage2-500067-diagnosis.csv`, `stage2-timeouts.png` and
`stage2-500067-replay.npz`. Archive keys use chunk index, seed and episode.
Trace columns are Unity X/Z, goal X/Z, speed, distance, relative goal angle
in radians, normalized turn, rejected ticks, route distance and end distance.
Samples store the decision index as int32 bits followed by the grid and vector.
Options store the direct obstruction count then clear turn counts per decision.
Maps mark blocked loaded positions at 0.25 m cell centres.

### When the left bias appeared

Feed each export the same 16 observations immediately after the first
rejected decision in the final failures. The Stage 1 parent turned left
3/16 times, the revised 400,082 model 15/16 and the revised 500,067 model
16/16. Earlier Stage 1 attempts 001 and 002 gave 16/16 and 11/16 respectively.
Both original Stage 2 exports also produced 16/16 left turns, though
the original 500,085 model selected Wait in all 16. The parent already
turned left on 62/64 late loop inputs. Thus the tendency near first
blockage strengthened during Stage 2 in both runs. These selected inputs
do not establish why training favored left or how often earlier policies
would reach those states themselves.

### Goal direction and trail memory

For each of the 64 late inputs above, vary only the sine and cosine of
the goal bearing from −180° through 175° in 5° steps. Count inputs where
the final model turns left at every sampled angle.

| Grid | Trail memory | Always left |
| --- | --- | ---: |
| Recorded | Recorded | 64/64 |
| Recorded | Zeroed | 57/64 |
| Clear reference | Recorded | 27/64 |
| Clear reference | Zeroed | 0/64 |

These are synthetic sensitivity tests. Clearing the grid uses a saved
open Stage 1 grid with the same footprint boundary. No clearance checks
are disabled during motion. The two input groups together can outweigh
the influence of goal bearing. An always-left response on these inputs
does not imply that the policy always turns left elsewhere.

`TrailMemory.Write` probes 3 m away with a 1.5 m radius. A loop confined
within 1.5 m of the current position can escape those probes. Eleven of 64
late samples had no active directional probes. The separate distance flown
since best progress saturates at 50 m and was saturated in 44/64. This
observation encodes no additional distance beyond that point. Zeroing only
this scalar weakened the left turn on 63/64 inputs (median change 0.63°
per decision). Thus the model responds to a signal of prolonged poor
progress by steering farther left on these samples.

### Closed-loop diagnostic controls

Use the 82 final Stage 2 episodes with at least one blocked physics tick,
including all 16 timeouts and 66 goals. In a disposable Unity Edit-mode
copy, regenerate the static layouts and feed fresh observations to the
frozen 500,067 ONNX policy at each decision. Reuse sensor grids within a
layout only at identical snapped origins. Retain the normal loaded safety
box, 80 ms branch transition, 1 m arrival radius and 300 s timeout.

Brief turn controls override steering by 9° per decision for eight decisions
(72° total), then return control to the same policy. Start at the first
decision containing a rejected tick in the baseline, or ten decisions
earlier, clipped at episode start. These are diagnostic interventions with
advance knowledge of a blockage. Memory tests zero selected inputs from
the original first blocked decision onward while still recording the trail.
No model update, new training or warehouse trial is involved.

For sustained reflection, mirror the observation about world X = 0 from
the trigger onward (reverse grid columns, negate X velocity and heading,
relative bearing sine and previous turn, reverse the directional probe
order around the forward axis). Negate the resulting steering action back
into the real layout. The same safety checks still run in the original
world. This changes the policy's preferred side throughout the detour.

| Intervention | Rescued of 16 | Lost of 66 |
| --- | ---: | ---: |
| Brief left, early | 2 | 2 |
| Brief right, early | 4 | 2 |
| Brief left, at blockage | 1 | 0 |
| Brief right, at blockage | 0 | 1 |
| Sustained reflection, early | 10 | 9 |
| Sustained reflection, at blockage | 11 | 10 |
| Zero all trail inputs | 0 | 2 |
| Zero directional probes | 0 | 1 |
| Zero both progress history inputs | 0 | 1 |

All 87,750 baseline steering and branch outputs matched the recorded
actions exactly, as did episode lengths, rejection counts and outcomes.
Both Unity runs exited successfully. All 820 episodes used Move throughout.
See `ROS1/build/reward-experiment-check/stage2-turn-study.csv` and
`stage2-turn-study.png`. The CSV records the baseline first blocked decision
(zero-based), decision count, arrival, rejected physics ticks, closest goal
distance in metres, net left rotations and Wait decisions.

### Conclusion and limits

Sustained reflection at blockage rescued 11 failures but created 10 new
timeouts. The five persistent failures under that control accumulated
50–79 net **right** rotations. The loop persists with either handedness.
Removing all memory reduced median net left rotations on the original
failures from 58 to 39 but recovered none. Fourteen different failures
reached the goal under at least one control. This is a retrospective
union across different interventions, not an achievable score for a
single tested policy. Seed 102 episodes 1 and 50 resisted every control.

The two unresolved baseline traces differ. Episode 1 reached its best
route-field distance of 35.70 m at 185.2 s. At 298.6 s it was just 7.04 m
from the goal in a straight line but still 38.83 m away by the route field.
Trail progress uses straight-line distance while reward uses route distance,
so those signals can disagree. Episode 50 at 0.314 m/s was still improving
its route distance at 299.5 s (35.02 m initially, 8.34 m remaining) after
about 49 net rotations. The field is a training estimate of traversable
distance. These traces do not prove that either layout is impossible.

The evidence implicates persistent circling and sensitivity to detour side
and timing. It does not identify a training update responsible for the bias.
No repair was applied. The runner remains at review before Stage 3.

### Recovery preflight follow-up — 2026-12-22

The separate v2 recovery contract and direction-neutral cost are implemented;
no new learning ran. [Preflight controls](verification.md#cp5-recovery-preflight)
reproduced all 82 blocked episodes exactly and compared Unity/ROS features.
The retained trigger charged all 16 failures and 21 successful controls, including
tight circling in seed 102 episode 62. All 66 successful totals remained above
stationary timeout, but the controls cannot establish future learning gains or
rule out charges on useful detours. Configured Noetic verification now passes;
the fresh `-02` preparation is ready at step 0. Training has not started and
requires separate authorization.

## Original retention regression

The user requested a pause after repeated regression while learning Stage 2.
That original run remains paused. The revised experiment above used a separate
run directory. No restart of the original run is authorized.
The independent i9 CPU benchmark remains
running on the other machine according to the user and was not controlled here.
Round 6 remains deployed.

## Reproduction

Read saved `evaluation.json` and `actions.jsonl` under
`ROS1/build/curriculum-results/cp5-20261221-01/attempt-003-stage-1`,
`attempt-004-stage-2` and `attempt-005-stage-2`. No new evaluation was launched.
Seeds 101 and 102 pin the same stage/layout sequence for checkpoint comparisons.
For offline replay use the pinned pilot environment and each attempt's
`model.onnx` with `action-fixtures.npz` (decisions 0 and 10, alternating).
Use CPU ONNX Runtime, both actions enabled, and deterministic outputs.
Expose the discrete Softmax output in memory to inspect Move probabilities.
For the controlled input comparison, copy channel 1 of Stage 1 seed 101
episode 4 decision 0 (no wall visible) over channel 1 of each test grid.
Keep the other planes and vector unchanged. This synthetic probe isolates
model sensitivity and cannot establish physical safety or arrival.

## Evidence and investigation

- At 300,056 steps Stage 1 passed with 100/100 goals on each seed. Export
  parity passed on 200 recorded action samples; accepted weights are preserved.
- At 400,115 steps Stage 1 fell to 89/100 on each seed; Stage 2 achieved
  70/100 and 69/100. All remaining episodes timed out, with zero contacts.
- At 500,085 steps Stage 1 fell to 57/100 and 56/100. Of 87 timeouts,
  79 spent the whole 300-second episode waiting. Stage 1 reported no rejected
  actions. Stage 2 seed 101 was interrupted at 33 episodes: 15 goals,
  18 timeouts, zero contacts. Seed 102 did not start; no complete Stage 2 gate.
- Code inspection confirms optimizer/model resume, 20% earlier-stage rehearsal
  and fixed evaluation seeds. These checks do not prove the complete training,
  reward or evaluator implementation is correct.
- The observed regression is separate from the earlier swap-monitor false stop.
  That repair remains applied as monitoring revision 001. Original attempt 000,
  archived manifests, repair tests and thresholds remain preserved; see
  [verification](verification.md#ppo-curriculum-checkpoint-5) and
  [operations](operations.md#curriculum-training).

### Offline replay and input comparisons

- Model hashes matched the reports. All 1,666 saved turn and branch outputs
  replayed exactly across the three attempts. All 200 Stage 1 initial grids
  and vectors matched across checkpoints. Initial Wait counts rose from
  0 to 21 to 79. On the 79 latest full waits, median initial Move probability
  fell from 99.99% to 64.8% to 15.2%. The intermediate exports at 424,952,
  449,987 and 474,967 steps chose Wait on 12, 63 and 99 starts respectively.
  The change was uneven.
- Trace lengths and digests matched for attempts 004 and 005. At 500,085
  all 79 initial Stage 1 waits persisted for all 3,001 decisions. The
  remaining eight timeouts began with Move and later spent 142–277 s waiting
  including transitions. All 113 successes spent only 0.08 s in transition.
- Stage 1 has no interior obstacles. `AvoidanceLayout.Ends` points the agent
  across a bounded arena. In all 79 stalls the only occupied strip was a
  boundary wall behind the starting heading (39 horizontal, 40 vertical).
  Other starts with walls succeeded. `LocalGridProjection.Project` expands
  obstacles by the loaded footprint in channel 1. Replacing that plane alone
  flipped all 79 to Move at both sampled decisions. Replacing raw occupancy
  alone flipped only eight starts. Setting normalized speed alone to 0, 0.5
  or 1 changed none of the 200 starting branches.
- Stage 2 seed 101 had 33 matching initial observations across attempts 004
  and 005. Goals fell from 23 to 15 and rejected physics steps from 14,487
  to zero. Seven latest episodes waited throughout. The same channel 1
  probe flipped all seven initial waits. This subset cannot establish the
  full gate result or explain every later stall.

### Direction versus proximity

The 500,085 model saw the same 200 Stage 1 and 200 Stage 2 starting inputs
from attempt 004. Count the smallest centred square containing a restriction
cell (channel 1, zero-based slice `[24-r:24+r,24-r:24+r]`). These descriptive
bands were chosen after inspecting Stage 1. They measure the grid representation,
not physical separation. Stage 2 here is offline inference on saved starts only.

| Square half-width r | Stage 1 initial Wait | Stage 2 initial Wait |
| --- | ---: | ---: |
| 1–8 cells | 71/71 | 51/58 |
| 9–10 cells | 8/20 | 5/19 |
| 11 or more cells | 0/109 | 0/123 |

Negating just the two heading components (vector indices 3 and 4) while
keeping the goal straight ahead retained 75/79 and 55/56 Wait choices.
This synthetic rotation changes travel direction relative to the fixed world
grid. The signed heading is available to the network, but these choices
depend much more on nearby restrictions than on which way the agent faces.
Changing only the previous branch to Move retained 76/79 Stage 1 waits.

### Eight late Stage 1 timeouts

Seed 101 episodes 7, 60, 69, 85 and seed 102 episodes 13, 19, 32, 35
first chose Wait at decisions 570, 246, 400, 682, 234, 389, 285, 276
respectively. All were 1.012–2.317 m from the goal (arrival radius 1 m).
Three never moved again. Five resumed but still timed out.

- In six cases, swapping in the preceding grid alone restored Move. Using
  the preceding vector alone left Wait unchanged.
- For seed 101 episodes 7 and 85 the grid did not change. Restoring only
  the previous relative goal bearing (vector indices 0 and 1) raised Move
  probability from 49.84% to 50.24% and 49.82% to 50.13% respectively.
- Replacing only the restriction plane with the clear reference restored
  Move in all eight (95.6–97.7%). Both older models also chose Move on all
  eight unmodified inputs. This explains the first switch, without showing
  what would have happened after a different decision.

### Reward accounting

`DronePolicyPilotAgent.DynamicAction` calls `MoveWaitEpisode.Advance` every
0.02 s. Both branches cost 0.01 per second. Each blocked movement step
costs another 0.02, so one second of continuous rejection costs as much
extra as 100 seconds of waiting. Progress pays 0.02 per new best metre.
A stationary timeout totals about −4 including the terminal −1. In the
400,115 Stage 2 evaluation, 11 of 139 successful episodes incurred more
than 4 in rejection penalties alone. The training summary at 305,000
recorded 100% goals, mean 719.3 rejections and mean reward −13.36.
These are undiscounted totals. Training samples actions with gamma 0.997,
while evaluation chooses the highest-probability branch deterministically.

Across the two Stage 2 training chunks, 14 of 40 TensorBoard summaries
(5,000 steps each, including rehearsal) had mean reward below −4, including
two with 100% goals. Adding back only the recorded rejection cost on the
same trajectories left zero below −4. This isolates the accounting effect
without estimating how a differently trained policy would behave.

| Training steps | Rejected physics steps | Wait seconds | Goal rate |
| --- | ---: | ---: | ---: |
| 300–350k | 502 | 4 | 90% |
| 350–400k | 217 | 66 | 69% |
| 400–450k | 147 | 116 | 57% |
| 450–500k | 64 | 126 | 56% |

Each row equally weights ten summary means. These are sampled training
actions across changing layouts, not fixed-seed evaluation results.

The pinned ML-Agents `trainer_utils.get_gae` computes a per-decision advantage
before batch normalization. Holding critic estimates fixed in a synthetic
64-decision window (gamma 0.997, lambda 0.95), ten fully blocked Move
decisions instead of waiting change the first advantage by −0.793. Ten
decisions gaining 0.1 m each change it by +0.0159. A +1 goal reward 50
decisions later contributes +0.0662 directly. The critic can also carry
future value. These controlled differences isolate immediate reward scale,
not the actual gradients or what another training run would learn.

## Current conclusion

The candidate learned to select Wait in response to some restriction patterns
even when the wall was behind it. Deterministic evaluation repeatedly selected
Wait without a movement rejection. This explains 79 of 87 Stage 1 timeouts.
The other eight first switched near arrival, also sensitive to restrictions.
The cost of blocked moves provides a plausible incentive for excessive caution.
The replay identifies decision triggers. It cannot establish which training
updates caused that sensitivity or whether a different action would ensure arrival.

## Repair

The separate revised reward experiment was prepared without training and later
launched with authorization; see [verification](verification.md#cp5-reward-experiment)
and the latest [handoff](HANDOFF.md). The incomplete first-candidate evaluation
does not establish a passing Stage 2 gate. The original identity-checked runner received SIGTERM
at the user's request. Its evaluator stopped with interrupt exit -2 and Unity
closed with exit 0, without forced shutdown. `state.json` records `interrupted`,
`KeyboardInterrupt()` and saved step 500,085. This is an intentional stop,
not a spontaneous crash. All 14 recorded owned processes were absent afterward.

## Verification and continuation

State, results, checksums, frozen-source validation and shutdown evidence are in
`ROS1/build/curriculum-check/paused-regression-20261221-173813.json`.
All attempts, accepted/regressed checkpoint weights, traces and isolated
training project are preserved. Deployed Round 6 and frozen sources are unchanged.
No tests were rerun for this documentation-only pause.

The isolated Play-mode evaluation timed out connecting before collecting
episodes. In a disposable Unity Edit-mode copy, replayed recorded actions
from the original seeded layouts with five physics ticks per decision and
the recorded zero rejections. A literal 0.02 s produced small discrepancies.
Using Unity's actual fixed timestep (0.0199999921 s) matched all 311 sampled
observation hashes and reproduced every sampled turn and branch exactly.
Samples cover decision 10, every 100th decision and ±3 decisions around each
first Wait. The verified tensors are in the ignored local file
`ROS1/build/curriculum-check/late-wait-500085-verified.npz`. Use
`first_wait_indices` and the preceding rows of `obs_0` and `obs_1` for the
input swaps. This was a reconstruction, not a new physical trial.

No training ran during the original diagnosis. Isolating a causal learning effect
requires a controlled comparison from identical weights with the rejection term
varied independently.
Do not resume automatically, weaken gates or increase budgets.
Plain `--resume` on the original curriculum run trains another chunk first and
does not continue its partial 33-episode evaluation. The revised reward runner
has different pending-evaluation recovery. The full continuation state is in
[handoff](HANDOFF.md).

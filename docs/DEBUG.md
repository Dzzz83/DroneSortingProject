# Checkpoint 5 retention regression — training paused

Separate warehouse investigation: [Round 6 at 2 m/s on the extended yard](round6-highspeed-diagnosis.md).
The refill/reporting repair passed three subsequent 1.2 m/s trials; 1.6 and 2.0 m/s
remain unsuitable for the demo after moving-forklift contacts. The curriculum
investigation below is preserved.

## Problem and scope

The user requested a pause after repeated regression while learning Stage 2.
That original run remains paused. The separate revised reward experiment was
subsequently authorized and launched; its latest timestamped evaluation snapshot
is in [handoff](HANDOFF.md). A complete candidate gate and second-chunk comparison
are still pending in that snapshot. No restart of the original run is authorized.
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

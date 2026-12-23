# Checkpoint 5 — Stage 2 timeouts

Separate warehouse investigation: [Round 6 at 2 m/s on the extended yard](round6-highspeed-diagnosis.md).
The refill/reporting repair passed three subsequent 1.2 m/s trials; 1.6 and 2.0 m/s
remain unsuitable for the demo after moving-forklift contacts. The curriculum
investigation below is preserved.

## V2 recovery experiment — 400,069 steps

Stage 2 finished at 95/93 with 12 timeouts and no contacts. The runner is
at review. Investigate repeated right turns and increased rejection counts
using frozen evidence from `ROS1/build/curriculum-results/cp5-loop-v2-20261222-02`.
Diagnosis only. The training cause remains open.

### Matched Stage 2 results

Read the completed sets in each run's `state.json`. Compare decision 0
in `action-fixtures.npz` by seed and episode. All 200 initial grids and
shared 28 vector values matched the 500,067 baseline. Both v2 checkpoints
retained 200/200 on Stage 1. Stage 2 rose from 94/92 at 300,053 to 95/93
at 400,069 with seven rescues and five regressions between chunks.
Stage 2 requires 95 on each seed. The runner validated frozen sources,
manifest, saved evidence and restoration/export reports.

| Baseline → final v2 | Episodes | Baseline rejected ticks | V2 rejected ticks |
| --- | ---: | ---: | ---: |
| Goal → goal | 177 | 29,413 | 80,571 |
| Timeout → goal | 11 | 35,502 | 20,056 |
| Goal → timeout | 7 | 2,710 | 37,353 |
| Timeout → timeout | 5 | 18,258 | 18,681 |

The paired successes account for 51,158 of the 70,778 additional rejected
physics ticks. Their median elapsed time improved from 28.94 to 26.08 s,
but the mean rose from 37.81 to 43.95 s and the 75th percentile from
43.46 to 60.50 s. The median hides slower detours. Across all blocked
successes, median rejected ticks rose from 320.5 to 1,046. A tick is
about 20 ms of denied translation. There were zero contacts.

Using the baseline layout survey below, failures on zero, one and multiple
direct obstructions changed from 0/118, 8/63 and 8/19 to 1/118, 7/63 and
4/19. Six of the 11 rescues and none of the seven regressions were in
the lowest quarter of the configured speed range (0.3–0.725 m/s).
These are descriptive differences. Speed and layout vary together.

### Two different problems after blockage

1. **Slow steering while stopped.** On the 47 matched goals where both
   models had rejected motion, 35 had more rejected ticks in v2. Median
   absolute steering on the decision immediately after first blockage fell
   from 2.69° to 1.03°. The median longest uninterrupted run of fully
   rejected decisions rose from 1.9 to 7.8 seconds. Across all 200 episodes,
   rejected ticks on turns smaller than 1° per decision rose from 1,410 to
   51,184, accounting for 70% of the increase. This is a descriptive cutoff.
   Seed 102 episode 17 lost 37.6 continuous seconds to blocked Move.
   No v2 Stage 2 final decision selected Wait.
2. **Repeated right turns after getting stuck.** All 12 timeouts turned
   right at the first rejection. From that decision onward 34,475/34,739
   turns were right. Eight never turned left again. All accumulated 54–89
   net rotations (rounded). During the final 100 s each stayed in a box
   with diagonal 0.74–3.38 m. None came closer than 5.5 m at a decision.
   Arrival requires coming within 1 m. The 12 timeouts and 60 goals
   crossed the two-rotation flag. Of 92 blocked episodes, 80 reached the
   goal, including 73 that turned right at the first rejection.

`DronePolicyPilotAgent.DynamicAction` updates heading once per decision.
The safety box can deny translation on each of the five physics ticks.
Small turns can keep the drone pointing into an obstacle for many ticks.
The separate loop cost requires translation and excludes rejected ticks.
Successful episodes with no loop charge still contributed 49,881 rejected
ticks. Rejection and time costs apply independently.

Seed 102 episodes 1, 32, 49, 62 and 75 failed in both runs. Episode 1
last reached its best route distance around 107 s, with 30 m remaining.
Episode 50 recovered after 292.5 s and 4,888 denied ticks. Seed 101
episode 77 failed despite a clear sampled direct path. It was about
0.85 m off that line at the first blockage. A clear direct route does
not guarantee the learned trajectory stays on it.

### What the network does with the inputs

Use the pinned pilot CPU adapter on the 92 observations one decision
after first rejection and 84 late failure observations (decision 2100
through 3000 every 150). Feed the same grid and shared vector to each
export, omitting indices 28–31 for the previous model.

| Export | Right after first rejection | Right on late inputs |
| --- | ---: | ---: |
| Previous 500,067 | 0/92 | 0/84 |
| V2 Stage 1 at 200,019 | 37/92 | 84/84 |
| V2 Stage 2 at 300,053 | 92/92 | 84/84 |
| V2 Stage 2 at 400,069 | 86/92 | 84/84 |

On these inputs, the late preference was present before Stage 2.
The response near first blockage became more one-sided during Stage 2.
The final model turned right on only 95/200 actual starting decisions.

- At first blockage + 1, zeroing only the loaded restriction plane reduced
  right turns from 86 to 10. Zeroing raw occupancy alone retained 78.
  Absolute turns under 1° occurred on 44/92 inputs versus 6 at 300,053.
  Zeroing only the four new inputs left 35 small turns, zeroing only the
  older trail inputs left 10 and clearing both left five.
- On the late samples the goal was left on 54/84. Varying goal bearing
  alone in 10° steps across a full circle still produced right turns at
  every angle on all 84. Reflecting the grid and signed directional
  inputs, including signed turning, also retained 84 right turns.
- Zeroing just the time-without-progress input reduced median late right
  steering from 8.27° to 6.21° per decision. Zeroing all four new inputs
  reduced it to 6.02°. Neither changed direction. In the actual timeout
  logs all 27,531 decisions with the timer capped at 30 s turned right.
  Twenty goals also hit that cap. The policy responds to stalled progress
  by tightening the turn on many sampled states. These single-decision
  probes cannot establish what a different trajectory would achieve.

All 12 timeouts and 27 goals received loop charges. Seventeen goals
earned negative undiscounted totals. One goal (102/36, 250.7 s) earned
−5.28 including −2.54 for loops and −2.96 for blocked motion, below the
roughly −5 stationary timeout. The preflight's earlier 66 successes
did not cover this learned behavior. Training summaries include loop
costs too. They aggregate sampled actions and rehearsal. These totals
do not explain the PPO gradients or prove that penalties caused the bias.

### Replay and limits

In an isolated Unity 6000.6.0f1 Editor copy, extend `RecoveryVerification`
to replay all recorded turns from each blocked episode, using the existing
seed, speed, transition, safety and timing logic. Both runs exited cleanly.
All 82 previous and 92 current outcomes and rejection counts matched.
Use original reports for rewards. Reconstructed v2 loop costs differed
by up to 0.0541. Raw reconstruction matched 296/910 tensor hashes.
Using the four logged recovery values from `actions.jsonl` instead of
recomputing them (maximum sampled difference 0.00000257) restored 908/910
hashes and their exact deterministic turns and branches. Exclude seed 102
episode 30 decisions 1050 and 1200. Both probe groups matched completely.

Local evidence in `ROS1/build/cp5-v2-diagnosis-400069/` includes
`episodes.csv`, `observations.npz` (verified seed, episode, decision IDs,
grids and vectors) and `replay.npz` keyed by step, seed and episode.
Replay columns are time, Unity X/Z, heading radians, straight-line distance,
four reconstructed features, route distance, loop window, rejected ticks and
loop reward delta. Loop window and reward delta describe the v2 rule
even on previous trajectories. The temporary Editor copy was removed.

### Closed-loop follow-up

Use all 92 blocked starts, including all 12 timeouts. A disposable Unity
Editor copy regenerated the static layouts and ran CPU ONNX inference from
fresh observations at each decision. Cache static grid tiles per layout
with margins for footprint projection. Keep the 48-cell sensor boundary,
actual safety checks, heading update, branch transition, speed and timeout.
Use the runtime float step for motion and 0.02 − 1/141120000 seconds for
the double history clock. This clock reconstruction is validated here by
the resulting actions, not a general Unity timing guarantee. No saved
actions or recovery values were injected. All 101,159 baseline steering
and Move/Wait outputs, decision counts, rejection counts and outcomes
matched exactly. The model receives no reward or route field at inference.

During the first 100 decisions after first blockage, raise turns smaller
than 3° to 3° in the requested direction only when the preceding decision
had a rejected tick. This changed actions in 76 episodes. Rejections from
the triggering decision through the next 99 dropped from 30,081 to 24,558.
The median longest standstill dropped from 5.9 to 4.25 s. Total rejections
rose slightly to 156,773. All 12 timeouts remained, with two new timeouts.
This isolates an early delay but does not explain the persistent loops.

| Independent diagnostic intervention | Rescued of 12 | Lost of 80 | Rejected ticks |
| --- | ---: | ---: | ---: |
| Unmodified | 0 | 0 | 156,661 |
| Faster small turns for the first 10 s of blockage response | 0 | 2 | 156,773 |
| Zero only time without progress after first rejection | 1 | 35 | 606,555 |
| Zero only older trail inputs 10–27 after first rejection | 3 | 12 | 201,196 |
| Reflect steering preference after the 30 s timer first caps | 7 | 5 | 156,082 |

With the timer hidden, 36 episodes spent at least 100 consecutive seconds
fully blocked, including 31 of the 35 lost goals. All kept requesting
Move. The timer helps break prolonged standstills even though higher
values also increase right steering on many loop states.

Reflection mirrors the grid, signed X heading and velocity, bearing sine,
previous turn, signed turn history and directional probes and negates the
output turn back into the layout. Of the 32 episodes that hit the cap,
seven timeouts recovered, but five former goals failed, including 102/50.
The five persistent timeouts accumulated 38–61 net left rotations.
The choice of side matters for individual layouts. Circling persists
in either direction.

### Where the steering preference appears

Sweep goal bearing in 5° steps on the same 84 late inputs. The least
rightward command over the sweep had a median of +5.26° per decision.
Even the smallest command across all 6,048 probes was +3.48°. After
clearing local obstacles while keeping the sensor boundary, all 84
states still produced right turns at every angle. Zeroing only history
(10–31) reduced this count to 82. Combining the changes reduced it
to zero. With a goal 30° left, all 84 then turned
left. At 90° left all still turned right. The model's response to goal
angle is already asymmetric and either signal group can suppress its
narrow range of left corrections. See `bearing-sweep.png` and the
underlying `bearing-sweep.npz` in the diagnosis directory.

For localization, replace one group of weights in memory in the final
ONNX graph and repeat the 92 post-blockage probes. Using the Stage 1
visual encoder reduced right turns from 86 to 39, near Stage 1's 37.
Replacing only the two shared dense layers gave 83. Replacing only
the continuous mean output layer gave 84. For the later slowdown,
restoring just the 300,053 dense layers reduced sub-degree commands
from 44 to five, near the earlier checkpoint's six. Swapping only
the visual encoder gave 46. These hybrids localize changes in specific
outputs. They do not identify the learning update responsible or
establish how well a hybrid would fly.

On the same 92 first-blockage follow-up inputs, deterministic turns
smaller than 1° in magnitude occurred 6, 6, 27, 56, 44 and 44 times
at 300,053, 324,971, 349,963, 374,998, 399,941 and 400,069 respectively.
The middle exports are under the run's `results/` directory. The slowdown
developed unevenly within the second Stage 2 chunk. These are fixed-input
probes, not full evaluation results for the intermediate exports.

For a separate reference, take the 92 initial vectors, replace the grid
with an open field retaining the sensor boundary and vary bearing in 5°
steps. At 90° left the 200,019 parent and both v2 Stage 2 checkpoints
turned right on all 92 inputs. The old 500,067 export turned left on all
92 using the shared vector. The asymmetry predates v2 Stage 2 even
without late-loop history. The different runs cannot isolate initialization.

### Does weakening the turn restore navigation?

Use only the 32 routes that reached 30 s without 0.5 m of new best
straight-line progress after a blockage. Replay the recorded prefix
and let the frozen policy fly from that point onward. The unaltered
control again matched every decision. Keep measuring true history in
all tests. Clear obstacles only in the policy input, retaining the
grid boundary and the physical movement check. Zero history means
indices 10–31, including both the older and newer memory.

| Change from timer cap onward | Rescued of 12 | Lost of 20 | Episodes blocked continuously for ≥100 s |
| --- | ---: | ---: | ---: |
| None | 0 | 0 | 0 |
| Zero history | 1 | 15 | 7 |
| Hide obstacles | 1 | 9 | 1 |
| Both | 0 | 20 | 32 |

The same single route, 102/80, recovered in both individual tests.
Removing both inputs cut the median absolute net rotations on the 12
failures from 67.76 to 8.04. All 32 flights then timed out while still
requesting Move. This distinguishes suppressing a circle from finding
a usable detour. These are deliberately synthetic interventions.

In two further controls, sample just the steering action from the
exported Gaussian after the cap. Keep the deterministic Move/Wait
decision. Use NumPy default_rng with seed 1000 × evaluation seed +
episode, adding 1,000,000 for the second set. Apply the exported
mean and standard deviation, clip to ±3 and divide by three as in
ML-Agents. The standard deviation before clipping corresponds to 3.73°
per decision. Each draw sequence rescued two timeouts and lost two
or one goals respectively. Ten of the 12 timeouts persisted in each
set. Sampling can change individual outcomes. Two draws per layout
cannot estimate training performance or rule out a sampling effect.

### Phase 1 — what PPO could learn from these episodes

The right-turn preference was already visible in open-field navigation.
Stage 2 strengthened the response to blockage. The timing of the rewards
helps explain how a poor recovery strategy could persist, but does not
explain why the initial preference was rightward.

#### When the preference appeared

Use the four completed chunks of `-02` in order, including the completed
seed 101 retry at 100,032. Run CPU deterministic inference on the same
verified `observations.npz` rows. For the synthetic bearing probe keep
the actual 92 decision-zero grids and change only vector 0–1 to (−1, 0).
Use `bearing-sweep.npz` IDs for the late sample.

| Step | Right with goal 90° left at start | Right after blockage | Right on late inputs | Median late turn |
| --- | ---: | ---: | ---: | ---: |
| 100,032 | 92/92 | 47/92 | 71/84 | +1.62° |
| 200,019 | 92/92 | 37/92 | 84/84 | +5.28° |
| 300,053 | 92/92 | 92/92 | 84/84 | +7.63° |
| 400,069 | 92/92 | 86/92 | 84/84 | +8.27° |

Actual Stage 1 evaluations corroborate the asymmetry. At 100,032,
163/169 goals and all 31 timeouts had positive net steering. **27 goals**
accumulated over two net right rotations and none over two left. Net
steering includes turning while waiting. For example, 102/11 rotated
29.8 times without moving. At 200,019 all 200 reached the goal with
positive net steering (median +42°, maximum +79.4°), no rejection and
no capped timer. Stage 1 success therefore coexisted with asymmetric
steering and an even stronger late response on fixed Stage 2 inputs.
The late inputs need not have occurred during Stage 1.

The first available run export already reflects 100,032 steps. The
preflight fixture is not an authenticated copy of the starting weights.
`headless.py` passes the chunk seed to ML-Agents and Unity. Seeds
18/19/21/22 continue one model, not four independent initializations.
Even the learning rate changes at resume (TensorBoard means 0.0000027
at 300k and 0.0000730 at 305k). The later slowdown coincides with
changes in sampling, optimization and experience. Its onset alone
cannot distinguish them.

#### What training encountered

`DronePolicyPilotAgent.OnEpisodeBegin` points directly at the goal.
Stage 1 has boundary walls. Stage 2 samples 6–18 scattered boxes,
with no requirement to block the direct path. `AvoidanceArena` retries
invalid endpoints and disconnected routes. `CurriculumScenario` selects
20% earlier-stage rehearsal in expectation. Neither stage explicitly
starts in a stalled recovery state.

Average the 20 TensorBoard summary means per Stage 2 chunk equally
(5,000 steps each, sampled actions including rehearsal). Blocked goals
are GoalRate minus CleanGoalRate. Stage 2 share is mean Stage minus one.

| Steps | Stage 2 share | Goals | Blocked goals as share of all episodes | Rejected ticks | Loop reward |
| --- | ---: | ---: | ---: | ---: | ---: |
| 200–300k | 81.5% | 86.2% | 24.2% | 1,305 | −0.098 |
| 300–400k | 83.5% | 81.5% | 33.1% | 1,190 | −0.620 |

The last ten Stage 1 summaries had zero rejections. In Stage 2, 39/40
summaries had rejections, 33 included blocked goals and 37 had loop
charges, including 11 with 100% goals. One all-Stage-2 summary averaged
5,455 rejected ticks (~109 s) per episode. This rules out a complete
lack of exposure to costly blockage or successful recovery. The means
cannot reveal continuous stall lengths, actions at the timer cap, or
how often a particular maneuver succeeded. They weight completed
episodes differently from PPO's sampled decisions.

#### Reward timing and credit

`MoveWaitEpisode.Advance` charges 0.001 for a full 0.1 s decision,
plus 0.005 if fully rejected or 0.002 if fully translated under the loop
rule. It pays 0.05 per new best route metre. A turn that stays blocked
costs the same regardless of angle. Moving in a charged loop costs less
immediately than continued rejection and more than waiting. There is
no direct preference for right over left.

From the decision after first rejection, the first reconstructed loop
charge came ≥64 decisions later in **all 12 timeouts** (median 23.75 s)
and 23/27 charged goals. Arrival was ≥64 decisions away in 79/80 blocked
goals. Frozen PPO uses a 64-decision horizon, gamma 0.997 and lambda 0.95.
Within a trajectory the direct weight of a reward 50 decisions later
in generalized advantage estimation is (0.997 × 0.95)^50 ≈ 0.066.
Beyond the segment, credit depends on the critic's bootstrap estimate.
Thus immediate rejection can distinguish moving free from staying stuck
well before the cost of repeatedly coming back is apparent. These are
evaluation timings applied to the trainer's credit calculation.

For an approximate discounted return from episode start, weight decision
t by 0.997^t. Use `replay.npz` rejection counts and loop deltas, decreases
in running minimum route distance between decision starts, and assign
remaining recorded progress, time and terminal reward to the last action.
Decision counts and rejection totals matched all 92 reports. This misses
within-decision minima and replay loop totals differ by up to 0.0541.
Exclude 102/1 from route-based estimates. Its replay implies 0.9053
progress (48.102 → 29.996 m) versus 0.5978 recorded. The discrepancy
is unresolved. Use the recorded components for undiscounted totals.

| Outcome | Episodes | Median reconstructed discounted return |
| --- | ---: | ---: |
| Blocked goal without loop cost | 53 | +0.669 |
| Blocked goal with loop cost | 27 | −0.494 |
| Circling timeout with usable route trace | 11 | −0.626 |
| Stationary timeout, calculated | — | −0.334 |

For **102/36** the recorded total was −5.278. The estimated discounted
total was −1.030 (time −0.333, progress +0.011, rejection −0.341,
loop −0.369, arrival +0.0011 at decision 2506). Even adding back the
entire discounted loop cost on that trajectory leaves it below stationary
timeout. Roughly 16/27 charged and 6/53 uncharged blocked successes
fell below that reference. A stationary timeout is a comparison from
reset, not an alternative action value at blockage. Circling itself
usually had poor returns. These figures do not show PPO preferred loops.

#### Similar observations and different outcomes

Compare all 12 × 80 timeout/goal pairs one decision after first rejection.
Rank by the sum of restriction-plane Jaccard distance (fraction of the
union that differs) and three root mean square vector differences on
0–9, 10–27 and 28–31. This exploratory metric gives each group one term.
The closest pair was 101/74 decision 157 and 101/79 decision 126
(0.092, 0.080, 0.001, 0.009). Goal bearings were +0.69° and +7.80°,
timers both 0.1 s and turns +1.35° and +0.82°. The first timed out
after 63 net rotations. The second reached the goal in 80.92 s after
nearly ten. Similar local cues can precede both outcomes. Neither
identical inputs nor a need for opposite actions has been shown.

Compare changes in running best straight-line and route distance over
overlapping 100-decision windows. At a 0.5 m threshold, route alone
improved in 6,012/57,147 windows across 54/80 blocked goals. Straight
line alone improved in 1,024 across 40. Among 11 usable failures the
counts were 428 and 524 of 31,911. These are descriptive windows,
not independent samples or exact timer resets. `RecoveryMemory` uses
anchored straight-line gains while reward uses route progress hidden
from the policy. Useful detours can therefore look stalled, including
on successes. Disagreement alone does not explain the failures.

#### Saved critic follow-up

The critic estimates the future discounted reward from a state. It does
not score left and right separately. The final critic recognized stalled
progress but gave little early warning of which blocked routes would
fail. Its estimates were optimistic on costly detours and pessimistic
on many easy routes relative to these deterministic flights.

Verify each completed chunk's checkpoint SHA-256 against `state.json`.
Restore `Optimizer:critic` strictly into the pinned ML-Agents CPU
`ValueNetwork` (extrinsic, grid then vector, two 128-unit layers,
no normalization). On all 908 verified observations per checkpoint,
`critic_pass` and a separate calculation using the saved convolution,
linear and activation layers agreed within 2.4 × 10⁻⁷. Final predictions
on the 92 blocked starts also matched the original decision-zero
`action-fixtures.npz` predictions within 0.00001.

At the first decision after a rejected tick, compare the 400,069 critic
with the remaining return calculated above, restarting discounting at
that decision. Exclude 102/1 only where route reconstruction is needed.
The last column counts predictions higher than the realized estimate.

| Outcome | Median prediction | Median reconstructed return | Higher |
| --- | ---: | ---: | ---: |
| Goal without loop cost | +0.369 | +0.441 | 26/53 |
| Goal with loop cost | +0.166 | −0.810 | 26/27 |
| Timeout | +0.343 | −1.271 | 11/11 |

Across all 12 × 80 timeout/goal pairs the critic scored the timeout
lower only 48.3% of the time. For the similar 101/74 and 101/79 inputs
above it predicted +0.723 and +0.722. Their remaining returns were
about −1.220 and −0.591. On 102/36 at decision 56 it predicted −0.29
against −1.17. By decision 1500 it predicted −1.16 against −0.83.
The error can change sign during recovery.

As a control, take the 108 Stage 2 goals without rejection or loop
charges. Even crediting all positive progress at the last decision
along with arrival, 99/108 earned more than the critic predicted at
reset. The same held for 163/200 Stage 1 starts. This conservative
lower bound uses the time cost each decision and the recorded remainder
at termination. There is no evidence of uniform optimism.

**Immediate blockage.** In 75/92 episodes, including every timeout, the
next nine decisions after first rejection lost all 45 ticks. Route
distance stayed fixed and loop cost was zero. Compare the observed
0.9 s cost plus discounted critic prediction at the next saved sample
with the initial prediction. The difference
`−0.006 × sum(0.997^j for j=0…8) + 0.997^9 V(t+9) − V(t)`
was negative in all 75 (median −0.079). This short sequence looks worse
than expected even before the loop penalty. It is a diagnostic using
frozen weights, not the advantage PPO used or evidence that a particular
turn was rewarded.

**Persistent circling.** On the same 84 late failure observations,
median critic predictions at 100,032, 200,019, 300,053 and 400,069
were −0.606, +1.552, −0.250 and −0.655 respectively. Stage 2 learned
to assign lower values to these states while the actor kept steering
right. The earlier critics correspond to different policies.

At the first saved observation with the 30 s timer capped, the final
critic scored all 12 failures lower than just after first rejection.
Zeroing only vector index 28 raised predictions on all 84 late samples
(median increase +0.190). The critic responds to the stall signal.
It has no explicit time left in the episode. From decision 2100 to
2850, median predicted value across the 11 usable failures changed
from −0.650 to −0.570 as median remaining return fell from −1.297 to
−1.722. Approaching timeout can deepen the discrepancy even if the
local situation barely changes.

These comparisons group trajectories by what happened later. The
critic estimates an expectation under sampled actions. One deterministic
future per state cannot establish a systematic training error. The
actor selects actions without consulting the critic at inference.

#### Remaining uncertainty

The saved checkpoints and aggregate value estimates do not contain
the sampled training trajectories with contemporaneous critic values,
bootstrap targets, action probabilities and normalized advantages.
They cannot identify which updates reinforced turning or whether
initial weights determined its sign. The strongest supported account
is that Stage 1 tolerated asymmetric corrections, Stage 2 made them
more responsive to restrictions, and delayed consequences made local
escape and lasting recovery different credit problems. The last link
to actual learning remains an inference. Separating initialization
from sampled experience would require independently varying starting
weights with the same layout stream and paired evaluations. Testing
reward attribution would require a separate single-factor comparison
from identical weights. Neither comparison ran. No repair or training
was undertaken.

#### i9 control launch: CUDA storage tags on CPU — 2026-12-23

The first i9 control prepared and passed both parent fixture restores, but
its first training launch failed before any rollout/update. The pinned
`TorchModelSaver._load_model` uses `torch.load(load_path)` without
`map_location`; the transferred checkpoint contains CUDA storage tags.
The CPU preflight/export checks explicitly use `map_location='cpu'`, so
those successful checks did not exercise the failing loader path.

The trace process now temporarily supplies CPU mapping to `torch.load`
for its lifetime, restoring the original callable on exit. Installed
ML-Agents and the transferred checkpoint are unchanged. A focused fixture
checks the actual call and scoped restoration without an optimizer update.
The failed `ROS1/build/recovery-campaign/control-0` and its immutable
manifest remain preserved. A fresh staged project/output is required;
reuse the shared campaign budget and record the retry's CPU loader change.
The 13 diagnostic controls passed, including the scoped-loader regression.
An additional no-update check exercised the actual trainer loader and exactly
restored all parent modules at 200,019. The fresh retry's first live rollout
and optimizer update passed row/reward/bootstrap/GAE/normalization/loss-input
and action-probability checks. See its `first-update-inspection.json` and
`first-5k-telemetry.json`. The control subsequently completed at 400,030:
Stage 1 scored 100/100 on both seeds, Stage 2 scored 95/93 and failed the
paired gate. Both chunks, all seed evaluations and strict export checks
finished normally. See [published i9 results](../artifacts/ppo/i9-control-0-20261223/README.md).
These aggregate results alone do not identify a cause of the remaining failures.

#### Logging for the next run

The [isolated trace runner](operations.md#ppo-learning-traces) captures
critic estimates at the input to `get_gae`. In the pinned ML-Agents
`buffer.py`, `RewardSignalUtil.value_estimates_key` and `returns_key`
both use `RETURNS`. The PPO trainer writes the target after calculating
advantages. A CPU fixture confirmed that both fields then contain the
target in the minibatch. Reading that field alone would misreport the
earlier prediction. This finding does not establish a cause of circling.

Preparation froze both trace sources. The CPU fixtures exercised
trajectory processing, normalization, shuffling and mismatch rejection
with optimizer updates disabled. A Unity contact/reset control matched
two identical 14-decision episodes including the short terminal step.
Unity wrote another 24 rows outside those episodes. Join only processed
rollout IDs. Real weight changes and logging overhead remain unverified.

### Current causal conclusion

The frozen model often steers too little when initially blocked. Later,
its responses to local restrictions and accumulated history can keep
steering right through every goal angle. Returning to the same area
retains those signals. The timer helps escape standstills but does
not reliably cause a change of strategy. The early delay, the selected
side and the late persistence have different effects in the controls.
Nine of the 12 reached the goal under at least one intervention, across
different experiments. No single intervention rescued all nine.
101/77, 102/1 and 102/32 resisted every test. The previous 500,067
policy completed 101/77. The evidence does not show the others are
impossible.

Both isolated Editor sessions exited successfully. The 652 episode
records are in `ROS1/build/cp5-v2-diagnosis-400069/closed-loop.csv`.
The first five sets cover 92 starts each and the last six cover the
32 late cases each. Decision indices are zero-based. `first` is the
decision following the first rejection, `late` the first capped timer
from there, and `longest` counts consecutive fully rejected decisions.
The temporary project and harness were removed. No training, source
policy changes, deployment or coupled warehouse runs occurred.

The checkpoint comparisons localize learned behavior, but separate
training seeds, initial weights, reward schedules and observation sizes
prevent attributing it to any one training choice. Identifying a training
cause requires a controlled training comparison keeping the initialization,
layout sequence, budget and evaluation fixed while varying one factor.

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
the subsequent run is covered in the v2 investigation above.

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

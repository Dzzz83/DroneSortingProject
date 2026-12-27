# PPO recovery investigation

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

### Decision after diagnosis

The measured loss and derivative differences justify testing the
[isolated critic treatment](PLAN_A.md#isolated-experiments) next if authorized.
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

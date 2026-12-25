<a id="ppo-3d-fan-plan"></a>

# Active feature plan — PPO 3D direction probability fan (`feat/arrows`)

Add an opt-in, presentation-only 3D steering probability fan on the drone in
`Unity/Assets/Scenes/TwoWarehouseDelivery.unity` for coupled ROS–Unity PPO
navigation (`algorithm:=ppo`). Keep the existing
[PPO recovery and generalization plan](#ppo-recovery-and-generalization-plan)
below intact.

## Outcome and scope

- **Target workflow:** Coupled ROS–Unity warehouse flights launched via
  `ROS1/package/launch/warehouse.launch` with `algorithm:=ppo` and
  `ppo_visual:=true` (default `false`).
- **Supported PPO contracts:** `round6` (`PpoPlanner`), `traffic_v1`
  (`TrafficPpoPlanner`), and `shared_move_wait_v1` / `shared_move_wait_v2`
  (`MoveWaitPlanner`).
- **Exclusions:** Deterministic planners (`astar`, `heuristic`, `dstar_lite`),
  standalone Unity-only `WarehouseAvoidanceDemo`, training scenes, ONNX
  retraining, and any changes to movement authority, loaded sweeps, queue/expiry
  rules, STOP handshakes, or physical package mechanics.
- **Observable success:**
  - With `ppo_visual:=false` (default), ROS parameters, trajectory commands,
    existing tests, and Unity visuals match baseline behavior with no fan shown.
  - With `algorithm:=ppo ppo_visual:=true`, Unity renders a collider-free
    5-slice curved gauge floating ahead of the carried package, a crisp needle
    at the chosen turn angle, and legible `%` labels summing to 100%, aligned
    with the drone's actual turns and auto-hidden on vertical legs, stops,
    resets, or stale updates (`> 0.5 s`).

## Required decisions

1. **Launch switch:** Add `ppo_visual` (default `false`) in
   `ROS1/package/launch/warehouse.launch` and validate `~ppo_visual` via
   `read_bool('ppo_visual', False)` in `MotionController`.
2. **Display-only topic:** Add `/drone/ppo/visual` (`std_msgs/String` JSON) in
   `ROS1/package/python/drone_sorting/interfaces/ros_topics.py` and
   `Unity/Assets/Scripts/ROS/DroneRosTopics.cs`, leaving
   `/drone/navigation/diagnostics` (2 Hz) and `/drone/approved_trajectory`
   contracts unchanged.
3. **5-slice continuous probabilities:** Slice the per-decision `[-12°, +12°]`
   turn cone (`±MAX_TURN_RATE * decision_s`) into five equal `4.8°` sectors
   (`Sharp Left`, `Slight Left`, `Straight`, `Slight Right`, `Sharp Right`).
   Compute exact slice probabilities from the actor's unclipped Gaussian mean
   `μ` and learned `log_sigma` using `math.erf`, folding clipped tail mass
   beyond `[-3, 3]` into the corresponding left/right edge slice so the 5
   values always sum to `1.0`. Live ROS still steers along the deterministic
   clipped mean; the fan visualizes the learned distribution around that peak.
4. **Move/Wait support:** For `shared_move_wait_v1` / `shared_move_wait_v2`,
   also extract discrete `Softmax` probabilities (`wait_prob`, `move_prob`) and
   dim/tint the Unity fan amber when PPO chooses `Wait`.
5. **Unity presentation:** Attach one collider-free component
   (`Unity/Assets/Scripts/Warehouse/PpoFanVisualizer.cs`) to the `Drone` in
   `TwoWarehouseDelivery.unity`:
   - Five procedural ring-sector wedges (`HDRP/Unlit`, transparent vertex colors,
     shadows off) from `1.7 m` inner radius (clear of the ~3.16 m loaded box)
     to `1.9–3.7 m` outer radius scaled by slice probability.
   - One `LineRenderer` needle along `chosen_turn_deg`.
   - Sharp screen-projected `%` labels via `Camera.main.WorldToScreenPoint` +
     `OnGUI` at each slice's outer tip, omitting slices `< 2%` to prevent
     clutter.
   - Map ROS angle `theta` directly to Unity horizontal vector
     `(cos(theta), 0, sin(theta))` (matching `DroneRosFrames.FromRos`).

## Ordered steps

1. **Launch argument and topic contract**
   - Update `ROS1/package/launch/warehouse.launch` (`ppo_visual` default
     `false`), `ROS1/package/python/drone_sorting/interfaces/ros_topics.py`
     (`PPO_VISUAL = "/drone/ppo/visual"`), and
     `Unity/Assets/Scripts/ROS/DroneRosTopics.cs` (`PpoVisual`).
   - Document the display-only `/drone/ppo/visual` JSON schema (`session`,
     `reset_sequence`, `stamp`, `active`, `heading_rad`, `chosen_turn_deg`,
     `slice_probs`, optional `move_prob`/`wait_prob`) in
     [data contracts](data-contracts.md).
   - Extend `ROS1/tests/test_warehouse_launch.py` to check `ppo_visual`
     default `false` and `ppo_visual:=true` without changing movement settings.
   - *Done when:* Launch XML and contract tests pass with identical baseline
     movement params.
2. **PPO distribution extraction and 5-slice computation**
   - Update `ROS1/package/python/drone_sorting/mapping/ppo_policy.py` and
     `ppo_pilot_policy.py` with an optional distribution-inspection path that
     exposes unclipped `μ`, `log_sigma`, and (for Pilot) `Softmax`
     probabilities. **Constraint:** Use only existing ROS runtime dependencies
     (`onnxruntime`, `numpy`, `google.protobuf`, and stdlib `math.erf`)—`onnx`
     and `scipy` are absent from `ROS1/build/ppo-deps`. Keep existing
     deterministic `__call__` unchanged when distribution metadata is not
     requested.
   - Update `PpoPlanner` (`ppo_planner.py`), `TrafficPpoPlanner`
     (`ppo_traffic.py`), and `MoveWaitPlanner` (`ppo_move_wait.py`) to store the
     latest visual payload (including pre-turn decision heading so the fan
     centers on the decision frame alongside the chosen turn offset).
   - Add unit tests in `ROS1/tests/test_ppo_planner.py`,
     `test_ppo_traffic.py`, `test_ppo_pilot_policy.py`, and
     `test_ppo_move_wait.py` covering symmetric/skewed means, saturated `±12°`
     clipping tail-mass folding, probabilities summing to `1.0`, and Move/Wait
     Softmax parity against PyTorch/reference math.
   - *Done when:* All new and existing PPO mapper tests pass under Noetic.
3. **Display-only ROS publication**
   - Surface the latest PPO visual state through `PlanningCompletion`
     (`ROS1/package/python/drone_sorting/control/planning_worker.py`) and
     publish `/drone/ppo/visual` from `MotionController`
     (`ROS1/package/python/drone_sorting/control/motion_controller.py`) only
     when `self.ppo_visual` is `True` and `self.algorithm == 'ppo'`.
   - Publish `active: false` on holds, confirmed stops, vertical legs,
     resets, and terminal states; never publish or instantiate the extra topic
     when `ppo_visual` is `False`.
   - Add controller/worker tests verifying `ppo_visual=False` silence,
     `active` gating across vertical legs/holds/resets, and zero impact on
     `/drone/approved_trajectory`.
   - *Done when:* Worker/controller tests pass and `run_typecheck.sh` reports
     zero errors.
4. **Unity 3D fan visualizer and scene wiring**
   - Create `Unity/Assets/Scripts/Warehouse/PpoFanVisualizer.cs` (preserving
     generated `.meta`) and attach it to the `Drone` GameObject in
     `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.
   - Confirm zero `Collider` / `BoxCollider` components on the visualizer so
     `LocalVoxelCapture.cs` and `LocalOccupancyPublisher.cs` ignore it.
   - Implement session/reset gating, `0.5 s` staleness auto-hide, 5-wedge
     procedural mesh (`1.7 m` to `1.9–3.7 m`), `LineRenderer` needle, Wait amber
     tinting, and `WorldToScreenPoint` `+ OnGUI` percentage labels (`>= 2%`).
   - *Done when:* Unity 6000.6.0f1 compiles cleanly with zero errors/warnings on
     the new script and the serialized scene diff touches only the `Drone`
     visualizer component.
5. **Documentation and verification**
   - Update [ARCHITECTURE](ARCHITECTURE.md#entry-points-and-ownership) and
     [operations](operations.md) with `ppo_visual:=true` usage and limitations
     (distribution around deterministic peak; no effect on movement).
   - Run all planned checks below and confirm live coupled visual alignment in
     `TwoWarehouseDelivery`.

## Planned verification

From the repository root in the configured Noetic environment (buffered
unittest and typecheck):

```bash
bash ROS1/scripts/run_typecheck.sh
source /opt/ros/noetic/setup.bash
source ROS1/build/linux-camera-workspace/devel/setup.bash
export PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/build/ROS-TCP-Endpoint/src:$PWD/ROS1/build/ppo-deps:$PYTHONPATH"
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_warehouse_launch.py'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_ppo_*.py'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_planning_worker.py'
```

- Compile C# in Unity 6000.6.0f1 (`~/Unity/Hub/Editor/6000.6.0f1/Editor/Unity`)
  and inspect compiler logs.
- Coupled smoke test in `TwoWarehouseDelivery.unity`:
  1. Launch `PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_visual:=true speed:=0.4`
     and press Play: confirm fan hides during initial climb, appears during
     level PPO steering ahead of the package, slices sum to 100%, needle aligns
     with actual drone turns, and fan clears on arrival/reset.
  2. Repeat with `ppo_visual:=false`: confirm no fan renders in Unity.

---

# PPO recovery and generalization plan

**Fix static recovery first.** The next decision is whether PPO can escape
blockage reliably on familiar and unseen layouts. Spend up to one day on
that question if needed. Stop early when the evidence is sufficient.
**Stages 3–6 remain blocked until the recovery review passes.** A passing
success rate alone cannot unlock them.

The user authorized implementing/verifying/publishing the one-arena CPU
control workflow for launch on the i9. The later treatment queue remains
subject to the control review. This document alone authorizes no stage
transition or deployment. Keep Round 6 deployed and
preserve the [existing runs and source snapshots](HANDOFF.md).

## PPO checkpoint tracker

| Checkpoint and evidence | Status | Commit |
| --- | --- | --- |
| [1. Round 6 baseline and refactor](verification.md#ppo-refactor-checkpoint-1) | Verified | `fb54d56` |
| [2. Training and inference pilot](verification.md#ppo-pilot-checkpoint-2) | Verified | `1dc6547` |
| [3. Shared sensing and grid selection](verification.md#ppo-shared-sensing-checkpoint-3) | Verified | `fae4a0c` |
| [4. Dynamic scenarios and Move/Wait](verification.md#ppo-dynamic-movewait-checkpoint-4) | Verified | `fb0495f` |
| [5. Curriculum training and loop recovery](#ppo-5) | v2 Stage 2 failed at 400,069; review required | — |
| [6. Comparison and deployment](#ppo-6) | Not started | — |

## Goal and constraints

Train one policy for loaded navigation around static and moving obstacles.
Prioritize contact-free arrival, then reliable recovery and elapsed simulation
time including waits. The last test is the real ROS–Unity workflow in
`Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.

Keep the [movement contract](data-contracts.md#planning-and-movement), loaded
sweeps, speed limits, queue and starvation protections, STOP acknowledgement,
measured restart and physical package checks unchanged. The policy proposes
steering and Move/Wait. It cannot override safety. A stopped drone can still
be hit. Keep privileged route distances, layout seeds and future traffic
out of policy inputs.

<a id="ppo-5"></a>

## Checkpoint 5. Resolve the Stage 2 failures

### Stage 2 reward experiment

The original run remains paused at 500,085. The [revised reward run](verification.md#cp5-reward-results)
at 500,067 is a historical comparison. Use the final v2 candidate from
`ROS1/build/curriculum-results/cp5-loop-v2-20261222-02` as the primary
behavioral baseline. Its `state.json` is at review. Use completed sets only.

| Saved candidate | Stage 1 goals | Stage 2 goals by seed 101 / 102 | Timeouts | Rejected physics ticks |
| --- | ---: | ---: | ---: | ---: |
| Revised v1, 500,067 | 200/200 | 95 / 89 | 16 | 85,883 |
| Recovery v2, 400,069 | 200/200 | 95 / 93 | 12 | 156,661 |

Timeouts and rejections are Stage 2 totals. Both recorded zero contacts.
V2 recovered 11 previous failures and lost seven previous goals. Of 92
blocked starts, 80 reached the goal. All 12 timeouts and 60 goals made at
least two net rotations. Count rescues and regressions separately.

### Training cause investigation

- [x] [Replay and interventions](DEBUG.md#closed-loop-follow-up) reproduced
  the blocked flights. Faster initial turns shortened some standstills but
  rescued no timeouts. Mirroring changed which layouts failed. Removing
  history could replace circles with permanent blockage.
- [x] [Checkpoint and reward analysis](DEBUG.md#phase-1--what-ppo-could-learn-from-these-episodes)
  found asymmetric steering by 100,032 steps. In all 12 failures the first
  reconstructed loop charge was beyond the 64-decision horizon from first
  blockage response. The critic can still carry future value. Successful
  detours sometimes earned less than stationary timeout.
- [x] [Saved critic comparison](DEBUG.md#saved-critic-follow-up) found
  limited discrimination at first blockage and lower values after prolonged
  stalls. Deterministic evaluations cannot reveal the sampled training
  advantages or establish which update caused the bias.
- [x] [Learning traces](operations.md#ppo-learning-traces) are available
  in an isolated runner. CPU fixtures and Unity contact/reset controls
  passed without learning. Live update logging and overhead remain unverified.

### Preflight

**Next work, before any retraining.** Use the pinned pilot Python and a
fresh staged project per experiment. Keep changes outside the frozen
source sets. The existing v2 profile supports Stages 1 and 2 only.
The experiments and extra review checks below are proposed additions.

1. [x] **Check the critic loss.** In the pinned ML-Agents buffer,
   `value_estimates_key` and `returns_key` resolve to the same field.
   The [fixture](DEBUG.md#logging-for-the-next-run) confirmed the overwrite.
   Feed unequal old predictions and targets through the actual value loss
   with and without separate keys. Check numerical losses and gradients
   inside and outside the clipping range without stepping the optimizer.
   Confirm the original GAE inputs, targets and actor loss stay identical.
   Only schedule the critic experiment if the difference is material.
   Keep the installed dependency untouched. Numerical tests found a material
   difference outside clipping; separate-key fixtures preserve GAE, targets
   and actor probabilities. An isolated critic treatment is implemented.
2. [x] **Make separate trials reproducible for control and critic trials.** Extend the isolated
   `run_curriculum.py` profile and runner tests to accept a verified
   Stage 1 parent for Stage 2 trials and independent seeds for weights,
   action sampling and layouts. Preserve model, optimizer, step and
   learning-rate schedule on forks. Reject incompatible contracts and
   modified manifests. Never resume an old experiment to create a new one.
3. [x] **Freeze the control comparison at preparation.** Record source and package hashes,
   hardware, arena count, settings, parent hash, seeds, episode order,
   review thresholds and time limit. Keep a single arena, 20% rehearsal,
   0.3–2.0 m/s, 10 Hz, 300 s timeout, 80 ms transition and the
   [v2 reference](#frozen-v2-reference) except for the named treatment.
   Check generated starts and speeds, since different episode lengths
   can change exposure even with the same seed.
4. [x] **Separate development and holdout data.** Use 101/102 for paired
   regression and stage gates. Before training, reserve two fresh static
   seeds and a separate pair for final six-stage evaluation. Check against
   prior runs and training episode seeds. Record them in the manifest.
   Keep their results hidden until a single candidate is selected for
   each review. Retire exposed holdouts after a failed review. Reserve static
   6101/6102 and final 7101/7102; the bounded recipe audit exposed no outcomes.
5. [ ] **Validate the controls.** Run [affected checks](#verification-procedures).
   Verify reset, reward sums, mirrored fixtures, terminal and truncated
   segments, shuffled row IDs, no extra random draws and exact restoration.
   Extend static evaluation logging to include per-decision
   positions, route distance, branch, displacement and rejected ticks.
   Match counts and outcomes against existing reports. Recheck configured
   Noetic access. The latest logger check was blocked
   by container permissions. Stop on failed parity or missing evidence.

The implementation for the first i9 run is described in
[i9 recovery control](i9-recovery-control.md). Local checks validate the traced
CPU fork and separate critic key path without learning. The i9 must verify
its transferred evidence/environment, run the prescribed preflight and inspect
the first real rollout/update before continuing. Experiment 0 subsequently
completed with measured live trace cost and retained the Stage 2 review stop;
see [i9 results](verification.md#i9-control-results). No other treatment or
Stage 3 was launched. The configured Noetic retry remains unverified.

### Training budget

Use **24 hours maximum** as a proposed wall-time limit for training and
evaluation together. Track actual elapsed compute time, including retries,
exports and checks. No quota has to be consumed. No time is reserved for
later stages at the expense of fixing recovery.

| Priority | Initial allowance | Deliverable |
| --- | ---: | --- |
| 1. Instrumented control | 3 h | Measure trace cost and reproduce the comparison baseline |
| 2. Separate experiments | 12 h | Test prioritized changes, dropping unsuccessful candidates early |
| 3. Confirmation and static holdout | 6 h | Repeat the strongest result independently and assess unseen layouts |
| 4. Contingency | 3 h | Allow for slow evaluations, retries or further diagnosis |

The untraced v2 Stage 2 chunks took 1,468 and 1,525 s each for about
100k steps. Their four evaluation launches added 2,459 and 2,225 s
respectively, from the completed attempts' `run.json` files. Two chunks
with evaluation therefore took about 2 h 10 min before other overhead.
These are historical timings on the original machine. The budget cannot
guarantee every experiment or all six stages.

- [x] After authorization, inspect the first completed rollout and update
  of the control. At the first 5k summary measure steps/s, bytes/step,
  RAM, GPU memory and time remaining. Check the saved starting weights,
  Unity row alignment, raw and normalized advantages, bootstrap values,
  loss inputs and before/after action probabilities. Stop for missing
  or corrupt evidence. Use the measured rate to revise the queue.
  Experiment 0 completed on the i9 at 400,030; first live update and 5k checks
  passed. Full training measured 97.72 / 99.21 steps/s; Stage 2 scored 95/93
  and remains below gate. See [completed control evidence](verification.md#i9-control-results).
  Further treatments still require control review.
- [ ] Before each launch allow for a complete comparison, evaluation,
  checkpoint and shutdown. Protect confirmation time. Defer lower-priority
  tests if they no longer fit. Stop safely on memory or disk pressure.
  Preserve partial records and resume missing evaluations first. Do not
  count interrupted or shortened trials as passes.

### Isolated experiments

**One proposed fix per run.** Start with the control. Run the highest
priority supported hypothesis next. Each treatment compares against its
unchanged control, never against a chain of previous changes. Record the
exact treatment before launch. All numbers below are proposed starting
settings, subject to fixture checks before freezing.

| Order | Single change | Question and evidence |
| --- | --- | --- |
| 0. Control | Use the traced v2 settings unchanged from the verified 200,019 Stage 1 parent. | Can the new runner reproduce the baseline behavior? Quantify drift from 400,069 before interpreting treatment effects. |
| A. Critic | If preflight supports it, give the old value estimate a distinct buffer key in an isolated trainer copy. | Does restoring the old value for clipping improve critic predictions and recovery? Compare clipping frequency, prediction errors and policy changes on blocked samples. |
| B. Recovery practice | In `AvoidanceLayout`, condition half of Stage 2 non-rehearsal starts on one traversable detour around a direct obstruction. Preserve the ordinary evaluation generator. | Does experience with successful detours reduce repeat visits and standstills? Check coverage by speed, obstacle side and number of obstructions. |
| C. Loop timing | In `MoveWaitEpisode`, test a 5 s loop window instead of 10 s, using the same window for turn, displacement, return and route progress. Keep the cost rate and other thresholds fixed. | Replay first. Skip if it misses slow circles or increases charges on productive detours without earlier detection. Verify no charge while waiting or rejected. |
| D. Credit assignment | In the experiment YAML change only GAE lambda from 0.95 to 0.98. | Does a longer weighting of rewards within each segment help? Check advantage variance and stability. This cannot directly carry credit beyond a 64-decision segment. |
| E. Observation | In a new versioned contract test one extra input, the fraction of the last decision spent denied translation while requesting Move. | Can measured blockage distinguish a stall from an intentional wait? First prove comparable ROS and Unity measurements across STOP/restart. Drop the trial if that is infeasible. |
| F. Steering symmetry | In the Stage 1 generator pair starts with physically mirrored layouts and headings. Keep the number of episodes sampled within the same step budget. | Does early steering generalize to both sides? Check mirrored bearing sweeps, actual left/right detours, rescues and regressions. A 50/50 turn count is not a success criterion. |

For B, check reachability, preserve valid endpoint checks and bound layout
generation retries. For loop timing, change only training eligibility in
`RecoveryMemory` and `MoveWaitEpisode`. Keep the policy history unchanged.
For E, define zero at reset and during intentional Wait and transitions.
Update Unity, ROS `mapping/ppo_move_wait.py`, contract selection, export
and adapters together. Verify tensor parity before learning. Never expose
the privileged route field to resolve the progress disagreement.

**Comparison rules**

- [ ] For A through D, fork the same approved Stage 1 checkpoint as the control.
  This tests Stage 2 effects only. E changes the input shape and F changes
  Stage 1. Give each a separate from-scratch run and a matched unmodified
  from-scratch control. Pair seeds and budgets. Different input shapes
  cannot share identical initial weights. Never pad a checkpoint.
- [ ] Keep chunk targets, optimizer settings, rehearsal, traffic and
  evaluation identical unless explicitly varied. Compare at matched
  steps. Record realized layouts and any mismatches. Rank eligible
  candidates by fewer timeouts, then fewer rejected ticks, then lower
  paired median time. For confirmation
  repeat the control and winner with a second matched sampling seed.
  Require the same direction of improvement in goals and rejected ticks
  against that control, with both static gates retained. To test
  initialization specifically vary only initial weights with the same
  layout stream. Report a single training seed as preliminary evidence.
- [ ] Inspect trace segments from first rejection, prolonged standstill,
  loop onset and successful escape. Compare sampled actions, reward terms,
  critic estimates, bootstrap, advantages and probability changes after
  each minibatch. Separate stochastic training from deterministic gates.
  Report changes attributable to the batch without assigning them to a
  single sample.
- [ ] Prefer a single effective change. Only test a combination in a new
  run after each component independently helped. Retain each individual
  comparison. If none helps, return to the traces and revise the hypothesis.
  Do not compensate with more stages or looser gates.

### Training and mandatory reviews

Keep the v2 review stops. At every scheduled checkpoint use deterministic
actions on 100 unique episodes per seed, same model hash, zero contacts,
complete reports and strict optimizer, step and ONNX parity. Record actual
steps including buffer overshoot. No partial or pooled result can pass.

| Stage | Budget | Required result on each seed |
| --- | --- | --- |
| 1. Open navigation | From scratch up to 300k in 100k chunks | ≥98/100. Stop at first pass or cap. Record approval of the exact parent before Stage 2. |
| 2. Static clutter | Two additional 100k chunks from the approved parent | ≥95/100 and Stage 1 ≥98/100. Evaluate both stages after each chunk. Stop for review even on success. |

Retain both checkpoints and flag regressions. At the first checkpoint,
abandon a clearly failed experiment only as an incomplete screen. Never
advance or declare success from a screen. Select a qualifying checkpoint
on development data before opening the static holdout.

### Recovery review before Stage 3

**All checks below must pass before recommending Stage 3.**
The stage gates are existing requirements. The additional comparisons
below are proposed acceptance criteria to freeze before the first run.

- [ ] Pass both static gates on 101/102 and on each fresh static holdout
  seed. Confirm the improvement in the independent repeat. No full-episode
  waits or contact. Require complete trace and export evidence.
- [ ] On the original 200 Stage 2 starts, improve on 188 goals, 156,661
  rejected ticks and 72 episodes with ≥2 net rotations. Require no increase in the median longest
  continuous blocked interval on matched blocked successes. Compare
  alongside the traced control. A reduction in rotations without arrival
  gains fails this review.
- [ ] Compare paired wins and losses, timeouts, recovery after rejection,
  rejection duration, median and 90th-percentile elapsed time, time spent
  waiting and visits after stalled progress. Require no more than 5%
  median slowdown on paired goals. On unseen layouts require no loss of
  goals or increase in rejected ticks versus the frozen v2 baseline across
  the matched holdout set. Show counts by seed and speed, with uncertainty.
- [ ] **Reject persistent recovery failures on either static panel.**
  Flag timeouts with ≥2 net turns in the final 100 s and no 0.5 m
  improvement in best route distance during that interval. Also flag
  ≥100 s continuously denied Move or stationary Wait. Inspect position,
  steering and route traces for repeated returns, including alternating
  turns that cancel. Any confirmed persistent loop, replacement stall
  or unresolved flag blocks advancement even if the success gate passes.
- [ ] Inspect every remaining timeout, new regression and prolonged stall.
  Include 101/77, 102/1, 102/32, 102/36 and 102/50. Distinguish
  blocked Move from deliberate Wait. A recovery is arrival after at least
  one rejection. Report its denominator. Exclude 102/1 from historical
  route-return estimates only, retaining its actual outcome.
- [ ] Record the decision, model hash, observed limitations and remaining
  time. If any check fails or evidence is incomplete, **stay at Stage 2**.
  Keep the best candidate and report the unresolved failure. A passing
  review permits a request for Stage 3 authorization only.

### Remaining curriculum

**Deferred until recovery is verified and continuation is approved.**
Only then use remaining time if a complete stage fits. Otherwise stop and
estimate a separate budget. Extend the traced v2 runner in isolation before
Stage 3. The generic runner has different contract and review logic.
Test refusal of unapproved transitions, restoration from the selected
checkpoint and retention failures. Keep the existing additional caps.

| Stage | Training coverage | Minimum goals per 100 per seed | Additional cap |
| --- | --- | ---: | ---: |
| 3 | Complex static yards, doorways and buildings | 90 | 2M |
| 4 | One mover crossing, approaching, overtaking, blocking or turning | 90 | 2M |
| 5 | Three movers in a mixed encounter | 85 | 3M |
| 6 | Mixed layouts and traffic patterns | 90 | 5M |

- [ ] At each gate recheck every earlier stage on the same export and
  require zero contacts. Preserve rehearsal and stop on regression.
  Report by encounter, speed and mover count. Check that the drone yields
  when necessary, resumes after clearance and avoids contact while stopped.
- [ ] Lock the final model before evaluating the untouched final seed pair
  on all six stages. Apply the same per-seed gates and recovery checks
  against paired baselines where available. Report any unsupported
  scenario. A failure keeps Checkpoint 5 open. Never tune on this panel.

<a id="ppo-6"></a>

## Checkpoint 6. Final ROS–Unity warehouse test

Run last, after all six stages and the final holdout pass. No tuning on
the warehouse course. Keep the deployed model intact during comparisons.

- [ ] Verify contract and sensor parity, loaded clearance and command
  timing. Confirm all four planners support the shared sensor setup.
  Freeze paired Round 6 and candidate trials on the extended staggered
  yard with both approach-triggered forklifts. Use identical controller
  settings, traffic conditions and timeout. Record that Round 6 lacks Wait.
- [ ] Start at 0.6 m/s, then 1.2 and 2.0 m/s. Use at least three paired
  attempts per speed where safe. The [previous high-speed study](round6-highspeed-diagnosis.md)
  recorded forklift contacts. Stop on contact, detachment, starvation or
  unexpected rejection. Mark missing trials incomplete. Do not escalate
  speed after a safety failure.
- [ ] Require independent Unity evidence of a loaded flight to ROS
  (34, 143.5, 2.8) metres, physical arrival, stopped dwell, empty queue,
  correct STOP/restart and package outcome. Check contact throughout.
  A ROS completion message alone is insufficient.
- [ ] Report all attempts and paired times. Require repeatable dynamic
  gains, no static success regression, no safety failure and ≤5% median
  slowdown on matched static successes. Keep Round 6 on uncertain results.
  Record results in [verification](verification.md) and [handoff](HANDOFF.md).
  Promotion is a separate decision. Switch model and configuration together
  only with approval, repeat the coupled smoke test and roll back both
  if it fails.

## Current review and machine migration

- [x] Publish minimal i9 one/two-arena benchmark and v2 dependencies in
  `db91583` on `feat/milestone2`; four local benchmark controls passed.
- [x] The user reported the two i9 trials: 67.17 vs 103.12 total steps/s,
  a 53.5% increase without observed memory pressure. One arena was selected
  for the matched diagnostic control; no further throughput benchmark is needed.
- [ ] Prepare a recorded migration for future training after benchmark results
  and stage review. Preserve original manifests and evidence. No further
  curriculum learning or Stage 3 transition is authorized by migration alone.

## Frozen v2 reference

The [verified preflight](verification.md#cp5-recovery-preflight) retained
indices 0–27 and the 5×48×48 grid. Sample measured horizontal motion once
per decision in ROS X/Y or Unity X/Z metres. Heading is clockwise about
Unity +Y. Preserve history through ordinary waits and same-trip restarts.
Clear it on reset or destination change.

| Index | New input | Frozen calculation |
| --- | --- | --- |
| 28 | Time without progress | Seconds since a new best horizontal goal distance improved by at least 0.5 m, divided by 30 and capped at 1. Use the existing best-distance update. |
| 29 | Local revisits | Scan the last 30 s around the current position. After a sample within 0.2 m, count each departure beyond 0.4 m followed by a return within 0.2 m. Divide by 3 and cap at 1. A stationary hold adds no visits. |
| 30 | Signed turning | Sum signed heading changes over the last 10 s, divide by 720° and clamp to [−1, 1]. Opposite turns cancel. |
| 31 | Displacement efficiency | Horizontal displacement divided by measured path length over the last 10 s. Use 0 below 0.05 m of travel and clamp to [0, 1]. |

The v2 reward is −0.01/s elapsed, −0.05/s extra when blocked,
+0.05/m new best route progress, +2 arrival, −2 timeout or −3 contact.
The additional −0.02/s loop charge requires translation, a full 10 s
window, ≥360° absolute net rotation, ≥1 m travel, efficiency ≤0.25,
a local return and <0.5 m best route progress. Exclude rejected ticks,
Wait and transitions. Preserve v1 and Round 6 compatibility.

## Verification procedures

From the repository root, inspect helpers before running them. Use the
[configured Noetic environment](setup-and-troubleshooting.md) for affected
ROS suites. Start with the contract and gate tests below. Include affected
planner, worker, controller and trajectory tests when their behavior changes.

```bash
source /opt/ros/noetic/setup.bash
source ROS1/build/linux-camera-workspace/devel/setup.bash
export PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/build/ROS-TCP-Endpoint/src:$PYTHONPATH"
/usr/bin/python3 -c 'import numpy; print(numpy.__version__)'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_ppo_move_wait.py'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_ppo_pilot_policy.py'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_ppo_curriculum.py'
```

From the host root, parse changed Python, run `bash ROS1/scripts/run_typecheck.sh`
and use the pinned pilot environment for the affected runner tests.

```bash
ROS1/build/ppo-pilot-venv/bin/python -m unittest discover -b -s Training/ppo_avoidance -p 'test_curriculum_runner.py'
```

Run the [trace fixtures](operations.md#ppo-learning-traces) for logging changes.
Compile C# in Unity 6000.6.0f1 and inspect compiler logs. Extend
`DynamicScenarioVerification`, `CurriculumVerification` and shared fixtures.
Check both model shapes and compare all tensor channels, deterministic
actions and reward accounting across resets. Use the [Move/Wait controls](operations.md#dynamic-training-and-live-movewait)
for affected integration and [coupled trials](operations.md#automated-speed-trials)
before making physical claims. Update README, operations, architecture and
project context when implementation changes supported behavior.

# PPO refactor and dynamic obstacle training

**2026-12-21 · 4 of 6 PPO checkpoints verified.** The
[completed command-starvation repair](#prevent-command-starvation-during-loaded-navigation)
remains below for reference. Its movement guarantees still apply.

**Active work: [Checkpoint 5](#ppo-5).** The revised reward experiment is
implemented and running with user authorization in a separate Stage 2 run from
the accepted Stage 1 checkpoint; see [implementation evidence](verification.md#cp5-reward-experiment).
Keep the [original experiment](HANDOFF.md) paused at 500,085 steps.
Round 6 remains deployed. No training starts automatically.

The separate demo repair is published as `aa831fe`, following teammate scene
`064ef12` and training tools `5fffe71`. Three 1.2 m/s Round 6 trials passed;
1.6 and 2.0 m/s failed on moving-forklift contact. This does not complete a PPO
training checkpoint or establish a universal speed boundary. No further demo
implementation is currently assigned. See [handoff](HANDOFF.md) for the 21:15
training snapshot and [demo evidence](round6-highspeed-diagnosis.md).

## Goal and scope

Reach the destination with the load attached and no contact. Among successful
flights prioritize elapsed simulation time, including waits. Report distance
without optimizing it. Keep Round 6 deployed until the candidate demonstrates
an improvement. A small static slowdown is acceptable for a substantial
dynamic improvement.

Refactor PPO, its training tools and affected integration points. Extend
shared sensing for all four planners. Leave other planning strategies alone.
Coordinate with the teammate building the dynamic-obstacle scene; movement and
sensing code belong here. Training can use independent moving colliders before the warehouse scene is ready.

**Deferred** — Predictive safety and emergency evasion. Preserve fresh loaded
sweep checks, queue limits, feedback, STOP and restart rules. A moving obstacle
can hit a waiting drone or enter an approved path. Record these contacts as
failures. Re-evaluate interventions and travel times when predictive checks
arrive, then fine-tune from a compatible checkpoint if necessary.

## PPO checkpoint tracker

| Checkpoint | Status | Verified commit |
| --- | --- | --- |
| [1. Round 6 baseline and refactor](#ppo-1) | Verified | `fb54d56` |
| [2. Training and inference pilot](#ppo-2) | Verified | `1dc6547` |
| [3. Shared sensing and grid selection](#ppo-3) | Verified | `fae4a0c` |
| [4. Dynamic scenarios and Move/Wait](#ppo-4) | Verified | `fb0495f` |
| [5. Curriculum training](#ppo-5) | Blocked by retention loss. Reward experiment running | — |
| [6. Comparison and deployment decision](#ppo-6) | Not started | — |

Work in order. Resume at the first unverified checkpoint after reading the
[handoff](HANDOFF.md). Mark it **In progress** and tick tasks as evidence
becomes available. If a required check fails or cannot run, mark **Blocked**
and record the failure and next check in the handoff.

When the tasks and acceptance criteria pass, record commands, results,
limitations and artifact locations in [verification](verification.md).
Mark **Verified**, update the count and make a scoped Git commit for that
checkpoint. Keep unrelated edits and local training outputs out of the commit.
Record its short hash in the tracker with the next documentation update.
Saved trainer checkpoints resume learning independently of Git commits.

<a id="ppo-1"></a>

## Checkpoint 1. Preserve the baseline and separate PPO responsibilities

Implementation sequence: capture Round 6 inputs/actions and a loaded 0.6 m/s
trial first; extract arena layout and route-distance helpers, make agent
observation/action/reward phases explicit, and move ROS encoding/inference into
a policy module. Preserve random-call order, serialized arena settings, model
weights and navigation state ownership. Compare recorded inputs and decisions,
run affected Noetic suites and typecheck, then compile and repeat the loaded
trial. Keep the pre-refactor source snapshot under ignored
`ROS1/build/ppo-refactor-check/` for replay and rollback.

- [x] Record the source revision, model checksum, configuration, scenario
  seeds and reproducible launch environment for Round 6. Keep
  `ROS1/package/models/ppo_avoidance.onnx` intact. Capture deterministic
  observations, actions and warehouse outcomes before changing behavior.
  Use [prior trials](verification.md#checkpoint-5-ppo-and-speed-limits)
  for context, including the 2 m/s loop.
- [x] In `Unity/Assets/PPO/Scripts/`, separate layout generation from
  episode setup and route-distance rewards in `AvoidanceArena.cs`. Make
  observation construction, action application and reward timing explicit
  in `DroneAvoidanceAgent.cs`. In ROS `mapping/ppo_planner.py`, isolate
  model encoding and inference from navigation decisions. Preserve worker
  ownership, trip memory, simulation-time scheduling and measured feedback.
- [x] Compare seeded Round 6 traces before and after refactoring. Exercise
  bearing signs, reset, blocked motion, final approach and invalid model
  outputs with the existing PPO tests. Keep a reproducible baseline checkout
  or run configuration without requiring permanent legacy code.

**Acceptance.** The original model checksum is unchanged. Identical seeded
inputs reproduce Round 6 decisions, affected tests pass and a loaded
warehouse smoke trial confirms attachment, arrival and stopped dwell.

Verified 2026-12-20: unchanged model hashes; 366 ROS replay records and
3,000 Unity callback samples/model turns match byte for byte; 181 affected
Noetic tests and required Pyright pass; Unity compiles; loaded baseline and
post-refactor trials pass physical and speed acceptance at 0.6 m/s. See
[evidence, commands and limits](verification.md#ppo-refactor-checkpoint-1).
Checkpoint implementation and verification are committed as `fb54d56`.

<a id="ppo-2"></a>

## Checkpoint 2. Prove the training and inference path on this laptop

Implementation sequence: establish a separate compatible Python/trainer/CUDA
environment; add Linux headless launch and a small, opt-in hybrid-action pilot;
compare CNN and stacked-clearance MLP training, resume and ONNX export; verify
signed observations and matching actions in Unity, the evaluator and ROS CPU
inference. Keep pilot models/results under ignored build output and Round 6
unchanged. Shared warehouse sensing and live Move/Wait control remain later
checkpoints.

- [x] In `Training/ppo_avoidance/`, support Linux headless runs alongside
  the Windows helper. Verify the installed Unity ML-Agents package against
  the Python trainer, PyTorch and CUDA. Record versions and commands.
  Start with a small arena count and buffer on the 6 GiB RTX 3060 and
  16 GB host. Check clean shutdown, separate run IDs, checkpoint resume
  and deterministic ONNX export before committing to long runs.
- [x] Prototype a small CNN for five spatial channels plus a vector encoder
  for goal bearing and distance, heading, configured speed (0.3–2 m/s),
  measured movement, previous actions and trip memory. Verify signed
  velocities survive the input path. Test one continuous turn and one
  discrete Move/Wait branch through Unity, `evaluate.py` and ROS CPU ONNX
  Runtime. Check tensor names, shapes, branch decoding and invalid values.
  Resolve encoder or export incompatibilities here.
- [x] Compare throughput, peak RAM/VRAM and inference latency with a small
  stacked-clearance MLP in a short pilot. Use measured steps per second to
  estimate training time. Keep Round 6 as the deployment baseline.

**Acceptance.** A Linux GPU pilot saves and resumes training. The exported
policy produces matching deterministic turns and Move/Wait decisions in
the evaluator and ROS on shared fixtures. Both pilot measurements are saved.

Verified 2026-12-20: both GPU pilots saved at step 2,152 and resumed to
4,098; duplicate exports were byte-identical; evaluator, ROS CPU and Unity CPU
matched 20 fixtures per encoder, including both branches. The 29 affected tests,
required typecheck, Python parsing and Unity compilation passed. Cancellation
saved a checkpoint and closed both child processes normally. Measurements and
limits, including the unresolved Unity allocation warning, are in
[verification](verification.md#ppo-pilot-checkpoint-2). The verified implementation
is committed as `1dc6547`.

<a id="ppo-3"></a>

## Checkpoint 3. Validate shared sensing and select the grid size

- [x] Resolve ownership and define how to read instantaneous world velocity
  for moving colliders, including scripted turns and pauses. The teammate builds
  scene content; this repository owns the movement/velocity API. Extend
  `LocalOccupancyPublisher.cs` and ROS `mapping/occupancy.py` together.
  Version the snapshot and validate dimensions, payload lengths, timestamp,
  session, reset and sequence. Make occupancy and velocity available in the
  same local snapshot to every planner. Exclude future paths and global maps.
- [x] Use ROS (X,Y,Z) = Unity (X,Z,Y), metres and m/s, ROS Z up.
  Project the loaded vertical span onto world-aligned horizontal cells.
  Encode raw occupancy, inflated loaded clearance restrictions, signed
  X and Y velocity and validity. Use zero velocity for static cells.
  As a starting rule for overlaps, select the fastest mover with a
  stable tie break. Treat missing evidence at footprint edges conservatively.
  Keep full 3D evidence for controller checks. Compare Unity and ROS tensors
  on fixed scenes, including turns, overlapping cells and grid boundaries.
- [x] Benchmark 64 × 64 × 24 at 0.25 m and requested 10 Hz. Compare with
  48 × 48 × 24 if needed. The reference capture queries each voxel, so the larger
  grid quadruples those queries over 32 × 32 × 24. Measure capture time,
  transport, snapshot age, worker latency and feedback gaps in coupled
  trials across all modes. Separately benchmark training with real grid
  generation. Reduce arena count and batch sizes before reducing range.
- [x] Select 16 m if training fits without sustained swapping or memory
  failures and live runs sustain fresh sensing and movement without
  starvation or late commands. Otherwise verify 12 m against the same
  criteria. Investigate if both fail. Provisional CPU p99 targets are
  5 ms for inference and 10 ms for complete PPO planning. Freeze the
  selected input dimensions, scaling and action meanings before training.

**Acceptance.** Unity and ROS agree on the five channels, invalid snapshots
are rejected and the selected grid passes the training and coupled checks
above. Record the measured costs and the reason for the range choice.

Verified 2026-12-20: selected **48×48×24 (12 m)** after two 16 m starvation
failures. All four final-source loaded trials at 0.6 m/s with diagnostics passed
physical/speed checks, with zero contact, detachment, starvation or rejection.
36 Unity/ROS fixtures matched, the reduced-arena GPU pilot saved at step 4,148
without sampled task swap/host swap-out, and 48-cell Unity/ROS CPU actions matched.
The input is unscaled five-channel CHW in spatial ROS Y/X, with raw m/s velocity;
hybrid turn/Move/Wait meanings are unchanged. The 253 affected Noetic tests,
Pyright, parsing and Unity checks passed. See [full evidence and limits](verification.md#ppo-shared-sensing-checkpoint-3).

<a id="ppo-4"></a>

## Checkpoint 4. Match training behavior to live navigation

- [x] Generate seeded warehouse-inspired layouts with static clutter,
  entrances and traps. Add non-reactive human and forklift proxies with
  varied sizes, speeds, waypoint turns, crossings, head-on encounters,
  overtaking and temporary blockages. Verify contact during motion and
  waiting, including between decisions. Check resets and seed replay.
- [x] Move at configured constant speed or wait. Keep the policy deciding
  in simulation time while waiting. In the planning worker and motion
  controller distinguish intentional waits from stale sensing, queue
  starvation and failure. Stop through the existing handshake, restart
  from measured pose and recheck clearance. Model the delay in training.
  Preserve a bounded mission timeout. Test repeated waits, the current
  30-second stall rule, blocked final approach, cancellation and restart.
- [x] Reward arrival and charge elapsed simulation time equally during
  movement and waiting. Use static navigable progress for training guidance
  only. Penalize rejected unsafe actions, contact and timeout. End episodes
  on contact, timeout or success. Check that waiting can beat a long detour,
  a short detour can beat waiting and looping cannot farm progress reward.
  Avoid distance and proximity penalties initially.

**Acceptance.** Seeded encounters replay, including contact while stationary.
A scripted Move/Wait sequence in coupled ROS and Unity confirms a stopped
wait and safe restart from feedback without starvation. Reward checks rank
the faster safe outcome higher in both detour examples.

**Verified 2026-12-21.** The 37 Unity controls cover seeded static/traffic replay,
loaded contact, delay and reward ordering. A real waiting agent replayed its
14-decision contact episode twice with identical tensors and ContactRate=1.
The corrected loaded ROS/Unity sequence retained 383 decisions, stopped for
34.92 s and 1.95 s and restarted from measured STOP acknowledgements without
contact, detachment, starvation or rejection. All 192 affected Noetic tests,
Pyright, parsing and Unity compilation passed. Preserve the earlier run that
physically passed but lost planner state; the corrected asynchronous-completion
gate rejects it. See [evidence and limits](verification.md#ppo-dynamic-movewait-checkpoint-4).
No long training or candidate promotion occurred.

<a id="ppo-5"></a>

## Checkpoint 5. Curriculum training and retention

**2026-12-21 · Blocked: paused after retention regression.** Six stages, 20% earlier-stage rehearsal, seeded
explicit-outcome evaluation, cap gates, retention checks and checkpoint/export
parity are implemented. Acceptance remains open until every stage passes.
After the container was started, 11 focused Noetic tests and the required
typecheck passed; see [current evidence](verification.md#ppo-curriculum-checkpoint-5).
Stage 1 passed both seeds at 300,056 steps. During Stage 2 training,
Stage 1 success fell to 89%/89% at 400,115 and 57%/56% at 500,085.
The user paused the run; the latest Stage 2 evaluation is incomplete (15 goals,
18 timeouts, zero contacts across 33 episodes). Keep the independent i9
throughput benchmark separate from policy evaluation.

- [x] Use new run directories and save the policy contract, trainer config,
  seeds, checkpoints and metrics. Start from random weights. Resume across
  stages and retain earlier scenarios in the mix to detect forgetting.
- [x] [Diagnose the regression](DEBUG.md). Of 87 Stage 1 timeouts, 79 waited
  throughout with a wall behind the drone and eight first waited near arrival.
  All 311 reconstructed samples matched. Rejection costs dominated some
  training rewards. Their causal role in the learned behavior remains open.

### Stage 2 reward experiment

**Question.** Can the candidate retain open-space navigation while learning
static clutter? Test the reward changes together for performance. This
comparison cannot attribute improvement to any one term.

| Reward | Original | Proposed experiment |
| --- | ---: | ---: |
| Elapsed time, Move and Wait | −0.01/s | −0.01/s |
| Reduction in best remaining route distance | +0.02/m | +0.05/m |
| Additional cost while movement is rejected | −0.02/physics step (≈−1/s) | −0.05/s |
| Goal | +1 | +2 |
| Timeout | −1 | −2 |
| Contact | −1 | −3 |

1. [x] **Verify the reward calculation.** In an isolated Unity copy, make
   the experimental schedule explicit in `MoveWaitEpisode` and record it in
   the run manifest. Keep the original schedule available for existing runs.
   Charge rejection by blocked simulation time (about −0.001 per 20 ms tick).
   Extend `DynamicScenarioVerification` to check one second of blocked motion,
   equal time cost for Move and Wait, no repeat credit for loops, terminal
   rewards applied once and the existing wait-versus-detour cases. Compile
   in Unity and check the seeded contact replay with the selected rewards.
2. [x] **Prepare a separate run.** Add an explicit start-from-checkpoint path
   to `Training/ppo_avoidance/run_curriculum.py`. Use the accepted
   `attempt-003-stage-1/checkpoint.pt` in
   `ROS1/build/curriculum-results/cp5-20261221-01/`. Verify its hash against
   the [pause record](HANDOFF.md), restore weights, optimizer and step 300,056,
   and verify export parity against saved Stage 1 fixtures before training.
   Record parent identity, Stage 1 evidence, Stage 2 start step, frozen
   sources, config and seeds under a new run ID. Never use plain `--resume`
   on the original. Test wrong parent, existing output, interrupted evaluation,
   seed selection and stop boundaries in `test_curriculum_runner.py`. Reuse
   the [curriculum gates](operations.md#curriculum-training) and run the
   [affected checks](#checks-during-implementation).
3. [ ] **Run only after authorization.** Authorized and started 2026-12-21
   at 20:03 +07 in `cp5-reward-v1-20261221-01`; results pending. Keep the architecture, observations,
   Move/Wait availability, 20% rehearsal, trainer settings and safety checks
   fixed. Match the original two 100k chunks and training seeds 21 and 22.
   Evaluate both stages at the original targets of 400,056 and 500,056 steps.
   Record actual steps. Keep Stage 2 fixed even if the first evaluation passes.
   Preserve both candidates and stop for review before Stage 3 or more training.
   On interruption or a failed integrity check, preserve the attempt and
   resolve missing evidence before starting another chunk.
4. [ ] **Compare and decide.** For each model and stage, run 100 episodes
   each on seeds 101 and 102. Report per-seed goals, contacts, timeouts,
   full-episode waits, waiting time, rejected physics steps and completion
   times on matched successes. Compare with attempts 004 and 005 by seed and
   episode. At 500k only 33 original Stage 2 episodes can be paired. Report
   them separately from the new full evaluation. Inspect the 79 stalled
   starts and eight near-goal cases for regressions.

**Decision rule.** A candidate must meet both targets on each seed at the
same checkpoint (Stage 1 ≥98/100, Stage 2 ≥95/100), with zero contacts,
complete reports, matching model hashes and verified reload/export parity.
Retain an earlier pass if the later candidate regresses and flag that loss
for review. If neither passes, keep Stage 2 blocked and inspect failures
before another experiment. Defer prolonged-wait penalties, directional
features and action restrictions. Give no reward for movement alone.

### Remaining curriculum

Keep the original stage targets and caps. The experiment counts toward the
Stage 2 budget. Passing it alone does not complete Checkpoint 5.

| Stage | Success target | Maximum additional steps |
| --- | ---: | ---: |
| Open navigation | 98% | 500k |
| Static clutter | 95% | 1M |
| Complex layouts | 90% | 2M |
| One mover | 90% | 2M |
| Multiple movers | 85% | 3M |
| Mixed traffic and layouts | 90% | 5M |

- [ ] For each stage and every earlier stage, require both 100-episode seed
  sets to meet the target with no observed contact on the same model.
  At the cap inspect failures before advancing. Track outcomes by scenario, wait time,
  safety interventions and completion time. Use warehouse failures freely
  to improve generated scenarios and retrain. Report the warehouse as a
  reusable development benchmark.

**Acceptance.** Each stage has recorded passing evaluations against its
documented targets. The selected checkpoint reloads and its exported model
reproduces the recorded evaluation actions. Round 6 remains deployed.

<a id="ppo-6"></a>

## Checkpoint 6. Compare and decide whether to promote

- [ ] Run paired Round 6 and candidate trials at 0.6, 1.2 and 2 m/s.
  Freeze the scenario list, traffic timing, seeds, speed, timeout and
  controller settings for each comparison. Feed both the same sensor
  snapshots for equivalent states through their respective encoders.
  Record unavoidable differences such as Round 6 lacking Wait. Verify
  all four planners can run with the same shared sensor configuration.
- [ ] Report every attempt, including timeouts. Compare dynamic success
  rates and paired wins/losses by scenario. Require repeatable gains across
  traffic seeds, no static success regression and no observed contact,
  detachment, starvation or unexpected command rejection for the candidate.
  Confirm actual arrival, stopped dwell and empty queue from Unity evidence.
  Compare median elapsed times on matched successes per speed. Proposed
  static slowdown allowance is 5%. Report missing comparisons explicitly.
- [ ] Keep Round 6 if evidence is inconclusive. Otherwise switch model and
  matching configuration together, repeat a coupled smoke trial and retain
  the baseline revision and artifacts for rollback. Record results and
  limitations in [verification](verification.md) and [handoff](HANDOFF.md).

**Acceptance.** The paired results support a documented decision to retain
Round 6 or promote the candidate. A failed performance comparison can
justify retention. Missing required trials leave the checkpoint open.
Promotion requires all criteria above and a passing post-switch smoke trial.
If that trial fails, restore the baseline model and configuration together.

## Checks during implementation

Use the [Noetic verification setup](#verification-procedures) below from
the repository root. Run affected buffered suites for PPO, occupancy,
worker, controller and trajectory behavior as each boundary changes.
Parse changed Python and run `bash ROS1/scripts/run_typecheck.sh`. Check
edited shell scripts with `bash -n`, compile C# in Unity and inspect logs.
Use [coupled trials](operations.md#automated-speed-trials) for physical
claims. Extend diagnostics and trial analysis where needed to distinguish
intentional waits from failures. Update README, architecture, operations
and project context alongside implemented changes.

---

# Prevent command starvation during loaded navigation

**2026-12-20 · Implemented, verified and pushed.** Commit
[`03e0049`](https://github.com/Dzzz83/DroneSortingProject/commit/03e0049dfc9c80161a169287f28c7c10e5ab664e) on `feat/milestone2` contains the completed repair.
Worker decoupling and feedback wakeups have focused regression coverage. All seven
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

Before repair, the 50 Hz controller checked for work every 20 ms. A command
expires within 200 ms. Reserving 80 ms for transport leaves at most 120 ms
of movement, or three full 40 ms pieces. To add a fourth full piece the
controller needs evidence that at most 80 ms remains. It counts unfinished
and in-transit pieces from the last measured position.

- At 1.2 m/s, planning call 17 occupied the controller for 82.84 ms. The
  controller held the same lock that feedback callbacks needed. Unity ran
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

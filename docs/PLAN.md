# PPO training and loop recovery

**2026-12-22 · 4 of 6 checkpoints verified.** The
[Checkpoint 5 preflight](#preflight) is implemented and verified, including configured Noetic checks. Stage 1 passed
at 200,019; Stage 2 was explicitly approved and launched in the new v2 run.
Review is required before Stage 3. Keep Round 6 deployed. Read the [handoff](HANDOFF.md) first.

## PPO checkpoint tracker

| Checkpoint and evidence | Status | Commit |
| --- | --- | --- |
| [1. Round 6 baseline and refactor](verification.md#ppo-refactor-checkpoint-1) | Verified | `fb54d56` |
| [2. Training and inference pilot](verification.md#ppo-pilot-checkpoint-2) | Verified | `1dc6547` |
| [3. Shared sensing and grid selection](verification.md#ppo-shared-sensing-checkpoint-3) | Verified | `fae4a0c` |
| [4. Dynamic scenarios and Move/Wait](verification.md#ppo-dynamic-movewait-checkpoint-4) | Verified | `fb0495f` |
| [5. Curriculum training and loop recovery](#ppo-5) | Stage 2 blocked. Fresh experiment planned | — |
| [6. Comparison and deployment](#ppo-6) | Not started | — |

## Goal and constraints

Prioritize contact-free arrival with the load attached, then elapsed simulation
time including waits. Preserve the [movement contract](architecture.md#planning-and-movement),
[starvation repair](verification.md#command-starvation-repair), fresh loaded
sweeps, speed and queue limits, STOP acknowledgements and measured restart.
Leave other planners and package handling unchanged. Predictive safety and
emergency evasion remain deferred. A moving obstacle can hit a stopped drone.

<a id="ppo-5"></a>

## Checkpoint 5. Curriculum training and loop recovery

### Stage 2 reward experiment

- [x] Preserve the original paused experiment at 500,085 and the completed
  [revised reward experiment](verification.md#cp5-reward-results) at 500,067.
  The latter is the comparison baseline. Both seeds reached 100/100 on
  Stage 1, but Stage 2 scored 95/100 and 89/100 with zero contacts.
- [x] [Diagnose the 16 timeouts](DEBUG.md). All involved repeated left
  turns. Reversing the preferred side at blockage rescued 11 and lost 10
  previous successes. Removing trail memory rescued none. The next experiment
  tests recovery in either direction. It cannot isolate the effect of each
  input or reward change.

### Preflight

**Stop before training.** The following contract name, feature definitions,
penalty and diagnostic thresholds were proposed starting values. Validate
them against saved traces and controls, document any adjustments and freeze
them in the new manifest before a run. They are now opt-in options; see [verification](verification.md#cp5-recovery-preflight).
The defaults were retained after replaying all 82 controls. Configured Noetic
verification now passes. The user authorized Stage 1 in the new `-02` run. Review and a recorded
stage decision are required before Stage 2.

#### 1. Match recovery observations in Unity and ROS

- [x] Add an opt-in `shared_move_wait_v2` contract. Preserve indices 0–27,
  append four float32 values and retain the 5×48×48 grid, 10 Hz decisions,
  turn rate, constant speed, Move/Wait branches and 80 ms training transition.
  Keep Round 6 and 28-value v1 models working. Reject incompatible models
  before movement or training. Never pad old weights or import an old checkpoint.
- [x] Compare equivalent measured horizontal positions in ROS (X,Y) and
  Unity (X,Z), metres, using simulation seconds. Sample once per decision
  before the next action. Use the policy steering heading, positive clockwise
  about Unity +Y. Integrate wrapped heading changes, including while waiting.
  Keep queued endpoints and privileged route fields out of these features.

| Index | New input | Frozen calculation |
| --- | --- | --- |
| 28 | Time without progress | Seconds since a new best horizontal goal distance improved by at least 0.5 m, divided by 30 and capped at 1. Use the existing best-distance update. |
| 29 | Local revisits | Scan the last 30 s around the current position. After a sample within 0.2 m, count each departure beyond 0.4 m followed by a return within 0.2 m. Divide by 3 and cap at 1. A stationary hold adds no visits. |
| 30 | Signed turning | Sum signed heading changes over the last 10 s, divide by 720° and clamp to [−1, 1]. Opposite turns cancel. |
| 31 | Displacement efficiency | Horizontal displacement divided by measured path length over the last 10 s. Use 0 below 0.05 m of travel and clamp to [0, 1]. |

- [x] Use available history during warm-up and initialize all four inputs
  to zero. Bound history by time. Preserve it through ordinary waits and
  same-trip STOP/restart. Clear on a new episode, destination or trip reset.
  Duplicate timestamps cannot add visits or turns. Reject invalid or backward
  time through the existing hold/reset path. Test wraparound and irregular
  sampling explicitly.
- [x] Update Unity `DronePolicyPilotAgent`, `AvoidanceArena` and `TrailMemory`
  under `Unity/Assets/PPO/Scripts/`. Inspect ROS `mapping/ppo_move_wait.py`,
  `ppo_planner.py`, `ppo_pilot_policy.py`, `control/planning_worker.py` and
  `motion_controller.py`. Trace contract selection through launch, headless
  configuration, `curriculum.py`, evaluator, export and CPU adapters. Avoid
  falling back to Round 6 on an unknown candidate contract.

#### 2. Charge repeated loops without penalizing a direction

- [x] In `MoveWaitEpisode` and its caller retain `stage2_reward_v1` values
  in a separate experimental schedule. Charge −0.01/s elapsed and another
  −0.05/s blocked, award +0.05/m of new best static route progress and apply
  goal +2, timeout −2 or contact −3 once. No reward for raw movement or
  penalty for steering alone. Preserve both existing schedules.
- [x] Proposed extra cost is −0.02 per eligible simulation second. Require
  a full 10 s window with at least 360° absolute net turning, at least
  1 m traveled, efficiency ≤0.25, a completed local return
  in that window and less than 0.5 m improvement in best route distance.
  Charge only during actual translation, using physics time and the latest
  completed window. Clear eligibility immediately on qualifying route progress.
  Never charge stationary Wait, transition or rejected ticks. Use route
  distance only for training reward and diagnostics. Log each reward component.
- [x] Verify equal costs on mirrored loops, sustained loops versus a single
  bend, productive detours, reversals, narrow passages, switching branches,
  blocked holds and waiting for crossing traffic. Replay the 16 failures
  and 66 blocked successes as controls. Compare trigger frequency and duration,
  inspect false positives and missed tight circles, and check that successful
  detours and strategic waits remain preferable to stalling. Reconstruct
  missing measurements from saved actions where necessary. Report counts
  before freezing settings. Include seed 102 episode 62, whose final 100 s
  occupied a box only 0.51 m across. If the trigger misses sustained loops
  or penalizes stationary waits, revisit the settings before training.

#### 3. Prepare the runner and prove compatibility

- [x] Give `Training/ppo_avoidance/run_curriculum.py` a separate fresh-run
  path and new ID, random weights, isolated Unity project and pinned pilot
  environment. Propose training seeds 18–20 for Stage 1 and 21–22 for Stage 2.
  Keep each seed tied to its chunk across retries. Freeze the contract, thresholds, seeds, source hashes,
  trainer config and stage budgets. Keep 20% earlier-stage rehearsal and
  existing memory guard. Preserve both old experiment directories and
  isolated projects. The separate `--prepare-recovery` profile implements this plan.
- [x] Save model, optimizer, step, ONNX, traces and per-seed reports after
  each chunk. Verify exact checkpoint restoration and action parity before
  continuing. Resume pending evaluation first, preserving partial sets and
  rerunning only missing complete sets under new paths. Reject changed
  manifests, mixed model hashes, missing files and accidental output reuse.
  Check available RAM and process ownership before launches. Stop on memory
  pressure or integrity failure and retain diagnostics.
- [x] Prove both mandatory review stops with runner tests. A normal resume
  must never bypass review. Require a recorded stage decision tied to the
  selected passing checkpoint. Verify v1 compatibility, Unity/ROS feature
  parity, 32-input inference, export wiring and seeded communicator controls
  without starting learning. Run [affected checks](#verification-procedures),
  update supported documentation and report readiness for authorization.
- [x] Complete the configured Noetic typecheck and affected ROS checks in its
  system Python/NumPy environment. After the container started, the required
  typecheck passed with 0 errors/warnings and all 34 affected tests passed.
  `cp5-loop-v2-20261222-02` was prepared at step 0 and subsequently launched
  with user authorization for Stage 1 only.

### Training and mandatory reviews

Use a new experiment only after authorization. Evaluate deterministic actions
at every 100k target. Record actual saved steps including buffer overshoot.
Use seeds 101 and 102, 100 unique episodes per seed per stage. Require each
seed to pass independently on the same model, zero contacts, complete
reports and verified restoration/export. A partial set cannot pass.

| Stage | New experiment budget | Gate and stop |
| --- | --- | --- |
| 1. Open navigation | Up to 300k from scratch, targets 100k, 200k, 300k | ≥98/100 per seed. Stop at the first passing checkpoint or the cap. **Review before Stage 2.** |
| 2. Static clutter | Two additional 100k chunks from the approved Stage 1 checkpoint | Evaluate both stages after each chunk, even if the first passes. Require Stage 1 ≥98 and Stage 2 ≥95 per seed. **Stop for review before Stage 3 regardless of outcome.** |

If Stage 1 ends at 300k, Stage 2 targets are about 400k and 500k.
Keep earlier passing candidates if a later one regresses and flag the
regression. Never extend a budget or advance a failed stage automatically.

- [ ] At each review report goals, contacts, timeouts, full waits, time
  without progress, revisits, net and absolute turning, left/right split,
  efficiency, rejected ticks, recovery and elapsed times. Separate intentional
  waits from rejected movement. Count a recovery as arrival after a rejected
  tick. Report arrivals divided by episodes with at least one blocked tick.
- [ ] Flag any full-episode wait in either stage. Also flag two or more net
  rotations in a Stage 1 episode or a Stage 2 result with ≥71 episodes accumulating at least two
  net rotations in either direction, ≥85,883 rejected ticks, or >5% higher
  median time on paired successes. These counts come from the 500,067
  baseline over 200 episodes. Net rotations are a screening measure, not
  proof of failure. Inspect flagged episodes and compare losses as well
  as rescues on matching layouts, including the 16 prior timeouts and
  seed 102 episodes 1 and 50. Report any mismatched starts separately.

### Remaining curriculum

After review, retain the existing later targets and additional caps.
Complex layouts and one mover each require 90% within 2M steps per stage,
multiple movers 85% within 3M and mixed traffic 90% within 5M. Recheck
all earlier stages at every gate. These later runs are outside this experiment.

**Acceptance.** Checkpoint 5 remains open until all six stages pass with
retention and export evidence. Record results and limitations in
[verification](verification.md) and [handoff](HANDOFF.md). Round 6 stays deployed.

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

Compile C# in Unity 6000.6.0f1 and inspect compiler logs. Extend
`DynamicScenarioVerification`, `CurriculumVerification` and shared fixtures.
Check both model shapes and compare all tensor channels, deterministic
actions and reward accounting across resets. Use the [Move/Wait controls](operations.md#dynamic-training-and-live-movewait)
for affected integration and [coupled trials](operations.md#automated-speed-trials)
before making physical claims. Update README, operations, architecture and
project context when implementation changes supported behavior.

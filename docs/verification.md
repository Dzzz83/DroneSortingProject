# Verification and recorded results

Round 7 (`traffic_v1`), trained for moving obstacles at up to 2.0 m/s: [results and limits](ppo-round7-traffic.md).

Latest extended-yard Round 6 checks: [refill/reporting repair and speed trials](round6-highspeed-diagnosis.md).
Three 1.2 m/s trials passed; the 1.6 and 2.0 m/s failures remain recorded.
Published repair: `aa831fe`; training experiment tools: `5fffe71`; teammate scene:
`064ef12`. Publication checks added 17 passing runner controls and five passing
curriculum gates. Previously tested runtime and frozen-training source hashes
were rechecked unchanged, so prior Unity and coupled evidence was reused rather
than rerun. Partial training progress belongs in the latest [handoff](HANDOFF.md).

## Dynamic warehouse scene integration

2026-12-21 · Replaced the saved warehouse with the scene from teammate commit
`e0e6ddd`, including its forklift controller/setup tool and both display maps.
The forklift starts at Unity Z=85 and Cargo B at Z=91. The forklift controller
implements `IObstacleVelocity` and lives on its collision object so static yard
siblings cannot inherit its motion. Paused, disabled and missing-target states
report zero velocity. The Round 6 model and ROS movement/sensing contracts stay
unchanged. See [traffic behavior](operations.md#warehouse-forklift).

Unity 6000.6.0f1 compiled the integrated source in an isolated copy.
`DynamicForkliftVerification.Run` passed six control groups covering saved
scene/package wiring, stationary versus advancing approach, aligned visual and
collider motion, five-second hold, one-shot return, reset/rearm, disabled and
missing-target boundaries. Real voxel captures confirmed outbound/return signed
velocity and zero velocity on a static yard sibling. Final report and log:
`ROS1/build/dynamic-warehouse-check/forklift-controls-02.{json,log}`.
Attempt 01 reached its checks but emitted Unity internal assertions from
Edit-mode `SendMessage`; it is retained. The corrected fixture calls managed
callbacks directly; attempt 02 exited zero without those assertions or compiler
errors. Existing package/API/import warnings remain in the logs.

The verification copy matched the integrated scene, scripts and display map;
hashes are in `integrated-source-hashes.json`. Both display maps match each other.
The active curriculum's frozen source hashes and deployed Round 6 model hash
were unchanged. The user narrowed scope to scene integration: no algorithm
comparison or coupled ROS/Unity mission was run. These Edit-mode controls do
not establish live obstacle avoidance or collision-free loaded travel.

## PPO curriculum Checkpoint 5

2026-12-22 · **Stage 2 remains below target.** See the [completed reward
comparison](#cp5-reward-results) and [next experiment](PLAN.md#preflight).
The original pause below predates the revised run. The runner and reward
tools are committed in `5fffe71`. Round 6 remains deployed.
The curriculum work changed no scene/prefab or ROS movement source; the warehouse
update above is separate. Both deployed model copies
retain SHA-256 `efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.
See [commands and ownership](operations.md#curriculum-training).

**User-requested pause, 2026-12-21 17:38 +07.** Stage 1 was accepted at
300,056 steps (100/100 goals for both seeds; 200 recorded export action samples
matched). At 400,115, Stage 1 retention fell to 89/100 for each seed and Stage 2
achieved 70/100 and 69/100. At 500,085, Stage 1 fell further to 57/100 and 56/100.
All completed failures were timeouts, with zero contacts. Of the latest 87
Stage 1 timeouts, 79 waited for the whole 300-second episode; Stage 1 rejections
were zero. The latest Stage 2 seed 101 is **partial**: 33 episodes, 15 goals,
18 timeouts, zero contacts; seed 102 was not started. Its `passed: false` is not
a completed 100-episode gate. Stage 2 remains unaccepted.

The identity-checked runner received SIGTERM; all 14 recorded owned processes
exited. The evaluator exit was -2, Editor exit 0 and forced shutdown false.
State is `interrupted` / `KeyboardInterrupt()` at saved step 500,085, an intentional
pause. Snapshot `ROS1/build/curriculum-check/paused-regression-20261221-173813.json`
contains counts, checkpoint/model hashes, unchanged frozen-source validation,
runner identity and shutdown report. Preserve accepted and regressed checkpoints
and all partial evidence. No policy changes or new tests accompanied this pause.
See [diagnosis](DEBUG.md); do not resume automatically. The independent i9 CPU
benchmark is still running according to the user; remote outcome is unverified.

**Memory-monitor repair and resume, 2026-12-21.** The initial full run stopped
at saved step 51,593 when the original task-swap occupancy guard triggered.
Trainer and Editor both exited normally; the checkpoint and failed attempt 000
remain intact. Summed RSS stayed near 6.7 GiB for roughly ten minutes. During
the final 30.51 s, host swap-out grew about 490 MiB while swap-in grew only
3.2 MiB; these counters do not establish task-specific thrashing.

The authorized repair replaces occupancy-based stopping with low available
RAM plus active memory stalls, with a separate critical-RAM floor. It records
PSI, available RAM, swap-in rates and per-process memory. Nine pressure tests
passed in both pinned Python and Noetic; eight runner tests passed. Five Python
3.8 parses, required typecheck (zero errors/warnings) and diff whitespace checks
passed. No Unity or learning/sensing contract changed; prior unaffected controls
are reused. Tests verify recovery, cold swap, sustained/critical pressure,
missing PSI, archived monitoring revisions, rejection of non-monitor changes,
saved optimizer continuation and the original chunk evaluation boundary.

Monitoring revision 001 archives the old manifest/state and records checkpoint
SHA-256 `57740e05482dd0bee451c3e2532a2873129dea1f796c156c16e83d6caa5117a3`.
The runner resumed at 11:17 local time as PID 46642 in `attempt-001-stage-1`,
from step 51,593 toward 100,000. This is historical: Stage 1 later passed and the run is now paused as above;
these chunk measurements do not establish long-term memory stability. See
[diagnosis and repair](DEBUG.md) and [operating thresholds](operations.md#curriculum-training).

**Chat-switch snapshot, 2026-12-21 11:31 +07.** Attempt 001 completed its requested
100k training boundary at saved step **100,018**. Trainer/Editor exits were both
zero and no forced shutdown occurred. The resumed chunk took 638.17 wall seconds;
peak summed RSS was 6.72 GiB, sampled task swap stayed below 1 MiB and sampled
compute VRAM peaked at 184 MiB. Its immutable `train/run.json` and resource trace
remain under `attempt-001-stage-1`. This establishes a successful resumed chunk,
not indefinite memory stability or policy quality.

At the historical 11:31 snapshot, runner 46642 was evaluating Stage 1, seed 101.
At that snapshot the
partial evaluation contained 8 episodes: 0 goals, 0 contacts and 8 timeouts.
No complete 100-episode seed pair or stage was accepted then. Evaluation/model traces
and `chat-switch-snapshot.json` retain the exact state and checksums; read live
logs before treating this changing count as current. The handoff includes
process identity, safe resume details and the interrupted-evaluation caveat.
This documentation-only update reused valid checks and did not rerun training
or tests, alter source files, commit changes or restart the job.

**Implementation.** Six seeded stages introduce open navigation, scattered
clutter, complex layouts, one mover, three movers and mixed traffic/layouts.
Training retains earlier stages in 20% of episodes; evaluation pins one stage.
The runner saves the contract/config/seeds, source hashes and content snapshots,
optimizer checkpoints, exports, metrics and resource traces in fresh directories.
Each 100k-step chunk is followed by two 100-episode evaluations on seeds 101/102
for the current and every earlier stage. Stage targets and zero-contact gates
must all pass before checkpoint reload/export parity and advancement. A failed
cap records `cap_failed`; errors and sustained harmful memory pressure stop
the experiment.
The legacy evaluator would classify contact/normal timeout as goals, so dynamic
launches must use the new evaluator's explicit Unity terminal metrics.

**New checks.** Unity 6000.6.0f1 compiled the isolated final C# and completed
18,867 curriculum assertions (`fixtures-01.json`/`.log`): deterministic stage
selection, pinned evaluation, 20% rehearsal, earlier-stage coverage, reachable
layouts, one/three-mover counts and repeated arena resets. The 37 existing
controls also passed (`dynamic-regression-01.json`/`.log`); their traffic replay
matches the prior checkpoint. The real communicator contact control, with
stage 6 and the swap guard enabled, replayed seed 2 twice at decision 14 with
ContactRate=1. Its full result equals Checkpoint 4's `agent-replay-02.json`,
including all tensor hashes and terminal reward.

Sixteen buffered Python tests passed in the pinned CPython 3.10.12 environment:
five gate tests, five runner/preflight tests and six existing pilot adapter
tests. They cover threshold boundaries, contact rejection, missing/duplicate/
wrong-seed evidence, invalid metrics, matching model hashes, earlier-stage
retention evaluation, scratch initialization, resumed weights, interrupted
checkpoint recovery, failed-cap stopping, source-change refusal and legacy
dynamic-evaluator refusal. The first adapter invocation lacked PYTHONPATH and
failed import before executing its cases; the corrected command passed.
Seven final Python files parse with 3.8 grammar; `git diff --check` passes.
The final isolated C#/new metadata/warehouse scene match source bytes; deployed
Round 6 hashes and original staged design blobs are unchanged.

**Real trainer/evaluator controls.** `smoke-train-01` started `cp5-smoke-01`
from random weights (`init_path=None`), requested 2,048 steps and saved at
2,112. `smoke-resume-01` explicitly resumed at 2,112 and saved at 4,160 after a
4,096 limit. The overshoot is retained, not rounded down. Both trainer and
Editor exited normally without forced shutdown. `smoke-eval-launch-01` evaluated
the first export on two stage-1 episodes: both waited throughout and timed out
at 300.014 simulation seconds, with zero contact/rejection and no goals. The
evaluator correctly returned `passed=false`; this is not a quality success or
a complete stage gate. Actual action traces, observation hashes and four sample
tensors are retained. `smoke-export-01` reloads the 2,112 checkpoint and verifies
two byte-identical exports matching all four samples (turn tolerance 1e-6 and
exact discrete actions), SHA-256
`f734b1651bb9f19d3a9d8532fd4a2fe650dec2c8a0ca8dac58d68c11ac29bad9`.

The first GPU control sampled 6.99 GiB summed RSS, 182 MiB compute VRAM and zero
task swap. Evaluation sampled 2.72 GiB task swap and 3.91 GiB host swap-out;
host-wide activity is not attributable exclusively to this task. Resume sampled
less than 1 MiB task swap. These short runs do not establish memory stability.
The initial curriculum launcher used a 512 MiB/30 s swap-occupancy stop.
It subsequently triggered during the full run and was replaced by the
pressure guard described above; original attempt records are retained.
Warm training spans were approximately 60–75 agent steps/s; all proposed caps
sum to 13.5 million steps, roughly 50–63 training hours at those rates, excluding
evaluations. Actual later-stage costs and passing step counts are unknown.

**Original experiment at launch.** `ROS1/build/curriculum-results/cp5-20261221-01` started
fresh at 10:51 local time on 2026-12-21 with the recorded defaults. It is separate
from smoke results and has no initialization model. The original runner owned PID 18664 and later stopped. The resumed runner
owns PID 46642; use its recorded process-start identity before signaling. Inspect `state.json`
and the latest trainer/evaluator logs for current progress. No 100-episode stage
pair has passed at this documentation update. All attempted runs are retained
under this root and `ROS1/build/curriculum-check/`.

**Noetic retry and limits.** The initial required Noetic unittest and
`bash ROS1/scripts/run_typecheck.sh` attempts failed before execution because
`newuidmap` could not set capabilities for the configured Distrobox namespace.
After the user started the container, the retry passed 11 buffered tests
(`test_ppo_curriculum`: 5; `test_ppo_pilot_policy`: 6). The wrapper verified
`/usr/bin/python3` with NumPy 1.17.4, and the required typecheck passed with
zero errors and warnings. The environment blocker is resolved. The focused
self-review checked default random-call order, current-only observations,
explicit outcome handling, seed/reset selection, cap/retention gates, resumed
optimizer state, process ownership and final diff. Stage acceptance, long-run
memory stability, learned-policy improvement and warehouse comparison remain
open. No coupled warehouse trial or promotion occurred; the prior native
allocation warning is unchanged.


<a id="cp5-reward-experiment"></a>

### Revised reward experiment preparation — 2026-12-21

Implemented the [planned combined reward comparison](PLAN.md#stage-2-reward-experiment)
with explicit `baseline` and `stage2_reward_v1` schedules. Baseline remains the
default. No observations, actions, waiting costs, safety limits, rehearsal ratio,
stage gates or deployed models changed. Experimental rejection costs simulation
time, not a count of physics ticks; terminal rewards are applied once per reset.

`ROS1/build/reward-experiment-check/unity` is a fresh isolated copy. Unity
6000.6.0f1 compiled it and `DynamicScenarioVerification.Run` passed **63
assertions**, including both reward schedules, one second of blocked movement,
equal Move/Wait elapsed cost, no repeated loop progress, terminal idempotence,
wait-versus-detour ordering and the existing seeded layout/traffic/contact checks.
Evidence: `dynamic-controls.json` and `dynamic-controls-retry.log` under
`ROS1/build/reward-experiment-check/`. No compiler errors; existing obsolete API
warnings in `DynamicForkliftSetup` and `ColliderSurvey` remain.

The real communicator stationary-contact replay also passed with the experimental
schedule (`contact-replay.json`, `contact-replay-launch/run.json` under the same
evidence root). Seed 2 replayed twice with identical observation hashes, contact
at decision 14, ContactRate=1 and terminal reward −3.000400066 (−3 contact plus
elapsed cost). The launcher invoked `check_scenarios.py`, not a trainer; evaluator
and Editor exits were zero, with no forced shutdown. Command:

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py scenario-check --project ROS1/build/reward-experiment-check/unity --output ROS1/build/reward-experiment-check/contact-replay-launch --pilot cnn --shared-grid 48 --arenas 1 --dynamic --reward-schedule stage2_reward_v1 --timeout 600 ROS1/build/reward-experiment-check/contact-replay.json
```

Preparation command (executed; starts no training):

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/run_curriculum.py --project ROS1/build/reward-experiment-check/unity --output ROS1/build/curriculum-results/cp5-reward-v1-20261221-01 --start-from-checkpoint ROS1/build/curriculum-results/cp5-20261221-01/attempt-003-stage-1/checkpoint.pt
```

The new run is `prepared`, Stage 2, step **300,056**, with no pending attempt or
completed chunks. The parent checkpoint hash matched the pause record
`b2b6c6f1c36d40ea0055f452fd58201eee6665ccee6519fe4bb3f8beac26e55a`.
Strict loading checked policy, critic, Adam moments/settings and global step
without an optimizer update. Both saved Stage 1 fixture sets passed: **400
samples**, turns within 1e-6, exact branches, byte-identical repeated exports
matching the accepted ONNX hash. Import/parity evidence is in the new run's
`parent/`; `manifest.json` records parent/evidence hashes, sources, config,
rewards, seeds 21/22 and targets 400,056/500,056.

Seventeen buffered runner/preflight tests and five existing curriculum gate tests
passed in the pinned Python environment. Controls cover rejected parent/output,
prepare-only import, export failure, fixed seeds/targets, both-stage evaluation,
interrupted evaluation recovery before further training, candidate integrity,
failed gates, log preservation and the review stop even after an early pass.
Five changed Python files parsed; required `bash ROS1/scripts/run_typecheck.sh`
passed with **0 errors and 0 warnings**. The focused self-review checked the
changed reward flow, full checkpoint import, interruption paths, fixed experiment
boundaries and final diff. Initial sandbox launches could not reach local Unity
licensing or the container runtime; permitted retries succeeded. One preparation
invocation aborted during Torch import with a non-monotonic-clock assertion,
before creating a run; the retry and both import parity checks succeeded.

The original paused state and every checkpoint/export/deployed-model checksum
in the pause snapshot were rechecked unchanged. Training has not started, the
independent i9 benchmark was untouched, and no coupled ROS/Unity warehouse trial
or policy-quality evaluation was run. Checkpoint 5 acceptance remains open.


**Authorized experiment launch — 2026-12-21 20:03 +07.** The user subsequently
authorized the prepared two-chunk run. The runner started with its exact saved
sources and imported checkpoint, using the isolated project above. Identity,
process-start timestamp and command are in
`cp5-reward-v1-20261221-01/authorized-resume-001.json`; the first attempt is
`attempt-000-stage-2`, training seed 21, target 400,056. Unity connected and the
trainer logged `Resuming training from step 300056` without module-loading
failures, then reached its first summary at step 305,000 (108.851 s after launch).
The owned trainer used the GPU; selected seed/reward settings and process
identities are recorded in `startup-processes.json`. Startup warned that the new run has no ML-Agents training-status file;
that file tracks lesson/checkpoint/self-play metadata, while policy/optimizer
and global step come from the imported checkpoint. This config uses the external
stage controller and no built-in lessons or self-play. No old-run status file
was copied, preserving separate run history.

<a id="cp5-reward-results"></a>

### Revised reward experiment results — 2026-12-22

The 28-value `stage2_reward_v1` run retained −0.01 per elapsed second and
used +0.05 per metre of new best route progress, −0.05 per rejected second,
+2 for arrival, −2 for timeout and −3 for contact. Training used seeds 21
and 22. Each cell below gives goals out of 100 deterministic episodes.

| Saved step | Stage 1 / 101 | Stage 1 / 102 | Stage 2 / 101 | Stage 2 / 102 |
| --- | ---: | ---: | ---: | ---: |
| 400,082 | 100 | 100 | 85 | 84 |
| 500,067 | 100 | 100 | 95 | 89 |

All failures were timeouts. Neither checkpoint met the Stage 2 gate of
95/100 on **each** seed. The runner stopped at `review_required` before
Stage 3. Under `ROS1/build/curriculum-results/cp5-reward-v1-20261221-01/`
use the paths in `state.json` → `completed_chunks`. Both final Stage 2
sets used `-retry-1` after interruptions. Exclude the 75- and 94-episode
partials. Final `attempt-001-stage-2/export-check/result.json` records
optimizer restoration, 200 matching actions and byte-identical exports.

The [loop investigation](DEBUG.md) reproduced all 87,750 decisions in 82
blocked episodes and compared nine diagnostic interventions. It used Unity
Edit mode and frozen ONNX inference. These controls do not establish warehouse
performance. The separate 32-value model has no training results yet.

<a id="cp5-recovery-preflight"></a>

## Checkpoint 5 recovery preflight — 2026-12-22

Implemented `shared_move_wait_v2` (32 floats + unchanged 5×48×48 grid),
`loop_recovery_v2` and the separate prepare-only fresh-run profile. Existing
v1 observations/rewards and Round 6 defaults remain available. No learning,
stage approval, old-run resume or model deployment ran. The only new network
is an untrained step-zero test fixture; it is separate from experiment weights.

Evidence: `ROS1/build/cp5-preflight-20261222/`. The fresh isolated project is
its `unity/` subdirectory. `RecoveryVerification.Run` compiled and passed
**905 assertions**, including zero initialization, duplicate timestamps,
mirrored tight loops, a single bend/reversal, straight/narrow travel,
stationary turning and translation-only charging. Wait, transition, rejected
motion and qualifying progress controls had no extra loop cost.
`DynamicScenarioVerification` passed **76 assertions** across all three
schedules, seeded traffic, contact, terminal accounting and wait/detour ordering.

Regenerated all 82 final blocked Stage 2 layouts from saved actions: 16 timeouts
and 66 goals. Every outcome and rejection count matched. Exact replay required
the measured float tick `0.0199999921`, used directly rather than round-tripped
through Unity's time-setting property, and the runtime's turn multiplication
order. Earlier divergent attempts remain logged; their results are not acceptance
evidence. `recovery-final.json` is the final fixture. Python comparisons passed
for every decision and both mirrored controls: maximum feature error
**0.000004963**, with identical loop-window eligibility. This is recorded-action
reconstruction, not a new policy or coupled warehouse trial.

The proposed numerical defaults were retained. `analysis/result.json` and
`episodes.csv` report:

| Control group | Episodes with actual loop cost | Episodes |
| --- | ---: | ---: |
| Prior timeouts | 16 | 16 |
| Prior blocked goals | 21 | 66 |

There were 38,794 qualifying decision windows and 2,838.846 eligible translation
seconds after route-progress, Wait/transition and blocked-tick exclusions.
Seed 102 episode 62 incurred 1.006414 in loop cost (50.321 eligible seconds),
including detection of its tight late circling. Episode 50 triggered only 56
decision windows and cost 0.0796: ongoing route progress suppresses most charges.
The 21 charged successes cost 0.0044–1.937491. All seven above 0.3 accumulated
13–34 net rotations. Their success does not make every such window a false
positive; these controls cannot show whether a faster productive detour existed.
All 66 complete successful trajectories still scored above the stationary-timeout
return of −5 (minimum −3.535615). The schedule discourages sustained loops while
retaining those recorded success preferences. It does not prove future learning
will improve or that useful detours can never be charged.

The real 32-input communicator replayed the overtaking stationary-contact
control twice with identical tensor hashes and terminal rewards. Both processes
exited 0 without forced shutdown. A separate inference-only probe captured
12 real tensor/action fixtures. CPU ONNX and Unity Inference Engine CPU both matched all 12 actions
(`cpu.json`, `unity-parity.log`). Seeded curriculum controls passed 18,873
assertions, including 32-input arena wiring and earlier-stage rehearsal. Strict policy/critic/optimizer/global-step restoration
at **step 0**, recorded action equality and byte-identical repeated exports
passed on all 12 fixtures; there was no optimizer update. Post-learning Adam
moments for the new network remain untested until authorized learning occurs.

**Python checks:** 28 buffered runner tests passed in the pinned Python 3.10.12
environment. They cover preparation without children, blocked readiness,
fixed retry seeds/targets, exact-restore-before-retry, reuse of completed seeds,
partial-set retries, integrity failures, Stage 1 early-pass/cap stops and Stage 2
pass/failure stops. No normal resume crosses review; explicit Stage 1 approval
selects a passing frozen checkpoint and prepares Stage 2 without training.
Host Python with read-only Noetic import sources passed 13 Move/Wait tests,
7 pilot-adapter tests, 4 recovery tests, 5 curriculum gates and 5 worker tests.
This fallback does not verify ROS system Python/NumPy. Supplemental Pyright
using the same rules plus explicit installed Noetic package paths passed with
0 errors/warnings. All 19 changed Python files parsed, and `git diff --check` passed.

**Readiness verified after container startup:** the initial Distrobox launch
failed with `newuidmap: Could not set caps`. Once the user started `ros-noetic`,
`bash ROS1/scripts/run_typecheck.sh` passed with **0 errors and 0 warnings**.
Noetic's `/usr/bin/python3` imported NumPy **1.17.4**. All **34 affected tests**
passed there: 13 Move/Wait, 7 pilot adapter, 4 recovery, 5 curriculum gate and
5 planning-worker tests. An initial malformed unittest command collected no
suite; the corrected explicit suite command ran all 34 successfully.
`noetic-verification.json` records these results. Earlier Unity, runner and
export results were reused after verifying their evidence hashes were unchanged.

The original `cp5-loop-v2-20261222-01` remains sealed as `preflight_blocked`.
The fresh `ROS1/build/curriculum-results/cp5-loop-v2-20261222-02` is **prepared
at step 0**, using `readiness-noetic.json`, with frozen source/manifest hashes
and no experiment weights. Its prepare-only command launched no learner.
Training requires separate authorization. Neither existing trained experiment
nor deployed Round 6 was modified. Checkpoint 5 remains open pending training.

**Authorized launch — 2026-12-22 21:47 +07.** The user authorized starting
training. Frozen sources, readiness evidence, empty fresh results, available RAM,
ML-Agents port and process/project ownership were checked before launch. The
runner started Stage 1 seed 18 with target 100,000 and no imported checkpoint.
Process identity and command are recorded in the run's `authorized-resume-001.json`.
No learning result or gate pass is claimed at launch. The first passing Stage 1
checkpoint or 300k cap requires review before Stage 2.

**Recovery — 2026-12-22 22:29 +07.** After laptop closure/reboot, the first
chunk's frozen and working checkpoint/model hashes matched at 100,032 steps.
The incomplete seed-101 set contained 66 goals and 17 timeouts, zero contacts,
in 83 episodes. No seed gate is claimed from that partial set. No owned
processes remained; the isolated Unity lock predated reboot and was removed.
Source/manifest integrity and available RAM checks passed. User-authorized
resume starts with pending evaluation, preserving partial files under their
original paths and using a retry directory. `authorized-resume-002.json`
records process identity, stale-lock evidence and the resume step. Stage 1
review before Stage 2 remains mandatory.

**Stage 1 result and Stage 2 authorization.** At 100,032 steps, complete
seed-101/102 results were 79/100 and 90/100 goals. At 200,019 steps both
scored 100/100, with no contacts, timeouts, full waits, rejected ticks or
≥720-degree net turns across all 200 episodes. Median elapsed was 36.351 s,
maximum 148.815 s; median waiting was the 0.08 s startup transition.
Strict restoration/export parity passed on 200 recorded samples at 200,019.
The runner stopped for review with no pending evaluation.

The user authorized Stage 2. Approval rechecked the selected frozen candidate
and repeated exact restoration/action/export checks successfully, recording
`stage-1-review.json`. Stage 2 launched at 2026-12-23 08:41 +07 from 200,019,
using seeds 21/22 and targets 300,019/400,019. Both stages are evaluated after
each chunk; the runner stops before Stage 3 regardless of outcome. Launch
identity and decision hash are in `authorized-stage2-001.json`. These are
launch checks, not Stage 2 acceptance evidence.

**Completed v2 Stage 2 review stop — 2026-12-23.** State is `review_required`,
step 400,069, no pending operation. At 300,053, Stage 1 goals were 100/100 on
both seeds; Stage 2 scored 94/100 and 92/100. At 400,069, Stage 1 again scored
100/100 on both; Stage 2 scored **95/100 and 93/100**. All failures were
timeouts and no contact was recorded. Stage 2 failed the ≥95 per-seed gate.
Final restoration passed at step 400,069 on 200 recorded samples with identical
actions and byte-identical exports (model SHA-256
`63e790f3c0a104e1d3b68512b73079eb7aff6ff552879badddb72e5f3bb07e22`).

Final Stage 2 had no full waits, 72 episodes accumulating ≥720° net turning,
156,661 rejected ticks and 80 arrivals among 92 blocked episodes. Both turning
and rejection counts triggered the plan's investigation thresholds. Final
Stage 1 had no full waits, two-rotation flags or rejections. No Stage 3 started.

The [paired review](DEBUG.md#matched-stage-2-results) matched all 200 starts
on shared inputs. On the 177 common goals, median time fell from 28.94 to
26.08 s while mean time rose from 37.81 to 43.95 s. The
[closed-loop study](DEBUG.md#closed-loop-follow-up) reproduced all 101,159
decisions, outcomes and rejection counts on 92 blocked episodes before
testing interventions. Both isolated Unity Editor sessions exited successfully.
The 652 records are in `ROS1/build/cp5-v2-diagnosis-400069/closed-loop.csv`.
These runs test the frozen policy in static training layouts. They establish
neither the cause of learning nor physical warehouse performance.

The minimal i9 CPU one/two-arena helper was published with v2 dependencies as
`db91583` on `feat/milestone2`. Four benchmark controls and Python parsing passed;
the user subsequently reported 67.17 versus 103.12 total learner steps/s
(53.5% improvement) with no sampled memory pressure. One arena was selected
for the diagnostic comparison. The benchmark-specific Noetic typecheck retry was
blocked by a stopped container; the earlier successful v2 Noetic checks remain
recorded above. No ROS production code changed for the helper.

<a id="i9-control-results"></a>

## One-arena i9 recovery control results — 2026-12-23

Experiment 0 completed at **400,030** and stopped at `review_required`.
The unchanged traced CPU control started from the verified 200,019 parent,
using one arena, sampling/layout seeds 21/22 and targets 300,019/400,019.
The initial CUDA-storage import failure is preserved; a process-local CPU
mapping fixed checkpoint loading without changing installed ML-Agents.
See [published summary and original JSON records](../artifacts/ppo/i9-control-0-20261223/README.md).

| Saved step | Stage 1 goals, seeds 101 / 102 | Stage 2 goals, seeds 101 / 102 | Training steps/s | Training wall seconds |
| --- | --- | --- | ---: | ---: |
| 300,034 | 100 / 100 | 90 / 88 | 97.72 | 1,080.88 |
| 400,030 | 100 / 100 | 95 / 93 | 99.21 | 1,030.61 |

All eight sets contain 100 unique completed episodes; all non-goals were
timeouts and contacts were zero. Stage 2 failed because seed 102 remained
below 95/100. Final aggregate counts match the original v2 reference's 95/93,
but paired trajectory/causal equivalence is not established by those counts.

All ten trainer/evaluator and Editor pairs exited 0 without forced shutdown.
Both checkpoint/model hashes and all recorded evaluation evidence hashes
matched. Both strict restorations matched optimizer/global step and 200 actions,
with byte-identical repeated exports. Normal training trace completion markers
recorded 100,015 / 99,996 rows and 4,521 / 4,533 minibatch updates. Publication
validation joined all eight evaluation CSVs with the saved physical/reward
reports: 454,004 scored decisions; shutdown tails remain unscored and preserved.

The 13 affected diagnostic tests passed after the CPU-loader repair; 28 staged
runner tests were reused with unchanged runner bytes. Fresh Unity warmup passed
76 controls and parent inference matched 2,238 historical scored decisions.
Both original 200-sample parent fixture sets passed restoration/parity. First
live update checks matched starting weights/optimizer, Unity rows/rewards,
critic bootstrap, GAE/targets, normalization and actual loss inputs, and recorded
real before/after probability changes. The control retained the original
old-value/target key alias. No critic treatment or holdout outcome was evaluated.

Training peak summed RSS was 10.75 / 5.52 GiB (shared pages may be counted
more than once). Throughput excludes startup using summary timestamps; wall
times include startup/shutdown. The ledger charged 5,270.01 seconds, including
the failed attempt and preparation; external interactive preflight time is
separate and must be counted at campaign review. Unity/import/allocation-eviction,
licensing/prewarm/debugger and PyTorch load warnings remain in local logs.
Normal exits do not establish long-run allocation stability. No ROS production
source changed; the prior configured Noetic attempt was blocked before execution.
No Stage 3, deployment or additional treatment was started.

<a id="i9-control-preflight"></a>

## One-arena i9 recovery control preparation

The user selected one arena for a fresh traced Stage 2 control and matched
experiments. New tools live only in `Training/ppo_avoidance/diagnostics/` and
staged copies; no frozen top-level training or Unity runtime sources were edited.
The installed trainer remains unchanged. The preparation below was completed
on the original laptop without new learning; the subsequent i9 run is recorded above.

**Critic check.** The actual pinned `trust_region_value_loss` was evaluated
with unequal old predictions and targets, without optimizer steps. With target
2, old value 0 and current prediction 1.5, the aliased path gave loss 0.25 and
gradient −1, while the distinct-key path gave loss 3.24 and gradient 0. Inside
the clipping interval both paths matched. Identical-weight rollout fixtures
confirmed unchanged GAE values, bootstrap, targets, normalized advantages and
actor probabilities. The process-local corrected-key variant leaves the old
prediction distinct in value-loss inputs and restores the original key helper
afterward. This supports a separate critic treatment; it does not establish
that the defect caused navigation failures or that correcting it improves them.

**Checks run.** Twelve diagnostic tests passed without learning. They cover
numeric loss/gradient differences, old-key restoration, terminal/nonterminal
segments, row identities through shuffling, no-extra-Torch-RNG behavior, missing
CSV rows, separate layout/sampling seed wiring, one-arena/CPU selection,
prepare-only import, tamper/output reuse rejection, transfer integrity and
shared/per-run budget limits. The staged runner's 28 existing tests passed,
including pending-evaluation recovery and mandatory review stops. Parsing and
final diff checks accompany publication. Required Noetic typecheck was attempted
but Distrobox failed before execution with `newuidmap: Could not set caps`;
no ROS production module was changed in this preparation.

**Real parent import.** Prepare-only restoration of the transferred 200,019
Stage 1 parent passed on both recorded seed fixtures: 200 samples each, exact
policy/critic/Adam/global-step restoration, deterministic action equality and
byte-identical exports. Outputs: `ROS1/build/i9-control-prepare-check/` and final
`ROS1/build/i9-control-clean-prepare-check/`.
This is test preparation only, never a curriculum continuation.

**Unity evaluation logging.** Initial staged controls compiled and two seeded
Stage 1 episodes reproduced all 2,238 action/observation decision digests from
the historical parent, with exact episode decisions/outcomes/rejected counts
and reward component sums. Both processes exited 0. The 62 next-episode rows
written before shutdown are retained, outside scored episodes. Evidence:
`ROS1/build/i9-control-eval*/`, `i9-control-eval-proof.json`.
The final metadata extension adds start/goal/speed and compiles; the final
project passed 76 existing reward/scenario assertions in
`i9-control-release-warmup-03.json`. Initial final-logger communicator attempts using a copied Library cache
timed out or were deliberately interrupted for startup diagnosis; their logs
remain preserved. The loaded scene had TrainingManager/OverviewCamera/Sun roots
but zero training-manager components. Force reimport and the Editor reload
setting did not restore that reference. These attempts are not passing evidence.
The canonical staging path copies only Assets/Packages/ProjectSettings and now
checks the manager component before Play, failing immediately on a missing
reference rather than silently constructing a substitute.
The clean cache-free staged project subsequently passed all 76 controls and
completed both inference-only parent episodes. The final check matched all
2,238 historical decisions and validated start/goal/speed, displacement, rewards
and row identities; 41 unscored next-episode rows were retained. Both evaluator
and Editor exited 0, no forced shutdown. `check_evaluation.py` passed;
see `ROS1/build/i9-control-clean-eval*/` and `i9-control-clean-warmup.json`.
This resolves the startup reproduction without changing the original scene
or policy mechanics; copied-cache attempts remain historical failed evidence.

**Portable evidence.** `ROS1/build/i9-recovery-transfer-20261223.tar.gz` is
about 101 MiB, with SHA-256
`46945a8754ff1cc800141f9f9b03e983ac5739e740d54ac351b36c55050b5d8e`.
The sidecar `.sha256` and per-member `transfer.json` verify the archive/evidence.
It contains the closed original run, pinned parent, baseline models, optimizer
states, reports/actions/fixtures, source snapshots and completed diagnosis.
It does not contain the new source implementation; pull that through Git.
No historical manifest or checkpoint was modified. The identical archive is
now tracked through Git LFS at `artifacts/ppo/i9-recovery-transfer-20261223.tar.gz`,
with its checksum as text. The subsequent i9 download/extraction and full
control passed verification as recorded in the results above.

Static holdout 6101/6102 and final holdout 7101/7102 are reserved without
outcome exposure. The recipe-space check covers previous evaluation reports
and historical seeds 17–22, arenas 0/1, first one million episodes each. This
bounded audit is recorded in `i9-control-holdout-audit.json`.

**Launch boundary.** Follow [the i9 guide](i9-recovery-control.md), rerun its
machine preflight and create a new readiness record. CPU migration and one
arena are recorded in a new manifest, not edited into the old experiment.
The control uses the 200,019 parent and targets 300,019/400,019, sampling and
layout seeds 21/22, 20% rehearsal and v2 reward/observation settings. Inspect
its first actual rollout/update and 5k bytes/step/resources. Live trace cost
was subsequently measured in the i9 results; long-run stability remains
unverified. An initial 3-hour
control cap and shared 24-hour campaign ledger include child phases and
retries; interrupted active time is charged conservatively. Stop before Stage 3.

## PPO dynamic Move/Wait Checkpoint 4

2026-12-21 · Checkpoint 4 is committed as `fb0495f` on `feat/milestone2`,
based on `f20c013`. Round 6 remains deployed and
both model copies retain SHA-256
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.
Scene/prefab assets, package mechanics, safety budgets and movement authority are
unchanged. The explicit `shared_move_wait_v1` candidate adds 48-cell hybrid
inference under the existing worker and controller. See
[contract](data-contracts.md#planning-and-movement) and
[commands](operations.md#dynamic-training-and-live-movewait).

**Seeded training controls.** `DynamicScenarioVerification.Run` compiled in Unity
6000.6.0f1 and passed 37 assertions (`fixtures-02.json`/`.log`). It replayed 300
physics steps for each of seeds 12–17: crossing, head-on, overtaking, temporary
blockage, waypoint turn and mixed traffic. Each replay matched sizes, speeds,
pauses, paths and every sampled position. Six static layout seeds 101–106 also
replayed start/goal, obstacle geometry and traffic after reset; each start had a
finite static route. Controls cover swept contact during movement and waiting
between decisions, pause/turn/reset velocity, 80 ms transition timing, repeated
actions, long waiting, rejection counts and the 300-second timeout.
Fixture attempt 01 failed because `100 × 0.08f` stopped fractionally short of an
8 m waypoint; the arrival control now advances 0.081 s. No production velocity
semantics were weakened. Its failed log is preserved.

**Reward controls.** At identical 20 m new-best progress and a safe goal outcome,
a 25 s wait route scored 1.15 versus 1.00 for a 40 s detour; a 20 s detour scored
1.20 versus 1.10 for a 30 s wait route. Moving and waiting pay the same elapsed
simulation-time cost, including terminal steps. A first 20→15→20 m loop scored
0.08; repeating it reduced the cumulative score to 0.06. These are deterministic
reward-accounting controls, not learned trajectories. Contact and timeout carry
negative terminal rewards; rejected motion is penalized separately. Static
route guidance is built before adding traffic and never enters live sensing.

**Real agent.** The pinned Checkpoint 2 environment ran `scenario-check` with one
CNN/shared-48/dynamic arena. Both `agent-check-01` and `agent-check-02` exited
trainer/client and Editor normally. In each attempt, eval seed 2 produced a
stationary agent hit by an overtaking proxy at decision 14. Reset replay matched
every navigation/grid tensor hash, terminal decision and reward (−1.0004).
The second attempt consumes the stats side channel and directly asserts
ContactRate=1 in both episodes; the first retained harmless unconsumed-stats
warnings. Reports, logs, manifests/source hashes and sampled resources are
retained. No weights were trained and no GPU-quality claim is made.

**Coupled warehouse.** `run_move_wait_trial.py` used real loaded occupancy,
feedback, approvals, execution, attachment/contact observations and the physical
recorder; only policy actions were scripted. The target was nearby ROS
`(34,53,2.8)` at 0.6 m/s, with Move → 35 s Wait → Move → 2 s Wait → Move.
`live-01` physically passed with waits 35.04/1.98 s and zero executor failures.
However, its planning logs exposed state loss: the cached-Wait shortcut canceled
an unconsumed asynchronous completion, retaining at most 27 decisions despite
384 policy calls. Its initial summary predates the retained-state check;
`summary-reviewed.json` now rejects it. This is preserved as failed behavioral
acceptance. The controller now consumes pending completions before using cached
Wait. A deferred-worker regression checks state and generation continuity.
External safety holds also preserve the turn cadence instead of granting an
extra 100 ms turn budget between decisions.

Corrected final-source `live-02` passed: 383 decisions were retained, waits were
34.919/1.948 s, all four restarts (including initial and altitude handshakes)
matched stopped feedback poses, and every stopped-wait sample had an empty queue
and unchanged position. The actual package remained attached after fixture
attachment. No contact, starvation or unexpected stop/rejection was observed.
The final position was `(34,53,2.79999995)`, stopped with an empty queue after the
recorder's two-second final dwell. Physical, command/feedback and controller
traces, planning logs, source hashes and both summaries are under
`ROS1/build/dynamic-navigation-check/`.

**ROS checks.** 192 buffered tests passed in sourced Noetic `/usr/bin/python3`
with explicitly verified NumPy 1.17.4: `test_ppo_move_wait`, `test_ppo_planner`,
`test_planning_worker`, `test_occupancy_controller`, `test_trajectory_execution`
and `test_approved_trajectory`. The eleven candidate tests cover >30 s waits,
active movement stall, signed navigation/velocity encoding, final-approach Wait
and blocked connectors, fixed timing/encoder/speed contracts, stale inputs,
contact/mission timeout, cancellation/late completion, STOP/restart anchors and
the asynchronous Wait regression. Required Pyright reported zero errors and
warnings. All eight changed Python files parsed with Python 3.8 grammar;
`warehouse.launch` parsed as XML. Unity compiled all affected C# and ran both
fixture and coupled entry points. The focused self-review checked the shared
sensor/action frames, worker cancellation, STOP ownership, serialized references
and final diff.

Reproduction (fresh paths, closed isolated Unity project):

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py scenario-check --project ISOLATED_PROJECT --output NEW_CHECK_OUTPUT --pilot cnn --shared-grid 48 --arenas 1 --dynamic NEW_REPLAY_REPORT.json
python3 ROS1/tools/run_move_wait_trial.py NEW_TRIAL_OUTPUT --project ISOLATED_PROJECT
distrobox enter --name ros-noetic -- bash ROS1/build/ppo-refactor-check/noetic_python.sh -m unittest -b test_ppo_move_wait test_ppo_planner test_planning_worker test_occupancy_controller test_trajectory_execution test_approved_trajectory
bash ROS1/scripts/run_typecheck.sh
```

The Noetic test wrapper is retained from Checkpoint 1 and sources the documented
workspace/package paths. Unity fixture flags and environment are in the
[operations section](operations.md#dynamic-training-and-live-movewait).

**Limits.** The 80 ms training transition is a representative stationary delay,
not a transport model or worst-case guarantee. Training models a loaded box;
only the coupled warehouse run uses the actual package. Training success uses
a 1 m radius; live success finishes the exact connector. Scripted acceptance on
a short static segment is not a full warehouse traffic trial or a learned-policy
comparison. No curriculum training, policy-quality claim, model promotion,
predictive safety or emergency evasion occurred. The earlier persistent native
allocation in Unity CPU inference remains unresolved and was not exercised by
this checkpoint's training agent and scripted ROS adapter.

## PPO shared sensing Checkpoint 3

2026-12-20 · Implementation on `feat/milestone2`, based on `947a69a`.
Checkpoint 3 is committed as `fae4a0c`; **12 m is selected**. Round 6 model copies retain SHA-256
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.
No planner policy, package workflow, command authority or safety budget changed.
The user clarified that the teammate builds scene content; movement/sensing code
belongs here. Scene/prefab assets were not edited.

**Shared contract.** Version 2 transports full 3D occupancy plus little-endian
uint16 references into a validated instantaneous ROS world velocity table.
Static/free entry 0 is valid zero; entry 1 is unknown zero. Saturation stays
occupied with unknown velocity. Scripted translation reports exact current
velocity at turns and pauses; Rigidbody fallback reads collider-centre point
velocity. Overlaps select greatest 3D speed with a stable entity-ID tie break.
The five unscaled CHW channels use spatial ROS Y/X: raw occupancy, loaded
restriction, signed ROS X/Y m/s and validity. Footprint edges are conservative;
current immutable evidence is shared across all modes. Velocity is never retained
in search memory. See [contract](data-contracts.md#occupancy-transport) and
[scene setup/commands](operations.md#shared-sensing-and-scene-movers).

**Equivalence and CPU.** Unity `SharedSensingVerification.Run` passed 36 fixtures
at 64/48/32 cells: moving, arrival, pause, turn, disabled, unequal and equal-speed
overlaps, tiny nonzero velocity, query saturation, thin grid boundary and three
fixed warehouse positions. Every optimized voxel state and selected velocity
matched the reference per-voxel capture. ROS decoded the same snapshots and
matched every five-channel float32 value exactly. The Noetic hybrid CPU adapter
also ran the real-grid pilot export on the 64-cell fixtures after 20 warmups and
200 calls per fixture; its timing excludes sensing and planning. Full data is in
`fixtures-08.json`, `fixtures-08.log` and `parity-08.json` under
`ROS1/build/shared-sensing-check/`.

**Capture repair and failed attempt.** Before culling, D* Lite and A* passed
loaded trials, but `heuristic64-01` failed speed acceptance with one starvation
at sequence 4394 near ROS `(33.96,118.80,2.8)`. Physical arrival, attachment,
contact and dwell checks passed. Captures around the event took 61–64 ms;
feedback gaps reached 77 ms and refill sequences 4395/4396 were issued only
~8 ms before the queue drained. This predates the subsequent default-setting
source copy by ~9.6 s; no Play-mode script reload was logged. The traces show
late refill relative to remaining motion, not each scheduler/transport delay.

A clear 1 m chunk now certifies its contained voxels free. Any overlap or
saturation retains the original per-voxel queries, preserving nonconvex mesh
surface behavior and all collision geometry. Fixed warehouse 64-cell captures
took 5.1/11.5/15.2 ms versus 30.4/29.7/60.7 ms for reference queries in the
same Editor. These are individual fixed-scene samples, not live percentiles.
`heuristic64-02` passed with zero starvation: capture p99 fell from 62.2 to
20.7 ms, acquisition-to-observer p99 from 66.0 to 26.0 ms, and maximum source
feedback gap from 77 to 41 ms. However, optimized `ppo64-01` arrived physically but
failed with one starvation
at sequence 1638 near ROS `(39.10,81.97,2.8)`. A 13.4 ms worker call coincided
with ~34 ms capture and refill issued ~5 ms before queue exhaustion. Neither
trace isolates every scheduling/transport delay. Thus 16 m is rejected rather
than selecting only passing attempts. The planned 12 m fallback was verified. All four final-source 12 m trials passed; their runtime source/model/scene hash
dictionaries match exactly.
No queue, lifetime, reserve, lead, speed or STOP changes were used.

**Selected 12 m coupled results.** Each ran at 0.6 m/s with diagnostics. All
four passed physical and speed acceptance, with continuous attachment, no
observed contact, zero starvation/rejections, stopped dwell and an empty queue.
Observer issue lists were empty.

| Mode | Duration, s | Capture p99, ms | Acquisition age p99, ms | Max source feedback gap, ms | Worker p99, ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| A* | 141.84 | 12.61 | 16.10 | 32 | 31.04 |
| D* Lite | 141.79 | 11.08 | 14.58 | 31 | 37.14 |
| Heuristic | 172.90 | 13.09 | 16.35 | 26 | 2.21 |
| Round 6 PPO | 159.76 | 11.39 | 14.83 | 31 | 3.48 |

Payloads were at most 224,496 JSON bytes. The PPO worker p99 (3.48 ms) uses the
deployed Round 6 planner; candidate shared-encoder live planning remains
Checkpoint 4. The 48-cell hybrid CPU inference p99 stayed below 0.17 ms, below
the provisional 5 ms target. The selected range freezes 5×48×48 unscaled float32
spatial input, 0.25 m cells and the existing turn/Move/Wait meanings. Four short
static trials do not establish reliability under arbitrary delays or traffic.
Nine coupled attempts were preserved: seven passed, and the two 16 m starvation
failures failed acceptance despite physical arrival. This is not a paired policy
comparison or an improvement claim. Raw and aggregate timing reductions live in
`*/sensing-summary.json` and `shared-sensing-check/sensing-summary.json`.

**Real-grid GPU costs.** All four attempts saved/exported checkpoints and both
owned processes exited 0. The first unculled two-arena pilot used minibatch 128 /
buffer 1024, measured 26.4 agent steps/s and 6.91 GiB summed RSS, and recorded
548.4 MiB host swap-out (global counters cannot attribute this to the task).
The second used one arena, minibatch 64 / buffer 512: 24.9 steps/s, 6.93 GiB
RSS, peak 44.2 MiB task swap and 47.8 MiB host swap-out. Its task paging was a
brief first-update burst, then flat. These findings prompted resource sampling
and the reduced configuration before considering a smaller range.

The optimized one-arena run `train64-03` saved at step 4,148 with 54.9 agent
steps/s, 6.89 GiB peak summed RSS, zero sampled task swap and zero host swap-out;
host swap-in was 2.19 MiB. Summed RSS can double-count shared pages. Keep
`run.json`, `resources.jsonl`, config, logs and `ROS1/build/shared-sensing-results/`.
The 48-cell, one-arena run `train48-01` also saved at step 4,148 with normal
exits: 79.3 steps/s, 6.89 GiB peak RSS, 182 MiB sampled GPU memory, zero task swap
and zero host swap-out (0.36 MiB host swap-in). The fallback export passed the
same ROS CPU checks, with p99 below 0.17 ms across matching fixtures. Unity CPU
matched all 12 48-cell action fixtures, including signed actual collider grids
and synthetic navigation vectors; it still reported one persistent allocation.

The sampled short runs establish systems feasibility, not long-run memory
stability or policy quality. Earlier pilots and their failures remain preserved.

**Checks and limits.** The 134 occupancy/controller tests and 113 affected
planner/worker/trajectory tests passed in sourced Noetic with NumPy 1.17.4.
The five shared projection/validation tests were rerun after strengthening
malformed-payload and asymmetric axis-order fixtures. The six CPU-adapter tests also passed, for 253 affected
Noetic tests in total.
Required Pyright reported 0 errors/warnings after the adapter extension; all ten
changed Python files parsed with Python 3.8 grammar. The tracked shared-sensing
YAML parses to exactly the measured trainer settings. Unity compiled and
executed the fixture controls. Failed
fixture attempts 01–04 (sandbox licensing, project lock and compilation) are
retained; 05–08 passed progressively broader controls. Existing Unity API/service
warnings and the prior inference-allocation uncertainty are not claimed fixed.
Traffic motion is validated in controlled fixtures; no moving warehouse course,
predictive safety, live Move/Wait or policy improvement is claimed here.

Reproduction uses a closed isolated project, the pinned Checkpoint 2 environment,
and fresh output paths (the 48-cell fallback uses a new run ID, not a resumed
64-cell CNN checkpoint):

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py train --project ROS1/build/shared-sensing-check/unity --output NEW_TRAIN_OUTPUT --pilot cnn --shared-grid 48 --arenas 1 --config Training/ppo_avoidance/ppo_shared_sensing.yaml --run-id NEW_RUN_ID --results-dir ROS1/build/shared-sensing-results
/usr/bin/python3 Training/ppo_avoidance/verify_shared_sensing.py ROS1/build/shared-sensing-check/fixtures-08.json NEW_PARITY_REPORT --model ROS1/build/shared-sensing-results/shared-grid-48-01/DronePolicyPilot.onnx --actions-output NEW_ACTION_FIXTURES
python3 ROS1/tools/analyze_sensing_trial.py CLOSED_TRIAL_FOLDER
```

The parity command runs in sourced Noetic. Unity batch fixtures use
`-batchmode -nographics -quit -executeMethod SharedSensingVerification.Run` with
absolute `SHARED_SENSING_OUTPUT`, project and log paths. Trial commands use
`run_speed_trial.py MODE NEW_OUTPUT --speed 0.6 --project ISOLATED_PROJECT --diagnostics`.
Observer timing is receipt at the independent observer, not controller receipt;
worker compute time excludes request queue delay. Acquisition age includes
capture, serialization and transport. Per-attempt manifests/source hashes,
physical traces, observer gaps and failed attempts are retained.

## PPO pilot Checkpoint 2

2026-12-20 · `feat/milestone2`, based on `2274a2d`. Round 6 remains deployed;
both model copies retain SHA-256
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.
The pilot is opt-in and has no ROS movement authority. See the
[commands and provisional contract](operations.md#experimental-ppo-training-pilot).
Implementation is committed as `1dc6547`, with tracker/handoff update
`cd7ae3b`. The subsequent chat-switch documentation update changes no runtime
source, model or environment configuration. Results below are the completed
Checkpoint 2 runs, reused without rerunning tests, training or inference.

**Environment.** A separate ignored `ROS1/build/ppo-pilot-venv` uses CPython
**3.10.12**, ML-Agents/ML-Agents Envs **1.2.0.dev0** from official source
revision `a2777719560e4676be99e2ea128c5eb1fbeb3dbb` (`release_23_tag`),
PyTorch **2.5.1+cu124**, CUDA runtime **12.4**, NumPy **1.23.5**, ONNX **1.15.0**,
ONNX Runtime **1.19.2**, setuptools **75.8.0** and psutil **7.2.2**.
Unity **6000.6.0f1** connects with ML-Agents **4.1.0**, communicator **1.5.0**.
The RTX 3060 Laptop GPU has 6,144 MiB; NVIDIA driver **620.85.02** reports
CUDA compatibility **13.5**. CUDA allocation/device access was verified outside
the filesystem sandbox. The older Python 3.11 environment was preserved.
`uv pip check` passed for all 62 installed packages. The source pin matters:
its channel-first tensor path matches Unity 4.x; the PyPI 1.1.0 build predates it.

**Implementation.** `headless.py` owns a Linux trainer/Editor pair, validates
project locks and run IDs, records source hashes/configuration/resources, and
requests normal Editor shutdown. The existing Windows helper remains unchanged.
`DronePolicyPilotAgent` selects two procedural arenas, a 28-value navigation/trip
vector and a hybrid turn + Move/Wait branch. CNN mode adds uncompressed 5×64×64
CHW input; MLP mode appends three clearance frames (76 values). The CNN uses
the toolkit's small simple encoder (16/32 convolution channels) and a 128-unit,
two-layer MLP. Both use a 1,024-step buffer and 128-sample minibatches.
Collider AABBs approximate occupancy/restriction. Velocity channels contain the
explicit signed fixture (-0.5, +0.75), not measured traffic. Shared sensing and
live STOP/restart waits remain Checkpoints 3 and 4.

**GPU save/resume.** `cp2-cnn-01` and `cp2-mlp-01` each started from random
weights, saved at step **2,152**, resumed from that exact step with optimizer
state and no failed-load warnings, and saved again at **4,098**. Configured
limits were 2,048 and 4,096; rollout collection accounts for overshoot.
All four trainer/Editor pairs exited **0**, with no timeout or forced Editor
termination. Separate IDs preserved both models. An existing ID and a locked
project were each rejected before launching another child or creating output.

| Pilot | Initial / resumed agent steps/s | Peak summed RSS, GiB | Sampled compute VRAM, MiB | ROS CPU p99, ms |
| --- | ---: | ---: | ---: | ---: |
| CNN + vector | 123.9 / 122.3 | 6.72 | 206 | 0.159 |
| Stacked-clearance MLP | 355.1 / 367.2 | 5.99 | 170 | 0.123 |

Throughput uses the first and last 512-step summaries within each phase,
excluding startup and the first reporting interval. Initial/resume whole-run
wall times were **59.20/59.55 s** for CNN and **49.16/49.50 s** for MLP.
RSS is the maximum summed process-tree RSS across both phases and can double-count
shared pages; VRAM was sampled every 0.5 s for task-owned compute processes.
At initial measured rates, 500k/6M agent steps take roughly **1.12/13.45 h**
(CNN) or **0.39/4.69 h** (MLP), excluding startup. These are short systems
projections, not training-quality forecasts. Real voxel/velocity generation,
larger arena counts, long-run memory behavior and sustained swapping were not
measured. Checkpoint 3 must measure those costs before selecting the grid.

**Export and inference.** Each resumed checkpoint was exported twice using
`verify_export.py`; the two files were byte-identical and their deterministic
turns/branches matched the original export on eight seeded tensor cases.
`probe.py` captured **12 real communicator observations per encoder**. CNN
channels 2/3 retained -0.5/+0.75 exactly without image compression. Repeated
inference on identical inputs returned identical actions. The corrected probes
closed the communicator and exited normally with the Editor.

The short-trained CNN chose Wait on the captured layouts, so `stress_fixtures.py`
adds **eight seeded numerical cases per encoder**, covering both branches.
These synthetic finite tensors deliberately extend beyond physical observation
ranges; they establish numerical interoperability, not physical behavior.
The evaluator, ROS ONNX Runtime **1.9.0** with Noetic NumPy **1.17.4**, and
Unity Inference Engine **2.6.1 CPU** matched all **20 fixtures per encoder**.
Turn tolerances were 1e-6 for ROS/evaluator and 1e-4 for Unity; discrete choices
matched exactly. CPU timing used 20 warmups and 200 batch-one calls, including
adapter validation, without sensing or planning. No policy improvement or
warehouse Move/Wait integration is claimed.

**Checks and diagnostic limits.** The **29** affected buffered Noetic tests
(`test_ppo_pilot_policy`, `test_ppo_planner`) passed, including signed inputs,
shape/batch validation, nonfinite outputs and invalid branch choices. Required
Pyright reported **0 errors, 0 warnings**. The updated default evaluator also
matched all **123** saved Round 6 baseline decisions within 1e-6. All eight changed/new Python files
parsed with Python 3.8 grammar. Unity compiled the pilot and validated warehouse
scene references with no C# errors; no scene, prefab or existing GUID changed.
The normal Round 6 planner, sensing, command protocol and models are unchanged;
no new loaded warehouse mission was run for this opt-in training checkpoint.

The first CNN communicator attempt (`cnn-probe-01`) failed because this SDK has
no `UnityEnvironment.__enter__`. Its open gRPC threads required interruption of
the task-owned launcher; cleanup closed the Editor. `probe.py` now uses explicit
`try/finally env.close()`. Keep that failed attempt and the passing
`cnn-probe-02` and `mlp-probe-01`. The early restart refusal created no attempt
folder. The dedicated `cancel-01` run received SIGTERM after its first 512-step
summary. The trainer saved the step-512 checkpoint/export and exited 0;
the Editor exited 0 without forced termination. The launcher returned 130
as expected for cancellation. Both project-lock and existing-ID rejection
checks left no new output directory.

Both successful Unity parity exits reported **one persistent native allocation**.
All checker tensors and workers use explicit disposal; model constants are
managed, and a focused stack-enabled rerun still passed parity but supplied no
allocation stack. The warning's owner remains unresolved. A next diagnostic
would enable allocation tracing before package/model initialization. Do not
claim long-running Unity inference is allocation-free. Existing deprecated API
and service-connection warnings also remain.

**Reproduction and evidence.** Keep ignored `ROS1/build/ppo-pilot-check/`
(manifests, environment freeze, logs, source hashes, fixtures, replay/export
results, resource summaries and failed attempt), `ROS1/build/ppo-pilot-results/`
(checkpoints, optimizer state and models), the pinned source checkout, Python
and venv. Per-attempt `run.json` contains exact commands and configuration;
`training-summary.json` and the `*-parity-ros.json` files contain measured data.
The operations guide records setup, initial training and resume instructions.
Additional commands from the repository root:

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py train --project ROS1/build/ppo-pilot-unity --output ROS1/build/ppo-pilot-check/cnn-resume-01 --pilot cnn --run-id cp2-cnn-01 --resume --config ROS1/build/ppo-pilot-check/resume.yaml
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py probe --project ROS1/build/ppo-pilot-unity --output ROS1/build/ppo-pilot-check/cnn-probe-02 --pilot cnn ROS1/build/ppo-pilot-results/cp2-cnn-01/DronePolicyPilot.onnx ROS1/build/ppo-pilot-check/cnn-fixtures.json
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/verify_export.py ROS1/build/ppo-pilot-results/cp2-cnn-01/DronePolicyPilot/checkpoint.pt ROS1/build/ppo-pilot-results/cp2-cnn-01/DronePolicyPilot.onnx ROS1/build/ppo-pilot-check/cnn-exports
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/stress_fixtures.py ROS1/build/ppo-pilot-results/cp2-cnn-01/DronePolicyPilot.onnx ROS1/build/ppo-pilot-check/cnn-fixtures.json ROS1/build/ppo-pilot-check/cnn-parity.json
```

Use fresh attempt/export directories for reruns. The same commands ran for MLP,
with its mode, run ID and paths. `verify_cpu.py MODEL FIXTURES OUTPUT` ran in
sourced Noetic via the retained `ppo-refactor-check/noetic_python.sh` wrapper.
Unity parity used `-batchmode -nographics -quit`, the isolated project,
`-executeMethod DroneSorting.PPO.EditorTools.PilotParity.Run`, absolute logs,
and `PPO_PARITY_MODEL` / `PPO_PARITY_FIXTURES` naming each imported model and
fixture file. Both logs contain `PILOT_PARITY_PASSED samples=20` and exit 0.
The disposable Unity project was removed after source/metadata comparison;
`source-snapshot/` preserves the verified code and configs. Port 5004 was free,
all task Editors had exited, and the original Unity lock was preserved.
The task-created broken Python user-bin shim was removed; the documented
setup now uses `--no-bin`. `git diff --check` passed.

## PPO refactor Checkpoint 1

2026-12-20 · `feat/milestone2`, starting from `03e0049`. Evidence is under
ignored `ROS1/build/ppo-refactor-check/`. Round 6 remains deployed; both
`ROS1/package/models/ppo_avoidance.onnx` and
`Unity/Assets/PPO/Resources/DroneAvoidance_round6.onnx` retain SHA-256
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.
No model, scene, navigation tuning, sensing or movement-protocol change is intended.
The historical [2 m/s loop](#checkpoint-5-ppo-and-speed-limits) remains comparison
evidence, not a problem claimed fixed by this refactor.

**Baseline and replay.** `baseline-manifest.json` records revision, environment,
seeds and configuration. `baseline-source/` retains the original PPO sources,
models and training/navigation configurations for reproducible rollback without
keeping legacy code in production. Loaded trials save full runtime hashes,
configuration, source snapshots, physical/observer traces and ROS/Editor logs.
The saved warehouse is static and uses no procedural scenario seed.

`capture_ros.py` replays seeds **3, 17, 41** through real CPU ONNX inference,
including route tips ahead of measured feedback, calls between policy decisions
and reset. `ros-before.json` and `ros-after.json` contain **366** records and
compare byte for byte. `Round6Trace.cs` creates an unsaved Edit Mode arena and
calls the original agent callbacks for two episodes per seed, 500 steps each.
It uses `Random.InitState(seed * 1000003 + episode)` at arena index zero, the
same seed formula as evaluation. `unity-before.jsonl` and `unity-after.jsonl`
contain **3,000** identical samples: observations, scripted turns, positions,
speeds, route distances, blocked counts and cumulative reward deltas.
`infer_trace.py` runs those observations through the saved and extracted ONNX
adapters; all **3,000** deterministic model turns also match byte for byte.
These callback traces use scripted actions, not closed-loop policy evaluation;
they do not advance the Academy episode clock or establish timeout/goal rates.
The loaded trials exercise the actual ROS policy and Unity clock together.

**Implementation and focused checks.** `AvoidanceArena` keeps serialized
settings, episode seeding, acceptance and agent wiring. `AvoidanceLayout` owns
pooled layout generation, preserving random calls; `AvoidanceRouteField` owns
the existing route-distance calculation and last-finite-distance fallback.
The agent names observation, steering and reward phases without changing order.
ROS `ppo_policy.py` holds sensing/encoding and ONNX validation/inference;
`PpoPlanner` retains worker-owned trip state and simulation-time decisions.
No scene/prefab references or existing Unity asset GUIDs changed.

Sourced Noetic system Python uses NumPy **1.17.4**, ONNX Runtime **1.9.0** from
`ROS1/build/ppo-deps`, and CPU inference. The pre-refactor **178** affected tests
passed. Three additional boundary tests passed against the original code before
extraction. After extraction **181** affected tests passed; coverage includes
bearing signs, blocked starts/final approach, explicit reset, malformed/nonfinite
model outputs, inference failure, worker ownership, simulation timing and the
trajectory/STOP boundary. Python 3.8 parsing passed for both production modules
and the changed test file. Required Pyright reported **0 errors, 0 warnings**.
Unity **6000.6.0f1** compiled the isolated project and completed both callback
captures with no C# errors; existing obsolete-API warnings remain.

From the repository root, `noetic_python.sh` in the evidence directory sources
Noetic and the existing Catkin workspace, then sets the package, test, tool,
endpoint and optional PPO dependency paths. Commands run:

```bash
distrobox enter --name ros-noetic -- bash ROS1/build/ppo-refactor-check/noetic_python.sh -m unittest -b test_ppo_planner test_planning_worker test_occupancy_controller test_trajectory_execution test_approved_trajectory
bash ROS1/scripts/run_typecheck.sh
distrobox enter --name ros-noetic -- bash ROS1/build/ppo-refactor-check/noetic_python.sh ROS1/build/ppo-refactor-check/capture_ros.py ROS1/build/ppo-refactor-check/ros-after.json
cmp ROS1/build/ppo-refactor-check/ros-before.json ROS1/build/ppo-refactor-check/ros-after.json
cmp ROS1/build/ppo-refactor-check/unity-before.jsonl ROS1/build/ppo-refactor-check/unity-after.jsonl
cmp ROS1/build/ppo-refactor-check/unity-turns-before.json ROS1/build/ppo-refactor-check/unity-turns-after.json
```

Unity capture used the installed Editor with `-batchmode -nographics -quit`,
`-projectPath` set to the isolated project, `-executeMethod Round6Trace.Run`,
an absolute `-logFile`, and `PPO_TRACE_OUTPUT` set to each JSONL path. Full
capture and inference commands are saved in the evidence directory's replay notes.

**Loaded trials.** Both use the saved `TwoWarehouseDelivery` scene, fixture load,
0.6 m/s, diagnostics off and fresh task-owned ROS/Editor processes. The original
Unity lock and user processes remain untouched. Commands:

```bash
python3 ROS1/tools/run_speed_trial.py ppo ROS1/build/ppo-refactor-check/warehouse-before --speed 0.6 --project ROS1/build/ppo-refactor-check/unity-project
python3 ROS1/tools/run_speed_trial.py ppo ROS1/build/ppo-refactor-check/warehouse-after --speed 0.6 --project ROS1/build/ppo-refactor-check/unity-project
```

The baseline passed physical and speed acceptance: 94.521 m applied, 159.766 s
recorded duration, 1.993 s stopped dwell, zero contact/detachment samples,
zero starvation/rejections and a stopped, empty queue at the goal.
The post-refactor trial also passed physical and speed acceptance:
94.504 m applied, 159.725 s recorded duration,
1.999 s stopped dwell, zero contact/detachment samples,
zero starvation/rejections and a stopped, empty queue at the goal. No extra
recovery STOP was observed in either trial. These two executions establish
smoke acceptance, not statistical reliability or a performance improvement.
The disposable Unity copy was removed after verifying its PPO sources and
metadata matched the working tree; replay drivers, source snapshots and raw
trial evidence remain. `git diff --check` passed. Checkpoint 1 is verified;
Checkpoint 2 has not started.

## Command starvation repair

2026-12-20 · Trials ran on `feat/milestone2`, based on `215e0e5` with local
changes. The final implementation and verification record were then committed
and pushed as [`03e0049`](https://github.com/Dzzz83/DroneSortingProject/commit/03e0049dfc9c80161a169287f28c7c10e5ab664e). Per-trial
snapshots remain the authority for earlier intermediate versions. This later
chat-switch documentation update changes no runtime code and does not invalidate
the recorded checks; no tests or physical trials were rerun for it.

[Plan](PLAN.md), [diagnosis](DEBUG.md) and [worker ownership](data-contracts.md#planning-and-movement).
Keep raw evidence under ignored `ROS1/build/starvation-check/`. Each trial saves
configuration, source hashes/snapshots, ROS/Unity logs, independent physical
samples, observer traces, speed acceptance and a version 1 run record.

**Implementation and checks.** Planning moved out of the movement/feedback lock
to one worker for all four modes. Grid prefetch joins only at the exact approved
endpoint; reactive decisions use measured pose at their existing boundary.
The mission target is kept separate from the execution goal's applied float32
altitude, preserving heuristic observation/recovery state.
Useful input/completion wakeups replenish the queue without increasing status
or diagnostics rates. Fresh sweeps, the 200 ms lifetime, 80 ms reserve, 0.24 m
lead, eight-piece limit and all STOP/reset/restart checks remain unchanged.
Canceled speculative calls also discard local-goal bookkeeping that could have
advanced from a join point never reached. Ordinary STOP retains grid memory.

Before repair, a blocked-planner fixture kept feedback blocked for at least
50 ms until release. Final regressions cover responsive feedback and STOP while
planning is blocked, grid refill on the existing route, CPU-bound Python search,
immutable evidence snapshots, exact joins, late/expired results, errors, bounded
shutdown, changed targets, resets, missing/repeated/out-of-order feedback,
recorded 83.35/107 ms gaps and a 250 ms pause. Separate regressions preserve
the heuristic mission target across float32 altitude pinning and keep blocked-side
holds accumulating recovery time. Callback fixtures verify protocol
recovery; they do not establish physical execution. Deterministic event-loop
fixtures issue eligible pieces before the next periodic tick while emitting no
additional status. Existing corners, reversal, altitude, expiry and final-dwell
checks remain in the command/protocol suites.

Sourced Noetic `/usr/bin/python3` verified NumPy **1.17.4**. The container first
failed to start with `newuidmap: Could not set caps`; after the user started it
in VS Code, required checks ran successfully. Host-shim checks were preliminary.
The final **178** controller, PPO, worker and trajectory tests passed. Another
**98** planner, clearance, dashboard observer/metrics and trial-analysis tests
passed in Noetic; their target modules stayed unchanged after that run. Required
`bash ROS1/scripts/run_typecheck.sh` reports **0 errors, 0 warnings**. All six
changed Python files parsed with Python 3.8 syntax. `git diff --check` passed.

With the setup/PYTHONPATH from [the plan](PLAN.md#verification-procedures), include
`ROS1/tests` and `ROS1/tools`, then run:

```bash
/usr/bin/python3 -m unittest -b test_ppo_planner test_occupancy_controller test_planning_worker test_trajectory_execution test_approved_trajectory
```

The supplementary modules were `test_local_planner`, `test_local_goals`,
`test_dstar_lite`, `test_heuristic_planner`, `test_clearance`,
`test_dashboard_metrics`, `test_dashboard_observer`,
`test_planning_trial_analysis` and `test_speed_trial_analysis`.

**Coupled trials.** Unity **6000.6.0f1**, saved `TwoWarehouseDelivery` scene,
fixture-attached load, Noetic, existing PPO model/dependencies, no scene, policy
or capacity changes. The original Unity project had a lock, so trials used the
isolated `ROS1/build/starvation-check/unity-project`. This disposable copy was
removed after trials. Its initial compilation emitted existing deprecated-API
warnings, with no C# compilation errors. The original project and user processes
are left alone.

During verification, `heuristic06-01` was stopped by the agent
after repeated motion near the last obstacle showed little net progress. Its
closed failed traces are retained (Editor exit -11 after SIGTERM). A focused
fixture reproduced recovery count resetting from 2 to 0 when worker observation
switched between the pinned execution altitude and the mission target. The
request now carries the unchanged mission target separately. This changes no
heuristic tuning. The isolated copy's stale lock was then removed only after
confirming that trial Editor exited; one restart was refused at preflight before
creating a new attempt folder. Final trials use `dstar06-{on,off}-02`,
`dstar12-{on,off}-02`, `astar06-02`,
`ppo06-01` and `heuristic06-03`. The passing `heuristic06-02` preceded the separate
blocked-side clock fix; that run had no blocked-side HOLD result. Earlier passing
attempts retain their original source snapshots; they are additional evidence,
not the matched final matrix.

**Results.** All seven final-source trials passed physical and speed acceptance
together, with zero starvation, executor rejection, observed contact or detachment.
Every run arrived at the ROS goal with the load attached, completed stopped dwell
and ended with an empty queue. The two measured stops per run are altitude alignment
and final arrival; there were no extra recovery stops. ROS, Unity, scene and model
source hashes match across this final matrix. Logged planning calls match final
controller totals in all fourteen closed attempts, including the interrupted one.

| Final attempt | Applied m | Moving m/s | Stops | Physical + speed |
| --- | ---: | ---: | ---: | --- |
| dstar06-on-02 | 81.966 | 0.59984 | 2 | Pass |
| dstar06-off-02 | 81.965 | 0.59975 | 2 | Pass |
| dstar12-on-02 | 82.341 | 1.19963 | 2 | Pass |
| dstar12-off-02 | 82.341 | 1.19949 | 2 | Pass |
| astar06-02 | 82.048 | 0.59989 | 2 | Pass |
| heuristic06-03 | 100.926 | 0.59980 | 2 | Pass |
| ppo06-01 | 94.505 | 0.59989 | 2 | Pass |

**Timing.** Source gaps below are between adjacent moving Unity feedback stamps;
they are not observer-to-controller transport latency. Callback lock wait and
feedback-to-next-command latency use the controller's wall clock. Stationary time
uses Unity simulation seconds, excluding final verification dwell. The latency
starts at the most recent changed feedback and can include queue eligibility,
planning and scheduling waits; it is not an isolated measure of eligible-refill
delay. See the event-loop fixtures for the controlled pre-periodic-tick check.
Counters and closed-trace reductions are in `timing-summary.json`; per-attempt
`planning-summary.json` files check the existing planning log/totals contract.

| D* Lite attempt | Moving source gap max ms | Callback lock max ms | Feedback → issue mean/max ms | Stationary simulation s |
| --- | ---: | ---: | ---: | ---: |
| dstar06-on-02 | 44 | 18.91 | 0.97 / 14.47 | 0.050 |
| dstar06-off-02 | 40 | 10.15 | 0.91 / 21.68 | 0.065 |
| dstar12-on-02 | 36 | 10.81 | 0.81 / 19.51 | 0.064 |
| dstar12-off-02 | 36 | 8.66 | 0.83 / 9.52 | 0.067 |

The earlier failed 0.6 m/s diagnostics run recorded four stops and 0.543 simulated
seconds stationary; the failed 1.2 m/s pilot recorded four stops and 0.295 seconds.
Both final matched pairs had two stops, no starvation and less stationary time.
Routes and scheduling differ, so these observations do not isolate a causal
performance gain. The diagnostics-on/off samples do not establish diagnostic
overhead. The historical Unity timing spikes did not recur at the same magnitude
in the final matrix; their cause remains unknown.

**Attempts and limits.** Fourteen physical attempts were retained: thirteen passed
and one was deliberately interrupted to investigate the heuristic regression.
Each D* Lite speed/diagnostics configuration passed twice (the earlier revision
and the final revision). A* passed twice; heuristic passed twice plus the
interrupted attempt; PPO passed once. One restart was refused at preflight due to
the isolated copy's stale lock, before a new attempt folder was created. The final
matrix above is the evidence for the final code; earlier snapshots remain separate.
Finite queues still require STOP when useful feedback or safe continuation does
not return within the remaining authorization budget. A few passing runs do not
establish reliability under arbitrary scheduling delays. No capacity, speed,
lifetime, safety reserve or verifier threshold was increased. Autonomous pickup,
package release/placement and exact minimum physical clearance are outside this
loaded-navigation repair.

Example executed host command (each output folder is unique):

```bash
python3 ROS1/tools/run_speed_trial.py dstar_lite ROS1/build/starvation-check/dstar06-on-01 --speed 0.6 --diagnostics --project ROS1/build/starvation-check/unity-project
```

Use `--speed 1.2` for `dstar12-*`, omit `--diagnostics` for `*-off-*`, and
select `astar`, `heuristic` or `ppo` at 0.6 m/s for their smoke trials.
`analyze_planning_trial.py <folder>` checks logged calls against final totals.


## Checkpoints 10 to 12 dashboard integration

2026-12-20 · Trials ran on `feat/milestone2` at `90ba2fd` with local changes.
Checkpoints 7–12 were subsequently committed and pushed as `215e0e5`.
Use each trial’s source snapshot for its exact inputs. See
[operating instructions](operations.md#live-analysis-and-diagnostics) and
[offline setup](operations.md#offline-dashboard). Evidence is under ignored
`ROS1/build/integration-check/`. The original Unity project had a lock.
Each trial used a fresh ROS graph and Editor process on an isolated copy.

**Loaded runs.** Each row is one 0.6 m/s trial. All four inspected planners
arrived with the fixture still attached, no observed contact, a stopped
executor and an empty queue. Arrival leaves the package attached. The
physical and speed checks are independent.

| Folder | Applied m | Motion s | Planning s | Calls | Inspection samples seen | Speed check |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| astar | 82.290 | 137.273 | 0.701 | 38 | 272 | Pass |
| dstar_lite | 82.493 | 138.240 | 0.780 | 38 | 274 | Failed, one starvation |
| heuristic | 105.628 | 176.143 | 0.084 | 180 | 348 | Pass |
| ppo | 94.542 | 157.719 | 1.643 | 1385 | 313 | Pass |
| astar-off | 81.723 | 136.347 | 0.706 | 36 | 0 | Pass |

The last row is the A* control with inspection disabled. Both A* trials
passed. With inspection enabled the closed record had 8,353 trajectory
samples versus 8,295 disabled. The maximum interval between consecutive
trajectory observations in the session was 94 ms versus 33 ms. Both
observer issue lists were empty. The transport has no per-frame loss
counter, so undetected drops remain possible. Path lengths and call counts
differed. One pair cannot establish an overhead estimate.

The D* Lite physical trace at 9.735380 Unity seconds had two queued
pieces totalling 0.047985 m (about 80 ms of movement). The next sample
at 9.818726 s had the same sequence 225, zero queued distance and
`command_starvation`. That simulation step spanned 83.35 ms. Unity's
`AdvanceTrajectory` stops when unfinished motion runs out. The trace
establishes queue exhaustion. It does not explain the timing or isolate
the effect of the viewer, diagnostics or other system activity. Preserve
the failed speed check alongside the [earlier pilot](#checkpoint-8-benchmark-pilot).

**Live and saved data.** A temporary verifier polled `/api/diagnostics`
every 350 ms and sampled `/api/snapshot` on new inspection timestamps.
Each `inspection-summary.json` stores counts, field names and end values.
All four final session/reset pairs, goal errors and cumulative planning
times matched their closed records exactly. Browser speed peaks of
0.612–0.631 m/s used rolling wall-clock positions. Unity's reported
executor peak was 0.600 m/s. Use the latter for the speed check.
Sampling does not imply receipt of every ROS packet. No triggered
observer queue overflow or gap above 0.5 s was reported on these runs.

**Display checks.** Headless Firefox exercised Live Monitor, Run Analysis,
History, Comparison and Diagnostics at 1350×850 and 390×850. See
`live*.png`, `analysis*.png`, `history*.png`, `saved*.png`,
`comparison*.png` and `inspection*.png`. PPO inputs originally overflowed
the column. The corrected view fit at 1280 and 390 px, including all 16
travel inputs and trail features (`ppo-fields*.png`). The live forward
travel graph was added after that ROS process started. Its scalar source
was checked with a synthetic input. The browser's run analysis window
starts at page open. Version 1 has no exact clearance or turn timestamps.

A separate Noetic master on loopback port 11371 ran a synthetic controller,
observer and HTTP fixture with no Unity endpoint. A loaded trial with
attachment false produced `package_not_attached` in ROS status, the HTTP
sample and the last hold. Advancing the telemetry reset cleared inspection.
The controller test also forces a rejected sweep and checks that the
diagnostics publisher cannot authorize movement.

**Focused commands.** Use the [Noetic paths](PLAN.md#verification-procedures)
and include `ROS1/tests` in PYTHONPATH for named tests. System NumPy was
1.17.4. The first selection passed 146 tests. Following the new hold,
expiry and route tests the second selection passed 107. The final metrics
and server selection passed 24. Counts overlap. Pyright initially flagged
inferred diagnostic dictionary types. Explicit payload annotations resolved
them, with zero errors or warnings on the final check. Both Node rendering checks
passed. Sixteen Python files and the launch XML parsed.

```bash
/usr/bin/python3 -m unittest -b test_occupancy_controller test_heuristic_planner test_ppo_planner test_dashboard_observer test_dashboard_metrics
/usr/bin/python3 -m unittest -b test_occupancy_controller test_dashboard_metrics test_dashboard_server
/usr/bin/python3 -m unittest -b test_dashboard_metrics test_dashboard_server
node ROS1/tests/test_dashboard_render.mjs
node ROS1/tests/test_dashboard_analysis.mjs
bash ROS1/scripts/run_typecheck.sh
```

From the host root, use a new ignored output path for another run.
The trial source snapshots reflect the worktree at launch. UI and observer
changes landed during verification. This was an integration check, not a
frozen benchmark.

```bash
base=ROS1/build/integration-check
mkdir -p "$base/Unity"
cp -a --reflink=auto Unity/{Assets,Library,Packages,ProjectSettings} "$base/Unity/"
for planner in astar dstar_lite heuristic ppo; do
    python3 ROS1/tools/run_speed_trial.py "$planner" "$base/$planner" --speed 0.6 --project "$base/Unity" --diagnostics
done
python3 ROS1/tools/run_speed_trial.py astar "$base/astar-off" --speed 0.6 --project "$base/Unity"
```

**History and Comparison.** The host history environment used psycopg
3.3.10 and aiohttp 3.14.5. The local disposable PostgreSQL 16 container
used a temporary filesystem, loopback port 55483, `warehouse_test` and
`warehouse_receiver`. Nine isolated host tests passed and the five
dashboard cases passed again after tightening report validation. They
cover filtering and pagination, unknown selections, rejected origins,
unavailable storage, malformed imports and rollback, annotations, pin and
delete boundaries, expiration, condition mismatches, failures and filters.

```bash
PYTHONPATH=ROS1/tools:ROS1/package/python ROS1/build/history-env/bin/python -m unittest discover -b -s ROS1/history
PYTHONPATH=ROS1/tools:ROS1/package/python ROS1/build/history-env/bin/python -m unittest discover -b -s ROS1/history -p test_dashboard_history.py
PYTHONPATH=ROS1/package/python ROS1/build/history-env/bin/python ROS1/tools/dashboard_history.py
```

The dashboard recomputation matched the complete pilot report including
all attempts, metrics, distributions and speed thresholds. In Firefox,
filtering to D* Lite at 1.2 m/s produced 1/2 speed passes. History alone
showed 8 physical successes at each speed. A report is required for the
15/16 combined verdict.

The HTTP import/export checks compared every JSON field in all 16 pilot
runs and five integration trials with a second local database after import.
All 21 matched. Exchange across physical machines remains unverified.
With the trial graph and Editor stopped, Firefox selected a single run,
opened its comparison, matched A* saved data to the entire closed record,
saved a private pin and note, displayed a synthetic gap and confirmed
deletion of that synthetic record. See `offline-run.png` and `partial.png`.
Stopping the disposable database produced the PostgreSQL recovery message
in `outage.png`. The downloaded report comparison matched the pilot
before and during the outage. The temporary service, verification scripts,
browser driver, downloads, credentials and isolated Unity copy were removed.

## Checkpoint 9 Live Monitor

2026-12-20 · `feat/milestone2` at `90ba2fd` plus local checkpoints 7–9.
See [monitor operation](operations.md#manual-dashboard-comparison). Keep
ignored `ROS1/build/monitor-check/` with the two attempts and Firefox
screenshots. The isolated Unity copy and temporary browser tooling were removed.

**Live evidence.** At http://localhost:10002 the first A* attempt showed
waiting and moving, attached package, algorithm, elapsed time and distances.
Checked zoom, follow, whole course, fit and full screen. Inspected 1440×900,
390×844 and full screen (1366 px wide) without horizontal overflow. See
`desktop.png`, `narrow.png`, `follow.png` and `fullscreen.png`. A second
viewer failed to establish a WebSocket during this attempt. The cause
was not established. The runner received SIGTERM before arrival. Keep
`astar01` as incomplete.

The fresh 1.2 m/s attempt (`astar02`, UUID
`2bd8ca6d-f762-40b1-9a5c-03fc65190bd6`) passed physical and speed checks
without PostgreSQL. Unity recorded 82.048 m applied, zero contacts or
detachments, 1.986 s stopped dwell and an empty queue. At /live in one
1280×720 viewer, arrival showed the package still attached. Disconnect
cleared live values and retained A*, 01:08 and 82.0 m as the last result
(`disconnect-final.png`). The arrival capture showed 0.17 m/s from the
rolling window. The subsequent renderer change hides positive residual
speed and direction at arrival until measured speed reaches zero.

**Focused checks.** The final transition was exercised with synthetic
telemetry in Firefox and the Node test. The browser also showed paused,
delayed, failed, disconnected, reconnected and reset states on a temporary
local server. These fixtures establish display behavior only. The real
WebSocket test passed two clients, third-client refusal and recovery.
Four changed Python files parsed. All 24 dashboard tests passed in sourced
Noetic with system NumPy 1.17.4. The affected 22 metrics tests passed again
after moving the partial-distance capture. Pyright reported zero diagnostics.
Use [the configured environment](PLAN.md#verification-procedures) for Python
tests and fresh paths for any new runs.

```bash
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_dashboard_*.py'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p test_dashboard_metrics.py
node ROS1/tests/test_dashboard_render.mjs
bash ROS1/scripts/run_typecheck.sh
mkdir -p ROS1/build/monitor-check/Unity
cp -a --reflink=auto Unity/{Assets,Library,Packages,ProjectSettings} ROS1/build/monitor-check/Unity/
python3 ROS1/tools/run_speed_trial.py astar ROS1/build/monitor-check/astar01 --speed 0.6 --project ROS1/build/monitor-check/Unity
python3 ROS1/tools/run_speed_trial.py astar ROS1/build/monitor-check/astar02 --speed 1.2 --project ROS1/build/monitor-check/Unity
```

## Checkpoint 8 benchmark pilot

2026-12-20 · `feat/milestone2` at `90ba2fd` plus local checkpoints 7 and 8.
See [benchmark commands](operations.md#repeatable-benchmarks). Keep the
393 MiB under `ROS1/build/benchmark-check/pilot/`, including `manifest.json`,
`report.json`, `attempts.csv`, `summary.csv` and individual trial folders.
The isolated Editor copy was removed. The experiment used one Ryzen 5
5600H host, Noetic, Unity 6000.6.0f1, the saved loaded course, constant
speed and the same dashboard node without a browser or database writer.

**Coupled pilot.** All 16 distinct sessions arrived with the package attached,
no observed contact or detachment, a confirmed stationary dwell, empty queue
and complete coverage. Fifteen passed the stricter benchmark. Flight, distance
and total planner time are means over passes only. Range is the difference
between longest and shortest flight in each pair. One pass has no spread estimate.

| Target m/s | Planner | Passed | Flight s | Range s | Distance m | Planning s |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 0.6 | A* | 2/2 | 137.305 | 0.637 | 82.285 | 0.696 |
| 0.6 | D* Lite | 2/2 | 137.296 | 0.046 | 82.306 | 0.692 |
| 0.6 | Heuristic | 2/2 | 168.118 | 17.954 | 100.771 | 0.073 |
| 0.6 | PPO | 2/2 | 157.723 | 0.050 | 94.549 | 1.503 |
| 1.2 | A* | 2/2 | 68.490 | 0.024 | 82.035 | 0.730 |
| 1.2 | D* Lite | 1/2 | 68.565 | — | 81.945 | 0.841 |
| 1.2 | Heuristic | 2/2 | 84.121 | 0.206 | 100.670 | 0.074 |
| 1.2 | PPO | 2/2 | 79.605 | 0.204 | 95.361 | 0.870 |

**Exclusion.** Inspect `1.2mps-002-dstar_lite/observations.jsonl` and
`speed-summary.json`. Unity reported command starvation at simulation
28.494 and 45.360 s. The first was followed by `invalid_chain` at 28.511 s.
Both recovered through requested STOP and resumed motion. Physical
verification passed. This attempt remains in the denominator and its
68.750 s flight is excluded from the mean. The traces establish empty
queues. They do not isolate the contribution of planning, transport or
frame timing. Preserve the existing safety limits.

**Interpretation.** The highest target with all repetitions passing was
0.6 m/s for D* Lite and the shared comparison, and 1.2 m/s for the other
three. These are the tested targets only. At 0.6 the heuristic distance
varied by 10.746 m while stationary time varied by 0.029 s. Route length
explains most of its flight variation. Across groups the shared sweeps
cost 2.55–5.95 s on average, more elapsed time than planner calls.
These timings cannot establish time blocked. Two attempts per group are
insufficient to rank reliability. No larger campaign was run.

**Checks.** Four changed Python files parsed and project Pyright reported
zero diagnostics. Three buffered synthetic tests passed in sourced Noetic
with system NumPy 1.17.4 and ROS1/tools on PYTHONPATH. They covered dry run,
rotation, interruption, resume, drift, known aggregates, failures, timeout,
crash, missing evidence and zero successes. The analyzer refused an active
matrix. Resume of the completed pilot launched zero trials. Compared all
16 attempt identities and metrics against their individual records, distances
against physical analysis within 1 mm, and 208 summary rows against CSV
sample counts, means, medians and bounds. Run the tests in the [Noetic
environment](PLAN.md#verification-procedures) and the rest on the host.
Use fresh UUIDs and directories for a new pilot.

```bash
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p test_benchmark.py
bash ROS1/scripts/run_typecheck.sh
mkdir -p ROS1/build/benchmark-check/Unity
cp -a --reflink=auto Unity/{Assets,Library,Packages,ProjectSettings} ROS1/build/benchmark-check/Unity/
pilot=(python3 ROS1/tools/run_benchmark.py ROS1/build/benchmark-check/pilot
       --project ROS1/build/benchmark-check/Unity --algorithms astar dstar_lite heuristic ppo
       --speeds 0.6 1.2 --repetitions 2 --timeout 480 --experiment 8efd1032-d1b1-48cd-8b8a-904006c3cf89)
"${pilot[@]}" --dry-run
"${pilot[@]}"
"${pilot[@]}" --resume
python3 ROS1/tools/analyze_benchmark.py ROS1/build/benchmark-check/pilot
```

## Checkpoint 7 local history

2026-12-20 · `feat/milestone2` at `90ba2fd` plus local checkpoint 7 edits.
See [setup and recovery](operations.md#local-experiment-history). Keep
`ROS1/build/history-check/astar01` (37 MiB) and the single selected JSON
in `ROS1/build/history-check/export/` as ignored evidence. The temporary
Unity copy, test databases, dump and redundant copies were removed.

**Outage.** With no browser open, A* at 0.6 m/s started before the test
service. We brought it up, migrated twice, started the watcher and stopped
the database at ROS Y 56.927 m during loaded travel. The watcher reported
connection refusals. We stopped the watcher and left the database down
through arrival. Physical and speed checks passed. Unity recorded 81.813 m
applied, zero contact or detachment samples, 1.984 s stationary dwell and
an empty queue. The record reported 136.502 s flight, 1,352 course samples,
8,308 trajectory samples and no coverage issues. The trial preceded a
developer-label guard, named scene/model paths and queue filename UUID
validation. Observer, reduction and movement code stayed unchanged.

**Recovery and exchange.** A fresh process drained the 243,734-byte
pending file after restart. A second Compose project with its own volume
imported one row and skipped a repeat. Parsed JSON from both exports and
a backup restored into a fresh database matched the original configuration
and record in full, including 1,247 graph samples and six events. PostgreSQL
reported 8,436,759 bytes for the recipient database and 155,648 bytes for
`runs` including indexes and TOAST. Both installations used the same host.
A teammate's machine and Docker Engine remain unverified. Docker Compose
5.8.1 used a temporary rootless Podman API socket with PostgreSQL 16.

**Checks.** Seven Python files parsed. Project Pyright reported zero
diagnostics. Six Noetic record tests passed with system NumPy 1.17.4.
Four host integration tests passed with psycopg 3.3.10 in disposable
schemas, including failed migration rollback, invalid batch rollback,
conflicts, queue limit, private notes, preview, pins and retention boundaries.
Use the [Noetic setup](PLAN.md#verification-procedures) with ROS1/tools
also on PYTHONPATH. The following commands group steps by terminal.
Use fresh output paths, an isolated Unity copy and a fresh test password.

```bash
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p test_run_record.py
bash ROS1/scripts/run_typecheck.sh
python3 ROS1/tools/run_speed_trial.py astar ROS1/build/history-check/astar01 --speed 0.6 --project ROS1/build/history-check/Unity --record --developer local

# From the root in separate host shells with PGPASSWORD set
export PGDATABASE=warehouse_test PGPORT=56471
export DOCKER_HOST=unix://$PWD/ROS1/build/history-check/podman.sock
podman system service --time=600 "$DOCKER_HOST"
# In another shell with the same exports
docker compose -f ROS1/history/compose.yaml -p history7a up -d --wait
ROS1/build/history-env/bin/python ROS1/tools/history.py migrate
ROS1/build/history-env/bin/python ROS1/tools/history.py migrate
ROS1/build/history-env/bin/python ROS1/tools/history.py retry --watch
# During travel, then after shutdown and watcher interruption
docker compose -f ROS1/history/compose.yaml -p history7a stop
docker compose -f ROS1/history/compose.yaml -p history7a up -d --wait
ROS1/build/history-env/bin/python ROS1/tools/history.py retry
RUN_ID=db2b0cb2-9e70-4047-b6da-390877433386
ROS1/build/history-env/bin/python ROS1/tools/history.py export ROS1/build/history-check/export "$RUN_ID"

export PGPORT=56472
docker compose -f ROS1/history/compose.yaml -p history7b up -d --wait
PYTHONPATH=ROS1/tools:ROS1/package/python ROS1/build/history-env/bin/python -m unittest discover -b -s ROS1/history -p test_history.py
ROS1/build/history-env/bin/python ROS1/tools/history.py migrate
ROS1/build/history-env/bin/python ROS1/tools/history.py import "ROS1/build/history-check/export/$RUN_ID.json"
ROS1/build/history-env/bin/python ROS1/tools/history.py import "ROS1/build/history-check/export/$RUN_ID.json"
ROS1/build/history-env/bin/python ROS1/tools/history.py export ROS1/build/history-check/roundtrip "$RUN_ID"
docker compose -f ROS1/history/compose.yaml -p history7b exec -T db pg_dump -U warehouse -Fc warehouse_test > ROS1/build/history-check/test.dump
docker compose -f ROS1/history/compose.yaml -p history7b exec -T db createdb -U warehouse restored_history
docker compose -f ROS1/history/compose.yaml -p history7b exec -T db pg_restore -U warehouse -d restored_history --single-transaction < ROS1/build/history-check/test.dump
PGDATABASE=restored_history ROS1/build/history-env/bin/python ROS1/tools/history.py export ROS1/build/history-check/restored "$RUN_ID"
```

## Checkpoint 6 run metrics

2026-12-20 · `feat/milestone2` at `baa8fbf` plus uncommitted checkpoints
5 and 6. See the [version 1 definitions](operations.md#run-record-version-1).
The loaded A* trial at 0.6 m/s passed the physical and speed checks. Keep
`ROS1/build/metrics-check/astar01` locally. The run UUID is
`9d66afac-f90d-482a-9812-07b5ddf33ffc`. The recorded runtime hashes matched
the source tree. The temporary Unity copy was removed.

| Measurement | Observer | Independent evidence |
| --- | ---: | --- |
| First movement interval start, Unity s | 0.496622 | 0.496622 before first positive applied distance |
| Confirmed final STOP, Unity s | 138.136398 | 138.136398 at final applied distance |
| Flight including waits, s | 137.639776 | 137.639776 |
| Sampled distance, m | 82.481254 | 82.481254 from physical positions |
| Average / peak, m/s | 0.599254 / 0.600000 | 82.481254 m divided by flight time / executor feedback |
| Planner calls / seconds | 37 / 0.749007 | 37 READY log entries, matching totals |
| Smoothing, seconds | 0.002083 | Sum of 37 distinct call diagnostics |
| Final error | <1 mm | Empty queue, no contact or detachment |

Unity accumulated 82.493538 m over individual legs, 0.012284 m longer
than the sampled chords through turns. Path efficiency was 0.84262.
The observer measured 0.0666 s from the first observed loaded feedback
to flight and 1.9740 s of final dwell, both in simulation time. The
physical recorder measured 1.9848 s of dwell on its wall clock.
Two stationary intervals occurred at the altitude transition and final
stop. Of 101.0 ms stationary, 64.1 ms coincided with STOP confirmation
and 36.9 ms had unknown cause. Shared sweeps took 5.2813 s cumulatively.
There was no starvation. Planning latency does not establish blocked time.

**Overhead and limits.** The additional course subscription recorded
475,415 bytes within the 27 MiB diagnostic trace. The 296 KiB scalar
record contains 1,260 graph samples from 8,363 loaded trajectory samples.
One host rebuild took 1.04 s after shutdown and matched byte for byte.
This measures reduction cost and data volume. A single trial cannot
isolate runtime overhead. Physical clearance and planning-blocked time
remain unavailable. No PostgreSQL writes or schema migrations were added.

**Checks.** All five changed Python files parsed, Pyright returned zero
diagnostics, 81 controller tests and six metric tests passed. The latter
cover wrapped angles, known distances, waiting, empty or gapped traces,
duplicate reports, identity changes, incomplete evidence and outcomes.
Use the checkpoint 5 sourced Noetic environment and system NumPy 1.17.4.
Run tests from `ROS1/tests` and host commands from the repository root.
For another trial create a fresh isolated copy and choose a new output path.

```bash
/usr/bin/python3 -m unittest -b test_occupancy_controller test_ppo_planner.ControllerTests
/usr/bin/python3 -m unittest -b test_run_record
bash ROS1/scripts/run_typecheck.sh
python3 ROS1/tools/run_speed_trial.py astar ROS1/build/metrics-check/astar01 --speed 0.6 --project ROS1/build/metrics-check/Unity
PYTHONPATH=ROS1/package/python python3 ROS1/tools/analyze_run.py ROS1/build/metrics-check/astar01
```

## Checkpoint 5 PPO and speed limits

2026-12-19 · `feat/milestone2` at `baa8fbf` plus local checkpoint 5 edits.
The baseline uses the same 0.6 m/s setting for every planner. The two higher
settings are experimental for PPO. These are single loaded runs in the saved
static scene. They establish feasibility on this machine, without ranking
planners or estimating reliability.

| Trial | Target m/s | Moving m/s | Applied m | Loaded s | Turns >1° | Calls | Max call ms |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| astar06b | 0.6 | 0.5998 | 82.291 | 139.43 | 20 | 37 | 35.49 |
| dstar_lite06b | 0.6 | 0.5999 | 82.327 | 139.45 | 20 | 37 | 41.00 |
| heuristic06b | 0.6 | 0.5999 | 106.007 | 178.91 | 36 | 182 | 0.81 |
| ppo06c | 0.6 | 0.5999 | 94.555 | 159.89 | 389 | 1394 | 4.11 |
| astar12 | 1.2 | 1.1994 | 82.048 | 70.62 | 22 | 40 | 62.62 |
| dstar_lite12 | 1.2 | 1.1990 | 81.972 | 70.54 | 22 | 40 | 77.83 |
| heuristic12 | 1.2 | 1.1994 | 101.377 | 86.73 | 32 | 164 | 1.09 |
| ppo12c | 1.2 | 1.1996 | 95.366 | 81.72 | 280 | 708 | 2.74 |
| astar20 | 2.0 | 1.9975 | 82.694 | 43.60 | 21 | 41 | 63.18 |
| dstar_lite20 | 2.0 | 1.9980 | 82.329 | 43.44 | 22 | 42 | 71.03 |
| heuristic20 | 2.0 | 1.9993 | 101.940 | 53.19 | 24 | 167 | 1.23 |

Every row above passed with all READY calls, zero contacts, detachments,
queue starvation events or rejected commands, under 1 mm final error,
and at least 1.96 s stationary with an empty queue. The planning log
totals matched the final navigation summaries.

**Recommendation.** Keep the model at 0.6 m/s for comparison. The highest
common target demonstrated was 1.2 m/s. Consider training with the current
envelope and a wider speed input only if 2 m/s PPO is required.

Moving speed uses Unity's accumulated distance over simulation intervals
with movement. Loaded wall time includes startup after attachment and final
dwell. Turns count changes between consecutive horizontal commands in a chain.
The independent physical verifier checks contact, attachment, vertical
transitions, final error and stationary STOP dwell. The constant-speed
analyzer also checks packet order, requested speed, reported peak (within
0.001 m/s), sampled peak (within 0.02 m/s), rejection and queue starvation.

**Decision timing.** The PPO log records simulation seconds, measured ROS
position in metres, decision index and heading in radians. At 0.6 m/s the
1,393 decisions had a median interval of 116 ms, median measured displacement
of 6.9 cm and maximum turn of 9.21°. At 1.2 m/s those figures were 707,
115 ms, 13.8 cm and 12°. Each run used one final straight approach.
Planning calls and policy decisions differ.

**Ceiling failure.** The initial `ppo20` timed out 15.33 m from the goal
after 1,130.35 m, with zero starvation. Refilling a short segment sometimes
postponed inference. Median time between distinct decisions was 183 ms.
A regression test reproduced the missed decision. The controller now
uses the last policy decision for scheduling. The corrected `ppo20c`
still circled Warehouse B. It timed out after 1,131.92 m at 2.0000 m/s
moving speed, 31.25 m from the goal. There was no contact or detachment.
Its 5,049 decisions had a median interval of 116 ms and 23.2 cm travel.
All 8,028 planning calls returned READY, with no final approach. ROS
refused eight sweeps. At 497.27 simulated seconds the queue drained at
sequence 14722 and Unity rejected a late continuation (`invalid_chain`,
14724). Movement resumed after STOP. The first missed entrance at about
42 s predates this event. Timeout ended with an empty queue.

The exported map places the loading opening at ROS X=31–37, Y=107.25 m.
At 1.2 m/s PPO turned in near X=33.9. At 2.0 it crossed sideways near
Y=104–105 m. The policy sees the same normalized speed for both, while
distance per turn increases. This is consistent with a control problem
outside training conditions. The trace does not isolate a single cause.
The 30 s stall rule detects staying near one point, so continued circling
can persist until the overall timeout.

**Delays.** Normal `waiting_for_queue` samples include backpressure while
moving. Use Unity starvation counts for actual empty chains. Check
`planning_metrics` for synchronous planner cost, `occupancy_unavailable`
for missing fresh sensing, and `authorization_inputs_expired_during_planning`
or `fresh_stopping_sweep_blocked` for refused movement. The controller
fixtures delayed a plan beyond the 200 ms command deadline with the grid
still fresh, then separately beyond 500 ms. Both required STOP. The latter
resumed at the acknowledged measured pose with a new grid and a fresh sweep.
The earlier [heuristic drain](#checkpoint-4-rule-based-avoidance) was observed
live. Injected delays were tested in fixtures.

**Reproduction.** Use the [speed runner](operations.md#automated-speed-trials).
The ignored evidence root is `ROS1/build/speed-check/`. The isolated Editor
copy used Assets, Packages, ProjectSettings and Library from Unity.
Recreate that copy before using the example path below. The
preliminary `ppo06` passed before the additional deadline guard and decision
logging. The first PPO attempts at 0.6 and 1.2 (`ppo06b`, `ppo12`) passed
before the PPO-only scheduling correction. The grid and heuristic trials
at those settings used unchanged non-PPO logic. Use the table names for
the successful trials. Substitute the planner, directory and target from each row. Use new output paths on rerun.

```bash
python3 ROS1/tools/run_speed_trial.py ppo ROS1/build/speed-check/ppo06c --speed 0.6 --project ROS1/build/speed-check/Unity
python3 ROS1/tools/analyze_planning_trial.py ROS1/build/speed-check/ppo06c
bash ROS1/scripts/run_typecheck.sh
```

Run these selections from `ROS1/tests` with the sourced Noetic workspace,
package Python, endpoint source, `ROS1/tools` and `ROS1/build/ppo-deps` on
`PYTHONPATH`. System NumPy was 1.17.4. All 105 distinct tests passed across
the affected selections and reruns. Pyright returned zero diagnostics.

```bash
/usr/bin/python3 -m unittest -b test_ppo_planner test_occupancy_controller
/usr/bin/python3 -m unittest -b test_occupancy_controller test_ppo_planner.ControllerTests
/usr/bin/python3 -m unittest -b test_ppo_planner
/usr/bin/python3 -m unittest -b test_speed_trial_analysis
```

## Checkpoint 4 rule-based avoidance

2026-12-19 · `feat/milestone2` at `a687ade` plus the local checkpoint 3 and
4 edits. Both loaded runs at 0.6 m/s in the saved scene reached ARRIVED.
Unity and the physical verifier exited 0. The ignored evidence directory is
`ROS1/build/heuristic-check/`. Use **heuristic02** for the final source.
Its recorded runtime hashes matched the working tree and isolated Unity
sources. The first run preceded two defensive checks for an uninitialized
bypass direction added after Pyright diagnostics.

| Observation | heuristic01 | heuristic02 |
| --- | ---: | ---: |
| Applied distance (m) | 90.659 | 101.515 |
| Loaded time including dwell (s) | 153.351 | 171.596 |
| Confirmed stationary dwell (s) | 1.998 | 1.973 |
| READY calls / total | 120 / 120 | 159 / 159 |
| Forward / bypass / alternate side / opening | 30 / 77 / 3 / 10 | 29 / 114 / 4 / 12 |
| Queue starvation events | 0 | 1 |

Both traces had zero contacts, detachments, mixed climbs and unconfirmed
transitions. Final error was below 1 mm with zero speed and an empty queue.
The planning analyzer matched the logged calls to the controller totals.

**Bypass review.** Both traces turned right for 6.75 m at the first barrier,
then steered obliquely back toward the destination. Near ROS Y=94.5 m the
final run moved left to X=33.53 m, advanced 0.25 m, then crossed back to
X=41.29 m. The earlier run passed on the left. Short openings can produce
retracing and different distances. Neither run remained trapped. Bounded
failure and recovery reversals were tested in fixtures.

**Queue review.** On the final run Unity reported command starvation at
sequence 423 near Y=59.834 m. ROS reported repeated `waiting_for_queue`
on planning call 5, then issued STOP 424. Feedback confirmed the stop
before restart 425 at the measured pose. No planner call occurred during
the refill gap. Transport and scheduling contributions remain unresolved.

**Checks.** The three affected Python files parsed, Pyright finished with
zero diagnostics and 53 focused cases passed across the two selections.
Use the same Noetic environment as checkpoint 3 (system NumPy 1.17.4).

```bash
bash ROS1/scripts/run_typecheck.sh
# Sourced Noetic in ROS1/tests
/usr/bin/python3 -m unittest -b test_heuristic_planner test_occupancy_controller.HeuristicControllerTests test_clearance
/usr/bin/python3 -m unittest -b test_heuristic_planner.HeuristicPlannerTests.test_oblique_bypass_slides_along_wall_when_perpendicular_hits_it
```

Used the [checkpoint 3 physical commands](#checkpoint-3-grid-planners)
with `mode=heuristic`, `D="$PWD/ROS1/build/heuristic-check"` and
`out="$D/heuristic01"` then `out="$D/heuristic02"`. Ran
`python3 ROS1/tools/analyze_planning_trial.py "$out"` for each folder.
The isolated Editor copy and temporary runner were removed.

## Checkpoint 3 grid planners

2026-12-19 · `feat/milestone2` base `a687ade` with local checkpoint 3 edits.
Evidence lives under ignored `ROS1/build/grid-check/`. Each run directory
includes source hashes, a patch, configuration, ROS and Unity logs, status
observations and an independent physical trace.

Both runs returned ARRIVED with Unity and verifier exit 0. All movement
commands requested 0.6 m/s. Each trace showed the package attached throughout
travel, zero contact, starvation, mixed climb or unconfirmed transitions,
final error below 1 mm and confirmed STOP at zero speed with an empty queue.

| Measure | A* (`astar01`) | D* Lite (`dstar_lite01`) |
| --- | ---: | ---: |
| READY calls / all calls | 36 / 36 | 36 / 36 |
| Raw → shortened points | 362 → 77 | 362 → 77 |
| Raw → shortened horizontal distance (m) | 83.425 → 82.266 | 83.425 → 82.293 |
| Applied distance including altitude (m) | 82.466 | 82.493 |
| Loaded time including dwell (s) | 139.698 | 139.737 |
| Stationary dwell (s) | 1.985 | 1.968 |
| Total planner time (ms) | 660.096 | 661.671 |
| Of which smoothing (ms) | 2.473 | 2.337 |

Deduplicated `observations.jsonl` by `planner_stats.call`. Point totals
include both ends per call, counting shared boundaries twice. Each run
had 41 shortened horizontal legs including 10 with both X and Y changing.
Endpoints matched across calls and no individual path grew. For example,
A* call 12 kept a right-angle turn at (30.125, 71.625) while shortening
20 points to three. The 0.2 m altitude adjustment is separate. Unity
accumulated travel matched the commanded distance within 1 mm.

The planning log matched the final totals via `summarize_planning` in
`analyze_planning_trial.py`. D* Lite initialized once and changed local
goals 35 times, with no same-goal repair in this run. The local endpoints
differed across runs. One run each cannot establish a speed advantage.

The isolated Unity sources and navigation hashes matched both runs. The
A* dashboard process still used the old reader and logged 30 throttled
warnings about missing `changed_edges`. This affected dashboard diagnostics.
The independent observer recorded the messages. The updated reader accepted
all saved grid statistics from both runs via `decode_object` and
`planner_statistics`. D* Lite used the updated reader live with no such
warnings. The temporary project and trial driver were removed.

**Planner checks.** Both raw searches matched independent Dijkstra costs on
the same swept graph, including 30 seeded rounds of moving starts and edits.
The tests check every raw and shortened leg for clearance, preserve endpoints
and reject length increases. They also cover blocked diagonal corners,
reopening, unreachable goals, repair budgets, rounded feedback and height
changes. Removing the legacy axial route cache initially failed one repeated
turn test (111/112 passed). Restoring that cache for explicit axial callers
fixed it. The seven unchanged clearance tests plus 110 planner/controller
and 22 dashboard tests passed, 139 distinct cases. Ten changed Python files
parsed. Pyright reported zero diagnostics.

**Commands.** Use the [Noetic setup](PLAN.md#verification-procedures) with
`$PWD/ROS1/build/ppo-deps` and `$PWD/ROS1/tools` also on PYTHONPATH.
System NumPy reported 1.17.4.

```bash
# Host root
bash ROS1/scripts/run_typecheck.sh
# Sourced Noetic, from ROS1/tests
/usr/bin/python3 -m unittest -b test_clearance test_local_planner test_dstar_lite test_local_goals test_occupancy_controller
/usr/bin/python3 -m unittest -b test_local_planner test_dstar_lite test_local_goals test_occupancy_controller
/usr/bin/python3 -m unittest -b test_dashboard_metrics test_dashboard_observer
```

**Physical checks.** As in checkpoint 2, a temporary adaptation of
`run_speed_trial.py` used the existing Catkin workspace and an isolated
Unity 6000.6.0f1 copy with the saved scene. It substituted 0.6 m/s in both
the launch and recorded configuration, required recorder ARRIVED and verifier
success, and omitted the legacy ramp analyzer. Entry points below use
`D="$PWD/ROS1/build/grid-check"`, the Editor path from checkpoint 2 and
`mode=astar` or `mode=dstar_lite`. Use separate shells and a fresh output
directory per run.

```bash
out="$D/${mode}01"
roslaunch drone_sorting warehouse.launch algorithm:="$mode" speed:=0.6 dashboard:=true
/usr/bin/python3 ROS1/tools/observe_speed_trial.py "$out/observations.jsonl"
WAREHOUSE_VERIFY_OUTPUT="$out" "$EDITOR" -batchmode -nographics -projectPath "$D/Unity" -executeMethod WarehouseVerification.Begin -logFile "$out/unity.log"
python3 ROS1/tools/verify_warehouse.py "$out/physical.jsonl"
```

## Checkpoint 2 shared motion

2026-12-19 · `feat/milestone2` base `aa31012` with checkpoint 1 and local
checkpoint 2 edits. Evidence is under ignored `ROS1/build/shared-motion/`.
The runtime hashes in `astar01/source-hashes.json` matched the working tree
and the isolated Unity sources. The temporary Editor copy and driver were removed.

**Queue diagnosis.** Matched each first increase in the earlier
`ppo-check/ppo02/physical.jsonl` to sequence, issue time and navigation
updates in `observations.jsonl`. Sequence 16 drained at altitude alignment
before STOP. For the other 30, ROS reported `waiting_for_queue` before the
next command. There were 28 gaps of 78–83 ms and two of 120 ms. The
reported recent planning calls took about 0.9–1.5 ms. The old 25 Hz loop
could skip a refill when another 60 ms piece exceeded the 5 cm budget.
The logs show refill waits and late continuations, without isolating exact
network and frame delays. No new PPO run was used to infer improvement.

**Unity controls.** Unity 6000.6.0f1 compiled the copied project with existing
obsolete API warnings and no compiler errors. `fixture01.log` contains
`WAREHOUSE_SCENE_VALIDATED` and `WAREHOUSE_CONSTANT_MOTION_VALIDATED`, exit 0.
The isolated loaded Play check exercised straight, oblique and diagonal travel
at 2 m/s with a mid-frame turn, duplicate and missing packets, expiry, session,
mixed movement rejection, starvation hold, STOP/restart, vertical motion,
physical wall interception and reset. No ROS launcher ran during the fixture.

**Loaded smoke.** `astar01` ran the saved scene with dashboard enabled and
A* at 2 m/s. Recorder ARRIVED, Unity and verifier exit 0. The 4,256 samples
covered 45.327 s loaded including 1.995 s of stationary acknowledged dwell.
No contact, detachment, combined climb/translation, unconfirmed transition
or starvation. Final goal error below 1 mm, empty queue, actual speed zero.
Of 1,095 consecutive commands, STOPs were 1, 5 and 1095 (startup, altitude,
goal). All 1,092 moves used 2 m/s, connected endpoints and ≤200 ms lifetime.
All moving samples lay on their active commanded segment. Peak sampled
remaining distance was 0.2144 m, maximum four pending pieces. From first to
last moving sample the applied distance divided by elapsed simulation time
was 1.996 m/s, including the altitude STOP. This is one throughput smoke.

The 21 multi-axis sample intervals spanned 21 level turns on an axial route.
Summed sample chords (`distance_m`) measured 86.047 m. Accumulated Unity
displacements (`applied_distance_m`) measured 86.200 m, matching the
commanded path. The updated analyzer was rerun on the saved trace after adding
that field and the session/reset check. ROS reported stale course and grid
after Unity exited, following ARRIVED. No further movement was issued.

**Commands.** From the repository root, the host typecheck passed with zero
diagnostics. Eleven changed Python files parsed. Noetic system NumPy was
1.17.4. In the sourced Noetic environment from [PLAN](PLAN.md#verification-procedures)
also prepend `$PWD/ROS1/build/ppo-deps:$PWD/ROS1/tools` to PYTHONPATH before
entering the tests directory.

```bash
bash ROS1/scripts/run_typecheck.sh
# In sourced Noetic, from ROS1/tests
/usr/bin/python3 -m unittest -b test_clearance test_approved_trajectory test_trajectory_execution test_occupancy_controller test_ppo_planner test_warehouse_launch test_speed_profile
/usr/bin/python3 -m unittest -b test_clearance test_occupancy_controller test_warehouse_trace test_speed_trial_analysis
/usr/bin/python3 -m unittest -b test_warehouse_trace test_speed_trial_analysis
```

First run 134/135 passed. A D* Lite fixture expected a second batch before
acknowledged progress. After correcting its setup and adding narrow-gap
coverage, 83/83 passed. Final affected verifier checks passed 7/7 including
a reset regression. All 143 distinct cases passed across the selections.

For the isolated copy set `D="$PWD/ROS1/build/shared-motion"` and
`EDITOR="$HOME/Unity/Hub/Editor/6000.6.0f1/Editor/Unity"`. Always choose
fresh run directories. The temporary adaptation of `run_speed_trial.py`
used the following entry points with the existing Catkin workspace and
the observer in a separate sourced shell. It checked physical acceptance
and recorder completion without the legacy ramp analyzer.

```bash
WAREHOUSE_VERIFY_OUTPUT="$D/fixture01" "$EDITOR" -batchmode -nographics -projectPath "$D/Unity" -executeMethod WarehouseVerification.ValidateMotion -logFile "$D/fixture01.log"
# Sourced ROS launch and observer, then host Editor and analyzer
roslaunch drone_sorting warehouse.launch algorithm:=astar speed:=2.0 dashboard:=true
/usr/bin/python3 ROS1/tools/observe_speed_trial.py "$D/astar01/observations.jsonl"
WAREHOUSE_VERIFY_OUTPUT="$D/astar01" "$EDITOR" -batchmode -nographics -projectPath "$D/Unity" -executeMethod WarehouseVerification.Begin -logFile "$D/astar01/unity.log"
python3 ROS1/tools/verify_warehouse.py ROS1/build/shared-motion/astar01/physical.jsonl
```

No new full-course PPO, heuristic or D* Lite runs, retraining, camera checks,
remote CI or comparative benchmark in this checkpoint.

## Checkpoint 1 local baselines

2026-12-19 · Linux Noetic Distrobox, Unity 6000.6.0f1 batch mode without graphics,
dashboard enabled. Each attempt used its own graph and Play session on an
isolated copy of the saved warehouse, loaded fixture and `speed:=0.4`.
Source base `aa31012` plus PR #13 `a5af1d0` and local integration fixes.
ROS and Unity model SHA-256 both equal
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.
ONNX Runtime 1.9.0 on Noetic system Python with NumPy 1.17.4 loaded the
39-feature input and single deterministic turn output.

| Evidence directory under `ROS1/build/ppo-check/` | Loaded duration | Travel | Goal error | Executor starvation count |
| --- | ---: | ---: | ---: | ---: |
| astar01 | 239.450 s | 86.200 m | <1 mm | 0 |
| heuristic01 | 269.595 s | 88.700 m | <1 mm | 0 |
| dstar_lite01 | 239.200 s | 86.200 m | <1 mm | 0 |
| ppo02 | 239.564 s | 94.150 m | 21.83 mm | 31 |

All four final runs had matching source manifests (72 files checked against the
working tree), validated scene references, recorder ARRIVED, Unity and verifier
exit 0, no observed contact or detachment and a stopped empty queue at the goal.
Duration includes stopped observation. The axial runs had no multi-axis samples.
For PPO only, `verify_warehouse.py --steering` accepted level diagonals and
found no climbing diagonals. All 3,916 observed steering commands stayed level.
Unity increments `starvation_count` when the pending queue empties with
`actualSpeed > 0.01` m/s. The 31 increments in `ppo02` do not establish
31 planner failures or measure time spent waiting. See the checkpoint 2 timing analysis above.
These single runs used different motion profiles and cannot establish a ranking.

Preliminary `ppo01` passed before the queued-corner fix and is excluded above.
A regression demonstrates that a clear straight chord can miss a blocked bend.
The controller now checks the actual outstanding steering legs and sums their
lengths for timing. Reproduce with the [physical recorder](operations.md)
and fresh output folders. The Linux trials used a temporary adaptation of
`run_speed_trial.py` at 0.4 m/s with the physical verifier only, no ramp analyzer.

Noetic buffered unittest modules under `ROS1/tests` covered `test_ppo_planner`,
`test_occupancy_controller`, `test_warehouse_launch`, `test_warehouse_trace`,
`test_approved_trajectory` and `test_trajectory_execution` (117 passed).
After the corner correction the affected PPO, controller and execution modules
passed 96 tests including the added regression. Pyright passed with zero
diagnostics, 13 Python files parsed, Catkin rebuilt and Unity compiled.
Both new shell helpers passed Bash syntax checks. Windows Docker, training,
camera smoke, GitHub Actions and higher PPO speeds were not exercised here.

## PPO steering live runs — 2026-12-19

The following evidence was reported by [PR #13](https://github.com/Dzzz83/DroneSortingProject/pull/13)
at `a5af1d0` before local integration. Windows 11 host, ROS Noetic in Docker (`ROS1/docker`), Unity 6000.6.0f1 in batch mode, loaded
fixture, default start and goal. One row per run; the last used the final code and image:

| Run | Speed | Result | Time | Distance | Contacts | Goal error |
|---|---|---|---|---|---|---|
| A* (`ramped`) | 0.4 m/s | ARRIVED | 239.3 s | 86.2 m | 0 | 0.000 m |
| PPO | 0.4 m/s | ARRIVED | 239.7 s | 94.2 m | 0 | 0.012 m |
| PPO | 0.4 m/s | ARRIVED | 239.8 s | 94.2 m | 0 | 0.018 m |
| PPO | 0.6 m/s | ARRIVED | 173.7 s | 94.5 m | 0 | 0.000 m |
| PPO | 0.4 m/s | ARRIVED | 239.7 s | 94.2 m | 0 | 0.012 m |

PPO traces were checked with `verify_warehouse.py --steering`. They fail the default
one-axis rule by design. At 0.6 m/s Unity counted 343 moments with an empty movement
queue (21 and 26 at 0.4 m/s, 0 for A*), so 0.4 m/s is the smoother setting.

A first PPO attempt never moved. The policy had been trained for a 1.55 x 1.40 m
box with 0.47 m above, measured in Edit mode without the rotor and fitting colliders added at
Play. The live box is 1.58 x 1.58 m with 0.772 m above, so the planner refused it. The same
policy was rechecked with the live box rather than retrained. The controller now keeps
reporting the refusal instead of `geometry_unavailable`.

Offline (`fly_course.py`, live box, 120 random trips from Warehouse A to B, seed 4,
0.4 m/s, constant profile for all planners): PPO, A* and D* Lite arrived on 120, the
heuristic on 97. On the 97 shared trips PPO averaged 248 s / 99.2 m, A* and D* Lite
223 s / 86.8 m, the heuristic 239 s / 91.4 m. PPO also arrived on 120 of 120 at 0.3 and
0.6 m/s. These trips use the one building layout the checkpoint was selected on; other
layouts, moving obstacles and live repeatability beyond these runs are untested.

341 Noetic tests passed in the container, and Pyright 1.1.414 reported 0 errors. `WarehouseVerification.Smoke` cannot pass
on its own: the code that wrote its `camera.json` was removed in `fdbd21f`. With a placeholder file its
protocol, attachment, release and reset checks passed, including the steering rules; no
camera was checked.

## Latest manual planning comparison — 2026-12-14

The user's manual A*, D* Lite and heuristic runs all logged ARRIVED. The
[comparison report](planning-comparison.md#latest-manual-comparison--2026-12-14)
owns full results and raw log locations. A* used 773.943 ms across 65 planning
calls; D* Lite used 715.588 ms across 58 calls, 7.54% less total time. D* Lite's
average call was 3.62% slower. All calls were READY, consecutive call numbers
were checked, and controller records matched `rosout.log` for each run.

A*/D* Lite launch logs both used `speed:=2.0 dashboard:=true`. Their intervals
from first MOVING to ARRIVED log were 131.916/127.235 s. These are controller-log
intervals, not independently verified loaded durations or stopped-arrival dwell.
No physical acceptance, cumulative-status cross-check or same-run hash validation
was performed for these manual sessions. The earlier accepted trials below
remain separate. No new runtime checks or navigation sessions ran for this
documentation update; a single pair does not establish a reliable ranking.

## Longer safe heuristic legs — 2026-12-14

The heuristic now extends forward legs up to 4 m within current observed loaded
clearance and the destination. The 0.25 m increment remains the short forward
probe and lateral bypass step. Opening/divergence exits can extend forward;
lateral decisions remain short. Shared controller/STOP/speed safeguards, A*/D*
Lite sources and the saved scene are unchanged.

107 focused Noetic tests passed: 88 heuristic/planner-clearance/controller/speed/
trajectory/launch checks, followed by 19 heuristic controller checks. New cases
cover destination limits, both horizontal axes/signs, observation bounds, loaded
geometry, occupied/unknown cells between clear endpoints, opening/divergence
exits, and short ramped commands with stale-input stopping. ROS system Python
NumPy was 1.17.4; required Pyright reported zero errors/warnings. Three affected
Python files parsed. The focused same-agent code review found no further issues.

One physical attempt ran on the **current staggered/right-side cargo layout**
with real fixture-attached load, `algorithm:=heuristic speed:=2.0 dashboard:=true`.
Evidence: `ROS1/build/milestone2/heuristic-long-legs/heuristic02/`.

| Measurement | Result |
| --- | --- |
| Recorder / Unity / physical analyzer / speed analyzer | ARRIVED / exit 0 / exit 0 / exit 0 |
| Loaded duration, including stopped arrival dwell | 167.494 s |
| Sampled travel distance | 88.700 m |
| Peak executor / sampled simulation speed | 1.643 / 1.638 m/s |
| Contacts / detachment / multi-axis samples | 0 / 0 / 0 |
| Buffer underruns / executor rejections / profile violations | 0 / 0 / 0 |
| Final queue / motion | Empty / stopped |

Recorded commands included 2.25 m straight travel between STOPs, demonstrating
that forward motion is no longer forced to stop every 0.25 m. Runtime/config/scene
hashes matched the checkout after the run; the saved scene matched its pretrial
copy. Unity reported zero console errors and no compilation failure during Play.
Irregular Editor wall-clock sampling produced an apparent 4.745 m/s peak; the
executor and simulation-clock speeds above are the relevant movement measures.

`heuristic01/` in the same root preserves a startup-only failure: Unity exited
before creating a physical trace, and both analyzers failed on that missing file.
It is not a navigation attempt or pass. The retry began after all first-attempt
processes had exited. No startup cause was established.

This is one accepted run, not repeatability or a matched timing comparison with
the earlier 310.600 s / 0.548 m/s heuristic result on the original layout. Short
bypasses still limit speed. No new A*/D* Lite trials or pickup/place ran.
Task-owned ROS/observer processes exited; ports 11311, 10000 and 10002 were closed.
The saved warehouse Editor was reopened for the user after the recorded trial.

## Right-side cargo relocation — 2026-12-14

After the first staggered arrangement, the user's manual screenshot showed the
heuristic following the open right corridor. No independent trace or timing
summary was supplied for that manual run. The user requested moving unused
obstacles to the right, with no tests or demos, followed by a dashboard-map update.

The existing parked forklift visual root moved from Unity `(14,0,77)` to
`(43,0,87)`; its collision proxy received the same `(29,0,10)` translation.
The palletised cargo and supporting pallet objects around Unity `(15,0,99)` moved
`(30,0,0)`, ending around `(45,0,99)`. Coordinates are metres, Y up. All 20 visual
and collision transforms moved together. The focused scene-diff review found
21 changed serialized lines, all existing transform positions/position overrides.
No objects, collider dimensions, planner settings or start/goal markers changed.

The intended spaces beside neighboring groups are approximately 4.4 and 5.2 m
wide, based on collider footprints. **At relocation, no loaded-clearance or
navigation test ran**, as requested. The earlier eight-leg check below covers only
the first staggered arrangement and must not be reused for the right-side layout.

Both dashboard exports were then regenerated from the saved scene and confirmed
byte-identical valid JSON. Revision:
`6c245f8733cf1829b7eb3552be6f8a765aaadb7de97cf3dd78ae25b4d1169b12`.
The temporary relocation script was removed. The scene restore point is ignored
at `ROS1/build/milestone2/course-layout/TwoWarehouseDelivery.before-right-cargo.unity`.
The later longer-leg heuristic trial above passed on this layout. Historical
accepted runs below refer to the original arrangement, before both scene edits.

## Staggered yard layout — 2026-12-14

The existing yard cargo was rearranged to make the middle course more demanding.
No obstacles were added. The three group positions below are **Unity (X,Y,Z)
metres, Y up**, not ROS coordinates:

| Existing group | Previous position | New position |
| --- | --- | --- |
| Cargo group A | (32, 0, 80) | (35, 0, 76) |
| Cargo group B | (40, 0, 94) | (31, 0, 87) |
| Tall box stack | (19.5, 1.8, 99) | (36, 1.8, 98) |

The tall stack's twelve decorative seams moved with it. The scene diff contains
only these 15 position changes; object identities, dimensions, collider settings,
materials, start/goal, drone and navigation settings are unchanged. Both existing
dashboard-map exports were regenerated and match byte-for-byte. Their structured
diff changes only the five moved collider footprints and layout revision.

Checks ran in Unity 6000.6.0f1 **Edit mode only**. Saved scene references passed
`WarehouseVerification.ValidateScene()`. Nine loaded-envelope positions and eight
axial BoxCast legs through a zigzag corridor were clear against actual colliders.
The conservative box is 3.16 m wide and 2.272 m high, including the unchanged
0.25 m margin, derived from the previous run's loaded geometry at 2.8 m root
altitude. This checks available physical space; it does not establish that either
planner will select that corridor or successfully complete the revised course.

The scene is saved and clean; Unity reported zero console errors and no
compilation failure. The focused self-review checked placement, decorative seams,
unchanged collider/reference data, dashboard exports and documentation. Final
whitespace checks passed. No persistent C# or Python source changed for this task;
temporary edit/inspection scripts were removed. The scene restore point, Editor
log and clearance result remain local/ignored in
`ROS1/build/milestone2/course-layout/`.

**No Play session, ROS launch, navigation demo or comparison trial ran.** All
physical results below and in [planning comparison](planning-comparison.md) refer
to the previous obstacle arrangement. The new layout awaits an authorized run.

## Planning-time comparison — 2026-12-14

The [planning comparison](planning-comparison.md) records the authorized pair of
fresh ROS/Unity warehouse runs with `speed:=2.0 dashboard:=true`. Both passed
physical and speed-profile acceptance on matching runtime sources. Each made 53
planning calls, all READY: A* used 742.103 ms total (14.002 ms average, 59.627 ms
maximum); D* Lite used 735.257 ms (13.873 ms average, 26.473 ms maximum). D* Lite's
total was 0.92% lower, too small a difference in one pair to establish a reliable
speed advantage. The timing includes complete local-goal planner calls, including
D* Lite synchronization and repair; it is not isolated search CPU time.

Evidence is under `ROS1/build/milestone2/planning-comparison/astar01/` and
`dstar01/`, with `planning-summary.json` per run and a shared `comparison.json`.
Per-call ROS logs matched final cumulative controller totals. Both had no
contact/detachment/multi-axis samples, stopped/empty arrival, zero underruns and
no executor/profile violations. All analyzers and Unity exited zero. Loaded
durations were 122.373 / 122.308 s; sampled distance was 83.700 m each.

All 49 affected Noetic controller/summary/launch tests passed; required Pyright
had zero errors/warnings; all four changed/new Python files parsed. Same-agent
focused self-review, whitespace and local-link checks passed. No C#/scene change
or full-suite rerun was needed for this measurement-only task. Task-owned
processes exited; ports 11311, 10000 and 10002 were checked closed. See the linked
report for the measurement boundary, commands and comparison limits.

## Smooth speed ceiling — implemented and accepted, 2026-12-14

The user requested smooth movement up to 2 m/s and one successful loaded run for
A*, heuristic and D* Lite, with the dashboard. **All three final runs passed both
physical and speed-profile acceptance on the same runtime source and tuning.**
Each used `speed:=2.0 dashboard:=true`, a fresh graph/Play session, real fixture
attachment, the saved scene and existing start/goal/tolerances. No pickup/place
was attempted. The default remains 0.4 m/s; 2 m/s is a ceiling, not a required
cruise speed. The older repeated comparison campaign remains deferred.

Evidence is local/ignored under `ROS1/build/milestone2/speed-profile/`:

| Algorithm / final run | Loaded duration | Sampled distance | Peak executor speed | Peak sampled simulation speed |
| --- | --- | --- | --- | --- |
| A* / astar13 | 122.358 s | 83.700 m | 1.731 m/s | 1.723 m/s |
| Heuristic / heuristic02 | 310.600 s | 77.700 m | 0.548 m/s | 0.544 m/s |
| D* Lite / dstar01 | 122.187 s | 83.700 m | 1.727 m/s | 1.725 m/s |

All had recorder ARRIVED, Unity exit 0, physical analyzer exit 0, speed analyzer
exit 0, zero contact/detachment/multi-axis samples, zero buffer underruns, no
executor rejections, and no recorded profile continuity/axis/sequence violations.
Each ended at ROS `(34,119.5,2.7999999523)`, stopped with an empty queue for the
required dwell; goal error was about 0.000000048 m from float32 altitude. Physical
sample counts were 8,948 / 23,455 / 9,174 respectively. Source hashes matched the
checkout and each other after all runs; `completion.json` records this check.

These runs predate the longer-leg heuristic improvement recorded above.
Short legs limit attainable speed. The heuristic then deliberately chose 0.25 m
steps and must normally accelerate/brake within each one, giving a roughly
0.548 m/s peak. Its new run took longer than the older 234.562 s constant-speed
example below. Increasing a ceiling does not remove this planner limitation.
The current controller accepts a step up to 0.5 m, but no new physical trial with
that setting has run. A larger step could reduce repeated stops; continuous
movement between safe aligned steps is another possible improvement. See
[operations](operations.md#runtime-output) for the current tuning limits. Under
the configured acceleration/braking, reaching 2 m/s from rest and returning to
rest needs about 3.33 m of straight travel, before timing/clearance allowances.
That is a calculated profile requirement, not an observed 2 m/s run; even a
0.5 m step would remain too short to reach that ceiling from rest.
These are single accepted runs, not a repeated performance ranking, a guarantee
of continuous 2 m/s, or a CPU-planning benchmark.

### Implementation and measured timing

ROS chooses bounded acceleration/cruise/braking pieces; Unity integrates the
explicit `linear_speed_v1` profile and checks every applied collider sweep. Normal
acceleration is at most +1 m/s² and braking at most -1.5 m/s². Turns and reversals
still need matching STOP/empty confirmation. Missing continuation, expiry, invalid
input, stale observations or attachment loss still cancel immediately. Profile
support is explicit; older constant-speed callers retain their behavior.

Movement supply now uses pieces up to 20 ms at a 50 Hz refill cadence, with a
24 cm frontier and at most 120 ms queued execution. An 80 ms delivery/frame reserve
fits inside the unchanged 200 ms lifetime; plan/observation ages and the loaded
clearance margin remain unchanged. Fresh evidence covers the normal slowing sweep.
Routes retain their braking endpoints instead of being replaced mid-ramp. Tiny
phase transitions that collapse in float32 are skipped by cruising or braking
slightly more gently while preserving real start speed and the exact endpoint.

A focused course-sized map reproduction initially cost about 95 ms per remembered
map read. An immutable dense memory cache reduced that read to under 1 microsecond;
removing per-capture Python cell allocations eliminated another command-loop cost.
The owned TCP adapter disables small-packet batching and re-arms prompt Linux
feedback acknowledgements. In the astar09 diagnosis, recorded feedback receive
age had median 0.95 ms, p95 1.55 ms and maximum 6.39 ms. Those figures are that
trace's observations, not whole-run timing guarantees. Planning remains synchronous;
no separate planner worker was needed for the final accepted runs.

Speed is checked against the Unity simulation clock as well as reported executor
speed. The Editor recorder's irregular wall-clock sampling produces short apparent
speed spikes (roughly 4 m/s in the final A*/D* traces) despite simulation-speed
peaks below 1.73 m/s. The analyzer reports both quantities rather than smoothing
away that measurement limitation. Maximum physical sample gaps were about
0.99 / 1.05 / 1.08 s, including startup; no continuous independent acceleration
or clearance measurement is claimed. The recording spectator retains its 25 m
far clip to reduce rendering load; this affects the view, not occupancy or physics.
Longer render distances have not been measured in these acceptance runs.

### Checks and retained attempts

- Complete final Noetic suite: **290 tests passed**, buffered unittest with ROS
  `/usr/bin/python3`, prepared workspace paths and NumPy 1.17.4.
- Required Pyright after the final runtime Python repair: **0 errors, 0 warnings**.
- Catkin rebuilt successfully for launch/endpoint integration. Unity 6000.6.0f1
  compiled the executor/recorder; the focused final smoke passed ramp integration,
  exact endpoints, physical sweeps, STOP, expiry and missing-continuation recovery.
- The focused self-review checked shared ROS/Unity profile assumptions, queue
  execution time, stream mutation ordering, immutable map replacement/reset,
  float32 phase boundaries, safe recovery and evidence interpretation. Concrete
  fixes were inspected and the affected checks rerun; no separate reviewer ran.
- All 13 changed/new Python files parsed; all 50 local documentation links/anchors
  and final whitespace checks passed. No shell source changed. No player build, CI run or
  autonomous pickup/place acceptance is claimed.

astar01–05 were stopped as unsuccessful development attempts. astar06 and astar07
arrived but failed smoothness; astar08 arrived with underruns; astar09 arrived but
failed combined analysis (an underrun and a coarse sample spanning a turn). astar10
and astar11 passed their then-current physical/smoothness checks but were superseded
by shared changes. heuristic01 arrived collision-free but had a late expiry stop;
astar12 arrived but had expiry and a float32-collapsed axial transition. These
remain separate evidence folders and are not counted as final accepted samples.
Physical recording was refined to each available frame rather than relaxing the
axial requirement. The final same-source set is astar13/heuristic02/dstar01.

Unity logs retain existing asset/rendering warnings and shutdown native
JobTempAlloc allocation warnings. No engine/cache repair was attempted or claimed.
Task-owned ROS, observer and Editor processes exited after the final run; ports
11311, 10000 and 10002 were checked closed. All raw evidence remains local/ignored.


## Recorded runtime comparison — 2026-12-14

These are three separate successful loaded A-to-B runs in the saved scene at the
configured 0.4 m/s speed. Durations use the independent physical analyzer's window
from first observed attachment through the final stopped observation. They include
travel, holds and STOP handshakes; they are not measurements of planner CPU time.

| Algorithm | Evidence under ROS1/build/milestone2/ | Loaded duration | Sampled distance |
| --- | --- | --- | --- |
| Heuristic | comparison-v2/heuristic01/ | 234.562 s | 77.589 m |
| A* | run04/ | 308.981 s | 83.692 m |
| D* Lite, repaired | dstar02/ | 311.055 s | 83.693 m |

All three traces were accepted, with zero contact/detachment/multi-axis samples
and a stopped, empty queue at arrival. Heuristic took 74.419 s (24.1%) less time
than A* and 76.493 s (24.6%) less than D* Lite in these examples. It also travelled
about 6.10 m less; route length explains part, not necessarily all, of the time
difference. D* Lite took 2.074 s (0.7%) longer than A*, with nearly identical
sampled distance.

This establishes the observed durations, not a reliable algorithm ranking. There
is only one accepted example per algorithm here, collected separately and at
different development checkpoints. Failed/interrupted attempts remain recorded
below and are not represented as successful samples. No matched repeated trial
set, variance estimate or comparable CPU-planning benchmark was completed. D*
Lite's intended search-reuse benefit has not established a whole-run speedup.
This comparison reuses existing traces; no extra simulation runs were started.

## D* Lite route-reanchor repair — accepted rerun

The rounded-feedback regression was reproduced before the repair: both positive
and negative 1 micrometre cross-track offsets returned a two-axis cached leg.
`DStarLite._remaining_route` now reuses a route only if every leg from the actual
confirmed position is exactly axial and swept-clear. Otherwise existing connector
construction rebuilds and clearance-checks the route from that position. It keeps
incremental search costs; controller one-axis validation and tolerances are unchanged.

Verification of the repair:

- All **67 affected Noetic tests passed** (D* Lite, controller, A*, local goals and
  launch), including the new positive/negative rounding regression. The complete
  265-test suite below is earlier evidence, not a full rerun of the repair.
- Required Pyright: **0 errors, 0 warnings**. Both changed Python files parsed.
- Replaying dstar01's original poses/occupancy produced valid axial routes after
  the fix; saved separately in `ROS1/build/milestone2/dstar-repair-replay.json`.
- The focused self-review checked the fallback's clearance and exact-axis checks,
  preserved search state and unchanged controller safeguards; document/link and
  whitespace checks passed. No Unity/scene/configuration change or new build was
  needed for this Python-only repair in the existing source-linked workspace.

**Fresh ROS/Unity rerun dstar02 passed.** Evidence under
`ROS1/build/milestone2/dstar02/` contains source snapshot/hashes, frozen tuning,
physical/navigation/occupancy records, logs, `summary.json`, `results.json` and
`repair-verification.json`. Source hashes matched after the run. The failed
dstar01 folder remains unchanged.

| Independent physical observation | Result |
| --- | --- |
| Unity recorder / analyzer | ARRIVED / accepted=true; both exit 0 |
| Physical samples | 3,105 |
| Loaded recording duration, including final stopped observation | 311.055 s |
| Sampled travel distance | 83.693 m |
| Final ROS position | (34, 119.493362, 2.79999995) m |
| Goal error | 0.006638 m |
| Contact / detachment / multi-axis samples | 0 / 0 / 0 |
| Final executor state | stopped, empty queue |
| Recorded non_axial_route holds | 0 |

Unity console/compiler checks reported zero errors during the run. The recorder
confirmed arrival with attachment and stopped/empty queue for its required dwell.
Task-owned Editor/observer/ROS exited; ports 11311 and 10000 were confirmed closed.
This establishes one loaded A-to-B pass after the repair. It does not establish
repeatability, comparative efficiency, continuous minimum clearance or autonomous
pickup/place. No further comparison campaign was started.

## First D* Lite physical attempt — failed, 2026-12-13

The user authorized one ROS/Unity run after the implementation checks. Evidence:
`ROS1/build/milestone2/dstar01/`, including source snapshot/hashes, configuration,
physical trace, navigation/occupancy records, Unity/ROS logs, `summary.json`,
`results.json`, `diagnosis.json` and `reanchor-probe.json`. Source hashes still
matched after the run. The saved course and tuning were not changed.

| Independent physical observation | Result |
| --- | --- |
| Analyzer accepted | false; exit 1 |
| Recorded physical samples | 2,138 |
| Loaded recording duration | 213.692 s, including the stalled observation period |
| Sampled travel distance | 25.837 m |
| Final ROS position | (34.125, 75.512001, 2.79999995) m |
| Remaining goal error | 43.988 m |
| Contact / detachment / multi-axis samples | 0 / 0 / 0 |
| Final executor state | stopped, empty queue |

The first persistent `non_axial_route` hold occurred at 78.375 s on the navigation
run clock, immediately after a turn STOP/reanchor. The pre-STOP command Y was
75.51200000000097; feedback Y was 75.51200103759766, a difference of about 1.04
micrometres. The drone remained safely stopped. The agent ended this stalled
attempt before the configured timeout; this is not an arrival or timeout pass.
Unity exited 1 by explicit request. The independent analyzer rejected the trace.

A focused replay using these poses, captured local occupancy and the normal
local-goal selector reproduced a READY path whose first leg changed X and Y.
`DStarLite._remaining_route` accepts the tiny cross-track discrepancy within its
1e-5 m proximity tolerance but inserts the actual start ahead of cached vertices
on the old line. `axial_direction` requires exactly one changing coordinate and
correctly rejects that leg. The live cached route was not itself logged, so the
replay establishes this defect and its consistency with the observed transition,
rather than a byte-for-byte reconstruction of all live planner state.

No production code or tuning was changed during the first run/report task. The
defect was unfixed at that checkpoint; the subsequent repair and regression are
recorded above. Do not count this failed run toward successful or comparative trials. Unity reported zero console
errors/compilation failure. Task-owned Editor, observer and ROS graph stopped;
ports 11311 and 10000 were confirmed closed.

## D* Lite integration — 2026-12-13

The third startup value `algorithm:=dstar_lite` is implemented. A* stays the
default; the existing launcher forwards selection, speed and optional dashboard.
D* Lite performs incremental fixed-height graph repair under full loaded clearance,
with the same local-goal scoring as A*. It does not invoke A* or fall back to it.

Executed checks:

- Final complete Noetic suite: **265 tests passed**, using buffered unittest and
  ROS `/usr/bin/python3`; NumPy 1.17.4 was verified in that interpreter. After the
  final controller type-narrowing guard, all **33 affected controller/launch tests
  passed**. The complete suite was not repeated after that guard.
- Final required Pyright: **0 errors, 0 warnings**.
- Catkin rebuilt successfully in the existing prepared workspace. New Python
  modules are included by the existing mapping package; no new node is installed.
- Changed Python parsed, and documentation link/anchor and whitespace checks
  passed. No shell, Unity C# or serialized scene changes were made.

New tests compare route reachability/cost on centered grid endpoints with an
independent BFS using the same loaded-edge geometry, including deterministic
random obstacle changes, moving starts, blocked/reopened edges, unknown cells,
changed bounds and off-root loaded clearance. Other cases cover off-grid axial
connectors, unchanged-map search reuse without a cached route, exact-goal/altitude
resets, shared budget exhaustion/resumption, intermediate-goal retention and
controller STOP, stale data, load/geometry, attachment and arrival boundaries.
Observer checks retain optional statistics and accept legacy status without them.

Initial runs exposed controller-fixture setup assumptions and introduced typing
diagnostics; these were corrected before the successful results above. The focused
self-review added explicit reset reasons and reduced temporary map-diff memory;
relevant checks were rerun after those fixes. Existing physical evidence below
belongs to A*/heuristic and cannot establish a D* Lite pass.

At this integration checkpoint physical acceptance had not been established.
The subsequent failed attempt and repaired dstar02 pass are recorded above; no
matched performance trial is established. Queue repairs are bounded, but full
snapshot comparison, clearance,
local-goal selection and route extraction still cost work. No speedup, shorter
travel, whole-cycle latency bound or repeatability is claimed.

## Selectable algorithm integration — implementation complete, evaluation deferred

A* and heuristic are selectable at startup; the default remains A*. The heuristic
uses fresh loaded corridors, latched axial bypasses, goal-directed lateral
preference and bounded physical-progress recovery without A* fallback.

**comparison-v2/heuristic01 passed in ROS/Unity:** ARRIVED and analyzer accepted=true.
2,341 physical samples, 77.589 m travel, 234.562 s including stopped observation,
8.53 mm goal error, zero contact/detachment/multi-axis samples, stopped with empty
queue. This is one heuristic pass, not the completed three-per-algorithm comparison.
heuristic02 was interrupted at the user's request. No new paired A* trial ran.
Historical run04 does not establish comparative performance against this run.

Checks: complete suite passed 230 Noetic tests before the last two refinements;
25 affected heuristic/controller/launch tests passed afterward. Final Pyright
reported zero errors/warnings. Catkin rebuilt; earlier parse/whitespace checks
passed. No Unity C#/scene changes were made for this integration.

Exploratory root heuristic01 safely failed no-progress. Its recovery counter
accumulated across successful earlier progress; recovery attempts now reset only
on new best physical goal-distance credit. diagnostic/heuristic01 was superseded.
comparison/heuristic01 was superseded after the trace showed long bypass detours
away from the goal: when both lateral corridors are safe, the new preference
reduces cross-track error; aligned ties retain RIGHT. Regression tests cover these
adaptations. Superseded/interrupted attempts are not passes.

All new evidence is local/ignored under ROS1/build/milestone2/. comparison-v2 has
source hashes, scene/environment identity, per-run tuning, independent physical
traces, navigation/occupancy timing records and logs. Reproduction drivers have
fixed output roots; preserve existing directories when continuing. Remaining
matched trials and metric aggregation are deferred by the user (2026-12-13).
No further tests or runs are requested now; do not resume automatically. This
deferral does not establish repeatability or comparative performance. Task-owned
services stopped.

## Earlier cleanup checkpoint — 2026-12-13

Cleanup and occupancy migration are implemented locally on `feat/milestone2`.
The loaded A-to-B milestone passed once in ROS Noetic + Unity 6000.6.0f1 in the
actual saved `TwoWarehouseDelivery` scene. Cleanup wrap-up checks and the focused self-review are complete. No autonomous pickup/drop-off, force-flight,
dynamic-obstacle or repeatability acceptance is claimed.

## Loaded navigation — run04

Evidence is local/ignored under `ROS1/build/milestone2/run04/`, with the Unity log
under `ROS1/build/milestone2/verification/run04-unity.log`. The verifier starts at
the saved root with a real package attached by premeasurement fixture setup.
ROS receives local collider occupancy and chooses the route; no diagnostic route
or manual intervention supplies navigation.

| Independent physical result | Measured value |
| --- | --- |
| Physical samples | 3,081 |
| Attached measurement duration, including final stopped observation | 308.981 s |
| Travel distance from sampled physical positions | 83.692 m |
| Start, ROS metres | (34, 50, 3) |
| Final, ROS metres | (34, 119.492302, 2.79999995) |
| Error from goal (34, 119.5, 2.8) | 0.007698 m |
| Reported contact samples | 0 |
| Detachment samples after attachment | 0 |
| Multi-axis sampled displacements above 1e-5 m | 0 |
| Final executor state | stopped, empty queue |
| Independent result / analyzer | ARRIVED / accepted=true |

`summary.json` was generated with `ROS1/tools/verify_warehouse.py`. Its exit code
is zero only when the physical trace passes its acceptance conditions. This is
one loaded-navigation run, not autonomous discovery/grasp/placement. Minimum
continuous clearance was not independently reduced to a scalar; the controller
checks its margin-expanded loaded envelope against fresh occupancy and Unity
independently checks physical collider sweeps/contact.

A separate 15-second transport sample during run04 recorded 138 captures, median
receive age 0.01064 s, maximum 0.05322 s and maximum receive gap 0.15752 s.
This sample is not a whole-run timing guarantee. Raw sample, observer output and
physical trace remain in the run directory.

## Preserved camera, package and protocol smoke — smoke03

`ROS1/build/milestone2/smoke03/` records a passing rendered-Editor smoke with an
endpoint-only ROS graph and no movement controller. `result.txt` reports:

- Saved scene references valid and real fixture attachment established.
- Synchronized 800 × 600 RGB8, metric depth, intrinsics and camera pose passed
  production frame validation. Recorded payloads were 1,440,000 RGB bytes and
  1,920,000 depth bytes; observed age was 0.2145 s.
- Unity rejected wrong-session and diagonal motion. A valid axial restart queued
  one segment; expiration prevented that segment from moving the drone.
- Real release restored package gravity/nonkinematic state; physical reset
  retired ownership and incremented reset identity.
- A real Unity snapshot decoded in ROS as 24,576 cells and 23 assembly boxes.

This does not establish YOLO inference, stable grasp localization or physical
placement in B. Normal HDRP camera acquisition requires a rendered Game view.

## Failed attempts and fixes

Keep these attempts under the new milestone root; do not count them as passes.

- `run01`: fixture positioned the package before jaw closure and gravity let it
  fall during the wait. Corrected order closes jaws, then positions/attaches the
  package before measurement.
- Initial scene validation detected a saved reference to the retired obstacle
  sensor. Removed its MonoBehaviour and prefab-added-component reference, along
  with the disabled hard-coded flight component.
- `run02`: timestamp sampling before lock acquisition caused repeated feedback
  holds. Clock sampling moved inside the lock. Snapshot ingestion was reduced
  from per-cell NumPy/Python conversion to bulk index/state replacement.
- `run03`: reached B without reported contact but failed exact arrival and timed
  out. A recorded grid showed the B goal free. Reproduction exposed the tiny
  difference between applied float32 height 2.79999995 and goal 2.8: an axial
  connector treated it as a vertical change. Fixed-height goals now retain the
  applied altitude within 1e-5 m; a regression test protects that case.
- `smoke01`: batch mode lacked a normal Game-camera render opportunity, so camera
  acquisition timed out. `smoke02` reused the endpoint graph and did not produce
  frames. Fresh graph plus rendered Editor/Game view passed as `smoke03`.

## Checks

The following checks actually ran:

- Complete surviving suite: **217 Noetic tests passed without skips** at the
  start of wrap-up. A later **71-test affected selection passed** after splitting
  geometry/load STOP regressions and removing unused legacy mission publications.
  The full suite was not rerun after those final changes.
- Required final Pyright: **0 errors, 0 warnings**.
- Catkin rebuilt successfully with the retired nodes, native ray extension and
  unused nav_msgs dependency removed.
- Unity 6000.6.0f1 final compilation completed with `failed=false`, no compiler
  errors, and console ground truth reported zero errors. Saved scene validation
  passed, the scene remained clean, and the sole enabled build scene is
  `TwoWarehouseDelivery`. The stale template default scene was corrected too.
- New `WarehouseVerification.ValidateOccupancy()` ran the production cell query
  in an isolated unsaved scene. Empty space, self exclusion, trigger exclusion,
  external package interior, a 1 cm wall crossing a cell edge, an outside-boundary
  control, convex closed-mesh interior and nonconvex mesh surface controls passed.
  A wholly enclosed cell inside a nonconvex cube mesh was **free**: nonconvex
  triangle meshes are surfaces in this interface, not filled solid volumes.
- Dashboard JavaScript render check passed (`node --test
  ROS1/tests/test_dashboard_render.mjs`).
- All 23 changed/new Python files parsed; all four affected shell scripts passed
  `bash -n`. Deleted Unity GUIDs have no surviving serialized/source references.
  All 40 local Markdown links/heading anchors across 13 current documents and
  final whitespace checks passed.

The first wrap-up test invocation incorrectly replaced ROS's PYTHONPATH and
selected a nonexistent HTTP module; it failed import discovery. The corrected
Noetic environment preserved ROS paths and produced the successful results above.

The Editor log `verification/final-unity.log` also contains one non-fatal native
asset-cache allocator error during `AssetDatabase.GetDependencies`, with a stack
through UDS/artifact dependency loading. The query returned 335 dependencies;
subsequent scene/occupancy controls and console checks passed. No engine/cache
repair was attempted or claimed. Existing obsolete-API warnings remain.

The physical run04 and rendered smoke03 results above are **reused evidence**.
Final changes add assembly-transition stopping and remove unused publications;
fixed-assembly route calculations and collider-query semantics are preserved.
No new full flight, rendered camera run, GitHub Actions job or player build was
performed at wrap-up.

From the root in sourced Noetic, keep the package, tools, tests and existing
endpoint source on PYTHONPATH; use ROS `/usr/bin/python3` with NumPy:

```bash
/usr/bin/python3 -m unittest discover -s ROS1/tests -b
```

From the host root, `bash ROS1/scripts/run_typecheck.sh` enters the configured
Noetic environment. Build/physical recording commands are in [README](../README.md)
and [operations](operations.md). No GitHub Actions result or player build was
observed during this task.

## Supported boundaries and later verification

The cleanup self-review is complete. Load or geometry changes now clear the route,
issue STOP, wait for matching stopped feedback, reanchor at the confirmed position
and then replan. Independent regressions cover changed boxes and changed load
with identical boxes. This does not establish the later pickup/place workflow.

Occupancy follows physical collider semantics. Box and convex mesh interiors are
occupied; arbitrary nonconvex mesh interiors are not filled. Use box/convex solid
colliders when an object must exclude its entire interior. Filling every mesh's
bounds would incorrectly block usable warehouse interiors. The current controls
establish this boundary rather than guaranteeing arbitrary volumetric meshes.

Shared warehouse assets and the referenced Player prefab remain. The scene's
335 dependencies, runtime Resources loads, remaining scripts, serialized deleted
GUID references and render-pipeline settings were inspected. URP global settings
still have a GraphicsSettings reference, so that dependency was retained. This
was a focused retirement audit, not removal of every unused art-library asset.

Minimum continuous scalar clearance, whole-run timing, repeated fresh-start
success, dynamic obstacles and autonomous visual pickup/place remain unverified.

# Handoff — Investigate PPO experiment 0 on the i9

## Start here — 2026-12-23

**Next task: analyze the existing raw learning traces on the i9.** Find
out which actions PPO reinforced when blocked, why persistent right turns
survived, and whether the critic buffer issue affected real updates.
Report findings and uncertainties before proposing another experiment.
This is diagnosis only. Do not launch or resume training, apply fixes,
use held-out seeds, deploy, or upload raw data. The launch instructions
in the i9 guide belong to the completed run.

### Find and validate the evidence

The published results are on `feat/milestone2` at `dfda161`. On the i9,
check `git status` and `git worktree list`. The published state records
the checkout at `~/.codex/worktrees/cpu-benchmark/DroneSortingProject`.
Look there if the active checkout lacks the ignored run directory.

From that checkout, locate
`ROS1/build/recovery-campaign/control-0-cpu-load-02/`. Use its
`state.json` and the completed launches below. The earlier `control-0`
failed before learning. Keep both intact. Git contains the
[compact reports](../artifacts/ppo/i9-control-0-20261223/README.md)
and a **pre-run** LFS archive. Neither contains the new raw traces.
If the files are missing, report exactly which evidence is unavailable.

| Attempt | End step | Processed decisions | Minibatch updates |
| --- | ---: | ---: | ---: |
| `attempt-000-stage-2` | 300,034 | 100,015 | 4,521 |
| `attempt-001-stage-2` | 400,030 | 99,996 | 4,533 |

Check each training launch's `learning/complete.json` and reconcile these
counts with the actual files. Use the [trace format](operations.md#ppo-learning-traces)
and `Training/ppo_avoidance/diagnostics/trace_ppo.py`. Join
`learning/rollout-*.npz` and `learning/update-*.npz` to `decisions.csv`
by zero-based data row **within the launch**. Rows repeat across epochs.
Check missing rows and incomplete segments. Exclude unscored shutdown
tails. Keep sampled training with Stage 1 rehearsal separate from
deterministic evaluation. Write analysis outputs outside frozen runs.

### Questions for the trace review

1. Compare the two chunks at first rejection, sustained blockage,
   circling, successful escape and intentional Wait. For comparable
   situations, split by turn direction and magnitude. Report sample
   counts, reward components, bootstrap, raw and normalized advantages,
   and changes in steering mean and sampled action log probability across
   updates. Check whether both directions were sampled often enough to
   compare. A minibatch change alone cannot identify one action's effect.
2. Use rollout `value` for the original critic estimate. The unchanged
   control fed the same field to `loss_old_value` and `loss_target`.
   With the saved pre-update estimates, targets and actual epsilon,
   quantify how often using the original value would change clipping
   and the loss. Compare failures and successful detours. A local loss
   difference does not establish how a retrained policy would behave.
3. Check the evaluation CSVs for sustained stalls, repeated returns
   and new regressions. Verify matching starts and speeds before treating
   seed/episode comparisons as paired. Save reproducible findings in
   [DEBUG.md](DEBUG.md) and summarize whether the evidence supports
   testing the separate critic correction next.

### Published results and comparison

**Experiment 0 completed on the i9 at 400,030 steps and is stopped at
`review_required`.** Both Stage 2 training chunks and all eight 100-episode
static evaluations finished normally. Stage 2
failed the two-seed gate. No Stage 3, corrected-critic treatment or deployment
was started. Review the control before authorizing the next experiment.

| Saved step | Stage 1 goals, seeds 101 / 102 | Stage 2 goals, seeds 101 / 102 | Contacts |
| --- | --- | --- | --- |
| 300,034 | 100 / 100 | 90 / 88 | 0 |
| 400,030 | 100 / 100 | 95 / 93 | 0 |

All 37 published checksums passed on the receiving laptop. Comparing
the final i9 reports with the earlier 400,069 v2 reports by seed and
episode, both reached 188/200 Stage 2 goals. Four failures became goals,
four goals became failures and eight failures persisted. Rejected ticks
fell from 156,661 to 94,585 while episodes with ≥2 net rotations rose
from 72 to 89. All 12 i9 timeouts accumulated 49–85 net right rotations.
Inspect new failures 101/48, 101/65, 102/44 and 102/50 alongside rescues
101/40, 101/77, 102/49 and 102/74. Four Stage 1 successes also exceeded
two net rotations (101/73 and 102/29, 60, 94). Check how these developed
despite perfect Stage 1 arrival scores.

All remaining episodes timed out. Stage 2 requires 95/100 on each seed.
Both final strict restores matched policy/critic/optimizer/step, 200 recorded
actions and byte-identical exports. Published results and original JSON records:
[artifacts/ppo/i9-control-0-20261223](../artifacts/ppo/i9-control-0-20261223/README.md).
[Verification](verification.md#i9-control-results) records validation and limits.

The unchanged one-arena CPU control used the verified 200,019 parent and
seeds 21/22. Measured training throughput was 97.72 / 99.21 steps/s; full
training phases took 1,080.88 / 1,030.61 seconds. Recorded control/campaign
budget use was 5,270.01 seconds (87.83 minutes), including the failed initial
launch and preparation. External preflight/manual time is recorded separately
and still belongs in campaign review. Preserve the shared ledger; do not reset it.

Raw local evidence remains under
`ROS1/build/recovery-campaign/control-0-cpu-load-02`, including all weights,
learning/decision/resource traces, reports, inspections and historical process
identities. The first `control-0` failed before learning because the pinned
trainer did not map CUDA-tagged checkpoint tensors to CPU; it is preserved.
A process-local CPU loader repair in the new trace entry point fixed this
without modifying installed ML-Agents or the transferred parent. Thirteen
diagnostic tests passed; 28 unchanged staged runner tests were valid reused
evidence. Fresh warmup passed 76 controls; two parent inference episodes
matched 2,238 historical decisions and reward/physical records. Both original
parent fixture sets passed 200-sample exact restoration/parity. The first live
rollout/update and 5k telemetry passed numerical inspection. All eight final
CSV/report joins and recorded hashes were revalidated for publication.

### Current implementation and transfer

- `diagnostics/stage.py` now builds an isolated **CPU** profile. It copies
  the runner and logger, disables CUDA visibility and avoids `nvidia-smi`.
  The frozen top-level trainer/Unity source sets remain unchanged.
- The staged `control.py` has a prepare-only import of the verified Stage 1
  parent at **200,019**, preserving policy, critic, optimizer and step. The
  400,069 candidate remains the behavioral comparison. Both original parent
  seed-fixture sets passed exact restore/action/repeated-export checks locally
  (200 samples per seed); preparation launched no learner.
- Control targets are **300,019 / 400,019**, sampling seeds 21/22, layout
  seeds 21/22, one arena, 20% rehearsal and unchanged v2 rewards. Layout and
  sampling seeds have separate controls; starting weights are the fixed parent.
- `diagnostics/check_critic.py` confirms material loss/gradient differences
  from the shared old-value/target key without an optimizer update. Fixtures
  also compare real rollout GAE/targets and actor probabilities with separate
  keys, using identical weights and no update. The installed package remains
  unchanged. A separate `critic_old_value_key` treatment applies a process-local
  correction; the unchanged traced control keeps the original behavior.
- Per-decision evaluation CSV now includes arena/episode/decision identity,
  initial/goal positions, measured speed, end position, displacement, route
  distance, rejection count and reward components. Training traces retain
  raw/normalized advantages, bootstrap, actual value loss inputs and update
  probabilities. Join within a launch; preserve and exclude unscored shutdown
  tails from completed-episode comparisons.
- Static holdout **6101/6102** and final holdout **7101/7102** were reserved.
  The transferred evidence had no prior evaluation on these seeds. A bounded
  recipe audit covered historical seeds 17–22, arenas 0/1 and one million
  episodes per seed. No holdout result was exposed.
- The control has an initial 3-hour cap and shared 24-hour campaign ledger,
  including preparation, child phases and retries. Keep all new outputs under
  the same campaign directory. Abrupt active time is charged conservatively
  including downtime. Do not reset counters to bypass a cap. External manual
  checks must be included in campaign review; confirmation time remains protected.

### Historical transfer to the i9 (Git LFS)

`artifacts/ppo/i9-recovery-transfer-20261223.tar.gz` (about 101 MiB) is tracked
through Git LFS with a text `.sha256` sidecar. It was already transferred
before experiment 0. The archive contains
the preserved experiment, parent/model/optimizer weights, reports, traces,
source snapshots, diagnosis and numerical critic check. `transfer.py verify`
checks every member and the pinned parent hashes. Never rewrite old manifests
or treat their absolute paths as portable resume paths.

### Validation and first launch boundary

Twelve local diagnostic and 28 staged runner tests passed. Parent restoration
on both original seed sets passed. The final cache-free staged project passed
76 existing controls and both parent inference episodes, matching all 2,238
historical decision digests and the final metadata/reward checks. Both
processes exited 0 without forced shutdown. Copied-cache tests
had lost the scene manager reference; never copy Library/Temp into the new
project. The staged startup assertion fails fast on that condition. Full
inference-only Unity trace checks are recorded in [verification](verification.md#i9-control-preflight).
The required Noetic check was attempted but Distrobox again failed at
`newuidmap: Could not set caps`; no ROS production code changed in this work.
The subsequent i9 control passed its **first rollout/update and 5k checks**,
then completed both chunks with measured trace throughput as recorded above.
Future runs must still stop on trace gaps, failed parity, insufficient disk
or memory pressure. Do not enable
the critic correction halfway through a control; use a separate matched run.
Experiment 0 is complete. Further experiments require separate authorization.
Reusing the Stage 1 parent isolates Stage 2 changes for diagnosis only.
After selecting fixes, retrain Stage 1 from scratch and then Stage 2
from that new Stage 1 model. Check for both original and new failures
before considering any later stage.

The user wants recovery fixed before later curriculum work. Allow at most
24 hours across training/evaluation and retries, stopping earlier if evidence
is sufficient. Keep Round 6 deployed. Four of six PPO checkpoints remain
verified. Both static stages must be evaluated after each chunk; stop for
review before Stage 3 even if success gates pass. Independent confirmation,
unseen static results and the recovery review remain required.

### Current task boundaries

The i9 benchmark is complete; the user selected one arena for the diagnostic
control despite the two-arena throughput advantage. The user will pull the
new source and use Codex there. Inspect Git
status before work and preserve existing edits and ignored experiment artifacts.
Do not edit frozen PPO/trainer/sensing sources, change either deployed model,
resume a preserved run, remove Unity locks or stop processes as incidental cleanup.
If another task must change those sources, coordinate before changing them;
source edits invalidate the frozen experiment's resume checks. Work on the
current branch without automatic switching or merging.

### Frozen v2 baseline

`ROS1/build/curriculum-results/cp5-loop-v2-20261222-02/state.json` is
`review_required`, step **400,069**, `pending: null`. Both Stage 2 chunks,
all complete seed sets and final strict restoration/export checks finished.
Use `completed_chunks` for evidence paths; interrupted partial sets are historical.

| Saved step | Stage 1 goals, seeds 101/102 | Stage 2 goals, seeds 101/102 |
| --- | --- | --- |
| 300,053 | 100 / 100 | 94 / 92 |
| 400,069 | 100 / 100 | 95 / 93 |

All remaining failures were timeouts, with zero contacts. Final parity passed
on 200 recorded samples with exact optimizer/global-step restoration and
byte-identical repeated exports. Stage 2 requires 95 on each seed, so it failed.
No Stage 3, budget extension, deployment or gate weakening is authorized.

### What the investigation established

- All 200 starts matched the 500,067 baseline on shared inputs. V2 rescued
  11 prior timeouts, lost seven goals and failed the same five routes.
  Median time improved on the 177 paired goals, but mean time rose.
  Those paired goals account for 51,158 of the 70,778 extra rejected ticks.
- All 12 timeouts kept requesting Move and repeatedly turned right.
  Slow initial steering prolonged standstills. Making those turns faster
  rescued none. Once circling, the policy steered right at every tested
  goal angle on 84 late observations. The Stage 1 parent already did this
  on the same inputs. These probes do not show it encountered them in Stage 1.
- Hiding the no-progress timer cost 35 goals. Reversing the preferred
  side after the timer capped rescued seven failures but lost five goals.
  Suppressing loops alone can leave the drone stuck. All failures incurred
  loop costs. One goal earned less than a stationary timeout before
  discounting. This does not establish what the optimizer learned from it.
- Both isolated Editor runs completed. The unmodified replay reproduced
  all 101,159 decisions in the 92 blocked episodes. Across 652 runs,
  101/77, 102/1 and 102/32 resisted every intervention. The temporary
  projects are gone. The [diagnosis](DEBUG.md#current-causal-conclusion)
  records the controls, limitations and evidence formats.

### Evidence for comparisons

Use `ROS1/build/cp5-v2-diagnosis-400069/` for `closed-loop.csv`,
`episodes.csv`, `replay.npz`, `observations.npz` and the bearing sweep
chart and arrays. These are local, Git-ignored artifacts. Keep them
with the run directories if moving machines. The published branch
alone lacks this evidence and the latest uncommitted documentation.

The [offline diagnosis](DEBUG.md#phase-1--what-ppo-could-learn-from-these-episodes)
and [saved critic analysis](DEBUG.md#saved-critic-follow-up) are complete.
Historical training summaries include rehearsal. They lack per-decision
advantages and update histories. Use the new traces to investigate which
updates changed behavior. Exclude 102/1 from reconstructed historical
route returns only, retaining its timeout in all outcome counts.

Final frozen candidate: `attempt-003-stage-2/checkpoint.pt`, SHA-256
`bf0fe0d042c0b086948f5350497dba41367609e1647b623794bdf9d182ee1cdf`;
model SHA-256 `63e790f3c0a104e1d3b68512b73079eb7aff6ff552879badddb72e5f3bb07e22`.
Preserve the earlier passing Stage 1 and both Stage 2 candidates. Launch PIDs
below are historical identities, not evidence that processes are still running.

## Historical records — previous experiments and related work

### Preflight and launch history

- Added opt-in `shared_move_wait_v2`, four measured-history inputs, symmetric
  `loop_recovery_v2` cost, strict model checks and a prepare-only random-weight
  runner with both mandatory review stops. Stage 1 approval is now recorded;
  no Stage 3 transition or deployment is authorized.
- Fresh controls are under `ROS1/build/cp5-preflight-20261222/`; 905 recovery
  assertions and all 82 recorded outcomes/rejection counts matched. Unity/ROS
  maximum feature error was 0.000004963. The retained trigger charged all 16
  failures and 21/66 blocked successes; every successful total stayed above
  stationary timeout. See verification for screening limitations.
- The seeded 32-input contact/reset control, real tensor probe and strict
  step-zero restoration/export checks passed without learning. All 28 runner tests
  passed, including interruption recovery and both review stops.
- **Readiness verified:** after the user started `ros-noetic`, the configured
  `bash ROS1/scripts/run_typecheck.sh` passed with 0 errors/warnings. All 34
  affected tests passed in `/usr/bin/python3` with NumPy 1.17.4: Move/Wait,
  pilot adapter, recovery, curriculum gates and planning worker. The earlier
  namespace failure is resolved; see `noetic-verification.json` and
  `readiness-noetic.json` under the preflight evidence directory.
- User authorized training on 2026-12-22. Launched the prepared fresh run
  `ROS1/build/curriculum-results/cp5-loop-v2-20261222-02` at **21:47 +07**,
  Stage 1, seed 18, first target 100,000. Runner PID 14341, creation time
  1797950849.1; always verify creation time before signaling. Startup RAM
  available was 11.87 GiB. Identity/command are in `authorized-resume-001.json`;
  launcher output is `authorized-resume-001.log`. Sources and readiness hashes
  matched before launch; no prior weights were imported.
- Preserve the blocked `-01` preparation and both older trained experiments.

### i9 benchmark and migration preparation

The user wants only the necessary i9 benchmarks, then future training moved
there. The helper and v2 dependencies were pushed to `feat/milestone2` as
[`db91583`](https://github.com/Dzzz83/DroneSortingProject/commit/db9158375e50b7a79080a75ddf36eda2daf8e6fb); the user will pull and
use Codex on that laptop. Follow [minimal v2 benchmark](cpu-benchmark.md#minimal-v2-arena-benchmark-on-the-i9):
two 5k-step CPU trials, one/two arenas from the same random v2 initialization,
with exact restore/export checks. No current checkpoint transfer is required
for this throughput test. Do not repeat the old four-phase benchmark or start
curriculum learning/Stage 3 there. Actual transfer and continuation need the
latest frozen candidate, reviewed stage outcome and recorded CPU/environment
migration. Existing manifests remain immutable. Earlier notes saying to leave
the independent i9 alone are historical; this new benchmark is now authorized.

### Stage 2 authorized and launched — 2026-12-23 08:41 +07

Stage 1 stopped at `review_required` at **200,019** steps. Its two complete
seed sets scored 100/100 goals each, with zero contacts, timeouts, full waits,
rejected ticks or two-net-rotation flags. Median elapsed time across 200 episodes
was 36.351 s; maximum was 148.815 s. The 100,032 candidate scored 79/90 goals
on seeds 101/102. Both candidates and all partial evidence remain preserved.

User explicitly authorized Stage 2. `--approve-stage2` revalidated the passing
200,019 checkpoint, strictly restored policy/critic/optimizer/step, matched 200
recorded actions and produced byte-identical exports. Decision:
`stage-1-review.json` in the `-02` run. Stage 2 continued this model with
seeds **21/22**, targets **300,019 / 400,019**, and 20% earlier-stage rehearsal.
Both chunks and their evaluations finished. The runner stopped before Stage 3.

Runner PID **53642**, creation time **1797990074.7**; verify identity before
signaling. Launch command and decision hash are in `authorized-stage2-001.json`,
output in `authorized-stage2-001.log`. Available RAM was 11.92 GiB. Frozen
sources, paired evidence, model hashes, port and process/project ownership
checks passed. Do not touch the two older trained experiments or deploy.

### Resumed after laptop closure — 2026-12-22 22:29 +07

First Stage 1 chunk finished at **100,032** steps. The seed-101 evaluation
was interrupted at 83 episodes (66 goals, 17 timeouts, zero contacts); seed 102
had not started. The partial set cannot establish a gate result. Frozen and
working checkpoint/model hashes matched, checkpoint loaded at 100,032, source
and manifest checks passed, and no owned training/Unity processes remained.
Only the isolated project's pre-reboot stale lock was removed after checking
process ownership. Both old trained experiments remain untouched.

User authorized resume. Runner restarted with PID **4246**, creation time
**1797953372.23**, at 22:29 +07; identity and cleanup evidence are in
`authorized-resume-002.json`, output in `authorized-resume-002.log` under `-02`.
It resumes pending evaluation first under a fresh `-retry-1` path, preserving
the partial evidence and frozen 100,032 candidate. Available RAM was 11.41 GiB.
The Stage 1 budget/review boundary remains unchanged. Do not approve Stage 2
automatically or interpret the old `KeyboardInterrupt()` text as a new failure.

### Evidence to preserve

- `ROS1/build/curriculum-results/cp5-reward-v1-20261221-01` finished at
  **500,067 steps** with `review_required`. Use `completed_chunks` in
  `state.json`, including the two final Stage 2 `-retry-1` sets. The old
  interrupt text is historical. Final export parity passed. Stage 1 scored
  100/100 on each seed, Stage 2 scored 95/100 and 89/100 with zero contacts.
  [Stage 2 failed](verification.md#cp5-reward-results). Use this model as
  the comparison baseline only. Do not import it into the new network.
- All 16 failures involved sustained left turns. Reversing steering at first
  blockage rescued 11 but lost 10 previous successes. Clearing memory rescued
  none. Reuse `stage2-500067-diagnosis.csv`, `stage2-500067-replay.npz`,
  `stage2-turn-study.csv` and both charts under
  `ROS1/build/reward-experiment-check/`. The diagnostic copies were removed.
  The archive contains selected inputs and traces for the 16 failures.
  Use the original action logs for the 66 successful blocked controls.
- Keep the [original paused run](#paused-experiment) at 500,085 and both
  isolated Unity projects under `ROS1/build/{curriculum-check,reward-experiment-check}/unity`.
  Use a fresh copy for new controls. Preserve source snapshots, partial
  reports, checkpoints and memory logs. An earlier evaluation froze under
  low available RAM. The cause remains uncertain. Keep the memory guard
  and verify process ownership before any cleanup. Leave the i9 benchmark alone.

### Workspace

On `feat/milestone2` at published commit `db91583`, the v2 preflight, runner,
benchmark and dependencies are committed. Current result/handoff updates are
local documentation edits. Inspect Git status and preserve unrelated edits.
Experiment artifacts remain ignored under `ROS1/build/`; they are not in GitHub.
Historical notes below describe earlier work. Use the start of this file for
current instructions.

## Previous dashboard and demo work — 2026-12-21

### Dashboard work completed

- Run Analysis keeps charts and event controls mounted during live updates,
  preserving scroll anchors and the expanded events control.
- The user reported the first fix still jumped to the top. Browser inspection
  found cached old code (canvas parent `DIV`) while HTTP served the new renderer
  (canvas parent `SECTION`). Versioned script, dependency and stylesheet URLs
  made the browser load the new renderer. Current asset version is `wording-3`.
- Earlier simulated browser checks had used cached code and do not verify the
  repair. After confirming the new renderer, a simulated 2 Hz feed retained
  scroll at 887.2 px across updates 8–18 and kept events expanded and focused.
  The actual page loaded the new DOM after reload, but the run had arrived by
  then. **The user has not confirmed scrolling in their browser after that fix.**
- The user strongly prefers short, plain dashboard text. Removed “Live estimates
  from rolling speed and heading”; changed the chart clock to “Time since opening
  this page (seconds). Shows the last 5 minutes.” The colour explanation is
  collapsed under **Chart key**. Simplified labels and messages across Run
  Analysis, History, Comparison and Diagnostics; kept measurement meanings intact.
  The browser loaded the new wording and Chart key correctly.

Relevant files: `ROS1/package/web/dashboard/analysis.js`, `workspace.js`,
`workspace.html`, `workspace.css`, `history.js`, `comparison.js`, `diagnostics.js`
and `index.html`. Regression coverage is in `ROS1/tests/test_dashboard_analysis.mjs`.
The existing index change shortening “Straight-line distance to goal” to
“Distance to goal” was preserved.

**Checks actually run:** both `node ROS1/tests/test_dashboard_analysis.mjs` and
`node ROS1/tests/test_dashboard_render.mjs` passed. The analysis suite covers
retained chart/event nodes, missing data, resets and matching asset versions.
Changed JS source syntax and `git diff --check` passed. No Python, Unity or
navigation behavior changed, so no new mission trial was run. Temporary browser
fixtures were removed. These UI checks do not establish physical flight safety.
Reloading Run Analysis loads the new assets and starts a new browser observation
window; ROS does not need restarting.

### Evaluation interruptions — resolved

A freeze interrupted seed 101 after 75 episodes and a later shutdown
interrupted seed 102 after 94. Both partial sets remain on disk. The
authorized retries completed evaluation and export verification without
more training. See [final results](verification.md#cp5-reward-results).

## Round 6 demo preparation — 2026-12-21

Pulled teammate `064ef12` by fast-forward on `feat/milestone2`: extended yard,
second longitudinal forklift, Cargo C, matching maps and ROS destination
`(34,143.5,2.8)`. This revision includes the authorized refill/reporting repair.
It fits movement pieces to the remaining 0.24 m allowance and reads the recorded
same-run destination for physical acceptance. Model and safety limits are unchanged.

**Use 1.2 m/s for demo rehearsal.** Three fresh coupled headless Round 6 trials
passed at that speed in 107.25, 108.44 and 107.97 seconds, with both forklifts
active and zero contact, detachment, starvation or rejection. Separate 1.6 and
2.0 m/s trials had zero starvation but failed when the second forklift hit the
stopped drone. Those speeds are not recommended. Predictive avoidance/escape
remains absent; rehearse in the visible Editor before presenting. These results
do not establish that every speed above 1.2 m/s fails: only one post-fix attempt
each at 1.6 and 2.0 m/s was collected. Higher speed changes encounter timing and
turning distance; the individual contributions were not isolated. Round 6's speed
input saturates at 0.6 m/s and its steering encoder does not consume velocity.

The 167 focused Noetic tests, Python 3.8 parsing, required typecheck and Unity
scene/compilation checks passed. Source/model/scene hashes match across all five
post-fix trials and final sources. See [diagnosis, repair and all attempts](round6-highspeed-diagnosis.md).
Preserve both evidence roots `ROS1/build/round6-highspeed-20261221-01/` and
`ROS1/build/round6-demo-fix-20261221-01/`; disposable trial Unity copies are removed.
Publication to `feat/milestone2` completed as `5fffe71` and `aa831fe`, including
the existing curriculum/reward experiment implementation and this demo repair.
At the `aa831fe` push the separate staged design files were excluded; they are
now included in `8343427`. The demo repair task did not stop or
restart curriculum training or inspect the independent i9 benchmark. Read its live state before reporting progress;
the earlier curriculum handoff below retains its original context.

## Earlier reward experiment launch record — 2026-12-21

The separate two-chunk run imported the accepted Stage 1 checkpoint at
300,056 steps. Training seeds 21 and 22 targeted 400,056 and 500,056.
[Preparation and checks](verification.md#cp5-reward-experiment) and
[final results](verification.md#cp5-reward-results) document its full lifecycle.
The import path remains specific to the 28-value reward comparison.

## CPU benchmark publication — 2026-12-21

Published as `4f18fec` on `origin/feat/milestone2` (push verified).

The user requested an independent benchmark on an i9-13905H / 32 GB CachyOS
machine with integrated Intel graphics. Follow [CPU benchmark](cpu-benchmark.md).
Run only that fresh benchmark there; do not migrate or resume the laptop's
curriculum. The benchmark copies its own Unity project and uses CPU explicitly.
The publication includes the curriculum scenario/evaluator dependencies needed
for the benchmark. Checkpoint 5 is now blocked/paused, Round 6 remains deployed,
and the full curriculum runner and local progress records are not part of this
publication. Benchmark preparation left the laptop experiment unchanged; the
user subsequently paused it as recorded below. Preserve staged design files.
Local checks passed as recorded in the benchmark guide; the i9 benchmark is
running per user report, with results pending. Warehouse integration and teammate histories were already merged and
pushed to `feat/milestone2` in `c029fa5`.

## Warehouse update — 2026-12-21

The saved `TwoWarehouseDelivery` scene now includes teammate `e0e6ddd`'s
approach-triggered forklift and revised Cargo B placement, with both display
maps updated. `DynamicForklift` implements the current velocity interface and
lives on the forklift collider rather than the yard parent to keep static
sibling velocities zero. The setup tool preserves that wiring.
Unity compilation and six focused Edit-mode control groups passed; see
[evidence and limitations](verification.md#dynamic-warehouse-scene-integration).
The user narrowed this task to replacing/integrating the scene; no four-mode
comparison or coupled ROS/Unity mission was run. Full mission behavior on the
updated scene is **untested**. Round 6 remains deployed. Use the four launch
commands in [README](../README.md#setup-and-commands) at 0.6 m/s; stop Play and
the ROS launcher between algorithms. Start the saved scene fresh each time.

Scene integration was committed as `ba1cd0a` with the exact requested message
"intergate the new unity scene into the code, hasn't tested yet." Both histories
were then joined in merge `c029fa5` and pushed normally to
`origin/feat/milestone2`; local and remote were synchronized when checked. The
merge retained the integrated tree without changing source bytes. The earlier
`codex/integrate-dynamic-warehouse` publication branch still exists at `ba1cd0a`.

The user canceled the proposed 12-trial warehouse comparison. A later request
adds an independent CPU benchmark for the i9-13905H / 32 GB machine; see
[cpu-benchmark.md](cpu-benchmark.md). Publish its required curriculum dependencies
without marking Checkpoint 5 complete. It starts from random weights and does
not migrate, stop or edit this laptop's active experiment. Keep the staged design
files out of the publication. The active training project and frozen hashes
remain unchanged. The stopped experiment state and continuation constraints
are recorded below.

<a id="paused-experiment"></a>

## Original experiment paused after regression — 2026-12-21 17:38 +07

Read [diagnosis](DEBUG.md), [Checkpoint 5 plan](PLAN.md#ppo-5),
[evidence](verification.md#ppo-curriculum-checkpoint-5) and
[operations](operations.md#curriculum-training). The **independent i9 CPU benchmark
is still running on the other machine, according to the user**. It was not
inspected or stopped here. Wait for its measured results; do not launch another
copy, reset its output, or treat throughput as candidate quality.

### Stopped experiment and results

Experiment: `ROS1/build/curriculum-results/cp5-20261221-01`.
Saved checkpoint: **500,085 steps**, Stage 2, `attempt-005-stage-2`.
`state.json` now records `status: interrupted` and `KeyboardInterrupt()` from
the requested stop, not a spontaneous training crash. Identity-checked runner
PID 46642 received SIGTERM; its owned launcher/evaluator/Unity cleaned up.
All 14 recorded processes, including runner, were absent at the final check.
Evaluator exit was -2 (interrupt), Editor exit 0, `forced_editor_shutdown: false`.
Do not reuse the old PID for signaling; it can be recycled.

| Checkpoint | Stage 1 seed 101 | Stage 1 seed 102 | Stage 2 seed 101 | Stage 2 seed 102 |
| --- | --- | --- | --- | --- |
| 300,056 | 100/100 goals | 100/100 goals | Not evaluated | Not evaluated |
| 400,115 | 89/100 goals | 89/100 goals | 70/100 goals | 69/100 goals |
| 500,085 | 57/100 goals | 56/100 goals | **Partial: 15/33 goals** | Not started |

All recorded failures above were timeouts, with zero contacts. At 500,085,
Stage 1 had 87 timeouts; **79 spent the entire 300 s waiting**, with zero
rejections across those Stage 1 evaluations. The partial Stage 2 set has 18
timeouts and zero contacts. Its `passed: false` does not make it a completed gate:
only 33/100 episodes were collected before interruption.

Stage 1 was accepted at 300,056 in `attempt-003-stage-1`; 200 recorded action
samples matched and duplicate exports were byte-identical. That accepted
checkpoint/export is preserved. Stage 2 has never passed. Targets remain
Stage 1 >=98%, Stage 2 >=95%, zero contacts, both seeds. Later stages are untested.

### Investigation completed after the pause

The 79 full waits began with a boundary wall behind the drone. The other
eight timeouts first switched to Wait 1.01–2.32 m from the goal. Substituting
a clear restriction channel restored Move at all 87 sampled decisions.
Rejection penalties dominated some training rewards. Their causal role remains
unproven. The planned experiment tests the combined reward changes for performance.

The isolated Play-mode evaluator timed out connecting. An Edit-mode reconstruction
with Unity's actual fixed timestep matched all 311 sampled observation hashes
and actions. Keep `ROS1/build/curriculum-check/late-wait-500085-verified.npz`.
The disposable replay copy was removed. No training or new mission ran.

### Durable evidence and workspace

Pause snapshot with state, complete/partial counts, runner identity, shutdown
report, frozen-source verification and checkpoint/model SHA-256 values:
`ROS1/build/curriculum-check/paused-regression-20261221-173813.json`.
Keep all attempts, action traces, fixtures, optimizer checkpoints, ONNX models,
resource logs, source snapshots, monitor revision 001 and previous snapshots.
The isolated project `ROS1/build/curriculum-check/unity` is preserved. Do not
remove the original project's Unity lock. Deployed Round 6 copies retain SHA-256
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`.
Frozen experiment sources still match the manifest; no learning source changed
for this pause. The monitoring repair is already applied; do not repeat
`--revise-monitoring`. Its original false stop and repair remain in verification
and operations. The unresolved Unity native-inference allocation warning and
moving-obstacle safety limits remain open.

Branch `feat/milestone2`, HEAD **4f18fec**, last pushed and synchronized with
`origin/feat/milestone2` during benchmark publication. The scene histories were
merged at `c029fa5`; scene integration and CPU benchmark dependencies are pushed.
Remaining local curriculum runner, headless launcher/export changes and detailed
progress docs are **uncommitted**, including untracked `run_curriculum.py` and
`test_curriculum_runner.py`. Preserve staged `docs/DESIGN.md` and
`docs/.impeccable/design-full.md`; exclude them from task commits.
The updated diagnosis, experiment plan and handoff are local and uncommitted.

Benchmark preparation passed 3 benchmark, 9 pressure and 5 gate controls,
5 Python parses and required typecheck (0 errors/warnings). Published C# matched
the previously compiled isolated sources; those Unity controls were reused.
No tests were rerun for this documentation-only pause. No coupled ROS/Unity
mission or new warehouse algorithm comparison was run. Keep the warehouse
verification reports/snapshots; its disposable verification project was already
removed. No cleanup of training evidence or other-machine output is requested.

## Completed Checkpoint 4 context — 2026-12-21

**Checkpoint 4 is verified (`fb0495f`). Resume at Checkpoint 5.** Four of six PPO checkpoints
are complete on `feat/milestone2`. Round 6 stays deployed. The original staged
`docs/DESIGN.md` and `docs/.impeccable/design-full.md` are preserved and excluded
from the checkpoint commit. Nothing was pushed.

Read [active plan](PLAN.md#ppo-5),
[Checkpoint 4 evidence](verification.md#ppo-dynamic-movewait-checkpoint-4),
[behavior contract](architecture.md#planning-and-movement) and
[commands](operations.md#dynamic-training-and-live-movewait).
`shared_move_wait_v1` is an explicit candidate contract with a matching model;
warehouse launch still defaults to Round 6. The candidate uses the selected
28-vector + 5×48×48 input, 10 Hz simulation decisions, signed world velocity,
constant speed and the existing loaded approval/STOP protocol. It honors Wait
through final approach, keeps deciding during waits, excludes intentional waits
from the 30-second movement stall, and retains the 600-second wall mission limit.
Restart requires stopped feedback, empty queue, measured pose and fresh clearance.
No movement lifetime, reserve, lead, queue limit or safety exception changed.

`headless.py --pilot cnn --shared-grid 48 --dynamic --arenas 1` selects seeded
warehouse-inspired static layouts plus non-reactive human/forklift proxies:
crossings, head-on traffic, overtaking, temporary blockages, turns and mixed
encounters. `PilotObstacleMotion` reports `IObstacleVelocity` at physics actions;
the warehouse teammate still places scene content using `WaypointObstacleMover`.
Training models an 80 ms stationary branch-transition delay, charges equal elapsed
time during Move and Wait, rewards only new best static route progress, penalizes
rejection/contact/timeout and ends on arrival/contact/300 simulation seconds.
Relative loaded sweeps catch contact between decisions, including while waiting.

**Evidence.** 37 Unity controls passed. Seeded layouts and all six traffic patterns
replayed, reset cleared motion, and reward controls preferred a 25 s wait route
over a 40 s detour and a 20 s detour over a 30 s wait route. Repeated loops could
not re-earn progress. The real communicator control replayed the same stationary
14-decision contact episode twice with identical tensors, reward −1.0004 and
ContactRate=1. The final coupled loaded trial retained 383 decisions, with waits
34.92 s and 1.95 s, acknowledged restart anchors, zero contact/detachment/
starvation/rejection, and stopped arrival at nearby ROS `(34,53,2.8)` with an
empty queue. The 192 affected buffered Noetic tests, Pyright, eight Python 3.8
parses, launch XML parse and Unity compilation passed.

Keep ignored `ROS1/build/dynamic-navigation-check/`: fixture attempts 01/02,
both real-agent replay checks, both coupled attempts, source hashes, raw physical
and command/feedback traces, summaries and final source/completion records.
Fixture 01 failed a floating-point arrival control; 02 passed. `live-01` physically
passed but logs exposed a completed-Wait shortcut canceling the unconsumed worker
proposal and resetting planner state (27 retained decisions versus 384 calls).
The new asynchronous regression and retained-state gate catch it; its original
summary is preserved and `summary-reviewed.json` rejects it. Corrected `live-02`
passes that gate. The isolated Unity copy is disposable after source consistency
and process-exit checks; preserve the original project's lock and all evidence.

**Historical limits.** No Checkpoint 4 model was trained or deployed. The existing shared-sensing export
is a systems pilot, not a candidate with demonstrated quality. Preserve all
Checkpoint 2/3 evidence and the unresolved Unity native-inference allocation
warning. The 80 ms delay is representative, not measured transport equivalence.
Reward detour comparisons are accounting controls, not learned physical routes.
The coupled test uses scripted actions on a short static warehouse segment,
not the full traffic course. Predictive safety and emergency evasion remain
deferred; moving obstacles can still hit a stopped drone or enter approved paths.

## Completed Checkpoint 3 context — 2026-12-20

**Checkpoint 3 is verified (`fae4a0c`).** This is the sensing baseline retained
for the completed Checkpoint 4 work above. Stay on `feat/milestone2` and preserve the staged
design files. Read the [sensing evidence](verification.md#ppo-shared-sensing-checkpoint-3),
[contract](architecture.md#occupancy-transport) and
[Checkpoint 3 evidence](verification.md#ppo-shared-sensing-checkpoint-3).

**Selected input: 48×48×24 at 0.25 m (12 m), requested 10 Hz.** Version 2 shares
3D occupancy and instantaneous ROS world velocity with every planner. The loaded
projection is unscaled float32 5×48×48 CHW, spatial ROS Y/X: raw occupancy,
restriction, signed X/Y m/s and validity. Footprint edges are conservative;
velocity is current-only. Hybrid turn/Move/Wait meanings remain unchanged.
Round 6 stays deployed; no planner algorithm, movement authority or safety
budget changed. No scene/prefab asset was edited.

The teammate builds scene content and places obstacles; code belongs here.
`WaypointObstacleMover` supplies scripted translation/turn/pause velocity through
`IObstacleVelocity`; Rigidbody fallback reads collider-centre velocity. See
[scene setup and commands](operations.md#shared-sensing-and-scene-movers).
Checkpoint 4 above adds dynamic scenarios and live Wait via the STOP handshake.
Traffic course acceptance, predictive safety and policy improvement are not
established by this sensing checkpoint.

**Why 12 m.** Two 16 m attempts starved despite physical arrival:
`heuristic64-01` before empty-chunk culling and `ppo64-01` afterward. Culling
preserves reference per-voxel evidence and reduced generation cost, but did not
make 16 m pass all modes. Preserve those failures and passing controls. All four
final-source 12 m trials (`astar48-01`, `dstar48-01`, `heuristic48-01`, `ppo48-01`)
passed physical/speed acceptance at 0.6 m/s with diagnostics: zero observed
contact, detachment, starvation or rejection; stopped dwell and empty queue.
Runtime source/model/scene hashes match across the four trials.

36 Unity/ROS fixtures matched, including reference queries, turns, pauses,
overlaps, equal-speed ties, saturation, tiny velocity and warehouse positions.
The 253 affected buffered Noetic tests, Pyright, Python parsing and Unity checks
passed. The reduced one-arena 48-cell GPU pilot saved at step 4,148 with normal
exits: 79.3 agent steps/s, 6.89 GiB summed RSS, 182 MiB GPU memory, zero sampled
task swap and zero host swap-out. CPU inference p99 stayed below 0.17 ms;
Unity CPU matched all 12 corresponding action fixtures. It still reported the
existing persistent native allocation. Long-run memory stability is unverified.

Keep ignored `ROS1/build/shared-sensing-check/` and
`ROS1/build/shared-sensing-results/`: all nine coupled attempts (seven passing,
two failed), four training runs, manifests/source hashes, configs, resource
samples, tensors, models and logs. The disposable Unity copy is removed after
checks; the original Unity lock is preserved. Recreate an isolated project for
reruns. Use tracked `ppo_shared_sensing.yaml` with `--shared-grid 48 --arenas 1`;
48-cell CNN runs require new IDs rather than resuming 64-cell checkpoints.

Checkpoint 2 added a Linux process owner (`Training/ppo_avoidance/headless.py`),
a pinned trainer environment, two opt-in encoder agents and a strict hybrid
CPU adapter. Round 6 and the warehouse launch remain unchanged. Read
[verification](verification.md#ppo-pilot-checkpoint-2) and the
[provisional contract/commands](operations.md#experimental-ppo-training-pilot).

Both pilots trained from scratch to step 2,152 and resumed to 4,098 with normal
trainer/Editor exits. Duplicate re-exports are byte-identical. Evaluator, ROS
ONNX Runtime 1.9 and Unity Inference Engine CPU match 20 fixtures per encoder,
including both branch outcomes. The 29 affected Noetic tests, required Pyright,
Python parsing and Unity compilation passed. SIGTERM cancellation saved a
checkpoint and closed both owned processes normally.

Initial throughput was 123.9 agent steps/s for CNN and 355.1 for MLP. ROS CPU
p99 inference was 0.159/0.123 ms on 200 warmed batch-one calls. These are systems
measurements, not policy-quality results. Captured CNN layouts all chose Wait;
eight numerical stress cases per encoder supplement twelve real communicator
samples. The numerical cases are not physical navigation scenarios.

Use the separate `ROS1/build/ppo-pilot-venv`: Python 3.10.12, official trainer
source `a2777719560e4676be99e2ea128c5eb1fbeb3dbb` (reports 1.2.0.dev0),
PyTorch 2.5.1+cu124, NumPy 1.23.5 and ONNX Runtime 1.19.2. Unity 4.1.0 and
communicator 1.5.0 connected successfully. The older Python 3.11 environment
was not changed. Keep `ppo-pilot-check/environment.freeze.txt`, source pins,
models/checkpoints and all attempt logs. `cnn-probe-01` failed on an unsupported
context-manager call; the explicit-close fix passed in `cnn-probe-02`.

**Checkpoint 3 is complete.** The original pilot still uses its AABB/signed
fixture unless shared sensing is enabled. Use the selected 48-cell shared path
for later work. 64/32 remain selectable for comparisons, with 64 explicitly
failing the timing gate. Long curriculum training and candidate deployment follow the active
Checkpoint 5/6 gates; the shared-sensing export alone does not justify them.

Unity CPU parity exits consistently report one persistent native allocation.
Explicit worker/tensor disposal and a stack-enabled diagnostic did not identify
its owner; functional outputs still matched and the Editor exited 0. Preserve
`unity-allocation-diagnostic.log` and the diagnostic source. Enable tracing before
package/model initialization for the next investigation. Existing API/service
warnings also remain. Do not claim long-running embedded Unity inference is
allocation-free.

Both deployed model copies retain SHA-256
`efd2e03b15239098e11f7b9a3b85dd3e7d15f2daa21e975be460ee18ae1abfe3`:

- `ROS1/package/models/ppo_avoidance.onnx`
- `Unity/Assets/PPO/Resources/DroneAvoidance_round6.onnx`

The [Checkpoint 1 replay](verification.md#ppo-refactor-checkpoint-1) and
[historical 2 m/s loop](verification.md#checkpoint-5-ppo-and-speed-limits)
remain baseline evidence. No new loaded mission was needed for Checkpoint 2's
isolated training/inference path.

## Historical decisions before curriculum training

- Keep Round 6 deployed until paired trials demonstrate improvement.
  Prioritize contact-free loaded arrival, then completion time including
  waits. A small static slowdown is acceptable for substantial dynamic
  gains. The 5% tolerance and curriculum thresholds are provisional.
- Train a lightweight CNN + MLP from scratch with continuous steering and
  constant-speed Move/Wait. The short Linux GPU and CPU-inference pilots passed;
  long curriculum training and real voxel/velocity generation costs remain
  unverified. Linux uses `headless.py`; the Windows `headless.sh` is retained.
- Use the verified 12 m shared occupancy/velocity input across all four
  planners; 16 m remains a failed comparison configuration. Coordinate
  scene changes with the teammate building traffic objects. Use independent
  procedural scenarios for training and warehouse failures to guide iteration.
- Defer predictive safety and emergency evasion. Preserve the existing
  movement authority, queue limits and STOP protocol. The repair below is
  completed work. Its test results predate the PPO refactor.

## Completed command-starvation repair

The repair was committed and pushed to `origin/feat/milestone2` as
[`03e0049`](https://github.com/Dzzz83/DroneSortingProject/commit/03e0049dfc9c80161a169287f28c7c10e5ab664e) — `fix a stravation bug.`

Start with `AGENTS.md` and [project context](project_context.md). Use
[architecture](architecture.md#planning-and-movement) for the implemented contracts
and [verification](verification.md#command-starvation-repair) for commands, exact
trial versions and evidence. The [repair evidence](verification.md#command-starvation-repair) records the completed work.
[DEBUG](DEBUG.md) separates the original diagnosis from remaining uncertainty.

**Worker and feedback-refill repair implemented and verified.** See [PLAN.md](PLAN.md),
[DEBUG.md](DEBUG.md) and [fresh verification](verification.md#command-starvation-repair).
The movement owner stays responsive during planning; safety budgets and the
Unity protocol remain unchanged. Grid continuation is prefetched from an exact
join point, while reactive calls retain their measured decision boundary.

All seven final-source loaded ROS/Unity trials passed physical and speed checks,
with zero starvation, observed contact or detachment, and no extra recovery stops.
The 178 affected tests, 98 unchanged supplementary tests and required Pyright
check passed in Noetic. Preserve all fourteen attempts (thirteen accepted and the
interrupted heuristic regression attempt), source snapshots and timing reductions.
These samples do not establish reliability under arbitrary scheduling delays.

The container initially could not start (`newuidmap: Could not set caps`);
after the user started it in VS Code, sourced Noetic became accessible and its
system Python verified NumPy 1.17.4. Host-shim checks preceded these real-environment
checks and do not substitute for them. Fresh physical trials are recorded under
`ROS1/build/starvation-check/`; see verification for final results and limits.

Keep speed, the 200 ms lifetime, 80 ms reserve, 0.24 m lead and eight-piece limit
unchanged. No capacity increase is proposed. The movement loop uses coalesced
input/completion wakeups plus periodic deadline checks; status remains capped at
50 Hz. Worker proposals have no movement authority. Late, canceled, mismatched or
expired proposals cannot bypass fresh sweeps or measured STOP/restart.

## Evidence to keep

- Fresh repair evidence: `ROS1/build/starvation-check/`, including
  `timing-summary.json`, per-trial `planning-summary.json` and all raw traces.
  Final trials are the four D* Lite `*-02` controls, `astar06-02`,
  `heuristic06-03` and `ppo06-01`. The disposable Unity copy was removed.
- `heuristic06-01` was deliberately stopped after a target/float32 altitude
  mismatch reset its observation state. The focused reproduction failed before
  the fix and passed after it. A second regression preserves active recovery
  time during blocked-side holds. `heuristic06-02` passed before that clock fix;
  `heuristic06-03` verifies the final code. No policy tuning or training changed.

The original investigation examined nine saved runs. The three starvation
events span two earlier failed speed trials. Both reached the destination with
the load attached.

- `ROS1/build/benchmark-check/pilot/1.2mps-002-dstar_lite/` contains the
  82.84 ms planning call at sequence 706 and a separate feedback gap at
  1134. The pilot predates controller diagnostics.
- `ROS1/build/integration-check/dstar_lite/` shows 79.98 ms of motion
  consumed by an 83.35 ms Unity step at sequence 225. No new plan ran
  during the gap. The cause of the timing spikes remains unknown.
- Preserve the ignored source snapshots, physical and observer traces,
  ROS logs and speed summaries. See [verification](verification.md) for
  earlier checks. The A* diagnostics-off control cannot establish D* Lite
  overhead. Use matched trials and separate simulation and wall clocks.

## Workspace

Snapshot: 2026-12-20. Branch `feat/milestone2`; see the active tracker for
Checkpoint 3's implementation commit. This checkpoint is committed locally;
no push is part of this continuation. Checkpoint 2 is `1dc6547`, with tracker
update `cd7ae3b`; Checkpoint 1 is `fb54d56`, with tracker update `2274a2d`.
Use `git status -sb` and `git log` for the current commit/upstream state.

The pre-existing `docs/DESIGN.md` and `docs/.impeccable/design-full.md` remain
staged and excluded from checkpoint commits. Preserve their staged state.
Checkpoint 3 changed sensing, its experimental training/verification path and
related documentation; its checks were run as recorded above. Model weights,
scene/prefab assets and safety budgets remain unchanged.

Keep ignored `ROS1/build/ppo-pilot-check/`, `ppo-pilot-results/`, the pinned
`ml-agents-release23/` checkout, `ppo-python/`, `ppo-pilot-venv/` and dependency
cache. They contain commands, configs, source hashes, model/optimizer states,
measurements, real and numerical fixtures, export results, a failed probe and
allocation diagnostics. Their directories and the retained environment/source
checkout were rechecked during chat-switch preparation. Both disposable Unity
copies remain absent. The recorded Checkpoint 2 cleanup confirmed task Editors
exited, port 5004 was free and the original Unity lock was preserved; these are
cleanup observations, not a fresh guarantee about live processes or ports.
The task-created broken user-bin Python shim was removed; setup now uses
`uv python install --no-bin`. No user environment was replaced.

Earlier evidence remains under `ROS1/build/ppo-refactor-check/` and
`ROS1/build/starvation-check/`. Noetic remains in Distrobox `ros-noetic`, with
CPU PPO dependencies in `ROS1/build/ppo-deps`. Read helpers before launch,
recheck live ports/ownership, and use a fresh isolated Unity copy when the
original is locked. No branch switch, merge or push occurred.

Keep unrelated issues separate: the second Firefox viewer failure remains
unexplained, heuristic path lengths vary and cross-machine database exchange
is unverified. No publication or broad benchmark campaign was run.

## Previous work

- [Live Monitor, Run Analysis and Diagnostics](operations.md#live-analysis-and-diagnostics)
  use the ROS process on port 10002. To see planner inspection enable
  `dashboard:=true diagnostics:=true`. No new Unity subscriptions or
  movement commands were introduced.
- [History, saved analysis and Comparison](operations.md#offline-dashboard)
  use `ROS1/tools/dashboard_history.py` on host port 10003. The ignored
  history environment includes aiohttp and psycopg. The temporary
  servers, test databases and isolated Unity copy were removed. For
  saved runs, use the [database setup](operations.md#local-experiment-history)
  and import selected exchange files.
- For a review without PostgreSQL, open `ROS1/build/benchmark-check/pilot/report.json`
  in Comparison on the offline server. Expect 15/16 combined passes.
  Version 1 history shows all 16 physical arrivals. Both views were
  verified. All 21 exchanged records matched across two local databases.
  Exchange between physical machines remains unverified.
- Live curves use wall time. Saved motion samples use Unity time. Version
  1 contains aggregate turns and no exact physical clearance. The optional
  PPO display measures forward travel limits. See [definitions](operations.md#run-record-version-1).
  Keep the original exchange fixture under `ROS1/build/history-check/export/`.

[Checkpoint 9](verification.md#checkpoint-9-live-monitor) evidence is in
`ROS1/build/monitor-check/`. Keep the interrupted `astar01` and the passing
`astar02` at 1.2 m/s. The second Firefox viewer's connection failure remains
unexplained. The final arrival speed display fix was tested with synthetic
data after the physical run.

Checkpoint 8 ran 16 coupled attempts. See [pilot commands, results and limits](verification.md#checkpoint-8-benchmark-pilot)
and [runner usage](operations.md#repeatable-benchmarks). Keep ignored
`ROS1/build/benchmark-check/pilot/` with the attempts and reports.
All arrived physically. The second D* Lite trial at 1.2 m/s had two
starvations and an invalid chain. It failed speed acceptance. All eight
0.6 m/s attempts passed. Review the exclusion and heuristic variance
before any larger campaign.

For checkpoint 7 see [local history](operations.md#local-experiment-history)
and [commands and evidence](verification.md#checkpoint-7-local-history).
The loaded A* trial passed through a PostgreSQL outage. Retry, exchange
between two separate local installations, backup restore and retention
checks passed. Keep the local evidence under
`ROS1/build/history-check/astar01` and `export/`. The test databases
and temporary Unity copy were removed. No permanent service was started.

- Impeccable Doctor returned zero findings after the local repair. The user
  chose manual checks and code-first builds. The ignored local config and
  refreshed metadata stay in `.impeccable/`. The [compact guide](DESIGN.md)
  links to the [staged original](.impeccable/design-full.md). The original
  predates Live Monitor. For current layout and behavior use [PRODUCT.md](PRODUCT.md),
  the dashboard sources and [integration evidence](verification.md#checkpoints-10-to-12-dashboard-integration).

## Historical baseline

The [local baseline record](verification.md#checkpoint-1-local-baselines)
contains the model hash, tests, physical measurements and verification limits.
All four modes passed one loaded ROS/Unity run each at 0.4 m/s on matching
runtime sources. No contact or detachment was observed. All stopped with
empty queues. Their different movement profiles prevent a fair speed ranking.

Retain ignored evidence in `ROS1/build/ppo-check/`. Use `astar01`, `heuristic01`,
`dstar_lite01` and **`ppo02`**. The earlier `ppo01` predates the queued-corner
fix. Prior layout and speed experiments are documented in [verification](verification.md)
and [planning comparison](planning-comparison.md). The older handoff is available
with `git show aa31012:docs/HANDOFF.md`.

## Shared motion

- All four launch modes now use constant-speed execution. Horizontal pieces
  use `steering`, vertical travel requires a separate chain. Unity advertises
  `constant_chain_v1`. A final `finish` distinguishes intended arrival from
  starvation. Both require STOP and measured reanchor. Preserve full fresh
  loaded sweeps through every outstanding bend and the 0.25 m margin.
- The old PPO trace had one altitude drain and 30 drains following refill
  waits. The new 50 Hz controller budgets 40 ms pieces, 120 ms queued travel
  and 80 ms delivery reserve. New evidence in `ROS1/build/shared-motion/`
  includes `fixture01.log` and `astar01`. The loaded A* smoke at 2 m/s
  passed with 21 turns, 86.200 m applied, zero starvation/contact/detachment.
  See the newer grid results below. See checkpoint 5 for PPO.
- Use `verify_warehouse.py` without flags for all modes. Sample chords
  undercount bends. Compare `applied_distance_m` against commands. The speed
  analyzer now supports both constant and historical ramped traces. See the verification record for exact checks.

## Grid planners

- The two grid modes now use eight neighbors, octile costs, the same 4 m
  selector and farthest-clear shortcuts. The controller drops the active
  route on confirmed STOP. Both rebuild exact connectors. D* Lite retains
  costs for an unchanged local goal and repairs affected diagonal edges.
- Inspect `planner_stats` on `/drone/navigation/status` by call number.
  It contains raw and smoothed ROS paths plus smoothing time included in
  overall planner time. Dashboard diagnostics accept both grid modes.
  See [operations](operations.md#runtime-output).
- See [commands and results](verification.md#checkpoint-3-grid-planners).
  Keep ignored `ROS1/build/grid-check/{astar01,dstar_lite01}`. Both loaded
  runs passed at 0.6 m/s, with 82.466 and 82.493 m applied respectively,
  no contact, detachment or starvation. All 36 D* Lite calls initialized a
  new goal. Same-goal repairs were exercised in tests. The A* dashboard
  used the old statistics reader. Its saved messages passed the fixed
  reader offline. D* Lite exercised the fixed reader live.

## Rule-based avoidance

- The heuristic uses the horizontal goal bearing, latched side steps and
  swept wall slides. It checks openings against physical displacement.
  Tuning values are unchanged. All four modes can now travel diagonally.
- See [commands and evidence](verification.md#checkpoint-4-rule-based-avoidance).
  Keep `ROS1/build/heuristic-check/heuristic01` and `heuristic02`. Both
  passed at 0.6 m/s. The final source run (`heuristic02`) traveled 101.515 m
  with some retracing, one queue drain and successful STOP/restart.
  No collision or detachment. 53 focused tests passed and Pyright was clean.

## Speed validation

- Use [these commands and results](verification.md#checkpoint-5-ppo-and-speed-limits).
  Keep ignored evidence under `ROS1/build/speed-check/`. All four completed
  at 0.6 and 1.2 m/s. Only A*, D* Lite and heuristic passed at 2 m/s.
  Use 0.6 for the shared comparison. Treat PPO above 0.6 as experimental.
- PPO uses Unity simulation seconds and measured trail and stall progress.
  Refill cannot postpone a policy decision. Commands still require current
  ROS safety evidence and revalidated queue deadlines after planning.
  The headless trial runner now requires `--speed`. Keep dashboard and
  training data out of live planning.
- At 2 m/s the policy repeatedly missed the loading entrance. Compare
  `ppo20` with `ppo20c` after the timing fix. Movement in a loop avoids the
  local stall rule. Consider a separate progress watchdog or retraining
  for higher speeds only by agreement. No training or model changes.

## Run metrics

- Review the [version 1 definitions](operations.md#run-record-version-1)
  before working with saved runs. Keep `ROS1/build/metrics-check/astar01` as evidence.
  A* passed at 0.6 m/s. Flight time (137.640 s) and sampled distance
  (82.481 m) matched independent Unity evidence. The 81 controller and six
  metric tests passed and Pyright reported zero diagnostics. See the
  [checks and commands](verification.md#checkpoint-6-run-metrics).
- `run_speed_trial.py` assigns a UUID. `analyze_run.py` builds the scalar
  record after shutdown. Earlier trials lack the UUID and course stream.
  Keep raw trial traces and source snapshots local and separate from any
  team exchange. See checkpoint 7 above for storage. Exact obstacle separation and
  actual time blocked by planning are unknown.

# One-arena recovery control on the i9

The user chose **one arena** for the new recovery control and matched
experiments. The i9 benchmark supports two for throughput, but it does not
replace this comparison design. Do not repeat either CPU benchmark.

The first run is **experiment 0**, an unchanged traced Stage 2 control from
the verified **200,019-step Stage 1 parent**. The failed 400,069 export is a
behavioral reference, not its starting network. Do not resume the old run,
start Stage 3, deploy, or change the installed trainer. Keep Round 6 intact.
See [PLAN](PLAN.md) for the remaining experiments and recovery review.

## Pull the code and LFS evidence

Pull `feat/milestone2` in the i9's isolated checkout, preserving local edits.
The code, updated plan and diagnostic hooks are in Git. The verified binary
bundle is tracked through **Git LFS** under `artifacts/ppo/`; its checksum
is ordinary text. No separate transfer from the original laptop is needed.

```bash
git lfs install --local
git pull --ff-only origin feat/milestone2
git lfs pull --include="artifacts/ppo/i9-recovery-transfer-20261223.tar.gz"
cd artifacts/ppo
sha256sum -c i9-recovery-transfer-20261223.tar.gz.sha256
cd ../..
mkdir -p ROS1/build
tar -xzf artifacts/ppo/i9-recovery-transfer-20261223.tar.gz -C ROS1/build
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/diagnostics/transfer.py verify ROS1/build/i9-recovery-transfer-20261223
```

Do not extract over an existing `ROS1/build/i9-recovery-transfer-20261223`
directory. Verify and reuse an existing matching extraction instead, or choose
a fresh extraction location. If the archive remains a small LFS pointer, the
LFS download has not completed; do not attempt extraction or start training.

Archive: `artifacts/ppo/i9-recovery-transfer-20261223.tar.gz` (about 101 MiB).
SHA-256: `46945a8754ff1cc800141f9f9b03e983ac5739e740d54ac351b36c55050b5d8e`.
It has one `i9-recovery-transfer-20261223/` root and contains the original
experiment, parent and comparison weights, optimizer states, reports, traces,
source snapshots, critic fixture result and completed diagnosis. Historical
absolute paths and manifests remain unchanged. The new experiment imports
verified copies and records new paths, CPU configuration, hardware and
package/source hashes separately. Treat all old PID records as historical.

## Preflight on the i9: no learning

Stage from source using only Assets/Packages/ProjectSettings. Never copy a
Unity Library or Temp cache from another project; a stale imported scene may
lose its training-manager reference. The staged startup check exits with a
specific error rather than waiting indefinitely for a missing agent.

Use the existing Python 3.10.12 CPU environment, pinned ML-Agents revision,
Unity 6000.6.0f1 license and local libcrypt compatibility library from the
previous i9 setup. Preserve its `LD_LIBRARY_PATH`. Confirm Torch is CPU and
close only identified owned Editors before using the new project. Check RAM,
disk, project ownership and port 5004. No ROS runtime is required for this CPU
workflow. The original laptop's latest required Noetic typecheck attempt was
blocked at `newuidmap`; no ROS production source changed in this work.

```bash
ROS1/build/ppo-pilot-venv/bin/python -B -m unittest discover -b -s Training/ppo_avoidance/diagnostics
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/diagnostics/check_critic.py ROS1/build/i9-critic-check.json
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/diagnostics/preflight.py ROS1/build/i9-recovery-transfer-20261223 ROS1/build/i9-holdout-audit.json
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/diagnostics/stage.py ROS1/build/i9-traced-control
ROS1/build/ppo-pilot-venv/bin/python -B -m unittest discover -b -s ROS1/build/i9-traced-control/Training/ppo_avoidance -p test_curriculum_runner.py
```

The numerical fixture confirmed that the old-value/return key collision changes
value clipping. It performs no update. The logger's fixtures compare the
original and corrected key paths: GAE inputs/targets, normalized advantages and
actor probabilities remain unchanged; old-value loss inputs become distinct.
The installed dependency is never patched on disk.

Warm/compile the fresh project first using the existing Edit-mode controls,
so a long cold import cannot consume the communicator's 300-second wait:

```bash
env PPO_PILOT=cnn PPO_SHARED_GRID=48 PPO_DYNAMIC=1 PPO_CONTRACT=shared_move_wait_v2 PPO_REWARD_SCHEDULE=loop_recovery_v2 DYNAMIC_SCENARIO_OUTPUT="$PWD/ROS1/build/i9-trace-warmup.json" "$HOME/Unity/Hub/Editor/6000.6.0f1/Editor/Unity" -batchmode -nographics -quit -projectPath "$PWD/ROS1/build/i9-traced-control/project" -executeMethod DynamicScenarioVerification.Run -logFile "$PWD/ROS1/build/i9-trace-warmup.log"
```

Inspect the fresh JSON and compiler log; do not infer success from launching
the Editor. Use the actual installed Editor path if it differs.

Run two seeded Stage 1 evaluation episodes with the staged launcher, one arena,
the parent model and development seed 101. This compiles the actual staged
C# and verifies physical/reward records without learning:

```bash
ROS1/build/ppo-pilot-venv/bin/python ROS1/build/i9-traced-control/Training/ppo_avoidance/headless.py curriculum-eval --project ROS1/build/i9-traced-control/project --output ROS1/build/i9-trace-eval-launch --pilot cnn --shared-grid 48 --dynamic --contract shared_move_wait_v2 --reward-schedule loop_recovery_v2 --stage 1 --arenas 1 --memory-guard --timeout 600 ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/model.onnx ROS1/build/i9-trace-eval --episodes 2 --seed 101
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/diagnostics/check_evaluation.py ROS1/build/i9-trace-eval ROS1/build/i9-trace-eval-launch --reference ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/eval-stage-1-seed-101/evaluation.json
```

Confirm clean trainer/Editor exits and no forced shutdown in `run.json`.
The CSV may contain a next-episode shutdown tail. Retain it; join only completed
report episodes for acceptance. The final original-laptop control matched all 2,238
scored decisions, rewards and metadata checks, with 41 unscored trailing rows
(the earlier metadata version had 62). Both processes exited 0. `passed:
false` on two episodes is expected because this is not a 100-episode stage gate.
Investigate a digest mismatch; do not silently relax checks.

Reserve static holdout seeds **6101/6102** and final six-stage seeds
**7101/7102**. The audit checks previous evaluation records and a conservative
training recipe range (seeds 17–22, arenas 0/1, first one million episodes).
It does not evaluate holdouts. Keep them hidden until candidate selection;
retire exposed panels after a failed review. Development remains 101/102.

Before marking `parent_import` ready, verify both original parent fixture sets
on the i9 using the staged CPU config (the prepare command repeats these checks):

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/verify_export.py ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/checkpoint.pt ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/model.onnx ROS1/build/i9-parent-restore-101 --trainer-config ROS1/build/i9-traced-control/Training/ppo_avoidance/ppo_curriculum.yaml --fixtures ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/eval-stage-1-seed-101/action-fixtures.npz --contract shared_move_wait_v2
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/verify_export.py ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/checkpoint.pt ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/model.onnx ROS1/build/i9-parent-restore-102 --trainer-config ROS1/build/i9-traced-control/Training/ppo_avoidance/ppo_curriculum.yaml --fixtures ROS1/build/i9-recovery-transfer-20261223/experiment/attempt-001-stage-1/eval-stage-1-seed-102/action-fixtures.npz --contract shared_move_wait_v2
```

After these checks, Codex should write a new `ROS1/build/i9-readiness.json`
with the evidence paths, actual check outcomes and booleans `ready`,
`critic_loss`, `parent_import`, `seed_controls`, `trace_controls`,
`evaluator_records`, `source_contract`, `holdout_audit`. Set a boolean true
only when supported by checks. Parent restoration is enforced again by the
prepare command below, on both original recorded fixture sets. Do not reuse
the old untraced preflight attestation as proof for this new workflow.

## Prepare, then launch experiment 0

Use the **staged `control.py`**, not either old runner CLI. Preparation
copies the Stage 1 weights without reinitialization and verifies exact
policy/critic/optimizer/global-step restoration and export/action parity on
both fixture sets. A failed check prevents a prepared state. It starts no learner.

```bash
ROS1/build/ppo-pilot-venv/bin/python ROS1/build/i9-traced-control/Training/ppo_avoidance/control.py prepare --project ROS1/build/i9-traced-control/project --output ROS1/build/recovery-campaign/control-0 --bundle ROS1/build/i9-recovery-transfer-20261223 --readiness ROS1/build/i9-readiness.json
ROS1/build/ppo-pilot-venv/bin/python ROS1/build/i9-traced-control/Training/ppo_avoidance/control.py resume --project ROS1/build/i9-traced-control/project --output ROS1/build/recovery-campaign/control-0
```

CPU, one arena, v2 observations/rewards, 20% rehearsal, layout seeds 21/22,
action-sampling seeds 21/22 and targets **300,019 / 400,019** are frozen.
Weight initialization is the selected parent, not a new random seed. Distinct
layout/sampling controls are implemented in the staged launcher and tested;
using their historical values keeps the control matched as closely as possible.
CPU/hardware drift still needs to be measured against the historical reference.

Inspect the **first rollout and optimizer update**, then the first 5k summary:
row alignment, reward sums, bootstrap, raw/normalized advantages, actual loss
inputs, before/after action probabilities, throughput, bytes/step, free disk
and RAM. Live learning overhead is not established by no-update fixtures.
Stop on corrupt/missing evidence or poor resource conditions. Trace saves
refuse to continue with less than 2 GiB free. Measure whether the full control
and its four per-chunk seed evaluations fit the initial 3-hour control cap.
A shared `recovery-campaign-budget.json` under the output parent caps the
campaign at 24 hours; keep all treatment outputs under that same parent.
Preparation and child phases consume the ledger; retries cannot reset it.
After abrupt process loss, active wall time including downtime is charged
conservatively on resume. External manual checks must also be accounted for
in the campaign review. Do not reset budgets or extend a frozen run silently.

Resume completes pending evaluation before learning, retaining partial sets
and using new retry paths. Both static stages are evaluated on 101/102 after
each chunk, followed by exact restore/export checks. Both chunks run even if
the first passes. The control stops at `review_required` before Stage 3.
There is no Stage 3 path in this profile.

## Corrected critic variant

`control.py prepare --treatment critic_old_value_key` supports a separate
critic correction. Use a new staged project and new output under the same
campaign parent, the **same 200,019 parent**, seeds and targets. It changes
only the old-value buffer key through a process-local patch in the traced
trainer. The unchanged control leaves the key collision intact. Both log the
actual value-loss inputs. Never enable a fix during a control resume or modify
an existing manifest. Run the control first and validate its live traces before
interpreting treatment results. Benchmark throughput is not evidence that
this fix improves recovery; evaluate rescues and regressions separately.

## Codex task on the i9

Read HANDOFF, PLAN, DEBUG and this guide. Preserve existing files and the old
benchmark. Verify the transferred bundle, run the CPU preflight, prepare and
launch experiment 0 only after checks pass. Inspect its first rollout/update
and 5k telemetry, then complete the two-chunk static comparison within budget.
Record identities and evidence paths in the handoff. Do not start Stage 3,
retrain from 400,069, change the installed trainer or deploy. Review the control
before scheduling the corrected critic treatment or other recovery experiments.

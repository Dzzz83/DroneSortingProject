# CPU PPO benchmark

This earlier four-phase benchmark was designed for the i9-13905H / 32 GB
CachyOS machine with Intel integrated graphics (see the later two-trial v2
arena-scaling benchmark below for the completed i9 run and selection). It starts
from random weights, trains Stage 2 for 10,000 steps, resumes to 20,000, then
evaluates 20 seeded episodes each of Stages 1 and 2. It uses the curriculum's
CNN, real 48-cell sensing, loaded geometry, Move/Wait and trainer settings, with
PyTorch explicitly on CPU.
It measures throughput, not candidate quality or curriculum acceptance.
The short evaluation's `passed: false` is expected: acceptance needs 100 episodes.

No active checkpoint or model transfer is needed. No ROS installation or
NVIDIA tools are required. Unity 6000.6.0f1 must be installed and licensed;
`-nographics` still requires a working Editor installation. This Arch-based
host has not been tested. Keep the machine plugged in and other heavy work
closed while measuring. Budget roughly 30–90 minutes after setup; cold import,
timeouts and CPU speed can change this substantially.

## Setup and run

Use a clean checkout of `feat/milestone2`; preserve existing changes before
pulling. Install `uv`, Git, Unity Hub and Unity 6000.6.0f1 as needed. Open the
Editor once to establish licensing, then close it. From the repository root,
run these commands in Bash (enter `bash` first if the login shell is Fish):

```bash
uv python install 3.10.12 --no-bin --install-dir ROS1/build/ppo-python
uv venv --python ROS1/build/ppo-python/cpython-3.10.12-linux-x86_64-gnu/bin/python3.10 ROS1/build/ppo-pilot-venv
uv pip install --python ROS1/build/ppo-pilot-venv/bin/python torch==2.5.1 --index-url https://download.pytorch.org/whl/cpu
uv pip install --python ROS1/build/ppo-pilot-venv/bin/python -r Training/ppo_avoidance/requirements-pilot.txt
ROS1/build/ppo-pilot-venv/bin/python -m unittest discover -b -s Training/ppo_avoidance/benchmark -p 'test_*.py'
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/benchmark/run_cpu.py --output ROS1/build/cpu-benchmark-i9-01
```

Specify `--unity /absolute/path/to/Editor/Unity` if installed elsewhere.
Every attempt needs a new output directory. The script copies only Assets,
Packages and ProjectSettings into its own project, refuses an occupied
ML-Agents port 5004, and never opens or changes the original Unity project.
Ctrl+C saves through owned-trainer shutdown and asks its Editor to close.
On failure, inspect evidence and use a new attempt; no automatic retry or resume
of an interrupted benchmark is provided. Leave the laptop's curriculum alone.

## Results and comparison

Read `summary.json`, `manifest.json`, each phase's `run.json`, `trainer.log`,
`unity.log` and `resources.jsonl` under the output directory. The manifest
records revision, source hashes, Python and host details. Trainer logs retain
dependency versions and the selected CPU device. Confirm resume starts near
10,000 steps and reaches about 20,000 with both phases exiting normally.

`steady_steps_per_second` excludes startup using the first and last trainer
summary timestamps. Keep both training measurements; cold project import and
initial learning differ from resume. Peak summed RSS includes shared pages and
can double-count memory. Evaluation wall time includes Editor startup; also
report episode outcomes, decisions and episodes/second from the saved records.
The immature benchmark model may time out often. Its evaluation duration does
not directly predict a trained model's evaluation duration.

For a controlled machine comparison, run this same command with the same
arguments on the RTX laptop after its active curriculum stops. This command
uses CPU on both machines. The current laptop curriculum's roughly 70 steps/s
and 64-minute evaluation are historical context, not a matched comparison:
they use GPU training and a different checkpoint and episode count. A separate
GPU comparison would need its own recorded configuration. Do not infer candidate
quality or a speedup from unmatched timings.

Local preparation: three benchmark controls, nine memory-monitor controls and
five curriculum-gate controls passed; five Python files parsed with Python 3.8
grammar, CLI help worked, and required ROS typecheck reported zero errors and
warnings. Existing curriculum Unity compilation and 18,867 fixture assertions
are reused from the unchanged curriculum sources. Full CPU training and Unity
startup on the i9 remain unverified until this benchmark runs there.

## Minimal v2 arena benchmark on the i9

Published on `feat/milestone2` in `db91583` and subsequently completed on the
i9 (see [reported results](#reported-i9-result-and-current-selection) below and
[i9 recovery control](i9-recovery-control.md) for the follow-on Experiment 0 run).

This replaced repeating the old four-phase benchmark for the migration decision.
Pull `feat/milestone2` into a clean isolated checkout. Keep the existing CPU
Python 3.10.12 environment, Unity 6000.6.0f1 license and the documented
libcrypt compatibility directory/`LD_LIBRARY_PATH` from that laptop's setup.
Do not run either curriculum experiment or modify their manifests.

Run only **two 5,000-step CPU trials**, one arena then two. Both restore the
same freshly generated 32-input network, critic and optimizer at step zero.
No current checkpoint transfer is needed. The schedule is `loop_recovery_v2`,
Stage 2, seed 22, 48-cell shared sensing and unchanged PPO batch/buffer settings.
This measures total learner steps/s, not per-arena steps/s. Cold import belongs
to phase wall time; use first-to-last summary timestamps for throughput.

```bash
ROS1/build/ppo-pilot-venv/bin/python -m unittest discover -b -s Training/ppo_avoidance/benchmark -p 'test_*.py'
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/benchmark/run_arena_scaling.py --output ROS1/build/cpu-v2-arena-benchmark-01
```

Specify `--unity ABSOLUTE_EDITOR` if needed. Output must be new and under
`ROS1/build`. The helper makes an isolated Unity copy, forces CPU and disables
CUDA visibility, checks RAM and port ownership, retains resource/log evidence,
uses the existing memory guard and closes only its own child processes.
It checks exact restoration and repeated export/action parity before the trials
and after each one. A failed or interrupted phase stops the benchmark; preserve
its evidence and investigate before retrying under a new output path.

Read `summary.json`, `manifest.json` and each `*-launch/{run.json,resources.jsonl,
trainer.log,unity.log}`. Report both total steps/s, actual saved steps, full wall
time, available RAM/PSI, peak summed RSS and shutdown/restore results. Keep
Unity allocation/import errors visible even if exits are normal. Do not claim
policy acceptance, long-term stability or a matched GPU speedup. No full seeded
evaluation is needed for this throughput-only decision.

Choose two arenas only if its measured throughput improves meaningfully
(proposed threshold: 10%) without memory pressure or failures. If the difference
is under 10%, retain one arena; repeat only if contradictory logs or strong timing
noise make the decision uncertain. Do not benchmark more arena counts yet.
Arena count changes the training conditions; the future migrated experiment
must record the selection rather than modifying the old experiment in place.

Optional representative checkpoint check: supply both `--candidate DIRECTORY`
(containing `checkpoint.pt`, `model.onnx`, `trainer.yaml`) and `--fixtures FILE`
(matching recorded `action-fixtures.npz`). Both trials start from that same
saved step and finish about 5,000 steps later; all outputs remain disposable
benchmark candidates. This optional mode is not required for the initial i9 run.

**Codex handoff on the i9:** read this section, inspect Git status and the prior
CPU setup README, confirm CPU package versions/license, run the four benchmark
controls, then the command above. Do not repeat the earlier scratch/resume/40
long-timeout evaluation benchmark. Report results and recommend one or two
arenas. Stop after the benchmark. Future curriculum migration needs the latest
frozen candidate and evidence from the original laptop, an explicit environment
migration record, strict restoration/action parity and the existing stage review
boundary. Do not start Stage 3 as part of benchmarking or migration preparation.

Local helper verification before the i9 run passed four buffered benchmark
controls. The Noetic typecheck attempt then failed at `newuidmap` because the
container was stopped; no ROS production source changed for this helper. The
i9 arena-scaling comparison later completed as recorded below (Experiment 0
subsequently completed at 400,030 steps; see [i9 results](verification.md#i9-control-results)).

## Reported i9 result and current selection

The user supplied completed results from `db91583`: one arena measured
67.17 total learner steps/s and two measured 103.12, a 53.5% gain. Full phase
wall times were 231.33/86.12 s; peaks were 17.76/10.13 GiB summed RSS, with
cold import only in the first phase. Available RAM minima were 12.91/17.96 GiB;
sampled PSI was zero and no guard triggered. Both trainer/Editor pairs exited
normally. Raw evidence remains on the i9; these figures were not rerun here.

The user chose **one arena for the recovery control and matched treatments**.
Do not repeat benchmarks or silently change arena count during resume. Use
[the i9 control guide](i9-recovery-control.md) for the new workflow. Throughput
results do not establish model quality or long-run trace overhead.

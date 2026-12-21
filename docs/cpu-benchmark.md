# CPU PPO benchmark

This independent benchmark is for the i9-13905H / 32 GB CachyOS machine with
Intel integrated graphics. It starts from random weights, trains Stage 2 for
10,000 steps, resumes to 20,000, then evaluates 20 seeded episodes each of
Stages 1 and 2. It uses the curriculum's CNN, real 48-cell sensing, loaded
geometry, Move/Wait and trainer settings, with PyTorch explicitly on CPU.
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

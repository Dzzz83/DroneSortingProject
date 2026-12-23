# i9 experiment 0 results — 2026-12-23

The one-arena CPU unchanged traced control completed both Stage 2 chunks and
all eight 100-episode evaluations, then stopped at `review_required` at
**400,030 steps**. Stage 2 did not pass. No Stage 3 or deployment occurred.

| Saved steps | Stage 1 goals, seeds 101 / 102 | Stage 2 goals, seeds 101 / 102 | Stage 2 timeouts | Contacts |
| --- | --- | --- | ---: | ---: |
| 300,034 | 100 / 100 | 90 / 88 | 22 | 0 |
| 400,030 | 100 / 100 | 95 / 93 | 12 | 0 |

Stage 2 requires at least 95/100 goals on each seed, so the final seed 102 set
fails the gate. Final aggregate goals match the original 400,069-step v2
reference's 95/93; this alone does not establish trajectory equivalence or
causal reproducibility. Neither a corrected-critic treatment nor a recovery
review/holdout acceptance was performed.

| Chunk | Measured steady training steps/s | Full training wall time | Peak summed RSS |
| --- | ---: | ---: | ---: |
| 200,019 → 300,034 | 97.72 | 1,080.88 s | 10.75 GiB |
| 300,034 → 400,030 | 99.21 | 1,030.61 s | 5.52 GiB |

Training rates use first-to-last trainer summary timestamps. RSS includes
shared pages and can double-count memory. All ten trainer/evaluator and Editor
pairs exited 0 without forced shutdown. Both training trace completion markers
exist (100,015 / 99,996 rows, 4,521 / 4,533 minibatch updates), with the original
critic value-key alias retained. Both final checkpoint restores matched policy,
critic, optimizer and global step, matched 200 recorded actions, and produced
byte-identical repeated exports. All eight CSV/report joins passed publication
validation: 454,004 scored decisions; unscored shutdown tails remain local.

The recorded control/campaign budget used 5,270.01 seconds (87.83 minutes),
including preparation and the initial failed launch. This is ledger accounting,
not total interactive elapsed time: external preflight/manual checks are
recorded separately in readiness and must be included in campaign review.
The control's hard limit was three hours and the shared campaign limit is 24 hours.

## Setup and repair evidence

The code/source baseline was `aedf193`, with Python 3.10.12, PyTorch 2.5.1+cpu,
Unity 6000.6.0f1, one 48-cell arena, the verified 200,019-step Stage 1 parent,
20% rehearsal and sampling/layout seeds 21/22. Parent hashes and the complete
transferred bundle verified. The first control failed before learning because
the pinned trainer's loader did not map CUDA-tagged tensors to CPU. The retry
used a process-local `torch.load(..., map_location='cpu')` mapping in the traced
entry point. Installed ML-Agents, transferred weights and old manifests were
not modified. Both parent fixture sets passed 200-sample exact restoration and
repeated-export checks. Thirteen affected diagnostic tests passed; the valid
28 staged-runner tests were reused with identical runner bytes. Fresh staged
Unity warmup passed 76 assertions. The two inference-only parent episodes
matched 2,238 historical scored decisions, reward/physical metadata and digests.

First live rollout/update inspection verified parent weights/optimizer,
Unity row alignment and rewards, critic values/bootstrap, raw GAE and targets,
normalization, loss inputs and before/after action probabilities. The maximum
reward-component rounding difference was 4.06e-8. First steady 205k–210k training
measured 91.67 steps/s. The telemetry snapshot recorded about 1,053 trace bytes
per processed row, zero memory PSI/task swap and about 447.5 GiB free disk.
These early observations do not establish long-term allocation stability.

Unity logs retained prewarm, licensing-refresh, import/allocation-eviction and
debugger warnings. The missing training-status-file warning and PyTorch load
future-warning were also retained. Normal exits do not imply error-free logs.
Full logs, binary checkpoints, ONNX exports, resource samples, decision CSVs,
actions and compressed learning/fixture traces remain preserved locally under
`ROS1/build/recovery-campaign/control-0-cpu-load-02`; the failed first attempt
remains under `control-0`. No model binary is deployed or included in this
compact results publication.

## Published records

`summary.json` contains measured phase metrics. `chunks/` contains the eight
full per-episode evaluation reports, ten launch records, both export checks and
both learning-completion records. `preflight/` and `records/` preserve selected
original attestations, manifests, state, budgets and live inspections. Historical
absolute local paths inside copied records are provenance, not portable resume
instructions. `publication-validation.json` records newly checked joins, hashes
and exits. `provenance.json` maps copied records to local sources; `SHA256SUMS`
covers every published file except itself. Raw local experiment files were not
rewritten for publication. Review the completed control before authorizing
another experiment; Stage 3 and deployment remain blocked.

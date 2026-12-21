# Handoff — PPO refactor and dynamic obstacle training

## Continuation snapshot — 2026-12-21, about 21:15 +07

The user is preparing a live demo for **2026-12-22** and wants fast, consistent
Round 6 navigation. The agreed refill/reporting fixes and publication are complete.
The subsequent Run Analysis scroll repair is local and uncommitted: live updates
retain chart and event controls instead of replacing the panel. The user reported
that the first attempt still jumped to the top. A follow-up browser inspection
found cached old code (canvas parent `DIV`) while HTTP served the new renderer
(canvas parent `SECTION`). Versioned workspace entry, analysis import and CSS URLs
now force the updated module graph on refresh. Both focused Node suites passed,
including renderer and asset-version checks. The live page loaded the new DOM after
reload; the run had arrived by then. A separate simulated 2 Hz feed confirmed the
new renderer, retained scroll at 887.2 px across updates 8–18 and preserved expanded
events/focus. Earlier simulated browser evidence had used cached code and does not
verify the repair. The user’s browser still needs confirmation. Refresh the analysis
tab once (this starts a new browser observation window); ROS needs no restart.
The user also requested plain dashboard wording. The follow-up removes the
rolling-estimates subtitle, states the chart clock as time since opening the page,
collapses the colour explanation under Chart key, and simplifies labels/messages
across analysis, history, comparison and diagnostics. Asset URLs now use
`wording-3`; the browser loaded the new wording and Chart key correctly. The two
Node suites passed; source syntax and diff checks passed. These UI changes remain
local and uncommitted.
Do not automatically start predictive-avoidance work or more mission trials.
Read the demo section below, [diagnosis/results](round6-highspeed-diagnosis.md),
and [README demo settings](../README.md#status-and-limits) for that workflow. Read
[Checkpoint 5](PLAN.md#ppo-5) only when continuing training work.

**Published state:** branch `feat/milestone2`, HEAD and fetched upstream
`aa831fe`, with the push independently verified against GitHub. Commits:
`064ef12` teammate extended scene; `5fffe71` curriculum/reward experiment;
`aa831fe` refill/reporting repair and project records. No additional merge was
needed because the scene commit was already an ancestor. Both training paths
remain in the repository; the deployed model is still Round 6. Only
`docs/DESIGN.md` and `docs/.impeccable/design-full.md` remained staged and
unpublished after the push. Preserve them. This compaction documentation update
is local and uncommitted; no new publication was requested.

**Training snapshot, read from files without controlling processes:** original
`cp5-20261221-01` remains `interrupted` at 500,085. Separate authorized
`cp5-reward-v1-20261221-01` is `evaluating`, Stage 2, step **400,082**, in
`attempt-000-stage-2`, target 400,056. Its completed reports have:

| Evaluation | Goals | Timeouts | Contacts |
| --- | ---: | ---: | ---: |
| Stage 1 seed 101 | 100/100 | 0 | 0 |
| Stage 1 seed 102 | 100/100 | 0 | 0 |
| Stage 2 seed 101 | 85/100 | 15 | 0 |

Stage 2 seed 102 was still incomplete: the latest read contained 85 episodes,
72 goals and 13 timeouts. Its count was advancing between reads. The first
candidate already misses Stage 2's 95% requirement on seed 101. Do not promote it,
mark Checkpoint 5 complete, or treat the partial seed set as a final gate.
All these reports identify model SHA-256
`fc7e97d857c6dead2222969bb44e62c1588995e04a371e6ef270163e660695e9`.
The runner had zero completed chunks recorded; evaluation/export verification
and the second authorized chunk may still be pending. Re-read live state before
reporting progress or taking action. This update does not authorize any additional
training beyond the existing two-chunk experiment and its `review_required` stop.
Do not resume the original run or disturb the independent i9 benchmark.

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
The separate staged design files remain excluded. This task did not stop or
restart curriculum training or inspect the independent i9 benchmark. Read its live state before reporting progress;
the earlier curriculum handoff below retains its original context.

## Earlier reward experiment launch record — 2026-12-21 20:03 +07

Four of six checkpoints remain verified. Checkpoint 5 is still blocked by the
original retention regression; Round 6 remains deployed. See the
[experiment plan](PLAN.md#stage-2-reward-experiment) and [verification](verification.md#cp5-reward-experiment).

The separate run `ROS1/build/curriculum-results/cp5-reward-v1-20261221-01`
started from **step 300,056**, Stage 2. Its first chunk uses seed 21 and target
400,056 in `attempt-000-stage-2`. Its project
is `ROS1/build/reward-experiment-check/unity`, a fresh isolated copy of the
revised sources. The import rechecked the accepted parent SHA-256 from the pause
record, copied the full checkpoint and saved Stage 1 evidence, strictly restored
policy/critic/Adam state and global step, and matched all 400 saved action samples
across seeds 101/102. Repeated exports were byte-identical to the accepted ONNX.
The manifest records rewards, parent/evidence hashes, frozen sources, config,
seeds 21/22 and targets 400,056/500,056. Preserve this project and run directory.

Verification passed: 63 Unity controls, seeded communicator contact replay twice,
17 runner/preflight tests, five curriculum gate tests, five Python parses and
the required typecheck (zero errors/warnings). No new policy-quality result was
available at launch. Full evidence and the existing Unity warnings are recorded in
[verification](verification.md#cp5-reward-experiment).

**The user authorized the prepared two-chunk experiment. Keep the original run paused.**
Runner identity and launch command are recorded in the new run’s
`authorized-resume-001.json`; launch log is `authorized-resume-001.log`. Recorded
PID is 638141 (check process-start identity before signaling). The trainer reached 305,000 steps in its first summary (108.851 s after launch).
At launch no new evaluation results were available; inspect live `state.json` and logs
before reporting progress. State records the last saved chunk boundary, not
every in-memory training step.
The new runner stays in Stage 2 for both planned chunks,
evaluates stages 1 and 2 with seeds 101/102 after each, retains both candidates,
and stops at `review_required` before Stage 3 even if the first candidate passes.
Explicit resume completes pending evaluation before any more training; interrupted
sets remain preserved and missing sets restart under new paths. Do not interpret
implementation checks as evidence of improved policy quality.

The original run remains paused at 500,085 steps. Its state and all checkpoint,
export and deployed-model hashes still match the pause snapshot. The independent
i9 benchmark was not inspected, stopped or duplicated. This launch record predates
the publication recorded above; staged design changes remain preserved.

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

**Next.** Implement Checkpoint 5's staged curriculum and seeded evaluations using
new run IDs and recorded configs/contracts. Start from random weights; no
Checkpoint 4 model was trained or deployed. The existing shared-sensing export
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
design files. Read the [sensing plan](PLAN.md#ppo-3),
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

## Decisions for later PPO checkpoints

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
trial versions and evidence. [Repair plan](PLAN.md#prevent-command-starvation-during-loaded-navigation) records the completed work.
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

# Drone Sorting Project

## Overview

A Unity/ROS warehouse simulation focused on obstacle avoidance while carrying a
package. ROS owns map storage, local-goal selection, selectable A*/heuristic/D* Lite/PPO
avoidance, clearance approval and movement commands. Unity owns local collider occupancy, kinematic execution,
collision observations and package mechanics. Unity never supplies a route.

The supported scene is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.
The current workflow starts with a package physically attached by fixture setup
and performs loaded A-to-B navigation. The extended yard includes two
approach-triggered forklifts: one crosses 10 m at 1.5 m/s, holds for 5 seconds
and returns; the second travels 19 m toward Warehouse A at 1.5 m/s and parks
until course reset.
See [traffic behavior and setup](docs/operations.md#warehouse-forklift).
All four modes share a constant-speed executor that can turn at any horizontal
angle. A* and D* Lite search eight
directions and shorten routes using clear straight lines. PPO steers directly.
The heuristic steers toward the destination and steps around obstacles on a
chosen side. See the [four-mode speed trials](docs/verification.md#checkpoint-5-ppo-and-speed-limits),
[heuristic run](docs/verification.md#checkpoint-4-rule-based-avoidance),
[grid planner comparison](docs/verification.md#checkpoint-3-grid-planners),
[shared motion checks](docs/verification.md#checkpoint-2-shared-motion)
and [earlier four-mode baselines](docs/verification.md#checkpoint-1-local-baselines).

[Local experiment history](docs/operations.md#local-experiment-history) is optional.
Use `--record` on automated speed trials to queue metrics for PostgreSQL and
export selected runs by UUID. Navigation works with the database offline.

Autonomous pickup and drop-off remain future work. Those phases will use the
retained package-facing RGB-D camera, YOLO localization, gripper operations
and physical acknowledgements.

Obstacle observations are ideal simulated occupancy, including behind walls.
They are not camera/LiDAR measurements. The rolling grid is 12 × 12 × 6 m,
with 0.25 m cells (48 × 48 × 24), requested at 10 Hz. Version 2 snapshots
also carry instantaneous collider velocity for all four planners. Checkpoint 3
selected 12 m after 16 m trials failed the starvation gate; `DRONE_OCCUPANCY_SIDE=64`
or `32` remains available for comparison. See the [sensing contract](docs/data-contracts.md#occupancy-transport)
and [scene mover setup](docs/operations.md#shared-sensing-and-scene-movers).
ROS retains last-seen occupancy for search; immediate motion requires fresh free-space coverage of the
whole loaded stopping sweep. Vehicle orientation stays fixed during travel.
The heuristic extends clear legs along the goal bearing up to 4 m, bounded by the destination
and current loaded clearance. Its 0.25 m probe increment remains the lateral
bypass step, so opening detection still uses short decisions. All four modes use
the same movement publisher and fresh loaded clearance checks.

[Checkpoint 5](docs/PLAN.md#ppo-5) remains open. The revised reward run
finished at 500,067 steps. Stage 1 passed both seeds, but Stage 2 scored
95/100 and 89/100 against a 95/100 target on each. The runner stopped for
review before Stage 3. See the [results](docs/verification.md#cp5-reward-results)
and [loop diagnosis](docs/DEBUG.md). The separate 32-value preflight is
implemented and [verified](docs/verification.md#cp5-recovery-preflight), including
configured Noetic checks. Its [prepare-only command](docs/operations.md#recovery-preflight-v2)
creates no weights. The v2 run stopped for review at 400,069: Stage 1 retained 100/100 on both
seeds; Stage 2 scored 95/93 and failed. No Stage 3 is authorized;
see [handoff](docs/HANDOFF.md) for its review boundary. Round 6 remains deployed.

The next recovery comparison will run on the i9 with **one arena**, using a
fresh traced control fork of the passing Stage 1 parent. See the
[i9 transfer and launch guide](docs/i9-recovery-control.md). The verified checkpoint/evidence
bundle is available through Git LFS under `artifacts/ppo/`; preparation starts no
learner. Stage 3 remains blocked pending the recovery review.

## Setup and commands

Use Linux, Unity **6000.6.0f1**, ROS **Noetic** (native or the existing Distrobox
`ros-noetic`), and ROS system Python with NumPy. The ROS-TCP endpoint is on port
10000. Noetic and the optional host detector use separate Python environments.

From the repository root, build the existing prepared workspace if needed:

```bash
mkdir -p ROS1/build/milestone2/verification
distrobox enter --name ros-noetic -- bash ROS1/scripts/internal/build_workspace.sh "$PWD" "$PWD/ROS1/build/linux-camera-workspace" "$PWD/ROS1/build/ROS-TCP-Endpoint" "$PWD/ROS1/build/milestone2/verification"
```

From the repository root, run one command at a time:

**A***

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=0.6 dashboard:=true
```

**D* Lite**

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=0.6 dashboard:=true
```

**Heuristic**

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic speed:=0.6 dashboard:=true
```

**PPO** (experimental, optional). With the existing Noetic Python 3.8
typecheck environment and system NumPy on Linux x86-64, install the inference
dependencies once inside Noetic from the repository root. The target directory
is local to this checkout. Other planners do not need it.

```bash
ROS1/build/typecheck-venv/bin/python -m pip install --target ROS1/build/ppo-deps --no-deps \
  onnxruntime==1.9.0 protobuf==3.20.3 flatbuffers==2.0.7
```

Launch from the host repository root with the local dependencies on the search path.

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=round6 speed:=0.6 dashboard:=true
```

**Round 7** (`ppo_contract:=traffic_v1`, opt-in) is the policy trained for moving obstacles at
0.6-2.0 m/s. It uses the same dependencies and its own model:

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=traffic_v1 speed:=2.0 dashboard:=true
```

**Transformer** (`ppo_contract:=history_v1`, opt-in) remembers the last 12.8 s and can wait. It is trained at
1.2-2.0 m/s for the scene's timed forklifts, which Round 7 was not. Same dependencies, own model:

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=history_v1 speed:=1.4 dashboard:=true
```

On Windows without native ROS, run ROS in Docker and Unity on the host:

```bash
docker build -t drone-sorting-ros -f ROS1/docker/Dockerfile ROS1
docker run --rm -p 127.0.0.1:10000:10000 drone-sorting-ros roslaunch drone_sorting warehouse.launch algorithm:=ppo
# or one recorded flight, with Unity closed beforehand (set UNITY to your Unity.exe):
bash ROS1/docker/live_trial.sh my-run algorithm:=ppo
```

Rebuild the image after changing anything under `ROS1/`. The dashboard listens only on
localhost inside the container, so it is not available this way.

For calling Unity (running in host OS) from a Distrobox container, use the following prefix:
```bash
sudo env UNITY_MODE=manual
# with the option of specifying a Python path
sudo env UNITY_MODE=manual DETECTOR_SETUP_PYTHON=</path/to/python3>
# Example:
sudo env UNITY_MODE=manual DETECTOR_SETUP_PYTHON=/home/hungg/.pyenv/versions/3.11.9/bin/python3
```

Open [Live Monitor](http://localhost:10002), then open `TwoWarehouseDelivery`
in the pinned Unity Editor and press Play.
The loaded fixture closes the jaws and attaches the package before publishing
occupancy. Do not manually steer or reset during a measured run. Stop Play and
press Ctrl+C in the ROS terminal to stop the graph. Use a fresh graph/Play session
for every attempt. The optional observer is enabled with `dashboard:=true` and
requires `python3-aiohttp` inside Noetic. The [read-only monitor](docs/operations.md#manual-dashboard-comparison)
on port 10002 works without PostgreSQL. Loaded arrival leaves the package attached.
[Run Analysis and Diagnostics](docs/operations.md#live-analysis-and-diagnostics)
share the observer. Run Analysis updates charts in place while you scroll.
Add `diagnostics:=true` to inspect the controller at 2 Hz.
Run [History and Comparison](docs/operations.md#offline-dashboard) separately
on port 10003 with the host history environment. These pages work with ROS
and Unity stopped. A physical pass can still fail the speed check. Use the
benchmark report for the combined verdict.

`ROS1/scripts/setup_demo.sh` retains project-local detector/endpoint installation
for a fresh machine. It installs the optional YOLO environment and needs network
access; existing loaded-navigation installations do not need to rerun it.

## Project structure and components

- `ROS1/package/python/drone_sorting/mapping/`: explicit occupancy, clearance,
  grid search and local goals.
- `control/`: the sole movement controller and ordered trajectory/STOP protocol.
- `interfaces/`, `mission/`, `perception/`: transport contracts and reusable later
  visual pickup/delivery logic; no package position is supplied to vision.
- `dashboard/` and `ROS1/package/web/dashboard/`: optional physical observer.
- `Unity/Assets/Scripts/`: scene, occupancy publisher, package camera, command
  executor, collision and package mechanics.
- `ROS1/tests/`, `Unity/Assets/Editor/WarehouseVerification.cs`: retained checks
  and independent physical trial recorder.

## Status and limits

Cleanup removed the force-flight bench, surround cameras, LiDAR/front sensors,
depth-ray mapping, native ray extension, old scenes/launchers and offline sensor
experiments. Unity physics remains for collision, package release and settling.
Old source is recoverable at `experiment/front-side-sensors`, commit `2de6c72`.
Selected old ignored evidence was deleted without upload.

See the [recorded runtime comparison](docs/verification.md#recorded-runtime-comparison--2026-12-14)
for the earlier 0.4 m/s examples, where heuristic had the shortest duration.
The [historical speed-ceiling results](docs/verification.md#smooth-speed-ceiling--implemented-and-accepted-2026-12-14)
record the accepted ramped runs and their different speeds. Single examples
have not established a reliable performance ranking. Final ROS checks, Catkin rebuild,
Unity compilation and scene/occupancy controls passed. See the verification record for reused physical evidence and limitations.
No camera-based obstacle avoidance, force-driven flight or autonomous full delivery
is established by this workflow. The current loaded fixture and collision rules
do not implement the scoped contact permissions required for visual pickup/place.

## Further documentation

[Operations](docs/operations.md) · [Architecture](docs/ARCHITECTURE.md) ·
[Mission plan](docs/PLAN.md) ·
[Cleanup plan](docs/CLEANUP_PLAN.md) · [Handoff](docs/HANDOFF.md) ·
[Setup/troubleshooting](docs/setup-and-troubleshooting.md) ·
[A* and D* Lite explained](docs/astar-and-dstar-lite.md)

Route-planning calls publish cumulative timing totals and log each call's duration
and result. See [runtime output](docs/operations.md#runtime-output) for the timing
boundary and `ROS1/tools/analyze_planning_trial.py` summary command.
The automated speed runner also writes a [versioned run record](docs/operations.md#run-record-version-1)
with physical motion, wait intervals, planning costs and verification coverage.
Use the [benchmark runner](docs/operations.md#repeatable-benchmarks) to rotate
planners, resume an interrupted matrix and export per-speed JSON and CSV reports.
The [earlier manual planning comparison](docs/planning-comparison.md#latest-manual-comparison--2026-12-14)
records A* at 773.943 ms total and D* Lite at 715.588 ms: 7.54% less total
planning time for D* Lite, with fewer calls but a slower average call. Both
logged ARRIVED; these manual logs do not establish physical acceptance or a
reliable performance ranking. The report also retains the earlier accepted pair.

Algorithm selection is read once at startup (`astar` by default). Tuning is in
`ROS1/package/config/navigation.yaml`; speed remains a launch argument. Heuristic
mode uses occupancy corridors and bypass memory without A* fallback. See
[the checkpoint archive](docs/CHECKPOINTS.md) for the original sequence.

The launch argument `speed` sets travel speed in m/s (default 0.4, maximum 2).
Use **0.6 m/s** for a shared comparison. All eight attempts at that target
passed the [pilot](docs/verification.md#checkpoint-8-benchmark-pilot).
All four planners reached the goal at 1.2 m/s, but D* Lite failed one speed
check there. A later [diagnostics run](docs/verification.md#checkpoints-10-to-12-dashboard-integration)
also recorded D* Lite command starvation at 0.6 m/s. These samples do not
establish reliability. PPO circled Warehouse B at 2 m/s. Speeds above
0.6 m/s are experimental for this model.
On the extended two-forklift course, the refill/reporting repair passed three
fresh Round 6 trials at **1.2 m/s** in 107–109 seconds. Use that tested speed for
demo rehearsal; 1.6 and 2.0 m/s contacted the moving second forklift. These
headless results do not establish general dynamic safety or visible-Editor
repeatability. See [diagnosis and all attempts](docs/round6-highspeed-diagnosis.md).
For that demo configuration, run from the repository root, then press Play in
the saved `TwoWarehouseDelivery` scene:

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=round6 speed:=1.2 dashboard:=true
```

Stop Play and ROS between attempts and start the scene fresh. The 1.2 m/s result
is a tested configuration, not a proven boundary above which every run fails.

Round 7 (`traffic_v1`) passed five of five recorded headless runs at **2.0 m/s** and two of
two at 1.2 m/s on this course before its forklifts were timed to meet the drone. See
[results and limits](docs/ppo-round7-traffic.md).

The transformer (`history_v1`) passed nine of nine recorded headless runs with the timed forklifts, three each at
1.2, 1.4 and 2.0 m/s, and arrived on 205 of 210 unused offline trips. All of it is on this one course. See
[results and limits](docs/superpowers/specs/2026-12-26-student-design.md).

All modes turn without braking between connected level segments. Vertical
movement requires a separate chain. If approved movement runs out, Unity
holds position until ROS confirms STOP and restarts from the measured pose.
Route planning now runs in one bounded worker. The movement owner continues
checking the existing route and wakes on useful feedback to refill promptly;
status remains capped at 50 Hz. Safety budgets and STOP/restart rules are unchanged.
Refill pieces shorten to the remaining queue allowance so coordinate rounding
does not withhold an otherwise valid continuation at the 0.24 m boundary.
See [planning and movement](docs/data-contracts.md#planning-and-movement) and the
[starvation repair verification](docs/verification.md#command-starvation-repair).
Use matching ROS and Unity sources. Older executors report
`constant_chain_unavailable` in ROS and cannot start the current workflow.

The yard now has three staggered cargo groups plus a forklift and pallet cargo
moved into the right corridor. Dashboard maps match the saved scene. The first
staggered arrangement passed Edit-mode clearance checks; the later right-side
changes were tested with the earlier axial heuristic at 167.494 s loaded duration,
1.643 m/s peak, zero observed contacts or detachment. See
[heuristic verification](docs/verification.md#longer-safe-heuristic-legs--2026-12-14).
Earlier accepted physical and planning-time results use the original obstacle
arrangement. See
[layout verification](docs/verification.md#right-side-cargo-relocation--2026-12-14)
and [manual comparison commands](docs/operations.md#manual-dashboard-comparison).

D* Lite retains grid search costs while repairing changed observed-space edges.
It shares A*'s local-goal selector and the same loaded-sweep/trajectory safeguards.
Set `dstar_lite.max_expansions` in `navigation.yaml` (default 4000 queue repairs
per whole planning call); budget exhaustion holds and resumes the pending goal.
Startup selection and ROS logic are tested. The first D* Lite ROS/Unity attempt
exposed a rounded STOP-feedback route-reuse defect; the repair and a fresh run
passed with zero reported contacts or detachments and a confirmed stopped/empty
queue. Repeatability and a performance advantage remain unproven. See [verification](docs/verification.md).

PPO mode (`algorithm:=ppo`, experimental) steers with a policy trained in Unity
(`Unity/Assets/PPO`, `Training/ppo_avoidance`). From each fresh
`/drone/occupancy` snapshot it reads how far the loaded safety box can move in 16
directions and turns by up to 12 degrees per 0.1 simulated seconds at default settings. Like every planner, it uses
the shared level steering protocol and fresh loaded clearance checks. Keep `speed` within the trained 0.3-0.6 m/s. The node needs
`onnxruntime` and the model at `ROS1/package/models/ppo_avoidance.onnx`; it holds
with the reason in the navigation status if the live drone box is larger than the one it was checked for. The policy has no
map, only a memory of where the current trip has been, so it can still follow a
wall the wrong way. It reports a stall after 30 simulated seconds of continuous planning
within 0.5 m of its anchor. For the PR author’s four recorded PPO runs see
[verification](docs/verification.md#ppo-steering-live-runs--2026-12-19). `Training/ppo_avoidance/fly_course.py`
flies the real controller offline on the exported course with its forklifts; ROS transport and
rendering are not simulated. Use the [ROS/Unity speed runner](docs/operations.md#automated-speed-trials) for validation.

For Linux GPU setup and opt-in encoder probes, see the
[training pilot commands](docs/operations.md#experimental-ppo-training-pilot).
The explicit `shared_move_wait_v1` candidate adds shared-grid CNN decisions,
intentional waits through the existing STOP handshake, and seeded dynamic
training with elapsed-time rewards. Round 6 remains the default. See
[dynamic training and live Move/Wait](docs/operations.md#dynamic-training-and-live-movewait)
for opt-in commands and [Checkpoint 4 evidence](docs/verification.md#ppo-dynamic-movewait-checkpoint-4).
No candidate policy-quality or predictive-safety claim follows from these controls.

For the next v2 investigation, [stage the traced runner](docs/operations.md#ppo-learning-traces)
before preparation. It records Unity rewards and PPO decisions through each
optimizer update in a separate copy. Existing runners keep their original logging.

The [PPO refactor record](docs/verification.md#ppo-refactor-checkpoint-1)
documents the Round 6 baseline, seeded replay and loaded smoke checks.
See [planner architecture](docs/ARCHITECTURE.md)
for policy encoding, navigation state and training responsibilities.

CPU-only machine comparison: see the independent [PPO CPU benchmark](docs/cpu-benchmark.md).

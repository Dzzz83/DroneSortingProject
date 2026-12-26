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
# Include live /ppo steering-distribution telemetry:
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=round6 speed:=0.6 dashboard:=true ppo_visual:=true
```

**Round 7** (`ppo_contract:=traffic_v1`, opt-in) is the policy trained for moving obstacles at
0.6-2.0 m/s. It uses the same dependencies and its own model:

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=traffic_v1 speed:=2.0 dashboard:=true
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

Open [Live Monitor](http://localhost:10002) (or [PPO Directions](http://localhost:10002/ppo) when running `algorithm:=ppo dashboard:=true ppo_visual:=true`), then open `TwoWarehouseDelivery`
in the pinned Unity Editor and press Play.
The loaded fixture closes the jaws and attaches the package before publishing
occupancy. Do not manually steer or reset during a measured run. Stop Play and
press Ctrl+C in the ROS terminal to stop the graph. Use a fresh graph/Play session
for every attempt. The optional observer is enabled with `dashboard:=true` and
requires `python3-aiohttp` inside Noetic. The [read-only monitor](docs/operations.md#manual-dashboard-comparison)
on port 10002 works without PostgreSQL. Loaded arrival leaves the package attached.
[PPO Directions](docs/operations.md#ppo-directions), [Run Analysis and Diagnostics](docs/operations.md#live-analysis-and-diagnostics)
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

Previous milestone cleanup retired the force-flight bench, surround cameras,
LiDAR/front sensors, depth-ray mapping, native ray extension, old scenes/launchers
and offline sensor experiments (recoverable on `experiment/front-side-sensors`,
commit `2de6c72`). Unity physics remains for collision, package release and
settling.

See [the verification record](docs/verification.md) and
[planning comparison](docs/planning-comparison.md) for recorded baseline,
speed-ceiling, layout and repair trials. Single sample runs do not establish
general repeatability or a planner ranking. No camera-based obstacle avoidance,
force-driven flight or autonomous full delivery is established by this workflow,
and the current loaded fixture/collision rules do not implement scoped contact
permissions for visual pickup/place.

## Further documentation

[Operations](docs/operations.md) · [Architecture](docs/ARCHITECTURE.md) ·
[Mission plan](docs/PLAN.md) · [Handoff](docs/HANDOFF.md) ·
[Setup/troubleshooting](docs/setup-and-troubleshooting.md) ·
[A* and D* Lite explained](docs/astar-and-dstar-lite.md) ·
[Checkpoint criteria](docs/CHECKPOINTS.md)

## Operating limits and planner notes

- **Targets and timing:** `speed` sets travel speed in m/s (default `0.4`,
  maximum `2.0`; use `0.6 m/s` for shared baselines). Planning runs in one
  bounded worker while `control/motion_controller.py` checks loaded sweeps,
  manages STOP/restart from confirmed feedback, and caps status at 50 Hz.
  All modes turn without braking between connected level segments and stop
  before vertical legs or on queue drain. ROS and Unity sources must match;
  older executors report `constant_chain_unavailable`. See
  [planning and movement](docs/data-contracts.md#planning-and-movement) and
  `ROS1/tools/analyze_planning_trial.py` / `ROS1/tools/run_benchmark.py` for
  metrics and matrix trials.
- **A* and D\* Lite:** Algorithm selection is read once at startup (`astar` by
  default) with tuning in `ROS1/package/config/navigation.yaml`. D\* Lite sets
  `dstar_lite.max_expansions` (default `4000`) and holds safely on budget
  exhaustion to resume on later updates. See
  [verification](docs/verification.md) for recorded grid comparisons and prior
  command-starvation notes.
- **Heuristic:** Uses occupancy corridors and bypass memory without A* fallback;
  see [operations](docs/operations.md#runtime-output).
- **PPO (`algorithm:=ppo`, experimental):** Reads fresh `/drone/occupancy`
  16-direction loaded clearances and trip memory, turning up to `12°` per
  `0.1 s` at default settings and holding on stall (30 sim s within 0.5 m) or
  oversized envelopes. Requires `onnxruntime` and
  `ROS1/package/models/ppo_avoidance.onnx` (`round6` default, trained at
  `0.3–0.6 m/s`; tested in three headless extended-yard trials at `1.2 m/s`,
  while `1.6–2.0 m/s` hit the moving second forklift—see
  [diagnosis](docs/round6-highspeed-diagnosis.md)). Opt-in `ppo_contract:=traffic_v1`
  passed five of five headless runs at `2.0 m/s` and two at `1.2 m/s` (see
  [results and limits](docs/ppo-round7-traffic.md)); `shared_move_wait_v1` adds
  shared-grid CNN Move/Wait decisions via STOP handshakes (see
  [operations](docs/operations.md#dynamic-training-and-live-movewait) and
  [Checkpoint 4 evidence](docs/verification.md#ppo-dynamic-movewait-checkpoint-4)).
  `Training/ppo_avoidance/fly_course.py` exercises the controller offline
  without ROS transport or rendering; use
  [automated speed trials](docs/operations.md#automated-speed-trials) for
  ROS–Unity checks.
- **CPU comparison and traced recovery:** See [CPU benchmark](docs/cpu-benchmark.md)
  and [i9 recovery control](docs/i9-recovery-control.md) (traced runs must be
  staged before preparation; see [operations](docs/operations.md#ppo-learning-traces)).

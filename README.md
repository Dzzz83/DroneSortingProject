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
All four planners share fresh loaded clearance checks and a constant-speed
executor. A* and D* Lite search eight directions and shorten clear routes;
PPO steers directly, while the heuristic uses bounded side bypasses.
Optional PostgreSQL recording does not block navigation when offline.

Autonomous pickup and drop-off remain future work. Those phases will use the
retained package-facing RGB-D camera, YOLO localization, gripper operations
and physical acknowledgements.

Obstacle observations are ideal simulated occupancy, including behind walls.
They are not camera/LiDAR measurements. The rolling grid is 12 × 12 × 6 m,
with 0.25 m cells (48 × 48 × 24), requested at 10 Hz. Version 2 snapshots
also carry instantaneous collider velocity for all four planners. ROS retains last-seen occupancy for search; immediate motion requires fresh free-space coverage of the
whole loaded stopping sweep. Vehicle orientation stays fixed during travel.
The heuristic extends clear legs along the goal bearing up to 4 m, bounded by the destination
and current loaded clearance. Its 0.25 m probe increment remains the lateral
bypass step, so opening detection still uses short decisions. All four modes use
the same movement publisher and fresh loaded clearance checks.

PPO recovery remains under review in [PLAN_A](docs/PLAN_A.md). The completed
one-arena i9 control reached 400,030 steps: Stage 1 scored 100/100 on both
seeds, Stage 2 scored 95/93 and failed its per-seed gate. Round 6 remains
deployed; further treatments, Stage 3 and deployment require review.
See the [published evidence](artifacts/ppo/i9-control-0-20261223/README.md).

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
requires `python3-aiohttp` inside Noetic. The read-only monitor on port 10002 works without PostgreSQL. PPO Directions
shows policy probabilities, rounded to total 100%, with WAIT for intentional
policy waits and no percentages for stale/inactive data. It has no movement
authority. Run Analysis and Diagnostics share the observer; add
`diagnostics:=true` for controller diagnostics at 2 Hz. Loaded arrival leaves
the package attached and does not establish delivery.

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

## Operating limits and verification

- `speed` defaults to 0.4 m/s and is capped at 2.0; use 0.6 for shared baselines.
  Round 6 was trained at 0.3–0.6 m/s; higher speeds remain experimental.
  Select the algorithm once per process; tuning is in
  `ROS1/package/config/navigation.yaml`. PPO models must match `ppo_contract`.
- Use fresh ROS and Unity sessions for measured attempts. A physical pass needs
  attachment throughout, zero obstacle contacts, goal error within 5 cm and a
  stationary empty-queue STOP. Check speed separately. Synthetic acknowledgements
  and ROS completion status do not prove physical success.
- Autonomous pickup/place, force-driven flight and camera-based obstacle
  avoidance are outside the supported loaded workflow. Preserve retained visual
  localization, gripper and physical package acknowledgements.

For a bounded coupled trial, close the Unity project first (or use the runner's
`--project` option with an isolated copy). Use the configured Noetic Distrobox
workspace, Unity 6000.6.0f1 and free ports 11311, 10000 and 10002. Use a new output
path for each attempt; inspect the summary rather than assuming launch means pass.

```bash
python3 ROS1/tools/run_speed_trial.py ppo ROS1/build/speed-check/example --speed 0.6
python3 ROS1/tools/analyze_speed_trial.py ROS1/build/speed-check/example
```

For ROS tests, source Noetic and the prepared workspace inside Noetic and use
system Python with buffered unittest:

```bash
source /opt/ros/noetic/setup.bash
source ROS1/build/linux-camera-workspace/devel/setup.bash
export PYTHONPATH="$PWD/ROS1/package/python:$PWD/ROS1/build/ROS-TCP-Endpoint/src:$PYTHONPATH"
/usr/bin/python3 -c 'import numpy; print(numpy.__version__)'
/usr/bin/python3 -m unittest discover -b -s ROS1/tests -p 'test_dashboard_metrics.py'
```

After Python changes run `bash ROS1/scripts/run_typecheck.sh`; install its tooling
with `bash ROS1/scripts/setup_typecheck.sh` if absent. Dashboard tests need
`python3-aiohttp` in Noetic. The host detector environment is separate. Shell
changes require `bash -n`; C# changes require the configured Unity Editor and
compiler log inspection. Documentation-only changes need no mission run.

If Unity cannot connect, check localhost port 10000, a single ROS graph and the
workspace's checkout path. For motion holds inspect `/drone/navigation/status`,
physical feedback, attachment, occupancy freshness and STOP/queue state before
changing planner behavior. Preserve freshness and clearance checks.

## Documentation

[Architecture](docs/ARCHITECTURE.md) · [Handoff](docs/HANDOFF.md) ·
[PPO direction plan](docs/PLAN.md) · [PPO recovery plan](docs/PLAN_A.md)

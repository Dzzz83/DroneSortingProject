# Drone Sorting Project

A ROS–Unity simulation of a drone carrying a package through a warehouse.
Choose A*, heuristic, D* Lite or PPO for obstacle avoidance. ROS controls
navigation; Unity simulates movement, obstacles and package handling.

## Setup and commands

Requires Linux, Unity **6000.6.0f1**, ROS **Noetic** (native or Distrobox
`ros-noetic`), and a built ROS workspace. Install NumPy and `python3-aiohttp`
in the Noetic environment. PPO also needs the local inference dependencies in
`ROS1/build/ppo-deps` (`onnxruntime==1.9.0`, `protobuf==3.20.3`, `flatbuffers==2.0.7`).

Run one command from the repository root:

**A* — 2.0 m/s**

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=2.0 dashboard:=true
```

**Heuristic — 2.0 m/s**

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic speed:=2.0 dashboard:=true
```

**D* Lite — 2.0 m/s**

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=2.0 dashboard:=true
```

**PPO — 1.5 m/s, with direction display**

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=round6 speed:=1.5 dashboard:=true ppo_visual:=true
```

Open `Unity/Assets/Scenes/TwoWarehouseDelivery.unity` in Unity and press **Play**.
View the [dashboard](http://localhost:10002) or [PPO Directions](http://localhost:10002/ppo).
To stop, exit Play mode and press **Ctrl+C** in the terminal. Start a fresh ROS
and Unity session for each run.

The package starts attached and stays attached on arrival. Autonomous pickup
and drop-off are not implemented in this workflow.

## Documentation

[Architecture](docs/ARCHITECTURE.md) · [Handoff](docs/HANDOFF.md) ·
[PPO direction plan](docs/PLAN.md) · [PPO recovery plan](docs/PLAN_A.md)

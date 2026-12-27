# Drone Sorting Project

A ROS–Unity warehouse simulation. A drone carries an attached package and avoids
obstacles using A*, heuristic, D* Lite, PPO or a transformer. ROS controls navigation. Unity
simulates movement and package handling. Autonomous pickup and drop-off are not part of this workflow.

## Setup and commands

Use an **x86-64 Windows or Linux** computer with a GPU capable of running the
Unity HDRP scene. Internet access is needed for the initial setup.

Install:

- Git and [Git LFS](https://git-lfs.com/).
- [Unity Hub](https://unity.com/download), then Editor **6000.6.0f1**. Activate
  your Unity license and open the Editor once.
- **Windows:** [Docker Desktop](https://docs.docker.com/desktop/setup/install/windows-install/)
  with the WSL 2 backend and Linux containers enabled.
- **Linux:** [Docker Engine](https://docs.docker.com/engine/install/) and the
  [Compose plugin](https://docs.docker.com/compose/install/). Your account must
  be able to run Docker.

Start Docker, then clone the project:

```text
git clone https://github.com/Dzzz83/DroneSortingProject.git
cd DroneSortingProject
```

**Windows — PowerShell:**

```powershell
powershell -ExecutionPolicy Bypass -File .\setup.ps1
```

**Linux — terminal:**

```bash
bash setup.sh
```

For a custom Editor location, pass `-UnityEditor "C:\path\to\Unity.exe"` on
Windows or set `UNITY_EDITOR=/path/to/Unity` on Linux. Setup downloads the
required LFS assets, builds ROS and checks dependencies, maps and the PPO and transformer models.
This Docker setup does not install host Python or ROS. The existing Linux
launcher commands below require a separate native Noetic or Distrobox
`ros-noetic` workspace and local inference dependencies in `ROS1/build/ppo-deps`.

In Unity Hub, add the repository's `Unity` folder and open it with **6000.6.0f1**.
Wait for package restoration and asset import, then open
`Assets/Scenes/TwoWarehouseDelivery.unity`. Under **Robotics → ROS Settings**,
check the ROS IP is **127.0.0.1** and port is **10000**.

## Run

From the repository root in a Linux terminal, run **one** command, then press
**Play** in Unity.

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

**PPO Round 7 — 1.6 m/s, with direction display**

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=traffic_v1 speed:=1.6 dashboard:=true ppo_visual:=true
```

With `algorithm:=ppo`, the default contract is `traffic_v1` and the default
speed is 1.6 m/s. Round 7 supports 0.6–2.0 m/s. Enable `ppo_visual:=true`
to see direction percentages. They show the policy's steering distribution.
ROS checks clearance before authorizing movement.

**Transformer — 1.4 m/s**

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=transformer speed:=1.4 dashboard:=true
```

The transformer learned from an offline teacher and uses the last 12.8 seconds
of observations. It supports 1.2–2.0 m/s and defaults to 1.4 m/s.
Use `algorithm:=transformer` in place of `algorithm:=ppo ppo_contract:=history_v1`.
The PPO direction display is unavailable for the transformer.

Open the [dashboard](http://127.0.0.1:10002) or
[PPO Directions](http://127.0.0.1:10002/ppo). Stop Unity Play mode and press
**Ctrl+C** in the terminal before starting another run. Ports 10000 and 10002
must be free. The package stays attached on arrival.

## Shared visibility

Unity defaults to `DRONE_VISIBILITY=occluded`. It reports a 360° local
3D grid from the drone position at 0.25 m resolution. Obstacles hide cells
behind them, including moving objects and their velocities. The grid excludes
the drone and its attached load. The same filter runs before ROS publication
and shared-grid PPO training observations. Existing policy checkpoints were
trained before this change.

For a regression comparison, start the Unity Editor or player with
`DRONE_VISIBILITY=ideal` in its environment to expose the entire local grid.
Restart Unity to switch modes. Rebuild the ROS image after updating this
checkout so the receiver accepts unknown cells.

ROS retains last-seen free space and stationary obstacles for planning.
Cells observed moving expire to unknown after 0.6 s unseen, configurable via
`mover_memory_s` in [navigation.yaml](ROS1/package/config/navigation.yaml).
A stationary object never observed moving is indistinguishable from a static
obstacle. Only fresh observed free space can authorize a loaded movement.

## Maintenance

Rerun setup after changing ROS code or dependencies: the image contains a copy
of the source. Recheck an existing image without rebuilding:

```text
docker compose run --rm -T ros bash /repo/ROS1/docker/check_runtime.sh
```

Runtime pins: [runtime.txt](ROS1/requirements/runtime.txt). Optional package
detection and PPO training use separate [detector](ROS1/requirements/detector.txt)
and [training](Training/ppo_avoidance/requirements-pilot.txt) environments;
setup covers running the five planners, not training or the history database.
Native Linux installations can still use `ROS1/scripts/run_warehouse.sh`.

Platform verification is recorded in [PLAN](docs/PLAN.md#windows-and-linux-setup).

## Documentation

[Architecture](docs/ARCHITECTURE.md) · [Handoff](docs/HANDOFF.md) ·
[Shared sensing plan](docs/PLAN.md) · [PPO direction plan](docs/PLAN.md#ppo-web-direction-plan) · [PPO recovery plan](docs/PLAN_A.md)

# Drone Sorting Project

Fly a drone carrying a package between two warehouses in Unity using ROS.

## Setup

- Install Git, [Git LFS](https://git-lfs.com/) and [Unity Hub](https://unity.com/download). Install and activate Unity **6000.6.0f1**.
- Start Docker with Linux containers. Use Docker Desktop with WSL 2 on Windows or Docker Engine with Compose on Linux.

**First checkout**

```sh
git clone --branch feat/dynamic_speed https://github.com/Dzzz83/DroneSortingProject.git
cd DroneSortingProject
```

**Existing checkout** — close Unity and run from the repository root.

```sh
git fetch origin
git switch feat/dynamic_speed
git pull --ff-only origin feat/dynamic_speed
```

After cloning or pulling, rebuild the ROS image for your platform.

**Windows PowerShell**

```powershell
powershell -ExecutionPolicy Bypass -File .\setup.ps1
```

**Linux**

```bash
bash setup.sh
```

## Run

1. In Unity Hub, add the `Unity` folder and open `Assets/Scenes/TwoWarehouseDelivery.unity`.
2. In **Robotics → ROS Settings**, set the IP to `127.0.0.1` and port to `10000`.
3. Run **one** command below from the repository root. Once ROS is ready, press **Play** in Unity.

<a id="shared-movement"></a>

**Constant speed · 2 m/s**

```sh
docker compose run --rm --service-ports ros roslaunch drone_sorting warehouse.launch algorithm:=ppo motion_profile:=constant speed:=2.0 dashboard:=true ppo_visual:=true
```

**Dynamic speed · up to 2 m/s**

```sh
docker compose run --rm --service-ports ros roslaunch drone_sorting warehouse.launch algorithm:=ppo motion_profile:=dynamic speed:=2.0 dashboard:=true ppo_visual:=true
```

To change planners, replace `algorithm:=ppo` in either command.

| Planner | Argument |
| --- | --- |
| A* | `algorithm:=astar` |
| D* Lite | `algorithm:=dstar_lite` |
| Heuristic | `algorithm:=heuristic` |
| PPO | `algorithm:=ppo` |
| Transformer | `algorithm:=transformer` |

Open the [dashboard](http://127.0.0.1:10002). Both commands include `ppo_visual:=true` so [PPO Directions](http://127.0.0.1:10002/ppo) can show steering probabilities during PPO flights.

**Stop** Unity Play mode, then press **Ctrl+C** in the terminal before the next flight.

<a id="shared-visibility"></a>

<details>
<summary>Optional Unity sensor settings</summary>

Unity defaults to `DRONE_VISIBILITY=occluded` and `DRONE_OCCUPANCY_SIDE=48`.
Set these in the Editor's environment before launch. Use `ideal` for unobstructed visibility.

</details>

<a id="paired-speed-benchmark"></a>

[Architecture](docs/ARCHITECTURE.md) · [Benchmark runner](ROS1/tools/run_benchmark.py)

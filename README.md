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
**Play** in Unity. The examples use dynamic movement. Each speed is a ceiling.
Omit `speed` for the shared 2 m/s default. Rebuild the ROS image and compile
Unity from the same checkout before using the new protocol.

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

With `algorithm:=ppo`, the default contract is `traffic_v1`. Round 7 was
trained for 0.6–2.0 m/s. Enable `ppo_visual:=true`
to see direction percentages. They show the policy's steering distribution.
ROS checks clearance before authorizing movement.

The experimental `ppo_approach_wait:=true` option retains a locally observed
approach target and requests a bounded wait for transient traffic instead of
immediately bypassing it. It applies only to `traffic_v1` and defaults to false.
Coupled doorway trials still detoured; keep this mode disabled for the
[clear-doorway comparison](docs/PLAN.md). Waits use the existing STOP and emergency checks;
a continuous wait is limited by `ppo/stall_s` (30 seconds by default).
The trial runner enables it with `--ppo-approach-wait` and records the option
in the trial configuration.

**Transformer — 1.4 m/s**

```bash
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=transformer speed:=1.4 dashboard:=true
```

The transformer learned from an offline teacher and uses the last 12.8 seconds
of observations. Its training range is 1.2–2.0 m/s.
Use `algorithm:=transformer` in place of `algorithm:=ppo ppo_contract:=history_v1`.
The PPO direction display is unavailable for the transformer.

Open the [dashboard](http://127.0.0.1:10002) or
[PPO Directions](http://127.0.0.1:10002/ppo). Stop Unity Play mode and press
**Ctrl+C** in the terminal before starting another run. Ports 10000 and 10002
must be free. The package stays attached on arrival.

## Shared movement

`warehouse.launch` defaults to `motion_profile:=dynamic` for all five planners.
Use `motion_profile:=constant speed:=2.0` for a fixed comparison. Without an
explicit speed, constant mode retains 1.6 m/s for Round 7, 1.4 for the
transformer and 0.4 for the remaining configurations. The speed trial runner
selects constant mode explicitly.

ROS checks every loaded segment against current free space. In dynamic mode,
it chooses up to the requested ceiling in open aisles and reduces speed for
short sight lines, bends or slow responses. Visibility follows known turns.
The full loaded envelope remains mandatory at every speed. A planner may
supply `PlanResult.desired_speed` in m/s. Zero requests a hold. Changes
take effect at piece boundaries without acceleration simulation. The speed
limit applies to the entire vector, including diagonals.

Both modes check movement and waiting against visible moving voxels. A
predicted crossing can stop movement for replanning. A predicted collision
while stationary triggers a search in 26 directions, including vertical
and diagonal escapes. Dynamic mode compares full and half speed. Every
escape needs full loaded clearance. Before sending each escape piece the
controller checks the proposed queue against moving obstacles. If even
the starting point intersects the predicted safety margin, it holds
and reassesses rather than repeatedly restarting the same unsafe queue.
It rechecks committed motion on new observations, then stops and returns
to cruise altitude when clear.
Every proposed normal endpoint must allow a safe hover through the same
1.25 s horizon. This includes altitude recovery. The Transformer can reverse
a stationary turn once per hover if filtering that turn would leave Wait
first and the new heading has a clear exit. If reversal is blocked or
already used, the planner proposes the best clear steering step or
continues turning toward an observed exit.
An explicit policy Wait remains valid. The controller still checks every
proposed step against traffic and fresh loaded clearance.
A safe wait has no per-blockage deadline. The 600 s mission limit still applies.

Unity advertises `shared_motion_v1` in trajectory feedback. ROS requires it
before sending `dynamic` or `emergency` segments. Each command expires within
200 ms. ROS limits outstanding travel to 0.24 m and eight pieces, counting
each bend at its own speed. ROS can send a shorter refill within the remaining
budget. If the queue may drain before the next controller cycle it requests
STOP. Elapsed time never grants extra movement. Changing between steering, axial and emergency
chains requires an acknowledged empty STOP and a measured restart position.
Inspect `/drone/navigation/status` for requested and executed actions,
speed reason, commanded and actual speeds, and response timing.

The 1.25 s threat horizon assumes constant observed velocities with a 5 cm
allowance plus 10 cm per second of prediction uncertainty. Hidden movers,
sudden direction changes and blocked exits can still cause collisions.
`least_risk_escape` indicates residual predicted risk. `no_legal_escape`
means the controller could not certify any exit. Learned planners receive
queue timing and the latest commanded travel speed. Their normalized speed
features stay within training bounds even when execution slows further.
Warehouse performance under these changes remains under evaluation.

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

In the December 2026 loaded A* smoke test, 327 consecutive default-grid
captures had a median interval of 104 ms and a maximum of 118 ms.
The 36-second test recorded no contact and ended before delivery.
These measurements are a baseline for latency tests, not a guaranteed rate.

## Paired speed benchmark

On native Linux with the ros-noetic Distrobox, prepared Catkin workspace,
PPO dependencies and Unity Editor, use a closed, isolated copy of Unity.
Set `project` to its path and `out` to a fresh directory under `ROS1/build/`.

```bash
DRONE_VISIBILITY=occluded python3 ROS1/tools/run_benchmark.py "$out" --project "$project" --algorithms astar dstar_lite heuristic ppo transformer --speeds 2 --profiles constant dynamic --repetitions 3
python3 ROS1/tools/analyze_benchmark.py "$out"
```

Use `--dry-run` to preview the matrix. The default profile for the trial
tools alone remains constant. Review the manifest, trial logs and cleanup
before using `--resume` with identical inputs. Existing attempt directories
are never retried. Use a fresh directory if inputs change. Compare the
profile groups in `summary.csv` and check failures in `attempts.csv`.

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

The original Linux setup check verified both dashboard pages and loopback
ports. Fresh Windows and Linux installations remain unverified.

## Documentation

[Architecture](docs/ARCHITECTURE.md) · [Handoff](docs/HANDOFF.md) ·
[Movement plan](docs/PLAN.md) · [PPO recovery plan](docs/PLAN_A.md)

# Drone Sorting Project

## Overview

A Unity/ROS warehouse simulation focused on obstacle avoidance while carrying a
package. ROS owns map storage, local-goal selection, selectable A*/heuristic/D* Lite
avoidance, clearance approval and movement commands. Unity owns local collider occupancy, kinematic execution,
collision observations and package mechanics. Unity never supplies a route.

The supported scene is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.
The current workflow starts with a package physically attached by fixture setup
and performs loaded A-to-B navigation. Separate A*, heuristic and repaired
D* Lite ROS/Unity runs passed with zero reported contacts and confirmed stops. Cleanup and algorithm
integration are complete locally; further testing and comparison are deferred
at the user’s request. Autonomous pickup and drop-off remain future work. Those
later phases will use the retained package-facing RGB-D camera,
YOLO localization, gripper operations and physical acknowledgements.

Obstacle observations are ideal simulated occupancy, including behind walls.
They are not camera/LiDAR measurements. The initial rolling grid is 8 × 8 × 6 m,
with 0.25 m cells (32 × 32 × 24), requested at 10 Hz. ROS retains static map
knowledge for search; immediate motion requires fresh free-space coverage of the
whole loaded stopping sweep. Fixed heading and separate axial legs simplify flight.

## Setup and commands

Use Linux, Unity **6000.6.0f1**, ROS **Noetic** (native or the existing Distrobox
`ros-noetic`), and ROS system Python with NumPy. The ROS-TCP endpoint is on port
10000. Noetic and the optional host detector use separate Python environments.

From the repository root, build the existing prepared workspace if needed:

```bash
mkdir -p ROS1/build/milestone2/verification
distrobox enter --name ros-noetic -- bash ROS1/scripts/internal/build_workspace.sh "$PWD" "$PWD/ROS1/build/linux-camera-workspace" "$PWD/ROS1/build/ROS-TCP-Endpoint" "$PWD/ROS1/build/milestone2/verification"
```

Start the single supported workflow:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar dashboard:=true speed:=0.6
# Or start a fresh run with the rule-based occupancy planner:
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic dashboard:=true speed:=0.6
# Or use incremental grid replanning:
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite dashboard:=true speed:=0.6
```

For calling Unity (running in host OS) from a Distrobox container, use the following prefix:
```bash
sudo env UNITY_MODE=manual
# with the option of specifying a Python path
sudo env UNITY_MODE=manual DETECTOR_SETUP_PYTHON=</path/to/python3>
# Example:
sudo env UNITY_MODE=manual DETECTOR_SETUP_PYTHON=/home/hungg/.pyenv/versions/3.11.9/bin/python3
```

Open `Unity` in the pinned Editor, open `TwoWarehouseDelivery` and press Play.
The loaded fixture closes the jaws and attaches the package before publishing
occupancy. Do not manually steer or reset during a measured run. Stop Play and
press Ctrl+C in the ROS terminal to stop the graph. Use a fresh graph/Play session
for every attempt. The optional observer is enabled with `dashboard:=true` and
requires `python3-aiohttp` inside Noetic; it serves port 10002.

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
for the three separate successful runs, failed attempts and measurement limits.
The heuristic had the shortest recorded duration; repeated matched trials have
not established a reliable performance ranking. Final ROS checks, Catkin rebuild,
Unity compilation and scene/occupancy controls passed. See the verification record for reused physical evidence and limitations.
No camera-based obstacle avoidance, force-driven flight or autonomous full delivery
is established by this workflow. The current loaded fixture and collision rules
do not implement the scoped contact permissions required for visual pickup/place.

## Further documentation

[Operations](docs/operations.md) · [Architecture](docs/architecture.md) ·
[Project context](docs/project_context.md) · [Mission plan](docs/PLAN.md) ·
[Cleanup plan](docs/CLEANUP_PLAN.md) · [Handoff](docs/HANDOFF.md) ·
[Setup/troubleshooting](docs/setup-and-troubleshooting.md)

Algorithm selection is read once at startup (`astar` by default). Tuning is in
`ROS1/package/config/navigation.yaml`; speed remains a launch argument. Heuristic
mode uses occupancy corridors and bypass memory without A* fallback. See
[the active plan](docs/PLAN.md) for the deferred evaluation procedure.

D* Lite retains grid search costs while repairing changed observed-space edges.
It shares A*'s local-goal selector and the same loaded-sweep/trajectory safeguards.
Set `dstar_lite.max_expansions` in `navigation.yaml` (default 4000 queue repairs
per whole planning call); budget exhaustion holds and resumes the pending goal.
Startup selection and ROS logic are tested. The first D* Lite ROS/Unity attempt
exposed a rounded STOP-feedback route-reuse defect; the repair and a fresh run
passed with zero reported contacts or detachments and a confirmed stopped/empty
queue. Repeatability and a performance advantage remain unproven. See [verification](docs/verification.md).

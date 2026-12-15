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
integration are complete locally. Smooth movement up to a 2 m/s ceiling is now
implemented, with one accepted physical/smoothness run per algorithm. The older
matched comparison campaign remains deferred. Autonomous pickup and drop-off
remain future work. Those
later phases will use the retained package-facing RGB-D camera,
YOLO localization, gripper operations and physical acknowledgements.

Obstacle observations are ideal simulated occupancy, including behind walls.
They are not camera/LiDAR measurements. The initial rolling grid is 8 × 8 × 6 m,
with 0.25 m cells (32 × 32 × 24), requested at 10 Hz. ROS retains static map
knowledge for search; immediate motion requires fresh free-space coverage of the
whole loaded stopping sweep. Fixed heading and separate axial legs simplify flight.
The heuristic extends clear forward legs up to 4 m, bounded by the destination
and current loaded clearance. Its 0.25 m probe increment remains the lateral
bypass step, so opening detection still uses short decisions. All planners use
the shared acceleration/braking and stop-before-turn controller.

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
bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=2.0 dashboard:=true
```

**D* Lite**

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=2.0 dashboard:=true
```

**Heuristic**

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic speed:=2.0 dashboard:=true
```

For calling Unity (running in host OS) from a Distrobox container, use the following prefix:
```bash
sudo env UNITY_MODE=manual
# with the option of specifying a Python path
sudo env UNITY_MODE=manual DETECTOR_SETUP_PYTHON=</path/to/python3>
# Example:
sudo env UNITY_MODE=manual DETECTOR_SETUP_PYTHON=/home/hungg/.pyenv/versions/3.11.9/bin/python3
```

Open [the dashboard](http://localhost:10002), then open `TwoWarehouseDelivery`
in the pinned Unity Editor and press Play.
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
for the earlier 0.4 m/s examples, where heuristic had the shortest duration.
The [new speed-ceiling results](docs/verification.md#smooth-speed-ceiling--implemented-and-accepted-2026-12-14)
record the accepted ramped runs and their different speeds. Single examples
have not established a reliable performance ranking. Final ROS checks, Catkin rebuild,
Unity compilation and scene/occupancy controls passed. See the verification record for reused physical evidence and limitations.
No camera-based obstacle avoidance, force-driven flight or autonomous full delivery
is established by this workflow. The current loaded fixture and collision rules
do not implement the scoped contact permissions required for visual pickup/place.

## Further documentation

[Operations](docs/operations.md) · [Architecture](docs/architecture.md) ·
[Project context](docs/project_context.md) · [Mission plan](docs/PLAN.md) ·
[Cleanup plan](docs/CLEANUP_PLAN.md) · [Handoff](docs/HANDOFF.md) ·
[Setup/troubleshooting](docs/setup-and-troubleshooting.md) ·
[A* and D* Lite explained](docs/astar-and-dstar-lite.md)

Route-planning calls publish cumulative timing totals and log each call's duration
and result. See [runtime output](docs/operations.md#runtime-output) for the timing
boundary and `ROS1/tools/analyze_planning_trial.py` summary command.
The [latest manual planning comparison](docs/planning-comparison.md#latest-manual-comparison--2026-12-14)
records A* at 773.943 ms total and D* Lite at 715.588 ms: 7.54% less total
planning time for D* Lite, with fewer calls but a slower average call. Both
logged ARRIVED; these manual logs do not establish physical acceptance or a
reliable performance ranking. The report also retains the earlier accepted pair.

Algorithm selection is read once at startup (`astar` by default). Tuning is in
`ROS1/package/config/navigation.yaml`; speed remains a launch argument. Heuristic
mode uses occupancy corridors and bypass memory without A* fallback. See
[the active plan](docs/PLAN.md) for the deferred evaluation procedure.

Warehouse movement now uses gradual normal acceleration and braking. `speed`
is a ceiling, default 0.4 m/s and maximum 2 m/s; try
`bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=2.0 dashboard:=true`.
Short legs and delayed updates can keep actual speed lower. Emergency stops still
cancel immediately. See [verification](docs/verification.md) for acceptance status.

The yard now has three staggered cargo groups plus a forklift and pallet cargo
moved into the right corridor. Dashboard maps match the saved scene. The first
staggered arrangement passed Edit-mode clearance checks; the later right-side
changes now have one accepted longer-leg heuristic run: 167.494 s loaded duration,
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

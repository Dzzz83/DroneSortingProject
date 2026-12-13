# Drone Sorting Project

## Overview

A Unity + ROS simulation for studying drone obstacle avoidance while carrying a
package between warehouses. **ROS owns mission decisions, mapping, planning and
movement commands. Unity owns the scene, obstacle observations, execution,
collision checks and package mechanics.**

The [current plan](docs/PLAN.md) uses an ideal local occupancy grid generated from
Unity colliders, so obstacle avoidance can be developed without camera coverage,
LiDAR sampling or surround-sensing work. Start with a real package already
attached and navigate autonomously from A to B. Later, navigate to a known
pickup-area hover point, discover the package using downward RGB-D plus YOLO,
physically grasp it, carry it to B, place it and withdraw. The package location
is not supplied to the visual pickup mission.

**This direction is planned, not implemented.** Initial grid settings are
8 × 8 × 6 m, 0.25 m cells (24,576 cells), requested 10 Hz. They need validation
against loaded clearance, stopping distance and processing cost. ROS computes
distances and routes; Unity supplies no route. Local occupancy includes obstacles
behind walls under this ideal observation model. These experiments will establish
avoidance under ideal perception, not camera-based obstacle navigation.

Existing quick-start commands below still run the existing demos. There is no
ideal-occupancy launcher yet; see [operations status](docs/operations.md#ideal-occupancy-navigation--planned).
The [handoff](docs/HANDOFF.md) identifies the next implementation work.

The saved `TwoWarehouseDelivery` scene includes the revised S-detour layout.
The former eight-camera kinematic profile verified short stops and post-expiry
continuation; its longer approach stopped after 2.30 m on unknown leading space.
See [recorded results](docs/verification.md#directional-clearance-results).
Those runs and the older LiDAR studies are historical evidence, not prerequisites
for the new occupancy profile. All existing demos and passive sensing studies
remain available. The separate [reference physics bench](docs/physics-flight.md)
remains isolated; force-driven warehouse integration comes later.

![Unity overview of the two-warehouse delivery course](docs/images/warehouse-delivery.png)

*The actual Unity course: pickup in Warehouse A, a loading yard, and delivery in Warehouse B.*

![Course Monitor with warehouse labels, physical drone position, trail and telemetry](docs/images/course-monitor.jpg)

*Course Monitor captured from the live service on port 10002. Screenshot provenance
and capture-run results are recorded in [verification](docs/verification.md#readme-illustrations).*

The updated S-detour warehouse scene is integrated from `feat/warehouse-map-update`.
[Plan A validation](docs/verification.md#plan-a-scene-integration--2026-12-11)
records scene/reference checks, physical diagnostic placement and stationary ROS
integration. Existing mission settings are unchanged; the proposed 2.7–2.8 m
transit root band still needs enforcement in later mission work. Autonomous full
delivery on this layout remains the objective.

## Project structure and components

```text
DroneSortingProject/
├── ROS1/
│   ├── package/                  # Catkin package: drone_sorting
│   │   ├── config/               # Mission, controller, mapping and display settings
│   │   ├── launch/               # Compose nodes and load configuration
│   │   ├── nodes/                # Executable ROS entry points
│   │   ├── python/drone_sorting/  # Mission, control, perception, mapping and telemetry
│   │   └── web/dashboard/        # Local HTML/CSS/JavaScript course monitor
│   ├── scripts/                  # Setup, launch and type-check commands
│   ├── tools/                    # Host detector, replay and process helpers
│   ├── models/                   # Detector checkpoint and provenance
│   ├── requirements/             # Python dependency definitions
│   └── tests/                    # ROS/Python regression tests
├── Unity/
│   ├── Assets/
│   │   ├── Scenes/               # MainWarehouse and TwoWarehouseDelivery
│   │   ├── Prefabs/              # Drone, package and reusable scene objects
│   │   ├── Scripts/              # Sensors, ROS bridge and package/movement execution
│   │   ├── Editor/               # Scene preparation, map export and verification
│   │   └── Resources/            # Runtime resources and exported display map
│   ├── Packages/                 # Unity dependencies
│   └── ProjectSettings/          # Editor version and project settings
└── docs/                         # Operations, architecture, evidence and design
```

Edit source here; `ROS1/build/` and Unity's `Library/`, `Temp/` and `Builds/`
contain generated local output.

| Component | Responsibility |
| --- | --- |
| [Mission](ROS1/package/python/drone_sorting/mission/) | Sequence observation, pickup, carried travel and confirmed dropoff. |
| [Perception](ROS1/package/python/drone_sorting/perception/) + [YOLO](ROS1/tools/detector.py) | Locate packages using synchronized RGB/depth observations and detections. |
| [Mapping](ROS1/package/python/drone_sorting/mapping/) + [navigation](ROS1/package/python/drone_sorting/navigation/) | Integrate sensor evidence, check clearance and choose reachable paths/goals. |
| [Movement controller](ROS1/package/python/drone_sorting/control/) | Sole movement publisher; enforce feedback, expiry, STOP/reset and command-lead checks. |
| [Unity simulation](Unity/Assets/Scripts/) | Render the scene, execute movement, publish sensors and physically attach/release packages. |
| [ROS–Unity bridge](ROS1/package/launch/unity_endpoint.launch) | Exchange commands and feedback over ROS-TCP-Endpoint/Connector, port 10000. |
| [Dashboard](ROS1/package/python/drone_sorting/dashboard/) | Serve physical telemetry, mission status and the course map to the browser. |

**Planned mission flow:** occupancy navigation first; visual pickup follows later.

```mermaid
flowchart LR
    Unity[Unity scene and execution] -->|RGB / depth, later pickup| Perception[ROS perception]
    Perception <--> YOLO[Host YOLO service]
    Perception --> Mission[ROS mission]
    Unity -->|Ideal local occupancy| Mapping[ROS map and planner]
    Mission --> Controller[ROS movement controller]
    Mapping -->|Approved paths| Controller
    Controller -->|Movement| Unity
    Unity -->|Feedback| Controller
    Unity -->|Physical telemetry| Dashboard[Browser map and telemetry]
    Mission -->|Status| Dashboard
```

In the existing runtime, the motion node selects one complete legacy or physics coordinator before creating
publishers. The mapping worker owns integration and publication; sensor adapters
own acquisition. Physical delivery safeguards are separate from ROS transport,
while guidance retains mission sequencing. The controller sends movement to
Unity; physical feedback closes the loop. A ROS
observer supplies the browser. Its static display map never supplies obstacle
layout to the planner. See [architecture](docs/architecture.md) and the detailed
[source/test index](docs/project_context.md).

## Setup and commands

### Prerequisites

Use x86-64 Linux with working graphics, an activated **Unity 6000.6.0f1** Editor,
**ROS Noetic** (native Ubuntu 20.04 or Distrobox `ros-noetic`), host **Python 3.11**,
Git and Git LFS. Unity and YOLO run on the host; ROS uses its own system Python.
The Catkin build requires `python3-dev` in Noetic to compile the opt-in study
ray-traversal helper; the default mapper still uses NumPy.
These launchers do not support Windows/WSL. Noetic is end-of-life.

Install the dashboard dependency **inside the selected Noetic environment**:

```bash
sudo apt-get install python3-aiohttp
```

[Setup and troubleshooting](docs/setup-and-troubleshooting.md) covers ROS packages,
containers, graphics dependencies and executable overrides.

### First-time setup

Run in a normal host terminal, outside the ROS container and without `sudo`:

```bash
git lfs install
git clone --branch feat/depth-avoidance https://github.com/Dzzz83/DroneSortingProject.git
cd DroneSortingProject
git lfs pull
bash ROS1/scripts/setup_demo.sh
```

For an existing checkout, skip cloning, enter its root and run the last two
commands. Wait for `[OK] Setup complete`. Setup prepares the detector and ROS
workspace; it does not install Unity or system packages. No training is needed.

The shared delivery/dashboard baseline is **`feat/depth-avoidance`**; `main`
currently contains the older demo. Existing checkouts should select the shared
branch with their own work saved before setup. See
[team checkout and scene handoff](docs/setup-and-troubleshooting.md#team-checkout-and-scene-handoff)
for M1/M2 scene work and M3/M4 code work.

### Run delivery with the live map

Save Unity edits first: the launcher reopens this project's Editor. From the
repository root:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --dashboard
```

Depth avoidance remains the default, but now uses the experimental fixed LiDAR
and package RGB-D profile. Its coverage check currently prevents full-envelope
travel; offline body-yaw observations also leave blind regions. Navigation depth
now has its own sampled 5 Hz schedule; package RGB-D remains at 2 Hz. Earlier
successful depth runs used the old moving-view sensor. Read the
[measured limitations](docs/LIMITATIONS.md) before attempting it.
To select heuristic avoidance for the same
full delivery mission, add `--avoidance heuristic`:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --avoidance heuristic --dashboard
```

Explicit `--avoidance depth` is also accepted. One observed heuristic delivery
with 30-second preference recovery completed on this course; see
[verification](docs/verification.md#heuristic-recovery-physical-trial--2026-12-06).
Start a fresh run and
Unity Play session when switching systems; do not switch during a mission.

1. Wait for **`[READY]`**, then press **Play** in `TwoWarehouseDelivery`.
2. Keep `HardcodedWarehouseFlight` disabled and leave the terminal open.
3. Open **[Course Monitor](http://127.0.0.1:10002/)** in your browser.

To stop, **stop Play**, then **Ctrl+C** in the launcher. Use the same command for
a fresh attempt. Closing the browser does not stop flight. Port 10002 is live;
the old port-10003 preview is not part of this workflow.

### Other workflows

Choose one workflow at a time.

| Demo | Command from the repository root |
| --- | --- |
| Combined delivery without the map | `bash ROS1/scripts/run_demo.sh --course-delivery` |
| Original MainWarehouse delivery | `bash ROS1/scripts/run_demo.sh` |
| Course pickup, lift and hold | `bash ROS1/scripts/run_demo.sh --course` |
| Navigation only, with the map | `bash ROS1/scripts/run_navigation.sh dashboard:=true` |

For navigation, open `TwoWarehouseDelivery` yourself and press Play after READY.
It starts no detector or package mission. See [operations](docs/operations.md)
for launch variants and standalone recording.

## Configuration and controls

For the featured demo, edit [course_delivery.yaml](ROS1/package/config/course_delivery.yaml).
`camera_pickup.access_speed` and `carry_speed` request **2.0 m/s**;
`motion_controller.speed` is the matching ceiling, not a multiplier. Sensing
holds, clearance and feedback affect actual speed. Package approach, descent,
lift and lowering retain separate slower settings. Restart after YAML edits.

Other workflows use `demo.yaml` or `course.yaml`; see
[tuning guidance](docs/operations.md#demo-settings) for destinations and heights.
Coordinates are metres: ROS X/Y are horizontal, Z is up; ROS `(X,Y,Z)`
corresponds to Unity `(X,Z,Y)`.

| Interface | Controls |
| --- | --- |
| Course Monitor | Fit route / Whole course, drag to pan, wheel to zoom, Follow drone; map-focused arrows, `+`/`-` and `0`. |
| Unity course camera | Click Game: `1` overview, `2` follow, `3` yard, `F` reset follow. Hold right mouse with WASD/Q/E; Shift moves faster. |

These controls change the view, not drone movement. Dashboard measurements use
physical displacement; gaps and stale values remain explicit.
Delivery failures publish `FAILED` on `/drone/mission_state`; the dashboard gives
the mission failure reason priority over planner diagnostics. The launcher uses
normal and 2× padded detector views to retain recognition near the gripper.
[Dashboard details](docs/operations.md#live-course-dashboard).

## Current status and limitations

The ideal-occupancy profile and loaded A-to-B milestone have not been implemented
or run. Fixture-attached navigation will not count as autonomous pickup/delivery.
Full-mission success requires actual attachment, safe loaded travel, settled
placement and withdrawal in one ROS/Unity run. Historical sensor limitations below
apply to their named workflows; they do not gate the proposed occupancy profile.

Separate front-only sensor experiments have completed controlled obstacle-course
navigation using one front range head and body turns. The loaded warehouse
prototype ended 4.34 m short at its time bound; normal ROS profiles are unchanged.
See the [placement study and assumptions](docs/verification.md#front-only-closed-loop-placement-experiments).

A mission performs one delivery. Repeated cycles, automatic failure recovery,
dynamic obstacles and a rebuilt standalone delivery player remain unverified.
The display map is not a sensor map or clearance approval.
The fixed LiDAR/RGB-D experiment has not passed autonomous delivery; see
[sensor coverage limitations](docs/LIMITATIONS.md).

## Further documentation

- [Setup and troubleshooting](docs/setup-and-troubleshooting.md) — environment and startup problems.
- [Operations and configuration](docs/operations.md) — workflows, tuning, dashboard and recording.
- [Architecture and contracts](docs/architecture.md) — ownership, ROS topics, sensing and movement.
- [Project context](docs/project_context.md) — detailed component, source and test index.
- [Unity course guide](Unity/TWO_WAREHOUSE.md) — scene controls, coordinates and physical checks.
- [Verification](docs/verification.md) and [human review](docs/human-review.md) — checks, evidence and review targets.

The [earlier three-head experiment](docs/PLAN.md#execution-checkpoint--2026-12-11)
recovered saved-start recognition but left forward and yaw clearance blocked.

Study replay supports [measured clearance export](docs/sensor-study.md#measured-clearance-export)
with actual cell slices for stationary maneuver diagnosis. This grants no flight permission. The current generic [LiDAR housing model](docs/sensor-study.md#lidar-housing-model-limitation)
obstructs nominal 360-degree sensing in the default setup. An opt-in
`warehouse-three-lidar-housing-v1.json` candidate places the casing below the
unchanged aperture; horizontal casing blockage is repaired, while startup
clearance and live inference freshness still block acceptance. The active config
is unchanged. See [validation](docs/verification.md#lidar-housing-validation-resumed--2026-12-12);
this remains an idealized model, not calibrated MID-360 hardware.

[Loaded unknown-cell diagnosis](docs/sensor-study.md#loaded-unknown-cell-diagnosis)
now exports complete per-cell inventories and ray witnesses with an attached-package
viewer. Required clearance remains blocked. The camera synchronization and physics-range
pose repairs are complete; remaining coverage and freshness limits are documented.

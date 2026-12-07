# Setup and troubleshooting

Use this guide to prepare another Linux machine, configure custom executable paths,
or diagnose startup problems. Check the [requirements](../README.md#prerequisites)
first. For everyday commands, use [Setup and commands](../README.md#setup-and-commands);
for drone speed, destination and other mission tuning, use
[Demo settings](operations.md#demo-settings).

Run project commands from the repository root in your host terminal unless a step
explicitly says to run inside the ROS container.

## Team checkout and scene handoff

All members start from **`feat/depth-avoidance`**, which contains the current
two-warehouse scene, both avoidance implementations and live dashboard. `main`
currently contains the older demo. Use the branch-specific clone command in
[README setup](../README.md#first-time-setup), then create individual work branches
from that baseline and open pull requests against it. Keep the current scene
available for code development and the presenter's runs until the revised scene
is ready for integration.

| Members | Starting point | Local requirements |
| --- | --- | --- |
| M1 and M2: scene and obstacle-course improvements | Open the repository's `Unity/` folder, then `Assets/Scenes/TwoWarehouseDelivery.unity`. Use the saved scene rather than rebuilding it. | Git with Git LFS, activated Unity **6000.6.0f1**, graphics and internet for the first package import. ROS and detector setup are needed for a ROS-driven flight, not ordinary scene editing. |
| M3 and M4: code and feature development | `ROS1/package/`, `ROS1/tests/` and, for the Unity bridge/sensors, `Unity/Assets/Scripts/`. Use the current saved scene first. | The complete Linux/Noetic/Python setup below and [README prerequisites](../README.md#prerequisites). Full-demo launchers require host Linux; Windows/WSL launchers are not provided. |

The repository includes both warehouse scenes, drone/package prefabs, imported
models/textures/materials and their `.meta` files; Unity package manifest/lock and
project settings; ROS source/configuration/launchers/tests; the detector checkpoint
and checksum; and dashboard HTML/CSS/JavaScript, local fonts and display map.
Unity restores its declared packages, including the pinned ROS-TCP-Connector.
`setup_demo.sh` fetches the pinned ROS-TCP-Endpoint and creates the detector
environment and Catkin workspace. No separate training dataset or copied local
workspace is required to run the included detector. Build outputs, Unity
`Library/`, local environments and ignored historical run recordings are not
distributed. First import/build may therefore take longer than a cached start.

For scene work and the later handoff:

1. Preserve existing `.meta` files and commit new assets with their generated
   `.meta` files. Submit the scene and every changed/added prefab, material,
   texture, script and required setting together through Git; a lone `.unity`
   file does not carry its dependencies. Avoid overlapping edits to the same
   scene file between M1 and M2.
2. Keep the drone, package, gripper, cameras, ROS components and `WarehouseCourse`
   references wired. Keep `HardcodedWarehouseFlight` disabled for ROS operation.
   Obstacles need solid colliders matching their intended physical bounds;
   spectator cutaways must not remove sensor-visible or physical obstacles.
3. Coordinate changes to start/pickup/delivery positions, delivery volume and
   support colliders with M3/M4. Mission targets/heights and perception bounds
   live in `ROS1/package/config/course_delivery.yaml`; clearance envelopes live
   in `course_delivery_depth.yaml`. ROS `(X,Y,Z)` is Unity `(X,Z,Y)`, in metres.
   Drone/package geometry changes require new clearance measurements.
4. Preserve the `Warehouse A`, `Warehouse B` and `Static loading yard` roots and
   the [course landmarks](../Unity/TWO_WAREHOUSE.md#scene-and-controls), or
   coordinate updates to `CourseMapExporter.cs`. Save the revised scene, then select
   **Drone Delivery > Export Course Dashboard Map** and commit both
   `ROS1/package/config/course_maps/two_warehouse.json` and
   `Unity/Assets/Resources/CourseMap.json`, preserving the Unity `.meta` file.
   The display export never supplies planner geometry.
5. M3/M4 integrate the reviewed scene/assets into their code branch. Retain
   `Assets/Scenes/TwoWarehouseDelivery.unity` as the supported scene path, or
   update launcher/editor/exporter references together if a new path is agreed.
   Allow import/compilation to finish, inspect missing references, and run the
   relevant [checks](verification.md#checks) followed by ROS/Unity physical
   pickup, carry and settled delivery checks. Repeat heuristic/depth evaluation
   on the revised layout; results on the old scene do not validate the new one.

Depth delivery at 2.0 m/s has recorded physical passes. One heuristic delivery
with 30-second preference recovery also passed on the current scene; use
`bash ROS1/scripts/run_demo.sh --course-delivery --avoidance heuristic --dashboard`.
See [results and limits](verification.md#heuristic-recovery-physical-trial--2026-12-06).
A matched two-system comparison remains future work. The dashboard supplies live per-run measurements;
an automated saved-run comparison is not an existing supported workflow.

## Additional prerequisites

Install system packages using your distribution's package manager. Setup installs
project dependencies; Unity and system packages must already be installed.

- OpenCV needs `libGL` and GLib libraries on the host.
- The scripts use Bash, `python3`, `flock`, `realpath`, and `sha256sum`.
- Distrobox needs a working Podman or Docker installation.
- A running systemd user manager enables memory isolation.
- First-time dependency installation needs internet access.

## ROS environment

Choose native ROS Noetic on Ubuntu 20.04 or Distrobox. Unity and YOLO run on the
host in both cases. Do not replace ROS's system Python with the detector's
Python 3.11.

For Distrobox, create the container once from your host terminal:

```bash
distrobox create --name ros-noetic --image docker.io/library/ros:noetic-ros-base-focal
distrobox enter --name ros-noetic
```

Inside the container, install the build and ROS packages, then return to the host:

```bash
sudo apt-get update
sudo apt-get install -y build-essential ros-noetic-catkin ros-noetic-message-generation \
  ros-noetic-message-filters ros-noetic-geometry-msgs ros-noetic-sensor-msgs \
  ros-noetic-std-msgs ros-noetic-nav-msgs ros-noetic-tf2-msgs python3-numpy
exit
```

Native Noetic users install the same packages in their Ubuntu 20.04 environment
after installing ROS; they do not need the container commands.

NumPy must be available to ROS's `/usr/bin/python3`, independently of the host
detector environment. Verify inside the selected ROS environment with
`/usr/bin/python3 -c "import numpy; print(numpy.__version__)"`. Setup and the run
commands check this before proceeding. If the check fails, install
`python3-numpy` there using the commands above, then retry.

The scripts prefer native ROS when `/opt/ros/noetic/setup.bash` exists. Otherwise,
they use container `ros-noetic`. To override that choice, set `ROS_ENVIRONMENT`
to `native` or `distrobox`; set `ROS_CONTAINER` to use another container name.
Use the same values for setup and launch.

If container entry fails with `newuidmap: Could not set caps`, retry from a normal
host terminal and inspect the host's rootless-container/user-namespace setup.
This permission error does not establish that ROS is missing.
Do not accept a prompt to create a replacement container as a repair for this
permission failure.

ROS Noetic is end-of-life. The image tag and operating-system packages are not
locked snapshots. See [ROS Noetic status](https://discourse.ros.org/t/ros-noetic-end-of-life-may-31-2025/43160).

## Python path

Setup normally finds `python3.11`. If yours has a different name or location:

```bash
DETECTOR_SETUP_PYTHON=/absolute/path/to/python3.11 bash ROS1/scripts/setup_demo.sh
```

Setup creates and uses `ROS1/build/detector-venv` automatically. Manual activation
is unnecessary. It also fetches a pinned Endpoint and builds the linked Catkin
workspace under `ROS1/build/`. It refuses to replace unrelated workspace packages
or use an Endpoint checkout with local changes or a different revision.

## Unity editor

Standard Unity Hub paths for version 6000.6.0f1 are detected. For another location:

```bash
UNITY_EDITOR=/absolute/path/to/Editor/Unity bash ROS1/scripts/run_demo.sh
```

To manage the editor yourself instead of letting the launcher reopen it:

```bash
UNITY_MODE=manual bash ROS1/scripts/run_demo.sh
```

Open the repository's `Unity` directory, select `MainWarehouse` for the default
demo or `TwoWarehouseDelivery` for `--course` / `--course-delivery`, and configure
**Robotics → ROS Settings** for ROS1 at `127.0.0.1:10000`. Wait for `[READY]` in
the terminal, then press Play. Manual mode does not check editor readiness.

If the Editor exits with code 198 and `No valid Unity Editor license found`,
inspect `unity.log` and `~/.config/unity3d/Unity/Unity.Licensing.Client.log`.
Renew or activate the license through Unity Hub, then retry the original command
and inspect its fresh log. If Hub itself fails to sign in or save the session,
use the official [Linux Hub installation](https://docs.unity.com/en-us/hub/install-hub-linux)
and [license management](https://docs.unity.com/en-us/hub/manage-license)
instructions. License recovery does not establish ROS/Unity mission success.

## NVIDIA GPU inference

CPU inference is the default. With an NVIDIA driver compatible with CUDA 12.4:

```bash
bash ROS1/scripts/setup_demo.sh --gpu
DETECTOR_DEVICE=0 bash ROS1/scripts/run_demo.sh
```

Set `DETECTOR_DEVICE=0` on subsequent GPU runs too. The optional CUDA installation
has not been validated by the current live checks. Perception rejects observations
older than `package_perception.maximum_age` in
[demo.yaml](../ROS1/package/config/demo.yaml), so inference speed affects delivery.

PyTorch is pinned to 2.5.1 and torchvision to 0.20.1. Other Python dependencies
are in [detector.txt](../ROS1/requirements/detector.txt). See the
[model notes](../ROS1/models/README.md) for provenance and licensing.

## Memory and startup

Keep `Unity/Library/` to reuse imported assets; a fresh import takes longer than
a cached restart. Close unused applications if startup runs short of memory.

With systemd available, host demo processes share an 8 GiB RAM / 2 GiB swap cap.
ROS inside Distrobox uses its container's resource group, outside the host cap.

| Setting | Purpose |
| --- | --- |
| `CAMERA_DEMO_MEMORY_MAX`, `CAMERA_DEMO_SWAP_MAX` | Override the RAM/swap caps. Check host capacity before increasing them. |
| `CAMERA_DEMO_MEMORY_MODE` | `auto` uses systemd when available; `required` refuses startup without it; `off` disables isolation. |
| `CAMERA_DEMO_MIN_AVAILABLE_GIB` | Optional positive minimum host available RAM checked before startup/restart. No minimum is enforced by default. |
| `UNITY_STARTUP_TIMEOUT` | Seconds to wait for editor startup, default 600. |

The launcher waits for editor startup work to settle before starting ROS/YOLO.
If startup takes longer than expected, inspect `unity.log` for the remaining
background tasks. Later actions or Play Mode can still increase memory use.

Fresh editor preferences disable automatic Search indexing. For an existing
checkout, turn off **Index on Editor startup** under **Edit → Preferences → Search**,
then close Unity before rerunning. Existing preferences are otherwise preserved.

## Logs and troubleshooting

### Machine setup report

When it is unclear where ROS is installed or which Python the workspace uses,
collect evidence first. From the repository folder in a normal **host terminal**,
without sudo, run:

```bash
/usr/bin/python3 -B ROS1/tools/diagnose_setup.py
```

Send the `drone-setup-<timestamp>-<id>.log` file whose absolute path it prints.
The report is saved in your home folder, outside demo cleanup; `--output-dir /tmp`
selects another existing writable folder. Collection can take a few minutes.
It records host/container markers, selected project overrides, Python/module
availability, Catkin's cached interpreter, generated node launcher prefixes,
ownership/access information, relevant listening ports and dashboard HTTP status.

The checker installs nothing, rebuilds nothing, changes no permissions and never
starts/stops a container or demo. It lists containers visible to the current user
and probes at most three ROS candidates per engine, only when already running.
Stopped containers remain stopped. Root-owned container stores can be invisible
to a regular user; an inventory error is recorded, not treated as proof ROS is
absent. Container probes use direct exec without sourcing login files, so they
do not reproduce every Distrobox login-shell customization.

Share the report directly; it contains local paths, selected environment values
and container names/images. It does not collect shell history, credentials or
the full environment. Delete it manually after diagnosis. Prepare a repair script
only after reviewing these results; do not guess which environment to rebuild.

### Per-run logs

Each run prints its directory under `ROS1/build/camera-demo-<timestamp>-<id>/`.
The next launch removes completed run output. Logs still used by an open Unity
editor in manual mode are retained. Startup preserves Unity recovery scenes in the
current run's `unity-scene-backups/` directory; before that run is later deleted,
they are moved to `Unity/UserSettings/SceneBackups/`.

| Log | Use it for |
| --- | --- |
| `unity.log` | Imports, shader compilation, editor readiness, connection/capture errors |
| `detector.log` | YOLO service startup and errors |
| `monitor.log` | Mission phases and vision results |
| `build.log` | Catkin build failures |
| `ros-logs/` | ROS node logs |

Before Play, `IDLE` and `missing_synchronized_camera_data` are expected. During
Play, look for repeated `DETECTIONS` or `NO_DETECTIONS`. If data remains missing,
open **Window → General → Game**, confirm Play is active, and check Unity's Console.

For mission timing and scan-coverage diagnosis, use [FINDINGS.md](FINDINGS.md).
Acceptance traces are retained separately under ignored
`ROS1/build/course-delivery-verification/`, which the run-directory cleanup does
not remove. Copy needed logs there or another evidence folder before restarting.

If a port is unavailable, identify its owner before stopping it. The demo needs
ports `11311`, `10000`, and `10001`; the optional dashboard also checks `10002`.
It refuses to terminate unrelated services. A manually opened recorded preview
may use another port; it is not a live ROS source or a supported replay workflow.

For dashboard dependency installation, launch flags, map export and stale/layout
warnings, see [dashboard operations](operations.md#live-course-dashboard).
The optional dependency is installed in Noetic, independently of host detector
Python. A missing dependency, invalid map or occupied port fails an explicit
dashboard startup request; an observer failure after startup does not stop flight.

### Dashboard connection refused

For combined delivery, run as your regular user:

```bash
UNITY_MODE=manual bash ROS1/scripts/run_demo.sh --course-delivery --dashboard
```

Keep the launcher running while opening `http://127.0.0.1:10002/`. Preflight only
checks dependencies, the map and port availability; the launcher also verifies
the actual HTTP service before READY. If the dashboard later becomes unavailable,
it reports that transition without stopping flight.

Send the absolute file printed after `[DIAGNOSTICS]`. This is a timestamped
JSON-lines report under `ROS1/build/dashboard-diagnostics/`, separate from the
disposable run folder. It includes Python/dependency versions, resolved paths,
startup stages, HTTP probe results, tracebacks, shutdown status and bounded ROS
log excerpts. It remains after Ctrl+C and the next demo restart. Do not commit
it; share it directly and delete it manually after diagnosis. It contains local
paths and machine information.

If the report confirms HTTP readiness but the browser still refuses, also run
this in the browser host's terminal and send its output:

```bash
curl -I http://127.0.0.1:10002/
```

The server binds loopback. A successful ROS-side check does not prove browser
access across separate VMs or containers. If earlier sudo runs cause permission
errors, inspect the reported paths before changing ownership.

## Other paths

Use these consistently during setup and launch when overriding defaults:

| Variable | Default |
| --- | --- |
| `DETECTOR_PYTHON` | `ROS1/build/detector-venv/bin/python` |
| `DETECTOR_WEIGHTS` | `ROS1/models/package_detector.pt` |
| `ROS_TCP_ENDPOINT_SOURCE` | `ROS1/build/ROS-TCP-Endpoint` |
| `CAMERA_DEMO_WORKSPACE` | `ROS1/build/linux-camera-workspace` |

# Setup and troubleshooting

Use Linux, Unity 6000.6.0f1 and native Noetic or Distrobox `ros-noetic`.
The prepared Catkin workspace is `ROS1/build/linux-camera-workspace`; the pinned
endpoint checkout is `ROS1/build/ROS-TCP-Endpoint`. Source paths and commands are
in [README](../README.md#setup-and-commands).

Verify NumPy with `/usr/bin/python3 -c "import numpy; print(numpy.__version__)"`
inside Noetic. The host detector environment does not verify ROS dependencies.
The optional dashboard requires `python3-aiohttp` inside Noetic. Typechecking uses
`ROS1/scripts/setup_typecheck.sh` once, then `ROS1/scripts/run_typecheck.sh`.
Do not substitute a different Python environment for runtime checks.

If the launcher reports missing workspace setup, build it using the README command.
If Unity cannot connect, confirm the endpoint listens on localhost port 10000 and
that only one ROS graph is running. Run from the same checkout as the workspace
symlink. Existing old launch wrappers may need removal after the cleanup rebuild;
they are not supported entry points.

Movement holds are explicit on `/drone/navigation/status`: missing/stale occupancy,
invalid course identity/contact, missing attachment, fresh stopping-sweep blockage,
or waiting for a confirmed STOP/queue. Inspect the physical trace and source age
before changing planner behavior. Do not relax freshness limits to bypass holds.

The package camera is normally disabled during loaded navigation. Package rendering
needs working graphics and the saved metric-depth shader. Unity compilation and
successful transport do not demonstrate usable visual pickup or delivery.

Unity Pipeline is installed for project-targeted Editor inspection. Use
`unity command --project-path Unity editor status` and the installed
`unity-pipeline` skill for Editor automation. Batch acceptance uses
`WarehouseVerification.Begin` as documented in [operations](operations.md).

## Handoff word limit

`docs/HANDOFF.md` is limited to 600 whitespace-separated words, counting all
Markdown content. Run `python3 scripts/check_handoff.py` from the repository root.

The agent-workflow bundle installs the handoff limit as a global Codex Stop
hook. Review/trust it in `/hooks` on each machine. It checks the active project's
`docs/HANDOFF.md` when present and requests at most one correction, then stops
with a warning if the check still fails. Remove older project-local handoff
registrations to avoid running it twice. `scripts/check_handoff.py` remains a
manual check. Hooks can be disabled; the check enforces length, not relevance.

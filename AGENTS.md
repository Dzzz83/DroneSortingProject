# Project instructions

## Project references

- Use [ARCHITECTURE](docs/ARCHITECTURE.md) when orientation is needed. Read
  [HANDOFF](docs/HANDOFF.md) and the active [PLAN](docs/PLAN.md) section when
  resuming mission work. Consult [data contracts](docs/data-contracts.md) for
  changes to cross-component interfaces or invariants.
- Supported setup and usage belong in `README.md`; component ownership and
  entry points belong in `docs/ARCHITECTURE.md`. Update those locations when
  their corresponding facts change.
- After editing the handoff, run `python3 scripts/check_handoff.py`.

## ROS–Unity constraints

- Preserve the [essential contracts](docs/ARCHITECTURE.md#data-flow-and-essential-contracts).
  For changes to ownership, coordinates, movement authority, trajectory/reset,
  navigation safety, package acknowledgements or sensor ordering, inspect both
  ROS and Unity implementations and keep their interfaces aligned.
- The supported workflow uses ideal local occupancy and loaded kinematic
  navigation. Retired camera/LiDAR studies and force-flight workflows remain in
  Git history; do not restore them unless requested. Preserve retained package
  mechanics and visual localization.
- Treat standalone delivery/training scenes and older helpers as separate
  workflows. Read helpers before reuse; some have fixed paths or terminate
  processes. Preserve Unity `.meta` files with their assets and inspect affected
  scene/prefab references and serialized diffs.
- Inspect Git status before changes. Stay on the current branch; do not switch
  branches or merge automatically.

## Project verification requirements

- After Python changes, run `bash ROS1/scripts/run_typecheck.sh` as well as
  affected tests. Run `bash ROS1/scripts/setup_typecheck.sh` if tooling is absent;
  use the Noetic environment documented in README. The typechecker covers ROS
  production modules and node entry points.
- Use sourced Noetic paths and buffered unittest (`-b`). When verifying ROS
  dependencies, check NumPy in ROS's `/usr/bin/python3`; the host detector
  environment is not equivalent.
- For shell changes, run `bash -n` on affected scripts. For Unity/C# changes,
  compile in the configured Unity Editor when available and inspect compiler logs.
- For ROS–Unity integration changes, check message types, topics, coordinates,
  sensor ordering, launch tolerances, wiring and package acknowledgements; use
  an appropriate coupled smoke test when practical.
- End-to-end claims require ROS and Unity together. `COMPLETE` or synthetic
  acknowledgements do not prove collision-free travel, actual pickup, package
  placement or delivery. Verify physical outcomes and course observations relevant
  to the claim. Documentation edits alone do not require a mission run.

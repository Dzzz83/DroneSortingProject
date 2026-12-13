# Warehouse operations

## Loaded navigation

Follow [README setup](../README.md#setup-and-commands). Run from the repository root:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar
# Or start a fresh run with the rule-based occupancy planner:
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic
# Or start a fresh run with incremental grid replanning:
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite
```

Optional ROS arguments are `speed:=0.4` (maximum 1 m/s) and `dashboard:=true`.
Open `TwoWarehouseDelivery` in Unity 6000.6.0f1 and press Play. Startup attaches the
actual package by fixture setup before occupancy; no detector or surround-camera
nodes run. Keep one endpoint and command publisher. Stop Play, then Ctrl+C in ROS.
Use fresh sessions; do not reset or reposition a loaded trial in progress.

## Physical acceptance recording

Start ROS first. Choose a new absolute output directory that has no physical trace:

```bash
WAREHOUSE_VERIFY_OUTPUT="$PWD/ROS1/build/milestone2/my-run"   "$HOME/Unity/Hub/Editor/6000.6.0f1/Editor/Unity" -batchmode -projectPath "$PWD/Unity"   -executeMethod WarehouseVerification.Begin   -logFile "$PWD/ROS1/build/milestone2/verification/my-run-unity.log"
```

The verifier opens the saved scene, validates required components, enters Play,
records physical pose/attachment/contact/queue and stops on contact, confirmed
arrival or its bounded timeout. It supplies no commands or navigation route.
The editor exits when the verifier ends. A failed attempt must remain a failure.

```bash
python3 ROS1/tools/verify_warehouse.py ROS1/build/milestone2/my-run/physical.jsonl
```

The analyzer exits zero only when its physical acceptance checks pass. Check
attachment throughout, no contact, position near the B hover goal, a stopped
executor and an empty queue. A time limit or ROS terminal flag alone is insufficient.
Physical sample intervals may span two axial legs; inspect command/STOP identities
when diagnosing a multi-axis sampled displacement.

## Later package perception

Keep loaded trials separate from later pickup implementation. For a resting-package
camera fixture only, launch Unity with `DRONE_LOADED_TRIAL=0`; the package remains
in A. Enable the package camera through `/drone/camera/enabled` when observing.
Retained YOLO service setup is `ROS1/scripts/setup_demo.sh`. Actual visual pickup,
placement and withdrawal are still mission-plan work, not a second supported demo.

## Runtime output

Current evidence lives under ignored `ROS1/build/milestone2/`. Preserve this output
and active Catkin/detector/typecheck environments. Obsolete sensor/physics artifacts
are no longer needed. Old launch names and camera-study APIs have been removed;
use Git checkpoint `2de6c72` on the old branch to inspect retired source.

Algorithm selection is read once at startup (`astar` by default). Tuning is in
`ROS1/package/config/navigation.yaml`; speed remains a launch argument. Heuristic
mode uses occupancy corridors and bypass memory without A* fallback. See
[the active plan](PLAN.md) for the deferred evaluation procedure. Further tests, runs and comparison are
currently set aside by user instruction; no automatic continuation is required.

D* Lite uses the same speed/dashboard options and local-goal policy as A*.
`dstar_lite.max_expansions` in `navigation.yaml` limits queue repairs across all
candidates in one planning call. `dstar_search_limit` means safe HOLD while repair
continues on later updates; it does not mean the destination is unreachable.
The bound does not limit total elapsed planning time: map synchronization,
clearance, local-goal search and route extraction also take time.
Navigation status includes optional `planner_stats` for the last planning call:
`expanded`, `changed_edges`, `synchronization_seconds`, `repair_seconds` and
`reset_reason`. The dashboard retains these in diagnostic data. Existing status
without this object remains accepted. The first D* Lite physical attempt stalled on a route-reanchor defect; the repair
and fresh dstar02 run passed. See [verification](verification.md). This is one
accepted loaded trial, not a repeatability or comparative-efficiency result.

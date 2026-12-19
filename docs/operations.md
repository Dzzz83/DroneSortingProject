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

Optional ROS arguments are `speed:=0.4` (ceiling up to 2 m/s) and `dashboard:=true`.
For ramped motion use, for example,
`bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=2.0 dashboard:=true`.
The drone accelerates and brakes normally within this ceiling; short legs and
delayed feedback may keep it slower. Restart the graph/Play session to change it.
Emergency stops remain immediate. See [verification](verification.md) for the
status of acceptance runs; a supported ceiling is not a measured cruise speed.
Open `TwoWarehouseDelivery` in Unity 6000.6.0f1 and press Play. Startup attaches the
actual package by fixture setup before occupancy; no detector or surround-camera
nodes run. Keep one endpoint and command publisher. Stop Play, then Ctrl+C in ROS.
Use fresh sessions; do not reset or reposition a loaded trial in progress.

## Manual dashboard comparison

Run one command at a time from the host repository root:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=2.0 dashboard:=true
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic speed:=2.0 dashboard:=true
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=2.0 dashboard:=true
```

Open [the dashboard](http://localhost:10002), then press Play in Unity. Stop Play
and Ctrl+C the ROS launcher between attempts. Keep the speed ceiling identical.
The current right-side layout has one accepted longer-leg heuristic run; see
[verification](verification.md#longer-safe-heuristic-legs--2026-12-14).

After arrival, while ROS is still running, read the built-in planning totals
from another terminal. Enter the existing Noetic environment:

```bash
distrobox enter --name ros-noetic
source /opt/ros/noetic/setup.bash
/usr/bin/python3 - <<'PY'
import json
import rospy
from std_msgs.msg import String

rospy.init_node("read_planning_measurements", anonymous=True)
message = rospy.wait_for_message("/drone/navigation/status", String)
status = json.loads(message.data)
print("Algorithm:", status["algorithm"])
print("State:", status["state"])
print(json.dumps(status["planning_metrics"], indent=2))
PY
```

Times are seconds. Save the output for each fresh run; these totals count each
planning call once, including HOLD/FAILED results. A manual status read does not
create a physical acceptance trace. Check safe arrival separately, or use the
independent recorder below for formal acceptance evidence.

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

For `algorithm:=ppo` add `--steering`, which allows level diagonals; diagonals that
climb or sink still fail. The analyzer exits zero only when its physical acceptance checks pass. Check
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

Planning measurements count each completed route-planner call once, including
READY, HOLD and FAILED results. `/drone/navigation/status` includes cumulative
`planning_metrics` (calls, total/average/maximum seconds and result counts).
Calls can reuse cached routes; the call count is not a count of fresh searches.
`planning_seconds` remains the latest call's duration; do not sum repeated status
samples. ROS logs also contain one `Planning call:` JSON record per call.
Timing covers the complete local-goal planner call, including D* Lite map
synchronization and repair, but excludes occupancy ingestion, map-memory lookup,
movement approval/execution, logging and metric aggregation. Direct vertical
alignment does not invoke the route planner and is not counted.

For a recorded trial with `ros.log` and `observations.jsonl`, summarize the calls
and verify that they match the final controller totals:

```bash
python3 ROS1/tools/analyze_planning_trial.py ROS1/build/milestone2/planning-comparison/astar01
```

The analyzer checks measurement completeness; physical arrival and safety still
require the independent warehouse analyzer above. Totals cover the controller
process lifetime and reset with a fresh ROS process, not on routine STOPs.

Algorithm selection is read once at startup (`astar` by default). Tuning is in
`ROS1/package/config/navigation.yaml`; speed remains a launch argument. Heuristic
mode uses occupancy corridors and bypass memory without A* fallback. See
[the active plan](PLAN.md) for completed speed-ceiling acceptance and the older
deferred comparison procedure. Additional trials await a new user task.

Heuristic uses `heuristic.step_m: 0.25` for its forward clearance probe/extension
increment and lateral bypass step. Clear forward legs now extend up to 4 m,
bounded by the destination and current observed loaded clearance. Extension stops
at the first blocked or unknown candidate; it cannot jump across an obstacle to
a free endpoint. Bypass travel stays short to preserve opening detection; forward
travel after an opening or divergence exit can use the longer leg again.
The shared controller still brakes to rest at each leg endpoint, confirms stopping
before turns, and freshly checks the loaded movement and slowing sweep.

The controller accepts `step_m` from 0.025 to 0.5 m; this bounds the probe/bypass
step, rather than the extended forward leg. Edit YAML before a fresh ROS/Unity
session; tuning is read once at startup. The earlier accepted speed-profile runs
used the old 0.25 m forward legs. Their timing does not measure this improvement.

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

# Warehouse operations

## Loaded navigation

Follow [README setup](../README.md#setup-and-commands). Run from the repository root:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar
# Or start a fresh run with the rule-based occupancy planner:
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic
# Or start a fresh run with incremental grid replanning:
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite
# PPO only, after the optional ONNX setup in README:
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo speed:=0.4
```

Optional ROS arguments are `speed:=0.4` (constant travel speed up to 2 m/s)
and `dashboard:=true`. All modes use the same execution limits. Time spent
waiting for safe commands reduces average speed. Stay within 0.3–0.6 m/s
for the pretrained PPO policy. Restart ROS and Play to change settings.
Use the updated Unity subscriber with the updated ROS controller.

Open `TwoWarehouseDelivery` in Unity 6000.6.0f1 and press Play. Startup attaches the
actual package by fixture setup before occupancy; no detector or surround-camera
nodes run. Keep one endpoint and command publisher. Stop Play, then Ctrl+C in ROS.
Use fresh sessions; do not reset or reposition a loaded trial in progress.

## Manual dashboard comparison

Run one command at a time from the host repository root:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=0.6 dashboard:=true
bash ROS1/scripts/run_warehouse.sh algorithm:=heuristic speed:=0.6 dashboard:=true
bash ROS1/scripts/run_warehouse.sh algorithm:=dstar_lite speed:=0.6 dashboard:=true
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo speed:=0.6 dashboard:=true
```

Open [the dashboard](http://localhost:10002), then press Play in Unity. Stop Play
and Ctrl+C the ROS launcher between attempts. Keep the speed ceiling identical.
See the [speed trials](verification.md#checkpoint-5-ppo-and-speed-limits) for measured results.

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

The same verifier accepts level turns for all modes. It rejects mixed altitude
and horizontal travel, direction changes between vertical and level motion
without an observed STOP, load loss, contact, goal error of 5 cm or more and
less than 1.9 s of stationary empty-queue dwell after STOP acknowledgement.
Check recorder completion, command identities and executor feedback alongside
the sampled trace. Samples can miss events between frames.

For a separate executor fixture use the same batch command with a fresh output
directory, no ROS launcher and `-executeMethod WarehouseVerification.ValidateMotion`.
This Play session injects commands and a temporary wall. Require exit 0 and
`WAREHOUSE_CONSTANT_MOTION_VALIDATED` in the log.

### Automated speed trials

From the repository root on Linux, use the built Noetic Distrobox workspace
(`ros-noetic`) and Unity 6000.6.0f1 under `~/Unity/Hub/Editor`. Close the
project first or pass `--project` with the path to an isolated copy of Unity.
Ports 11311, 10000 and 10002 must be free. For PPO install the optional
dependencies in `ROS1/build/ppo-deps` as in the README.

```bash
python3 ROS1/tools/run_speed_trial.py ppo ROS1/build/speed-check/example --speed 0.6
python3 ROS1/tools/analyze_speed_trial.py ROS1/build/speed-check/example
```

Use a new output directory per attempt. The runner starts ROS, the observer
and a headless Editor, writes `speed-summary.json` and shuts down its processes.
The second command rechecks saved evidence. A physical pass can still fail
the speed check for starvation, rejected packets or inconsistent speed.
Compare moving speed (applied metres per Unity second over moving samples)
with loaded time (wall seconds including holds and final dwell). Queue wait
status counts include normal refill backpressure while the drone is moving.
Keep these folders local. They include uncommitted source snapshots.

### Run record version 1

The [automated runner](#automated-speed-trials) also creates `run-record.json`
after the ROS processes exit. A UUID is assigned in `configuration.json`
before launch. To regenerate the same record on stdout from a closed trial
with that UUID and the course stream, run from the repository root:

```bash
PYTHONPATH=ROS1/package/python python3 ROS1/tools/analyze_run.py ROS1/build/speed-check/example
```

The record contains scalar samples, events, aggregate measurements and
coverage. The trial directory also contains the existing raw verification
traces. Keep them local. No database or browser is required.

- **Outcome.** Each UUID counts once as accepted, failed, timed out or
  incomplete. Acceptance requires a matching Unity session, reset and
  controller producer, complete observations, ROS and recorder arrival,
  and independent physical verification. A speed check can separately
  reject a physically successful trip. Check `coverage.issues` before
  comparing trials. An epoch change ends collection for the attempt.
- **Timing.** Match course and navigation reports by source UTC. Use Unity
  simulation seconds for flight. Begin at the last loaded sample before
  movement and end at the first confirmed stationary empty-queue STOP after
  the last movement. Report observed loaded startup and remaining dwell
  separately. Physical acceptance uses the recorder's wall-time dwell.
- **Distance and turns.** Sum 3D ROS XYZ chords from trajectory feedback,
  ignoring steps up to 0.1 mm. Samples over 0.5 s apart or faster than
  2 m/s with 2 cm tolerance break the path. Never interpolate gaps.
  Average speed includes waits. Peak speed comes from the executor.
  Efficiency is straight-line distance divided by observed travel for
  accepted nonzero trips. Sum absolute horizontal heading changes wrapped
  to ±180° between consecutive horizontal vectors longer than 0.1 mm.
  Changes of at least 5° count as significant. The graph keeps one scalar
  sample per 0.1 s or longer plus the endpoint. Aggregates use all samples.
- **Waiting.** One contiguous stationary interval counts as one stop.
  Each interval slice has one primary cause. Executor starvation takes
  precedence, followed by a fresh status indicating sensing, refused
  authorization or STOP confirmation. Otherwise the cause is unknown.
  This includes normal queue backpressure. Actual time blocked by planning
  is unavailable without direct evidence. Never substitute computation time.
- **Planning.** The monotonic call timer covers preprocessing inside the
  planner, search or inference and smoothing. Smoothing is a subset of
  the total. PPO initialization (including model loading) and shared
  clearance sweeps are separate cumulative seconds. The analyzer checks
  the final totals against the planning log.
- **Clearance.** The intended measure is minimum surface separation in metres
  between the physical loaded box and obstacles before the 0.25 m margin.
  The available feedback does not measure that separation. Version 1
  returns null even on a contact-free trip.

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
[the active plan](PLAN.md) for checkpoint acceptance and experiment scope.

The heuristic uses `heuristic.step_m: 0.25` along the goal bearing or the chosen
bypass direction. The default `opening_m` requires 0.5 m of measured lateral
progress with clear goal probes. After 30 active seconds without a new 0.5 m
improvement in goal distance it reverses side preference. Four unsuccessful
intervals trigger `heuristic_no_progress`. Clear forward legs now extend up to 4 m,
bounded by the destination and current observed loaded clearance. Extension stops
at the first blocked or unknown candidate; it cannot jump across an obstacle to
a free endpoint. Bypass travel stays short to preserve opening detection; forward
travel after an opening or divergence exit can use the longer leg again.
The shared controller can connect successive level legs without a stop. Each
new piece requires fresh clearance through the entire outstanding path.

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
For live grid inspection run `rostopic echo /drone/navigation/status`.
The optional `planner_stats` describes the most recent grid call. Use `call`
to deduplicate repeated updates. Compare `raw_path` and `smoothed_path`
as ordered ROS [X, Y, Z] points in metres with Z up. These are planned routes.
Use physical feedback to measure actual travel. `smoothing_seconds` is included
in the overall planning time. Both modes report `expanded`. D* Lite also
reports `changed_edges`, `synchronization_seconds`, `repair_seconds` and
`reset_reason`. Dashboard diagnostics accept both the new fields and older
status messages. See [grid results](verification.md#checkpoint-3-grid-planners).

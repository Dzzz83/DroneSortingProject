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
# PPO with opt-in display-only /drone/ppo/visual telemetry:
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_visual:=true speed:=0.4
```

Optional ROS arguments are `speed:=0.4` (constant travel speed up to 2 m/s),
`dashboard:=true`, and `ppo_visual:=true` (default `false`; PPO only, for
`round6`, `traffic_v1`, and `shared_move_wait_v1/v2`). When enabled, ROS
publishes display-only `/drone/ppo/visual` JSON telemetry containing the
learned 5-slice Gaussian steering distribution around the actor's deterministic
peak (plus `reason` and optional Move/Wait `Softmax` probabilities for
`shared_move_wait_v1/v2`), setting `active: false` during vertical legs,
safety holds, confirmed stops, resets, and terminal states. It has no effect on
movement authority, clearance sweeps, or trajectory commands. Unity no longer
renders a 3D fan; use `dashboard:=true ppo_visual:=true` to view the live
[PPO Directions](http://localhost:10002/ppo) page.
All modes use the same execution limits. Time spent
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
PYTHONPATH="$PWD/ROS1/build/ppo-deps:${PYTHONPATH:-}" bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=round6 speed:=0.6 dashboard:=true
```

Open [Live Monitor](http://localhost:10002), then press Play in Unity. Stop Play
and Ctrl+C the ROS launcher between attempts. Keep the speed ceiling identical.
See the [speed trials](verification.md#checkpoint-5-ppo-and-speed-limits) for measured results.

The root and [live page](http://localhost:10002/live) show the same read-only
monitor. Fit the route, view the whole course, zoom, pan or follow the drone.
Full screen uses the browser's full-screen API. The status panel stacks below
the map on phones. Expand Diagnostics for coordinates, data age and the
controller reason. No browser action sends movement commands.

Connected describes the browser feed. Waiting means a flight has yet to
start. Paused means the observed drone is stationary after travel. After
0.5 s without fresh position data, live measurements and the drone marker
clear. Package attachment also expires independently after 0.5 s. A completed
or failed run keeps a labelled summary in the open tab through disconnect.
The next trial replaces it. Arrival at the goal does not confirm delivery.

Elapsed time uses the navigation controller's wall clock. Speed and distance
use observed 3D positions and wall time. Distance to goal is straight-line
3D separation. The [closed trial record](#run-record-version-1) uses a
different sampling stream and Unity simulation time for comparisons.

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

### PPO Directions

Open [PPO Directions](http://127.0.0.1:10002/ppo) when launching ROS with
`algorithm:=ppo dashboard:=true ppo_visual:=true` (works with `round6`,
`traffic_v1`, and `shared_move_wait_v1/v2`). A fixed upward-facing drone graphic
shows **LEFT**, **STRAIGHT**, and **RIGHT** steering percentages (summed from
the 5-slice Gaussian policy distribution and rounded via largest remainder to
100%). Upward represents PPO's current decision heading, not north; side arrows
reflect steering mass within the next decision's `±12°` turn cone rather than
90-degree turns. During intentional `ppo_wait` decisions, the page displays
**WAIT** and suppresses directional percentages. Inactive, reset, terminal,
non-PPO, disconnected, and delayed states (> 0.5 s without fresh updates) show
`—`. Percentages reflect the policy's next-decision distribution while execution
uses deterministic steering and safety checks—they are not measured movement odds
or future-route predictions. The offline history server on port `10003` does not
store steering distributions and links back to the live `/ppo` page.

### Live analysis and diagnostics

[Run Analysis](http://127.0.0.1:10002/analysis) samples the browser feed
while open. It displays up to five minutes of wall time, including breaks
longer than 0.5 s. Speed and heading are rolling estimates. Turns count
changes of at least 5° between observed headings. Waits use observed
stationary intervals, so short stops may be missed. Planning time is the
controller's cumulative wall time. Live timing and turn estimates can differ
from the [closed record](#run-record-version-1). Live updates retain chart and
event controls so you can scroll and inspect events while data arrives.
The chart clock starts when this page opens; it is separate from the full run
elapsed time. The colour explanation is under **Chart key**. Reloading starts a
new window.

To inspect a planner, add `diagnostics:=true` to a dashboard launch or
`--diagnostics` to a single speed trial. Leave diagnostics off for benchmarks.

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=astar speed:=0.6 dashboard:=true diagnostics:=true
```

Open [Diagnostics](http://127.0.0.1:10002/diagnostics). The XY slice shows
one height. The controller checks the full swept assembly. The blue command
tip can be ahead of the physical position. Read queue depth, executor
stop reason and data ages alongside the current controller reason and
last hold. Grid planners expose search paths, physical path length and
expansions. D* Lite includes reset and repair data. Heuristic inspection
shows the forward probe, bypass and recovery state. PPO shows the latest
16 travel limits in metres, clockwise from the decision heading, and the
normalized trail inputs. Run Analysis graphs the forward limit when fresh
PPO inputs are available. These are travel limits for the loaded assembly.
Exact physical obstacle clearance remains unknown.

If the page waits for inspection, check both launch flags, fresh occupancy,
executor feedback and the session. Samples expire after 1.5 s. A short
event can fall between samples. Check the closed trial logs for complete
acceptance evidence. At most two live WebSocket viewers can connect at once.
Close unused monitor or analysis tabs if another viewer keeps reconnecting.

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
Arrival analysis reads the destination from same-session/reset navigation records
in the adjacent `observations.jsonl`; changed or mismatched goals are rejected.
Legacy traces without a recorded goal retain the original `(34,119.5,2.8)` target.
For the extended yard, retain the observer trace so arrival is checked against
the current `(34,143.5,2.8)` destination.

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
For Round 6 refactor replay, see the [Checkpoint 1 evidence and commands](verification.md#ppo-refactor-checkpoint-1).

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

## Repeatable benchmarks

Use the [automated trial setup](#automated-speed-trials) from the repository
root. Keep Unity closed on the chosen project. Use a fresh experiment UUID
and directory for every new matrix. The following example previews 16
attempts and keeps the higher target separate from the 0.6 m/s comparison.

```bash
experiment=$(python3 -c 'import uuid; print(uuid.uuid4())')
output=ROS1/build/benchmarks/$experiment
matrix=(python3 ROS1/tools/run_benchmark.py "$output" --project Unity
        --algorithms astar dstar_lite heuristic ppo --speeds 0.6 1.2
        --repetitions 2 --timeout 480 --experiment "$experiment")
"${matrix[@]}" --dry-run
"${matrix[@]}"
python3 ROS1/tools/analyze_benchmark.py "$output"
```

Dry run prints the manifest without writing files or starting processes.
If omitted, the experiment UUID is generated on each new invocation.
Pass `--record --developer alice` to queue individual records for
[local history](#local-experiment-history). Leave the dashboard browser
closed for consistent observer load. Each attempt launches a new Noetic
graph, observer and headless Play session with constant speed, the attached
fixture and ROS XYZ goal (34, 119.5, 2.8) m. Starting planner rotates one
place per repetition within each target. The Editor timeout includes import
and startup. The independent recorder still limits Play to 660 seconds.

The runner checks source, model, scene, prefabs, launch configuration,
timing settings and host against `manifest.json` before and after each
trial. It rejects conflicting ports, a held warehouse lock or an existing
Unity project lock. Inspect the attempt log before resuming. Stop with
Ctrl+C and wait for cleanup. After an interruption verify the previous
processes have exited, restore the same inputs and run `"${matrix[@]}" --resume`.
Use the same directory and arguments in a new shell. Already created attempt
directories are retained, including failures and interrupted starts. Each
run UUID derives from the experiment, speed, repetition and algorithm.
Start another experiment for replacements. Never merge a rerun into an
existing denominator.

**Reading the reports.** Run the analyzer after stopping or completing the
matrix. It rewrites only `report.json`, `attempts.csv` and `summary.csv`.
Keep local reports private, as they identify the host and paths. Each
attempt row links to the same named evidence folder. Pending slots are
excluded from the attempt denominator. An interrupted directory counts as
an incomplete attempt. The recorded outcome follows [version 1](#run-record-version-1).
Benchmark success additionally requires matching conditions, successful
process exits and the speed check. A verified arrival can fail for starvation.

Group statistics use only successful attempts at one target on one machine.
For each metric read the sample count, mean, median, minimum, maximum and
sample standard deviation. Missing values stay blank or null. Standard
deviation needs two observations. A target qualifies only when every
scheduled repetition passes. JSON reports the highest qualifying target
per planner and the highest shared by all selected planners. These are
observed results within this matrix. Avoid pooling CPU timings across hosts
or treating a small pilot as a reliability estimate.

## Local experiment history

Each developer can keep an independent PostgreSQL 16 installation. Use the
Linux host shell from the repository root, Docker Compose v2 or later and
a separate Python environment. On first setup, create the ignored local
configuration once. Keep the password local and use shell-safe hex.

```bash
umask 077
cp -n ROS1/history/.env.example ROS1/history/.env
# Set PGPASSWORD in ROS1/history/.env to the output of this command
openssl rand -hex 24
python3 -m venv ROS1/build/history-env
ROS1/build/history-env/bin/python -m pip install 'psycopg[binary]>=3.2,<4'
```

In each history shell load your own trusted settings. The service exposes
only 127.0.0.1 on port 55432 by default. The named volume retains data.
The initialization password applies only when the volume is empty.

```bash
set -a
source ROS1/history/.env
set +a
history_db() { docker compose -f ROS1/history/compose.yaml "$@"; }
run_history() { ROS1/build/history-env/bin/python ROS1/tools/history.py "$@"; }
history_db up -d --wait
run_history migrate
run_history retry --watch
```

In another shell use the [trial prerequisites](#automated-speed-trials).
No browser, PostgreSQL client or password is needed in the trial shell.

```bash
python3 ROS1/tools/run_speed_trial.py astar ROS1/build/trials/example --speed 0.6 --record --developer alice
```

Use `--experiment UUID` to group trials. Otherwise each gets a new group.
The observer buffers up to 512 messages. Overflow, write errors or missing
shutdown evidence flag partial coverage. After shutdown `--record` queues
the closed record and configuration under `ROS1/build/history-pending/`.
The 256 MiB limit applies to pending JSON only. Monitor raw trial directories
separately. Queue failure reports the trial directory. Once space is available
use `run_history queue ROS1/build/trials/example` for a closed checkpoint 7
trial with both JSON files. A crash before reduction requires recovery from
local traces. The watcher checks every five seconds and removes a file only
after commit or identical duplicate. Restart it after an outage or use
`run_history retry` once. Resolve flagged conflicts manually. Each checkout
has one pending directory, so point just one watcher at its intended database.

**Selective sharing.** Inspect developer label, OS, CPU, source revision,
dirty flag, tuning, scene and model checksums, ROS and Unity versions, load
and speed before sharing. The record includes observed ROS XYZ start and
goal when available. Query local UUIDs and supply only selected run IDs.
Choose a fresh directory per export. Transfer the selected files yourself.

```bash
history_db exec db psql -U warehouse -d "$PGDATABASE" -c 'SELECT experiment_id, run_id, stored_at FROM runs'
run_history export ROS1/history/exports/selected "$RUN_ID"
# In the recipient's configured history shell
run_history import "ROS1/history/exports/selected/$RUN_ID.json"
```

Version 1 exchange uses one JSON per run. An import batch commits together.
Identical content is skipped. Invalid versions or conflicting UUIDs roll
back the batch and leave source files intact. Notes and pins live only in
`annotations`. Raw traces, occupancy, paths and source snapshots stay local.

**Retention.** Preview with `run_history retain`. Only after review repeat
with `--apply`. Override whole days with `--graphs 90 --events 30 --abandoned 3`.
Age starts at local insertion, inclusive at the threshold. An incomplete
startup with no measured motion expires both details after three days.
Pinned runs are exempt. Active trials never enter the database. Summaries,
failure reasons, configuration, group and digest survive. Empty arrays mean
no observations. Null arrays with expiration timestamps mean retired detail.
Export before expiration. Reimporting an identical UUID leaves retention intact.
For example, in `history_db exec db psql -U warehouse -d "$PGDATABASE"`, use
`UPDATE annotations SET pinned=true, note='reference' WHERE run_id='<uuid>';`.

**Backup and upgrade.** Stop the watcher with Ctrl+C. Back up before upgrading,
then repeat `history_db up -d --wait` and `run_history migrate`. Pending SQL
files run in order in one transaction. Correct an interruption and rerun.
Use a fresh database name for restore and inspect it before selecting it with
PGDATABASE. Keep the major version fixed for volume reuse.

```bash
mkdir -p ROS1/history/backups
backup=ROS1/history/backups/$(date +%Y%m%d-%H%M%S).dump
history_db exec -T db pg_dump -U warehouse -Fc "$PGDATABASE" > "$backup"
history_db exec -T db createdb -U warehouse restored_history
history_db exec -T db pg_restore -U warehouse -d restored_history --single-transaction < "$backup"
history_db stop
```

Use `history_db up -d --wait` to resume. Avoid deleting the volume.
See [verification](verification.md#checkpoint-7-local-history) for disposable tests.

### Offline dashboard

Use a host Python 3.10+ history environment. Complete the [database setup](#local-experiment-history)
and load your local PostgreSQL settings in the dashboard shell. From the
repository root run the installation once, then start the server.

```bash
ROS1/build/history-env/bin/python -m pip install 'aiohttp>=3.10,<4'
PYTHONPATH=ROS1/package/python ROS1/build/history-env/bin/python ROS1/tools/dashboard_history.py
```

Open [History](http://127.0.0.1:10003/history) on the same machine.
The service binds to loopback and checks the request origin. Treat local
users as trusted. Keep credentials in the server environment. Ctrl+C stops
the service without stopping PostgreSQL. If history is unavailable, check
`history_db up -d --wait`, credentials and `run_history migrate`, then
retry Search. Live viewing on port 10002 remains independent.

- Search developer, UUID, experiment or note. Filter the UTC start date,
  planner, target speed, outcome, course or Git revision prefix. Pinned
  runs appear first, 20 rows per page. Opening a planner name shows saved
  Run Analysis. Expired detail leaves the summary and configuration.
- Save notes and pins locally. Deletion confirms a single UUID and requires
  a saved unpin. Export one intact run from its detail page. Import up to
  20 exchange files per transaction, within a 16 MiB JSON request. Use
  the CLI for larger files. An identical import leaves existing pins and notes intact.
- Select runs across pages or open an experiment group, up to 500 runs.
  Changing search filters clears the selection. Conditions separate course,
  start and goal, speed, load, settings, hardware and software. Use the
  version checkbox for a labelled side-by-side table. Dirty revisions
  may have different local edits. Means and repeat distributions include
  successes only. Missing values have their own sample counts.
- [Comparison](http://127.0.0.1:10003/comparison) accepts the benchmark
  runner's `report.json` even during a database outage. It recomputes groups
  from the selected attempts. Apply planner and speed filters before exporting
  comparison JSON. Version 1 history measures physical outcomes. Only the
  benchmark report includes speed verification, pending slots and runner
  failures. Review the [pilot limits](verification.md#checkpoint-8-benchmark-pilot)
  before drawing conclusions. Comparison exports are for review, separate
  from individual exchange files. Review machine and path metadata before sharing.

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

Planning runs in one bounded worker; `waiting_for_plan` means a proposal is
pending while already authorized motion may still be executing. That reason alone
does not establish a physical pause. Completed discarded proposals still count
once. The movement owner wakes on useful feedback and retains periodic deadline
checks; status stays capped at 50 Hz. `execution_metrics` reports queue/planning
waits, callback lock wait and wall time from the most recent changed feedback to
the next command. See [metric limits and worker ownership](data-contracts.md#planning-and-movement)
and [repair trials](verification.md#command-starvation-repair).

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
[the checkpoint archive](CHECKPOINTS.md) for the original acceptance criteria and experiment scope.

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

## Experimental PPO training pilot

Checkpoint 2 uses an isolated Linux trainer and a disposable Unity project.
Round 6 and `warehouse.launch` do not select the pilot adapter or agent.
Use Python 3.10.12, the pinned [pilot requirements](../Training/ppo_avoidance/requirements-pilot.txt)
and Unity 6000.6.0f1. The pinned source reports package version `1.2.0.dev0`; keep its revision
alongside that version. The existing Windows `headless.sh` remains available;
Linux uses `headless.py`. Setup with the installed `uv` tool:

```bash
uv python install 3.10.12 --no-bin --install-dir ROS1/build/ppo-python
uv venv --cache-dir ROS1/build/ppo-uv-cache --python ROS1/build/ppo-python/cpython-3.10.12-linux-x86_64-gnu/bin/python3.10 ROS1/build/ppo-pilot-venv
uv pip install --cache-dir ROS1/build/ppo-uv-cache --python ROS1/build/ppo-pilot-venv/bin/python -r Training/ppo_avoidance/requirements-pilot.txt
```

Create a disposable copy of `Unity` under ignored `ROS1/build/`, preserving
Assets, Packages, ProjectSettings and their metadata. Never remove the original
project lock. A copied Temp/lock directory may be removed only in the disposable
copy, after confirming no Editor owns it. Pass that copy with `--project`.

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py train --project ROS1/build/ppo-pilot-unity --output ROS1/build/ppo-pilot-check/cnn-start --pilot cnn --run-id cnn-pilot
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py train --project ROS1/build/ppo-pilot-unity --output ROS1/build/ppo-pilot-check/mlp-start --pilot mlp --run-id mlp-pilot
```

Each attempt needs a fresh `--output`. Training needs a new `--run-id` unless
`--resume` is specified; keep `--results-dir` consistent when resuming. To extend
a finished pilot, copy `ppo_pilot.yaml` to ignored build output, increase
`max_steps`, and pass it with `--config` and `--resume`. Two arenas, a 1,024-step
buffer and 128-sample batches are systems probes, not curriculum training.
The launcher owns its two child processes, requests an Editor exit using a
per-attempt stop file, and saves logs, commands, package versions, wall time,
peak summed process RSS and sampled task compute VRAM in `run.json`.
Summed RSS can double-count shared pages; VRAM is sampled, not an allocation trace.

`--pilot cnn` uses five uncompressed CHW channels at 64×64, in world-aligned
ROS horizontal coordinates: columns X = Unity X, rows Y = Unity Z. Channels
are collider-AABB occupancy, loaded restriction, signed X/Y velocity and validity.
Velocities currently carry the explicit fixed signed transport fixture
(-0.5, +0.75), not measured moving obstacles. Occupancy is an approximation
for this encoder pilot. Real voxel sensing, coverage and velocity costs belong
to Checkpoint 3. This input contract remains provisional.

Both pilot agents observe a 28-value vector: clockwise goal bearing sin/cos,
clamped distance/20, heading X/Y, speed scaled from 0.3–2 m/s, measured horizontal
velocity/2, previous turn and Move/Wait, and 18 trip-memory values.
`--pilot mlp` appends three 16-direction clearance frames (76 values total).
Both use one continuous clockwise turn and one discrete branch: 0 Wait, 1 Move.
Pilot waiting applies immediately in the arena; the live STOP/restart handshake
is deferred to Checkpoint 4. No pilot model may replace Round 6 on these checks.

`probe.py` captures signed observations from the real Unity communicator and
runs the evaluator's strict pilot adapter. `PilotParity.Run` compares those
fixtures with Unity Inference Engine CPU outputs. `verify_export.py` loads
one saved checkpoint, exports twice and compares deterministic CPU decisions.
`stress_fixtures.py` supplements communicator samples with clearly marked
numerical cases to exercise both branch outputs; those cases are not physical
navigation scenarios. `verify_cpu.py` replays the fixtures without a trainer
in the sourced ROS CPU environment.
See [Checkpoint 2 verification](verification.md#ppo-pilot-checkpoint-2) for the
commands actually run, measurements and remaining limits.


## Warehouse forklift

The saved warehouse incorporates teammate commit `e0e6ddd`: Cargo B is at
Unity Z=91 and the forklift starts at Unity `(43, 2.2321763, 85)`.
`DynamicForklift` watches the drone's positive Unity Z approach. Within 15 m,
it starts when estimated arrival is within half the crossing duration plus
2.5 s, or when the advancing drone is within 2 m. It translates 10 m along
negative Unity X at 1.5 m/s, holds for 5 simulation seconds, returns and stays
parked until course reset. This is reactive traffic; algorithms may trigger
the same behavior at different times.

The extended scene from `064ef12` also has `Longitudinal forklift collision`:
its collider centre travels from Unity `(30.5,2.2321763,124)` to
`(30.5,2.2321763,105)` at 1.5 m/s and parks until reset. Its approach trigger
uses a 20 m range, half travel duration plus 14 s lead, or a 9 m minimum distance.
Its independent velocity provider stays on that collider. Cargo C is a tall
container stack near Unity `(37,0,112)`; the ROS destination is `(34,143.5,2.8)`.

The velocity provider belongs to `Parked forklift collision`, not the yard
parent, so static yard siblings retain zero velocity. The visual and collider
move together. ROS receives instantaneous ROS world velocity through existing
version 2 occupancy; Unity `(vx, vy, vz)` maps to ROS `(vx, vz, vy)`.
The controller supplies no drone commands or future traffic path to ROS.
Round 6 PPO remains the default model and does not gain the candidate Wait action.

Use a closed, isolated project for checks and trials. Run
`DynamicForkliftVerification.Run` in batch Edit Mode with
`DYNAMIC_FORKLIFT_OUTPUT` set to a new absolute JSON path. It checks saved
wiring, approach, outbound/return velocity through real voxel capture, static
sibling isolation, hold, reset and disabled/missing-target boundaries.

The Editor menu `Drone Delivery/Configure Dynamic Forklift` reapplies the
reviewed placement and component wiring without saving automatically. Inspect
the scene before saving. Existing automated speed trials can use the updated
scene; inspect forklift start/hold/completion markers in `unity.log` alongside
physical outcomes. Algorithm comparisons are separate from scene integration.
The [Round 6 refill repair](round6-highspeed-diagnosis.md) passed three coupled
headless trials on the extended scene at 1.2 m/s. Trials at 1.6 and 2.0 m/s failed
when the second forklift hit the stopped drone. Other planners and visible-Editor
repeatability on this extended layout remain unverified by those trials.

The saved extended scene reflects a +24 m Unity Z translation of Warehouse B,
its three delivery objects, and `WarehouseBEntrance` (`40.3 -> 64.3 m` yard
door-to-door; `42 -> 66 m` asphalt centred at `Z=99.2`). `Cargo group C`
(`6.13 × 2.44 m` footprint, `5.18 m` tall) at `(37, 0, 112)` and the
`Longitudinal forklift collision` sweep have a `0.676 m` lateral separation that
is intentionally not a flight passage; the drone must route around, wait if
supported, or choose another safe route. Retained Editor menu helpers in
`Unity/Assets/Editor/ExtendedYardSetup.cs` and `CourseMapExporter.cs` provide
**Drone Delivery > Extend Yard and Add Second Forklift** (`EXTENDED_YARD_READY`,
unsaved), **Drone Delivery > Validate Extended Yard** (`EXTENDED_YARD_GEOMETRY_OK`),
and **Drone Delivery > Export Course Dashboard Map** (run only after saving
scene edits so `ROS1/package/config/course_maps/two_warehouse.json` and
`Unity/Assets/Resources/CourseMap.json` match; do not reuse stale exported JSON).

## Shared sensing and scene movers

The scene teammate places obstacles and world-space waypoint objects. The code
owns motion and sensing. Attach `WaypointObstacleMover` to an obstacle root with
solid child colliders, assign ordered waypoint Transforms outside that hierarchy,
and set `speed` (m/s), `pauseSeconds` (simulation seconds), and `loop`.
The mover translates without rotation, stops at each waypoint for at least the
arrival frame, then pauses before starting the next leg. Disabling it stops its
velocity. Re-enabling restarts the waypoint index; it does not teleport/reset
position. Keep physics bodies on these scripted objects kinematic, and do not
attach competing movement scripts. Future rotating scripted movers must implement
`IObstacleVelocity.VelocityAt` with the collider-centre point velocity.

The verified default is 48×48×24 (12 m). `DRONE_OCCUPANCY_SIDE=64` or `32` selects comparison coverage. All four startup modes
receive the same version 2 snapshot. The default policy remains Round 6; the shared Move/Wait candidate requires
an explicit contract and model selection below. The [transport contract](data-contracts.md#occupancy-transport) defines
coordinates, overlap selection, unknown velocity and the five unscaled channels.

Run the batch Editor method `SharedSensingVerification.Run` on a closed/isolated
project with `SHARED_SENSING_OUTPUT` set to an absolute new JSON path. It checks
scripted movement/pauses/turns and emits collider fixtures at 64, 48 and 32 cells.
Compare all channels in sourced Noetic:

```bash
/usr/bin/python3 Training/ppo_avoidance/verify_shared_sensing.py FIXTURES.json REPORT.json
```

For a short GPU cost pilot, use a fresh run ID and the pinned Checkpoint 2
trainer environment; `--shared-grid 48` replaces the signed/AABB fixture with
real 3D voxel capture and loaded projection:

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py train --project ISOLATED_PROJECT --output ROS1/build/shared-sensing-check/train-48 --pilot cnn --shared-grid 48 --arenas 1 --config Training/ppo_avoidance/ppo_shared_sensing.yaml --run-id shared-grid-48
```

Use `--arenas 1` with a copied config containing smaller minibatches/buffers
if memory pressure appears before reducing coverage. The manifest records shared
sensor source hashes, peak task swap, resources and host swap-in/out deltas.
`resources.jsonl` retains timestamped task RSS/swap and host swap counters. Host swap counters include other processes. Trial observer occupancy rows
record dimensions, version, capture duration and payload bytes. Reduce a closed
trial with `python3 ROS1/tools/analyze_sensing_trial.py TRIAL_FOLDER`; receipt minus
acquisition stamp includes generation, serialization and transport. Fixed-scene
parity and a successful pilot alone do not establish physical navigation safety.


The selected shared-sensing input is 5×48×48 CHW, unscaled float32 at
0.25 m/cell; the original pilot remains 5×64×64 unless `--shared-grid` is set.
Both explicit shapes are validated by the CPU adapter. The 64-cell warehouse
configuration failed the Checkpoint 3 starvation gate and is comparison-only. The navigation vector
remains the pilot's 28 values, including world steering heading (the vehicle
itself does not yaw). One continuous coefficient in [-1,1] requests clockwise
Unity turns up to 120 degrees/s; branch 0 requests Wait and branch 1 Move at
configured constant speed. The candidate live Wait/STOP path is described below.
For a Unity CPU parity run, pass `--actions-output NEW_JSON` to
`verify_shared_sensing.py`, import the matching ONNX into the isolated project's
Assets, and run `DroneSorting.PPO.EditorTools.PilotParity.Run` with
`PPO_PARITY_MODEL` (asset-relative path) and `PPO_PARITY_FIXTURES` (absolute JSON).
The helper accepts 48/64-cell fixtures; an existing native-allocation warning
remains unresolved. These checks do not establish allocation-free long runs.


## Dynamic training and live Move/Wait

Round 6 stays deployed. For the shared candidate, use the pinned Linux trainer
environment and a fresh run ID with `--pilot cnn --shared-grid 48 --arenas 1
--dynamic`. This retains seeded warehouse-inspired static layouts and adds
non-reactive human/forklift proxies, including crossings, turns, head-on traffic,
overtaking, blockages and mixed encounters. Evaluation `eval_seed` resets the
layout/traffic sequence; seed 0 keeps training variation. See the
[episode and reward contract](data-contracts.md#planning-and-movement).
The 300-second simulation timeout includes waits. Branch changes add a
representative 80 ms stationary delay; actual warehouse feedback timing varies.
This checkpoint establishes behavior, not a trained policy's success rate.

Run the communicator control on a closed isolated project:

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py scenario-check --project ISOLATED_PROJECT --output NEW_CHECK_OUTPUT --pilot cnn --shared-grid 48 --arenas 1 --dynamic NEW_REPLAY_REPORT.json
```

It holds a real agent stationary, checks terminal contact with an overtaking
proxy, then resets and compares every observation tensor and terminal outcome.
For layout, contact, reward and delay controls, invoke Unity with
`-batchmode -nographics -quit -executeMethod DynamicScenarioVerification.Run`,
absolute project/log paths, and environment `PPO_PILOT=cnn`,
`PPO_SHARED_GRID=48`, `PPO_DYNAMIC=1`, `DYNAMIC_SCENARIO_OUTPUT=NEW_ABSOLUTE_JSON`.
The controls use an unsaved scene. They do not edit warehouse scene assets.

Once a candidate has been trained and evaluated, the explicit live selection is:

```bash
bash ROS1/scripts/run_warehouse.sh algorithm:=ppo ppo_contract:=shared_move_wait_v1 ppo_model:=ABSOLUTE_MATCHING_MODEL.onnx speed:=0.6
```

The contract requires a 28-vector + 5×48×48 hybrid CNN, 0.1-second decisions,
shared version 2 occupancy and speed 0.3–2 m/s. This opt-in is experimental;
selecting it does not establish policy quality. Keep the existing model/config
for Round 6 until the paired comparison checkpoint supports promotion.
`ppo_wait` means a policy-requested STOP. `occupancy_unavailable`,
`fresh_stopping_sweep_blocked`, `waiting_for_plan`, `waiting_for_queue` and
executor starvation retain separate meanings. Intentional waits do not trigger
the 30-second movement stall, but the existing 600-second wall mission timeout
still applies. Cancellation and restart keep the normal STOP acknowledgement,
measured-pose anchoring and fresh loaded sweep requirements.

For a scripted coupled acceptance independent of model quality:

```bash
python3 ROS1/tools/run_move_wait_trial.py NEW_TRIAL_OUTPUT --project ISOLATED_PROJECT
```

It owns fresh endpoint/controller/Editor processes, scripts Move → 35 s Wait →
Move → 2 s Wait → Move, and targets nearby ROS `(34,53,2.8)` at 0.6 m/s.
The script substitutes actions only; occupancy, approvals, feedback, execution,
attachment and contact are real. The recorder reads the actual loaded warehouse.
The summary checks stopped empty queues, repeated decisions, retained planner
state, STOP acknowledgements, restart anchors and the final pose. Raw commands,
feedback, physical samples, source hashes and logs remain in the output folder.
Use `--analyze-only` to recheck a closed folder. See
[Checkpoint 4 evidence](verification.md#ppo-dynamic-movewait-checkpoint-4)
for observed results and limitations. A moving obstacle can still enter an
approved path or hit a waiting drone; predictive safety remains deferred.


## Curriculum training

**No active training.** Keep the original run paused at 500,085 steps.
The revised `cp5-reward-v1-20261221-01` run completed at 500,067 and stopped
at `review_required` before Stage 3. See [results](verification.md#cp5-reward-results)
and [handoff](HANDOFF.md). Neither run should be resumed. The commands below
describe the separate 28-value workflows. Use the opt-in v2 preparation below
for the [32-value experiment](PLAN.md#preflight) with both review stops.

### Recovery control on the i9

Use the [one-arena control guide](i9-recovery-control.md) for the verified
Stage 1 import, separate transfer bundle, CPU source staging, trace checks,
reserved seeds, budgets and exact launch commands. The ordinary v2 preparation
below starts random weights and does not replace that import workflow. Do not
resume the preserved 400,069 run or modify installed dependencies.

### PPO learning traces

For a new single-arena v2 investigation, stage an isolated copy **before**
preparing the experiment. Run from the repository root. Choose a new
directory each time. This command copies Unity and the runner, installs
the logging hooks in those copies and starts no learner or Editor.

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/diagnostics/stage.py ROS1/build/trace-v2
```

Prepare with the staged runner and use the same runner and project on
**every** later authorized resume.

```bash
ROS1/build/ppo-pilot-venv/bin/python ROS1/build/trace-v2/Training/ppo_avoidance/run_curriculum.py --project ROS1/build/trace-v2/project --output ROS1/build/curriculum-results/NEW_TRACED_EXPERIMENT --prepare-recovery --preflight-evidence READINESS_JSON
```

Keep the bundle in place. It
references the repository ROS package. Use a new experiment output and
the usual readiness evidence and review stops. Only the staged trainer
enables these logs. Do not apply it to an existing experiment.

Training and curriculum evaluation both write `decisions.csv` in their launch
directory. Each `attempt-*/train*` directory has its own zero-based learning row IDs.
Join within that directory, including on retries.

| Evidence | Meaning |
| --- | --- |
| `decisions.csv` | One Unity action per data row. Episode seed, actual stage including rehearsal, layout, arena/episode/decision IDs, start/goal positions, speed, applied turn, Move/Wait, displacement, end position (Unity X/Z metres), remaining route metres, elapsed seconds, rejected ticks, five reward components and terminal outcome. |
| `learning/initial.pt` | Actor and critic weights at the first processed trajectory, before this launch's updates. On resume these are restored weights. |
| `learning/rollout-*.npz` | Ordered CSV row IDs, trainer step at segment end, original grid and vector, final next observation, raw sampled actions and log probabilities, masks, done flags, trainer reward, critic predictions, bootstrap value, raw advantages and return targets. |
| `learning/update-*.npz` | One optimizer minibatch in execution order. Rows repeat across epochs. Includes normalized advantages, value loss inputs, optimizer statistics, critic values, raw turn mean and standard deviation, Move probability and sampled action log probabilities before and after the update. |
| `learning/complete.json` | Counts after normal trainer return. Missing on incomplete logging. Ignore unfinished `.partial` files. Unity can run ahead of processed trajectories, and some buffered rows may never enter a minibatch. |

Use `numpy.load(..., allow_pickle=False)`. Log probability columns are
steering log density and branch log probability. Applied turn is the raw
sample clipped to ±3 and divided by three, with +1 meaning 12° clockwise.
The trainer checks Unity turn, branch, terminal flag and reward sum before
recording each segment. Component deltas have float rounding. Use the
trainer reward for exact advantage calculations. In the pinned ML-Agents
version the buffer keys for old values and targets coincide. Use rollout
`value` for the original prediction. The update file preserves both actual
loss inputs. Changes reflect the whole minibatch, not an individual row.

Allow extra disk and wall time for compressed grids and two additional
forward passes per minibatch. Production overhead is unmeasured. Run the
CPU fixtures without learning with
`ROS1/build/ppo-pilot-venv/bin/python -B -m unittest discover -b -s Training/ppo_avoidance/diagnostics`.

### Recovery preflight (v2)

Use a fresh isolated Unity copy and the pinned pilot environment. Do not use
one of the two preserved experiment projects. Preparation freezes source hashes,
package versions, trainer config, contract, loop thresholds, stage budgets,
seeds and the readiness report. It creates no weights and launches no learner:

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/run_curriculum.py --project FRESH_ISOLATED_PROJECT --output ROS1/build/curriculum-results/NEW_RECOVERY_EXPERIMENT --prepare-recovery --preflight-evidence READINESS_JSON
```

The report must contain `contract`, `loop` and boolean `ready`, matching
`RECOVERY_CONTRACT` and `LOOP_SETTINGS` in `curriculum.py`. The prepared
`cp5-loop-v2-20261222-01` is `preflight_blocked` because configured Noetic
verification initially could not run. `--resume` refuses a blocked report.
After the user started the container, all configured checks passed. The new
`cp5-loop-v2-20261222-02` is `prepared` at step 0 using
`ROS1/build/cp5-preflight-20261222/readiness-noetic.json`. Both were prepared without experiment weights; the user has since authorized
Stage 1 learning in `-02`. Preserve the blocked manifest as historical evidence.
Do not start training without separate authorization.

A ready new run starts random weights only on an authorized `--resume`.
Stage 1 uses seeds 18–20 at targets 100k/200k/300k and stops at the first pass
or the cap with `review_required`. Normal resume cannot cross that stop.
After reviewing a passing candidate, `--resume --approve-stage2 CHECKPOINT`
records a decision tied to its checkpoint/model/manifest hashes and prepares
Stage 2 **without training**. A subsequent authorized resume uses seeds 21/22,
two additional 100k targets and 20% earlier-stage rehearsal. Both stages are
evaluated after both chunks; the runner stops for review regardless of outcome.
There is no Stage 3 transition in this profile.

Retries retain their chunk seed and original target. Pending evaluation resumes
before learning; completed sets are validated/reused and incomplete sets rerun
under new `-retry-N` paths. Every chunk retains checkpoint, optimizer, step,
ONNX, traces and paired reports. Strict restore/action parity runs before
resuming saved weights and after evaluation. Changed manifests/sources,
missing evidence or incompatible model shapes stop execution. The launcher
checks available RAM, port/project ownership and records process creation times;
its existing sustained memory-pressure guard remains enabled.

`headless.py --contract shared_move_wait_v2 --reward-schedule loop_recovery_v2`
requires `--pilot cnn --shared-grid 48 --dynamic`. The defaults remain v1 and
baseline. For inference-only controls use `scenario-check` or `probe`; for
Edit-mode fixtures use `RecoveryVerification.Run` with `RECOVERY_OUTPUT` and
optional recorded-action `RECOVERY_INPUT`. `check_recovery.py FIXTURES OUTPUT`
compares Unity/ROS features and reports trigger counts. `preflight_model.py`
creates only untrained step-zero export fixtures. See
[executed checks](verification.md#cp5-recovery-preflight).

### Existing 28-value runner profiles

Checkpoint 5 uses the same pinned Python/Unity environment and isolated-project
procedure above. `run_curriculum.py` starts from random weights in a new
experiment directory. It retains optimizer/checkpoint state across chunks and
stages. Round 6 stays deployed.

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/run_curriculum.py --project ISOLATED_PROJECT --output ROS1/build/curriculum-results/NEW_EXPERIMENT
```

For the revised reward comparison, `--start-from-checkpoint` is a preparation
command: it imports only the accepted checkpoint identified by the pause record,
checks both Stage 1 fixture sets and strictly restores the optimizer/critic/step,
then exits **without training**. Use a fresh isolated Unity copy containing the
revised sources and a new output directory:

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/run_curriculum.py --project ISOLATED_PROJECT --output ROS1/build/curriculum-results/NEW_REWARD_EXPERIMENT --start-from-checkpoint ROS1/build/curriculum-results/cp5-20261221-01/attempt-003-stage-1/checkpoint.pt
```

For a separately authorized reproduction, only the prepared output receives
`--resume`. This mode fixes Stage 2, training seeds 21 and 22, targets
400,056 and 500,056, and the `stage2_reward_v1` schedule from the
[recorded schedule](verification.md#cp5-reward-results). It evaluates stages 1 and 2
with seeds 101/102 after each chunk even if the first passes, retains both
candidates and stops at `review_required`. Actual steps may overshoot a target
by less than one 512-step buffer. A missing checkpoint or an integrity/tool
failure stops execution. Explicit resume finishes pending evaluation before more
training; incomplete launch files are preserved and missing sets rerun under
`-retry-N` paths. Successful Stage 2 comparison alone does not complete Checkpoint 5.

`headless.py --reward-schedule baseline|stage2_reward_v1` explicitly controls
`PPO_REWARD_SCHEDULE` in its children; baseline is the default. The experimental
schedule requires `--dynamic`. For the seeded stationary contact control, add
`--reward-schedule stage2_reward_v1` to the `scenario-check` command above.
For Edit-mode reward controls, set the same environment variable when invoking
`DynamicScenarioVerification.Run`; both schedules' accounting is checked.

Stages are open navigation, scattered static clutter, complex warehouse layouts,
one mover, three movers, and mixed layouts/traffic. One-mover episodes mix open
and scattered layouts; later stages use the warehouse layout distribution.
Training samples the current stage 80% of the time, distributing the remaining
20% uniformly over earlier stages. Each episode is seeded independently by
`training_seed × 1000003 + arena_index × 10007 + episode_index` with signed
32-bit arithmetic. The training seed starts at 17 and increases by attempt;
each launch records its actual seed. Evaluation uses fixed seeds 101 and 102,
with the same formula, and pins the requested stage without rehearsal. These
reused evaluation sets are development benchmarks, not held-out estimates.

The original runner trains in 100,000-step chunks by default. Its budgets and
targets are frozen in `curriculum.py`. The v2 review stops are separate. After each
chunk it saves a separate checkpoint/export and runs two consecutive evaluations
of 100 episodes on the current stage **and every earlier stage**. Each set must
meet its stage's target with zero contact. Only then may training advance.
A failed cap leaves `state.json` at `cap_failed` for inspection; it never advances
automatically. ML-Agents can finish a trajectory beyond the requested step limit;
the actual saved step and stage boundary are recorded. Tool errors and wall
limits also stop the runner. Curriculum launches use `--memory-guard`: they stop after 30 s with available
RAM below max(512 MiB, 5% of physical RAM) and Linux PSI `some avg10` at least
10%. If PSI is unavailable, sustained swap-in at least 8 MiB/s supplies the
stall signal. A separate available-RAM floor of 256 MiB for 5 s provides an
earlier critical-memory stop. Swap occupancy is recorded but does not itself
stop training. The old `--max-task-swap-mib` option is rejected. Checkpoints and
logs are preserved on a resource stop.
No candidate is copied into deployed model paths.

`manifest.json` saves the policy contract, stage targets, config, seeds and source
hashes. Attempts retain trainer configs, checkpoints, exports, logs and resource
samples (including available RAM, memory stalls, swap-in rate and per-process
RSS/private/proportional/swap memory) and content-addressed source snapshots.
Each evaluation saves explicit
goal/contact/timeout outcomes, elapsed
and waiting seconds, rejected physics actions, layout/encounter IDs, per-scenario
summaries, and every deterministic action with an observation hash. IDs are
layout 0 open, 1 scattered, 2 yard, 3 doorways, 4 buildings; encounter −1 none,
0 crossing, 1 head-on, 2 overtaking, 3 blockage, 4 turn, 5 mixed. Two actual
observation/action samples per episode (decisions 0 and 10 when present) are
retained for checkpoint re-export parity. On each successful stage, the runner
reloads the checkpoint and compares two independent CPU exports against those
recorded actions. This is sampled numerical parity, not exhaustive state coverage.

The legacy `evaluate.py` assumes every non-interrupted terminal is a goal.
`headless.py` rejects its use with `--dynamic`; use the explicit evaluator:

```bash
ROS1/build/ppo-pilot-venv/bin/python Training/ppo_avoidance/headless.py curriculum-eval --project ISOLATED_PROJECT --output NEW_LAUNCH_OUTPUT --pilot cnn --shared-grid 48 --arenas 1 --dynamic --stage 1 MODEL.onnx NEW_EVALUATION_OUTPUT --seed 101
```

Evaluation reads Unity's explicit outcome metrics because contact and the
simulation-time timeout both terminate normally. A smaller `--episodes` count
is useful for controls but cannot pass the 100-episode advancement gate.

For a paused experiment, inspect `state.json` and the last attempt before
resuming with the same arguments plus `--resume`. Changed source hashes, project,
training seed or chunk size require a new experiment. A stopped error/interrupted
run can accept an explicit monitoring-only revision using
`--resume --revise-monitoring "REASON"`. This archives the previous manifest
and state under `monitoring-revisions/`, records the saved checkpoint hash/step,
and snapshots the updated monitoring sources. Only the launcher, memory monitor,
runner and their tests can change this way; policy, Unity, contract and trainer
settings remain frozen. The interrupted chunk retains its original evaluation
boundary. Subsequent resumes with unchanged sources use `--resume` alone;
do not repeat the already-applied revision flag. In the original curriculum mode, partial evaluations are retained
but do not resume episode by episode; that mode may train the next
chunk before evaluating again after an interrupted evaluation. Report that
incomplete attempt instead of treating it as a passing set. Preserve the isolated
project for resume; do not remove its files while an Editor owns it. To stop a
long-running experiment, send SIGTERM to its recorded runner PID: it interrupts
only its current launcher, which saves training state and closes its own Editor.
Do not terminate unrelated Unity/ROS processes.

Controls use `CurriculumVerification.Run` with the same batch Editor flags as
`DynamicScenarioVerification`, substituting `CURRICULUM_OUTPUT=ABSOLUTE_JSON`.
Python gates and runner control tests run with buffered unittest:

```bash
ROS1/build/ppo-pilot-venv/bin/python -m unittest discover -b -s ROS1/tests -p test_ppo_curriculum.py
ROS1/build/ppo-pilot-venv/bin/python -m unittest discover -b -s Training/ppo_avoidance -p test_curriculum_runner.py
```

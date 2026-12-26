# Architecture and data contracts

## Ownership and flow

Unity collider occupancy → ROS occupancy map → startup-selected A*, heuristic, D* Lite or PPO planner → full-envelope
clearance → sole motion controller → expiring trajectory → Unity executor/feedback.
The optional dashboard observes physical state and never supplies planner geometry.
ROS coordinates are `(Unity x, Unity z, Unity y)` metres, with ROS Z up.

## Occupancy transport

`/drone/occupancy` is `std_msgs/String` containing one complete JSON snapshot:

| Field | Meaning |
| --- | --- |
| `frame`, `resolution` | `warehouse`, 0.25 metres |
| `version` | `2`; omitted/`1` is legacy occupancy-only input |
| `shape` | `[48,48,24]` by default; version 2 also accepts `[32,32,24]` and `[64,64,24]`, in ROS X/Y/Z |
| `origin` | Three integer indices on the fixed world lattice; metric lower corner is origin × resolution |
| `states` | Base64 uint8 array, C order: index `(x*shape[1]+y)*24+z`; 1 free, 2 occupied |
| `velocity_indices` | Version 2: Base64 little-endian uint16, same voxel order as states |
| `velocities` | Version 2: table of `{x,y,z,valid}`, ROS world m/s. Entry 0 is valid zero; entry 1 is invalid zero |
| `capture_ms` | Diagnostic capture/encoding duration before JSON serialization; never authorizes movement |
| `stamp` | UTC acquisition seconds before collision queries |
| `session`, `reset_sequence`, `sequence` | Unity session, physical reset and monotonic capture sequence |
| `loaded` | Actual gripper ownership |
| `geometry` | Array of objects with `bounds: [xmin,ymin,zmin,xmax,ymax,zmax]`, root-relative ROS metres |

The rolling window is snapped to a fixed world lattice near the root. Unity checks
collider overlap, including behind walls, ignores triggers and its owned assembly,
and conservatively marks saturated queries occupied. A clear 1 m chunk skips
its contained voxel queries; any overlap or saturation uses the original
per-voxel checks. This reduces empty-space cost without changing occupied geometry. A free cell is an ideal local
observation; outside the window is unknown. The package becomes an obstacle again
when released. Thin colliders remain occupied even when no cell centre is inside. Box and
convex-mesh interiors are solid; nonconvex triangle meshes contribute their
surfaces, not a filled interior. Use box/convex colliders for solid exclusion.

`LocalVoxelCapture` supplies both warehouse and opt-in training observations.
Scripted movers expose `IObstacleVelocity.VelocityAt(worldPoint)` after updating
position; physics movers use `Rigidbody.GetPointVelocity` at collider centres.
The warehouse captures in LateUpdate, after scripted Update movement. Unowned
colliders without either source are static. A disabled scripted mover is stopped.
Among overlapping colliders choose the greatest 3D speed, breaking ties by
Unity entity ID (stable within a run). Saturation/nonfinite velocity is unknown,
while occupancy stays conservatively blocked. These are instantaneous samples,
not predictions; a mover can still enter an approved path or hit a stopped drone.

Each immutable current ROS evidence grid retains velocity references and the
table alongside 3D occupancy. All planners receive this same map snapshot;
existing planners retain their current algorithms. Search memory has last-seen occupancy
only, never remembered velocity; it can retain an occupied moving-obstacle cell
until free evidence replaces it. It does not predict traffic. Legacy snapshots carry no velocity validity.
`occupancy_projection.py` and Unity `LocalGridProjection` project the loaded
vertical span at measured altitude onto cell-centred horizontal candidate roots.
Their unscaled float32 CHW channels are raw occupancy, loaded restriction,
ROS X m/s, ROS Y m/s and validity, with spatial axes ROS Y then X.
Restrictions include the full rectangular loaded footprint and margin; candidates
whose footprint leaves evidence are restricted/invalid. Velocity is the fastest
3D sample in the raw column (lowest Z on equal speeds); unknown samples clear
validity. Static/free cells are zero. Full 3D evidence still owns safety checks.

The adapter validates all dimensions, payload values, acquisition age, sequence,
identity and geometry before replacement. Invalid input revokes current execution
authorization. Valid snapshots replace free as well as occupied cells. Session,
reset, load and geometry transitions clear retained knowledge. Load or geometry
changes also cancel the route and queued commands through a matching STOP
handshake before replanning from the confirmed physical position. Static map memory
supports search; only the current snapshot authorizes immediate movement.

## Planning and movement

ROS uses rectangular loaded geometry plus 0.25 m exposed-face margin, conservatively
enclosed for the baseline planner. Both grid searches and local-goal selection use observed
space only; the alternative heuristic uses fresh loaded corridors, latched side
bypasses and bounded physical-progress recovery. All four feed the same clearance
and trajectory owner; no route or survey waypoints come from Unity. The initial destination
is ROS `(34,143.5,2.8)` on the extended yard; altitude alignment is its own axial leg.

`MotionController` alone publishes `/drone/approved_trajectory` (`String` JSON).
`TrajectoryExecution` owns matching STOP acknowledgement and restart. Commands
carry session/reset, monotonic sequence, start/end, speed and UTC issue/expiry.
Plan age is at most 0.35 s, observation age 0.5 s and lifetime 200 ms. The warehouse
launcher selects `motion_profile=constant`. ROS requires `constant_chain_v1`
in Unity feedback. Legacy ramp parsing remains available to older clients.
ROS marks every level piece `steering`. Its Euclidean length determines
duration at the selected speed. Connected bends and reversals do not rotate
the vehicle. Vertical legs are separate. A final altitude or destination
piece carries `finish` so Unity can distinguish completion from starvation.

The movement owner checks deadlines at 50 Hz and also wakes on changed valid
feedback, new occupancy/course/mission input and planner completion. Wakeups
coalesce; status remains at most 50 Hz and optional diagnostics at most 2 Hz.
Each update tries up to four pieces, each at most 40 ms. At
2 m/s three full pieces span 24 cm and 120 ms. ROS limits outstanding
travel to 24 cm and eight pieces, reserving 80 ms for delivery and frame
scheduling within the 200 ms lifetime. Unity independently caps the queue
at 25 cm and eight pieces. Shorter approval windows can prevent refill.
ROS subtracts queued count from the last received sequence to retire
completed endpoints. Each new approval checks fresh local evidence from
feedback through every unfinished and in-transit bend to the new endpoint.
New pieces fit the remaining 0.24 m lead allowance, including all queued bends;
the controller waits rather than emitting pieces of a micrometre or less when
the allowance is exhausted. Execution independently rechecks the original cap.
The path length includes all those legs. Cached routes grant no movement
authority. PPO reads Unity `simulation_time` from trajectory feedback. The default
decision period is 0.1 simulated seconds. Each action turns at most 12 degrees
(120 degrees/s), with no catch-up turns after delays. Trail and stall tracking
use measured ROS positions. Clearance and the next leg start at the approved
queue tip. Within the final metre a fully clear sweep can align directly to
the goal. ROS freshness and command expiry still use their original clocks.
One bounded worker owns mutable planner state for all four modes. It receives
shallow map snapshots whose current and remembered evidence grids are immutable;
it cannot publish or authorize movement. One job may run with one replaceable
pending request. Grid routes are prefetched within 0.24 seconds of the approved
route endpoint, planning from that exact join point. Reactive calls use measured
physical pose at the existing route/decision boundary and freeze the approved tip
until the proposal is ready. Heuristic observations use a separate latest-value
mailbox; its wall-clock progress accounting does not block movement. PPO retains
its simulation-time decision clock and makes no catch-up turns. The immutable
request keeps the mission target separate from the execution goal's float32-pinned
altitude so heuristic observations do not reset their destination/latched state.
Blocked-side holds retain the existing active recovery clock; other safety holds
pause heuristic progress accounting.

The controller accepts proposals only for the current request, target, session,
reset, assembly and exact approved anchor, within the original 0.35 s plan age.
STOP/cancellation invalidates pending results; reactive state resets before the
next job if a canceled call could have mutated it. Ordinary STOP retains grid
search memory. Every piece still requires fresh occupancy, course and feedback,
loaded sweeps through all outstanding bends, and current queue/deadline checks.
A missed deadline requires STOP and a measured restart. Shutdown sends STOP before
a bounded worker join; a blocked daemon cannot publish a late result or keep the
movement owner waiting.

Unity checks sequence, session, connector, speed, direction and expiry.
It sweeps each actual displacement separately even when a frame crosses a
corner. It spends no time from before receipt executing a new piece.
An empty unfinished queue increments `starvation_count` and stops immediately.
Completion, starvation and invalidation require a matching empty STOP
acknowledgement and restart from the applied position. Lost commands time
out even if feedback keeps arriving. Stale evidence, missing required load
or contact holds motion. A physical reset ends the trial. The endpoint and
ROS movement/feedback connections still disable small-packet batching.

Retained occupancy memory is updated as an immutable dense snapshot during
ingestion, avoiding a Python dictionary-to-array rebuild in the command loop.

## Package camera and mechanics

The retained RGB-D camera publishes matching RGB, metric optical-axis depth,
calibration and capture poses on `/drone/camera/*`; `/drone/camera/enabled` controls
acquisition. The render scheduler retains acquisition after normal scene rendering.
Invalid/no-surface depth remains NaN. Loaded navigation leaves this camera off.
YOLO and calibrated depth localization remain available for later visual pickup;
occupancy cells do not identify the package or replace precise surface depth.

Unity `PackageHandling`, `DeliveryPackage`, `GripperController` and
`PackageActionBridge` own actual grasp/release and `PICKUP_DONE`/`DROP_DONE`.
Kinematic attachment parents to the mount; release restores original Rigidbody
settings and gravity. The loaded fixture positions an unattached package only
before measurement. The saved scene/package geometry remains unchanged.

The later full mission still needs stable visual discovery, scoped intended
package/support contacts, loaded transition revalidation, placement and withdrawal.
Its reusable ROS guidance publishes one atomic movement request (legacy separate
target/speed/heading outputs were removed), but warehouse.launch currently starts only
loaded navigation and does not claim a working pickup mission.

## Observation

`/drone/trajectory_status` reports physical pose, queue, STOP identity and clocks.
`/drone/course/observations` reports actual attachment, contact, reset and settled
containment. `/drone/navigation/status` reports ROS progress and run clocks.
The optional dashboard uses physical telemetry and a separate presentation map.
That static scene export never enters navigation.

With `diagnostics:=true`, the controller also publishes ROS-only
`/drone/navigation/diagnostics` (`std_msgs/String` JSON, up to 2 Hz, queue
depth one). The dashboard observes the latest sample for the active Unity
session and reset. It expires after 1.5 wall seconds. The controller samples
after the movement update, with no requests or commands from the display.
Positions and assembly offsets use ROS XYZ metres, Z up. XY slices use
global cell indices, X first, at the executor's altitude. States 0, 1 and 2
mean unknown, free and occupied. The default current grid is 48 cells wide and
grid search memory is cropped to at most 96 cells per side. Neither the
slice nor the route is part of history exchange. No Unity listener is needed.

With `algorithm:=ppo` and `ppo_visual:=true` (default `false`), the controller
additionally publishes presentation-only `/drone/ppo/visual` (`std_msgs/String`
JSON) observed by `dashboard/observer.py` and `FlightMetrics` for the live `/ppo`
dashboard page (Unity does not consume or render this topic). This topic has no
movement authority and never modifies trajectories, loaded sweeps, STOP/queue rules, or
`/drone/navigation/diagnostics`; when `ppo_visual` is `false` or
`algorithm` is not `ppo`, the publisher is not created. Each JSON payload
carries `session` (`string`), `reset_sequence` (`int`), `stamp` (ROS seconds
`float`), `active` (`bool`; `true` during level PPO steering or intentional
`ppo_wait`, `false` on holds, confirmed stops, vertical legs, resets, and
terminal states), `reason` (bounded display-only controller reason string;
`ppo_wait` denotes intentional policy wait and is included in publish
change detection), `heading_rad` (pre-turn ROS decision heading in radians),
`chosen_turn_deg` (clockwise turn offset in degrees within `±12°` at 10 Hz),
`slice_probs` (5 probabilities summing to `1.0` across `[-12°, +12°]` from
left to right: `Sharp Left`, `Slight Left`, `Straight`, `Slight Right`,
`Sharp Right`, with clipped tails beyond `[-3, 3]` folded into the edge
slices; grouped by the `/ppo` page into **LEFT** = `slice_probs[0] + slice_probs[1]`,
**STRAIGHT** = `slice_probs[2]`, and **RIGHT** = `slice_probs[3] + slice_probs[4]`),
and optional `move_prob` / `wait_prob` (`[0, 1]` discrete `Softmax`
probabilities for `shared_move_wait_v1` / `shared_move_wait_v2`). These values
describe the policy's learned action distribution around its deterministic
steering output, not measured odds of executed motion or future route.
Dashboard snapshots expire active PPO visual data after 0.5 s without a valid
monotonic-clock update or when live physical telemetry is stale, while inactive
transitions remain inactive without reporting false delays.

`algorithm:=astar|heuristic|dstar_lite|ppo` is fixed for each ROS process. Invalid values fail
before command publisher construction. The controller owns the shared envelope;
heuristic mode does not instantiate the A* local-goal wrapper. Navigation status
records the selected algorithm and tuning separately from the occupancy source.

The heuristic probes along the current horizontal goal bearing. When blocked,
it fixes a perpendicular direction for the bypass and prefers the side toward
the original start-to-goal line. Within one step of that line it prefers
right (+X when heading +Y). It can slide along a voxel face if the oblique
step is blocked. It checks the full loaded sweep for each candidate, including
the opposite side. It uses no route search or remembered obstacle map.

An opening requires consecutive clear goal probes and measured displacement
along the chosen side. A clear last step can go directly to the goal. A
diverging bypass can also exit on a clear probe. Only a new 0.5 m improvement
in measured horizontal goal distance replenishes the recovery budget.
A timeout reverses the preference, and budget exhaustion fails safely.
See [tuning](operations.md#runtime-output).

`ppo` is reactive like `heuristic`: it reads only the fresh snapshot. It keeps
its own heading and asks the ONNX policy for a turn every `decision_s`, using
the free travel of the full loaded envelope in 16 directions (up to 2 m, inside
the 8 x 8 x 6 m window), computed with the same volume rule that approves motion.
It also feeds the policy a per-destination trip memory (directions already visited,
lost progress), which `Training/ppo_avoidance/headless.sh check` compares with Unity.
Training approximates these observations with Unity box casts and overlap checks.
`mapping/ppo_policy.py` owns travel sensing, vector encoding and deterministic
ONNX inference. `PpoPlanner` retains heading, trip memory, measured progress and
simulation-time scheduling under the planning worker's ownership.
In Unity, `AvoidanceArena` coordinates episode setup and acceptance;
`AvoidanceLayout` generates pooled obstacles in the original random-call order,
and `AvoidanceRouteField` supplies navigable distance for progress rewards.
`DroneAvoidanceAgent` writes travel, goal and trip observations before applying
steering, movement reward and terminal/time reward in that order. Neither that
distance nor a route map enters live inference. The round 6 model used a smaller
training box than the present fixture. Live checks use the measured loaded box.
Unity training measures angles clockwise about +Y, so the bearing and turn change sign in ROS. Its level diagonal pieces
are marked `steering`; Unity accepts them only as a level, constant-speed chain
that switches to or from vertical motion through a confirmed STOP.

The original opt-in Checkpoint 2 encoder pilot remains available.
`headless.py --pilot cnn|mlp` selects two training arenas with
`DronePolicyPilotAgent`; normal startup retains `DroneAvoidanceAgent` and Round 6.
`PilotGridSensorComponent` sends uncompressed signed CHW arrays, avoiding camera
rendering and image compression. Its collider-AABB projection and signed velocity
fixture only establish the encoder/transport path. `ppo_pilot_policy.py` validates
hybrid exports for the evaluator and CPU comparison and has no command authority.
See the [provisional contract and commands](operations.md#experimental-ppo-training-pilot).

The separate `shared_move_wait_v2` candidate appends four float32 inputs to
v1's unchanged 28 values: time without 0.5 m horizontal goal progress,
hysteretic local returns, signed integrated steering and displacement efficiency.
`RecoveryMemory.cs` and `mapping/ppo_recovery.py` sample measured Unity X/Z or
ROS X/Y once per decision, before applying the next action. Clockwise Unity +Y
is positive; ROS heading is negated. Time-bounded history includes ordinary
waits and same-trip STOP/restart, clears on destination/trip reset, ignores
duplicate timestamps and rejects backward/nonfinite time. Ten-second boundaries
are interpolated for irregular samples. All four values start at zero.
No queued endpoint, static route field or privileged map enters these inputs.

The v2 grid remains 5×48×48. Both adapters reject a mismatched vector/model;
unknown contracts fail before movement. `loop_recovery_v2` retains revised
rewards and charges 0.02 per eligible second of actual translation. The latest
completed ten-second window must include a completed local return, ≥360° net
turning, ≥1 m travel, efficiency ≤0.25 and <0.5 m best route improvement.
Route progress clears eligibility immediately. Stationary Wait, transition and
rejected ticks have no loop charge. Terminal rewards remain idempotent; reward
components are logged separately. See [definitions](PLAN.md#preflight) and
[controls and limitations](verification.md#cp5-recovery-preflight).

The shared candidate is explicitly selected with `ppo_contract:=shared_move_wait_v1`
and a matching `ppo_model`; the default remains Round 6. `MoveWaitPlanner` uses
current version 2 48×48×24 evidence, the 28-value navigation vector and five
48-cell channels. Navigation velocity is measured displacement per simulation
second between decisions. The world steering heading is independent of fixed
vehicle yaw. Every 0.1 simulation seconds it chooses a turn of up to 12 degrees
and branch 0 Wait or 1 Move; configured speed must be 0.3–2 m/s. Its adapter
rejects other tensor shapes and incompatible decision timing. Both actions
continue through the last-metre connector; only Move can request that connector,
and the normal loaded sweep still approves every issued piece.

An intentional wait is a HOLD proposal with reason `ppo_wait`. The movement
owner consumes that proposal, clears the route and requests the existing STOP.
It requires matching stopped feedback with an empty queue before reanchoring to
the measured pose. Wait decisions continue at the simulation-time cadence after
confirmation. The worker retains heading, trail and decision state during these
waits; a completed proposal must be consumed before the cached-wait shortcut.
External holds retain their separate reasons, and canceled speculative work is
reset through the existing generation protocol. Safety holds cannot add extra
turn budgets between decisions. Intentional waits exclude their elapsed time
from the 30-second movement-stall rule; unsuccessful Move attempts still count.
The existing 600-second wall-time mission timeout also bounds waiting. Stale
sensing, contact, missing attachment, target changes and shutdown still require
STOP. No velocity prediction, enlarged approval lifetime or queue exception is
introduced.

`headless.py --pilot cnn --shared-grid 48 --dynamic` opts into these training
semantics. The arena first accepts a seeded static layout and builds its route
field without movers, then creates seeded ground-supported human/forklift boxes.
`DynamicAvoidanceScenario` covers crossings, head-on encounters, overtaking,
temporary blockages, waypoint turns and mixed encounters. `PilotObstacleMotion`
is driven at each agent action/physics step, reports instantaneous world m/s,
and never reacts to the drone. Static layout random-call order is preserved
when the dynamic option is absent. The dynamic arena uses 2.8 m cruise height.

`MoveWaitEpisode` charges 0.01 reward per elapsed simulation second during both
movement and waiting, including terminal steps. It grants 0.02 per metre of new
best static navigable progress, +1 for arrival, −1 for contact/timeout and −0.02
per rejected movement step. Returning to an old best distance earns no progress.
There is no distance-travelled or proximity penalty. Success uses the training
1 m goal radius; live navigation completes the exact destination connector.
An 80 ms stationary transition represents STOP/ack/restart overhead when the
branch changes. Repeated actions do not restart this clock. This is a timing
approximation, not a transport model. Episodes end on contact, arrival or 300
simulation seconds. `LoadedTrainingContact` separates the physical loaded box
(shared extents minus the 0.25 m margin) from approval checks. Static box sweeps
and relative segment/AABB tests detect translating-proxy contact between
decisions, including during Wait. The training fixture is a model of the load;
physical warehouse checks use the actual attached package.
The default `baseline` schedule preserves those rewards. Explicit
`PPO_REWARD_SCHEDULE=stage2_reward_v1` keeps elapsed cost at −0.01/s, changes
best-distance progress to +0.05/m and rejection to −0.05 per blocked simulation
second, and pays +2/−2/−3 for goal/timeout/contact. `Finish` applies the terminal
reward once per reset. The launcher explicitly selects the schedule for training
and evaluation and records it, avoiding inherited environment selection.

Planning status also reports cumulative `planning_metrics` for completed planner
calls, including HOLD/FAILED outcomes. A monotonic wall clock times the full
local-goal wrapper call, including inner search/map synchronization. Each call is
logged once; repeated status publications do not add to the totals. Occupancy
ingestion, movement execution and logging lie outside this timing boundary.
Discarded completed proposals still count once. Planning logs include the ROS
request time and worker start/end from the monotonic performance clock; these
are separate from Unity simulation time and observer receipt time.
`execution_metrics` reports changed feedback count, maximum callback lock wait,
queue/planning waits and feedback-to-next-command wall latency (sample count,
total and maximum). The latency starts at the most recent changed valid feedback,
so it includes planning, queue eligibility and scheduling waits; it is not an
isolated transport measurement or proof that refill was already eligible.
Queue wait reasons distinguish piece capacity, lead distance and authorization
lifetime. These counters add no per-feedback log stream.

## Incremental grid replanning

A* and D* Lite share a 4 m local-goal radius and eight horizontal neighbors.
Cardinal edges cost 1 cell and diagonals cost √2 cells. The local-goal selector
converts edge costs to metres. Both searches use octile distance, the shortest
unobstructed grid distance. D* Lite uses it for queue priorities and the
moving-start offset while retaining backward `g` and `rhs` costs. A* starts
a new search for each route request.

Each edge and each connector from an exact endpoint to a grid center must
pass a full loaded sweep. Unknown cells block travel. The raw path includes
these connectors. Starting at each retained point, both planners look back
from the end of the level run for the farthest later point with a clear
straight sweep. If no shortcut clears, the original next edge remains.
This preserves height changes and cannot increase polyline length. A shortest
grid route need not be the shortest continuous path through the warehouse.

D* Lite compares complete remembered free masks in world indices. A conservative
bounding box of changed voxels selects cached edge sweeps to recheck, including
blocked edges that can reopen. This intentionally checks extra edges for widely
separated changes; it does not use a changed-voxel journal or a minimum dirty set.
Map diff and clearance remain linear-volume work. There is no claimed speedup.

Ordinary STOP/reanchoring and temporary stale-input holds preserve search costs;
all current authorization checks still apply before motion. A changed local goal,
mission destination, search altitude, assembly or session/reset clears the search.
Load transitions reset even when boxes are identical and retain matching STOP
confirmation. No new ROS/Unity wire contract or movement authority is introduced.
The queue-repair budget is shared across local-goal candidates; an incomplete
repair returns HOLD, preserves its goal and resumes without publishing a path.

The controller keeps the active route and checks outstanding motion against
fresh occupancy. Confirmed STOP feedback clears that route. Each grid planner
rebuilds the connectors and shortcuts from the measured position, including
any rounding offset. D* Lite can still reuse costs for the same local goal.


## Curriculum ownership

This section describes the implemented 28-value `shared_move_wait_v1`
curriculum. The separate [recovery features and review stops](PLAN.md#preflight)
are implemented as a separate opt-in profile. The existing runner's Stage 2 import path is
specific to the [completed reward comparison](verification.md#cp5-reward-results).

`CurriculumScenario` selects one of six training stages. `AvoidanceArena` owns
the seeded episode, static route field and stage-specific traffic count;
`AvoidanceLayout` owns geometry. Earlier stages retain 20% of training episodes;
evaluation pins an exact stage via `curriculum_stage`. Stage/seed/layout labels
are training metadata only and never enter observations or live navigation.
The shared Move/Wait sensor, action, reward and safety contracts above are
unchanged. Without the curriculum flag, prior seeded dynamic and Round 6 layout
random-call order remains unchanged.

`run_curriculum.py` owns experiment state and sequential launcher calls.
`headless.py` owns each trainer/evaluator and Editor pair. The evaluator consumes
one arena's explicit terminal metrics, distinguishing contact and the 300-second
timeout from arrival even though all call `EndEpisode`. Advancement requires
two complete, distinct 100-episode seed sets with matching model hashes, the
stage's success target and no contact, including retention checks on previous
stages. Caps and errors stop advancement. A saved checkpoint reload/export
check uses recorded evaluation observation/action samples before advancement.
The revised Stage 2 experiment imports the entire identity-checked accepted
checkpoint at 300,056 steps into a new run, strictly reloads policy/critic/Adam
state and step, and checks both saved Stage 1 fixture sets before marking it
prepared. Preparation launches no trainer. Its subsequent explicit resume uses
seeds 21/22 and targets 400,056/500,056 while keeping Stage 2 fixed. It freezes
each candidate, completes both stages' paired evaluations and verifies exports
before another chunk. Interrupted evaluations retain their files and rerun missing
sets under new paths before any further training. Both candidates are retained;
the runner stops at `review_required` before Stage 3 regardless of gate results.
See [operations](operations.md#curriculum-training) for commands and records.

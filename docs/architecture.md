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
| `shape` | `[32,32,24]` in ROS X/Y/Z |
| `origin` | Three integer indices on the fixed world lattice; metric lower corner is origin × resolution |
| `states` | Base64 uint8 array, C order: index `(x*32+y)*24+z`; 1 free, 2 occupied |
| `stamp` | UTC acquisition seconds before collision queries |
| `session`, `reset_sequence`, `sequence` | Unity session, physical reset and monotonic capture sequence |
| `loaded` | Actual gripper ownership |
| `geometry` | Array of objects with `bounds: [xmin,ymin,zmin,xmax,ymax,zmax]`, root-relative ROS metres |

The rolling window is snapped to a fixed world lattice near the root. Unity checks
collider overlap, including behind walls, ignores triggers and its owned assembly,
and conservatively marks saturated queries occupied. A free cell is an ideal local
observation; outside the window is unknown. The package becomes an obstacle again
when released. Thin colliders remain occupied even when no cell centre is inside. Box and
convex-mesh interiors are solid; nonconvex triangle meshes contribute their
surfaces, not a filled interior. Use box/convex colliders for solid exclusion.

The adapter validates all dimensions, payload values, acquisition age, sequence,
identity and geometry before replacement. Invalid input revokes current execution
authorization. Valid snapshots replace free as well as occupied cells. Session,
reset, load and geometry transitions clear retained knowledge. Load or geometry
changes also cancel the route and queued commands through a matching STOP
handshake before replanning from the confirmed physical position. Static map memory
supports search; only the current snapshot authorizes immediate movement.

## Planning and movement

ROS uses rectangular loaded geometry plus 0.25 m exposed-face margin, conservatively
enclosed for the baseline planner. Grid A* and local-goal selection use observed
space only; the alternative heuristic uses fresh loaded corridors, latched axial
bypasses and bounded physical-progress recovery. All four feed the same clearance
and trajectory owner; no route or survey waypoints come from Unity. The initial destination
is ROS `(34,119.5,2.8)`; altitude alignment is its own axial leg.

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

At 50 Hz ROS tries up to four pieces per update, each at most 40 ms. At
2 m/s three full pieces span 24 cm and 120 ms. ROS limits outstanding
travel to 24 cm and eight pieces, reserving 80 ms for delivery and frame
scheduling within the 200 ms lifetime. Unity independently caps the queue
at 25 cm and eight pieces. Shorter approval windows can prevent refill.
ROS subtracts queued count from the last received sequence to retire
completed endpoints. Each new approval checks fresh local evidence from
feedback through every unfinished and in-transit bend to the new endpoint.
The path length includes all those legs. Cached routes grant no movement
authority. PPO refreshes its heading on its decision clock.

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

`algorithm:=astar|heuristic|dstar_lite|ppo` is fixed for each ROS process. Invalid values fail
before command publisher construction. The controller owns the shared envelope;
heuristic mode does not instantiate the A* local-goal wrapper. Navigation status
records the selected algorithm and tuning separately from the occupancy source.

`ppo` is reactive like `heuristic`: it reads only the fresh snapshot. It keeps
its own heading and asks the ONNX policy for a turn every `decision_s`, using
the free travel of the full loaded envelope in 16 directions (up to 2 m, inside
the 8 x 8 x 6 m window), computed with the same volume rule that approves motion.
It also feeds the policy a per-destination trip memory (directions already visited,
lost progress), which `Training/ppo_avoidance/headless.sh check` compares with Unity.
Training approximates these observations with Unity box casts and overlap checks.
The arena uses navigable route distance for progress rewards. Neither that
distance nor a route map enters live inference. The round 6 model used a smaller
training box than the present fixture. Live checks use the measured loaded box.
Unity training measures angles clockwise about +Y, so the bearing and turn change sign in ROS. Its level diagonal pieces
are marked `steering`; Unity accepts them only as a level, constant-speed chain
that switches to or from axial motion through a confirmed STOP.

Planning status also reports cumulative `planning_metrics` for completed planner
calls, including HOLD/FAILED outcomes. A monotonic wall clock times the full
local-goal wrapper call, including inner search/map synchronization. Each call is
logged once; repeated status publications do not add to the totals. Occupancy
ingestion, movement execution and logging lie outside this timing boundary.

## Incremental grid replanning

D* Lite uses the same `LocalGoalPlanner` wrapper as A* at radius 4 m. It maintains backward
`g`/`rhs` costs, queue keys and moving-start offset on fixed-height four-neighbor
edges. Costs are integer grid steps internally (one step is 0.25 m in production).
Every edge uses the shared full-envelope swept-volume query; unknown is blocked.
Exact axial connectors and a fully checked direct connector can shorten the
returned polyline after repair. Grid shortest-path cost does not establish global
optimality over off-grid connectors, intermediate-goal choices or execution time.

The planner compares complete remembered free masks in world indices. A conservative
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

After confirmed STOP feedback, proximity to a cached line alone does not establish
an axial connector. D* Lite reuses a route only when all remaining legs are exactly
axial from the actual start and remain swept-clear. Otherwise it reconstructs and
checks connectors; it never rounds away physical feedback or relaxes the command
boundary's exact one-axis requirement. Search-cost reuse remains available.

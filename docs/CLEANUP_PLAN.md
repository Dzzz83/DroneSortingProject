# Cleanup and refactor for milestone 2

## Purpose and status

**2026-12-13 — cleanup, refactoring and final checks complete locally.** Reduce the project to
one understandable warehouse workflow focused on ROS obstacle avoidance. Remove
obsolete implementations, experiments and local evidence instead of maintaining
historical compatibility modes in this branch. Use Git history for old source.

Work on `feat/milestone2`. Source checkpoint
`2de6c7267e0f9106ddd54b8d26e5643915e2e77d` was pushed to
`experiment/front-side-sensors` before this branch was created. The ignored logs
and recordings were not pushed. The user permits their deletion without uploading
them; this plan selects that option for confirmed obsolete experiment evidence.
Deletion cannot be reversed from Git for ignored files.

This is the cleanup/refactor companion to [the checkpoint archive](CHECKPOINTS.md), which describes the
occupancy and mission implementation. This document supersedes earlier instructions
to preserve old demos, sensing studies and the force-driven bench in the working
branch. The new occupancy runtime is implemented locally. Reusable agent skills are
outside this cleanup.

## Target project

The supported scene is `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.
Unity publishes ideal local collider occupancy, executes kinematic commands,
checks collision and handles the package. ROS owns the map, obstacle avoidance,
mission decisions and the sole movement publisher. Keep the existing ROS-TCP
connection and coordinate convention: ROS `(X,Y,Z) = Unity (X,Z,Y)` metres, Z up.

First milestone: physically attach the package during fixture initialization,
then navigate autonomously from A to a known B hover goal and stop safely. No
pickup/drop-off phase, YOLO service or obstacle camera is needed for that run.
Fixture attachment does not establish autonomous pickup or delivery.

Later full mission: navigate to a known pickup-area hover point; discover the
package's unknown position using one package-facing RGB-D camera and YOLO; align,
grasp, lift, carry, place and withdraw. Keep the reusable code for these operations.
The camera is disabled when unused, not deleted as an obsolete obstacle sensor.

Starting occupancy settings remain 8 × 8 × 6 m, 0.25 m cells,
32 × 32 × 24 cells, requested 10 Hz. They require measurement. Keep loaded
rectangular clearance, the 0.25 m movement margin, full stopping sweeps, fixed
heading and axial legs initially. Preserve same-run feedback, STOP/reset,
command order/expiry and the existing initial safety limits in PLAN.

## Cleanup scope

Paths below are existing candidates, not permission to delete entire directories
without tracing their consumers. Complete caller, serialized, build, configuration,
test and documentation changes together. The target has one supported workflow;
old demo and heuristic launcher compatibility is intentionally retired.

| Area | Action and reason |
| --- | --- |
| Eight-camera surround | Remove `KinematicSurround`, `kinematic_surround.launch`, surround configuration variants and first/second-stop/access trial machinery. The occupancy interface replaces their obstacle observations. |
| Other obstacle sensors | Remove `FixedLidar`, `ForwardObstacleCamera`, `PhysicsObstacleDepth`, `DroneObstacleSensorPublisher`, scan requests and their ROS adapters/topics after disconnecting consumers. |
| Force-driven flight | Remove `PhysicsFlightController`, bridge/profile, force/motor/inertia model, ROS `physics_ros.py`, `physics_execution.py`, physics demo and warehouse-HOLD launch paths. Retain necessary collision geometry and package behavior first. |
| Passive sensor studies | Remove study capture/transport/setup, LiDAR density/housing/visibility/cylinder investigations, their configuration files, analyzers, inspectors, Editor fixtures and exclusive tests. Preserve camera capture/localization helpers and geometry still required by the surviving mission. |
| Depth-ray map | Replace ray acquisition/integration and scan scheduling with direct occupancy snapshots. Remove `fixed_sensors.py`, ray-specific portions of `live_mapping.py`/`depth_map.py` and `interfaces/depth_scan.py` only after extracting reusable grid behavior. |
| Native traversal | Remove `src/depth_raytrace.c`, its stub, native-only tests and CMake extension target once no surviving input needs ray integration. Do not leave an unnecessary Python development-library build requirement. |
| Old workflows | Retire original MainWarehouse demo, front-navigation prototypes, hard-coded warehouse flight, seven-distance heuristic workflow and their exclusive scripts/configuration/tests. Inspect scene/prefab dependencies before deleting assets. |
| Documentation | Remove historical handoffs, embedded archived plans and obsolete sensor/physics/research instructions from this branch. Keep concise current setup, operation, architecture, context, mission plan, handoff and verification documentation. Remove obsolete incoming links and images with no surviving consumer. |
| Local artifacts | Delete explicitly inventoried obsolete experiment recordings, forensic exports, temporary scripts, plots and reports. Preserve active workspaces, environments, model weights and current tool dependencies. |

Keep the existing dashboard and simple spectator view as optional observers.
They are not prerequisites for navigation. Do not redesign their UI or feed their
full-scene presentation export to the planner. Retain only relevant telemetry and
remove obsolete sensor diagnostics where their producers disappear.

Keep ROS setup/build/typecheck tooling, detector weights/service/dependencies,
Unity Editor tooling and required scene assets. Remove a package or third-party
asset only when its surviving source, serialized and build references are absent;
folder names or apparent age are insufficient evidence.

## Concrete refactor boundaries

| Observed coupling | Intended change | Evidence of completion |
| --- | --- | --- |
| `WarehouseSetup.ConfigureDrone` installs legacy obstacle sensors and selects surround/physics paths. | Make startup configure the single kinematic warehouse drone, transport, collision geometry and optional package camera. | Play starts without removed sensor/profile components or competing movement writers. |
| `control/motion_node.py` imports both `PhysicsRos` and `MotionController`; settings select old execution profiles. | Construct the single kinematic coordinator and remove obsolete profile parameters/imports. | Entry-point imports/typecheck succeed and one publisher owns commands. |
| `DroneCommandSubscriber` contains `KinematicSurround` checks and trial distance/queue restrictions. | Separate surviving protocol/axis/sweep enforcement from trial-only admission rules; remove trial branches. | STOP, reset, expiry, axis transitions, connector and collision tests still pass. |
| `FlightGeometry` needs `FlightSettings` for rotor regions, while fittings and gripper geometry are useful outside force flight. | Put necessary rectangular geometry under a neutral existing owner or small focused helper, with explicit dimensions and no dynamics dependency. | Unity and ROS agree on actual unloaded/loaded boxes; full rotor/gripper extent remains protected. |
| `DeliveryPackage.Attach` selects FixedJoint force-flight attachment or kinematic parenting; `DeliveryRotor` references the force controller. | Keep kinematic attachment/release/reset and simple rotor visuals; remove force-specific branches. | Genuine attachment, restored package gravity on release and reset work; no force-controller reference remains. |
| `DroneCameraPublisher` combines package RGB-D and obstacle-clearance publishing. `RenderedCaptureScheduler` is shared. | Keep one calibrated RGB-D publication path and scheduler/lifecycle repair; remove obstacle-clearance output and self-ray metadata once unused. | Matched RGB/depth/calibration/pose still support localization; camera can stay off during loaded-only navigation. |
| ROS grid/planner queries depend on `LocalDepthMap` and depth-named input paths. | Retain/extract `EvidenceGrid`-style queries and grid search; establish a direct occupancy adapter and descriptive names where ownership changes. | Clearance and planner logic can run on a supplied snapshot without camera, ray integration or Unity processes. |
| `CMakeLists.txt` installs old nodes/builds native traversal; `EditorBuildSettings.asset` currently enables MainWarehouse. | Align installation, launch, typecheck/CI and Unity build/startup selection with surviving entry points and TwoWarehouseDelivery. | No removed node/scene/build target is registered, and intended scene starts/builds without missing references. |

Preserve the existing ROS package organization (`interfaces`, `mapping`,
`navigation`, `control`, `mission`, `perception`, optional `dashboard`) and Unity
scene/ROS/package organization. Do not impose a new framework, plugin architecture
or broad rename. Consolidate equivalent helpers only after comparing their actual
contracts. Removal of features is a behavior change; moves/extractions of retained
behavior are refactors and must preserve their contracts.

## Execution order and checks

### 1. Inventory and protect the surviving behavior

Recheck Git state, branch and remote checkpoint before deletion. Identify active
Unity/ROS/detector processes and dirty scenes; avoid deleting or resetting files
beneath active consumers. Record an explicit removal list by feature, including
serialized GUID references, Resources/string loading, Editor menus, launch files,
package installation, scripts, tests and documentation links.

Map which old study geometry/perception helpers still serve required behavior.
Reuse existing tests for motion protocol, grid planning/clearance, package state
and camera localization as a focused baseline. Do not rerun the entire retired
sensor matrix. Record actual failures and prerequisites; historical passes do not
validate a changed dependency graph.

Inventory ignored output at folder level and classify evidence versus reusable
workspace/environment/tooling. In particular, `ROS1/build/` includes the Catkin
workspace, detector environment and typecheck environment. Never delete it as a
whole. Read helper scripts before running them; some terminate processes.

**Exit:** a concrete deletion/retention list, known baseline and resolved shared
consumers. No mass deletion based only on filename patterns.

### 2. Remove independent experiments and simplify shared components

First preserve neutral collision geometry, package mechanics, RGB-D scheduling
and command safeguards. Remove force-specific choices and old sensor setup/wiring,
then delete the corresponding runtime, Editor fixtures, configurations and tests.
Remove old scene components before deleting their scripts and matching `.meta`
files. Preserve GUIDs and `.meta` files for retained/moved assets.

Retire independently removable old study/front-navigation tools and their docs.
Keep the current navigation path only as temporary migration code where needed
until stage 3 replaces it. Do not create new compatibility wrappers or launch modes
for retired workflows. Intermediate Edit Mode/startup checks must distinguish
usable shared components from the not-yet-implemented occupancy navigation.

**Verify:** Unity compiles in 6000.6.0f1; surviving scene/prefabs have no missing
scripts/references. Check actual unloaded/loaded collision geometry and real
attachment/release/reset. Camera smoke validates one RGB-D stream with no surround
rendering. Run affected ROS tests and mandatory typecheck after Python changes.

### 3. Replace navigation input and finish the focused refactor

Coordinate this stage with PLAN stages 1–3. The occupancy publisher/adapter is a
new feature, not a refactor-only change. Define both ends of the snapshot contract
and wire one warehouse entry point before deleting the remaining active depth
navigation input. Keep exactly one endpoint and movement publisher.

Reuse grid A* as the initial baseline where suitable. ROS owns retained map memory,
route/local-goal selection and clearance; fresh local occupancy must cover every
immediate stopping sweep. Keep input age/order/reset validation independent of
route search. Do not fake depth messages or silently authorize travel through
unknown space. Remove old scan, ray, heuristic, trajectory trial and study plumbing
once its final consumers migrate. Retain ordered trajectory execution itself.

Simplify launch options and parameter loading around loaded-navigation mode now
and the later package mission; do not start YOLO for a run that does not use it.
Remove obsolete CMake targets, executable registrations, dependencies and generated
stale outputs for retired modules without erasing active environments.

**Verify:** focused grid boundary/thin-obstacle/self/load tests; malformed, stale,
out-of-order and wrong-run snapshot holds; planner corner/narrow-passage/unreachable
cases; loaded envelope, STOP/expiry/reset and attachment-loss behavior. Check both
ROS/Unity topic names, message encoding, axes, units, identities and timestamps.
Run a ROS/Unity loaded A-to-B acceptance trial, observing actual attachment,
contacts, arrival and stop. A package already attached is not full delivery.

### 4. Remove obsolete documentation, assets and local evidence

Rewrite current documentation around the implemented single workflow. Remove
preserve-all compatibility language from PLAN, HANDOFF and applicable local agent
guidance. Update source/test indexes as files move; remove obsolete commands,
topics, historical results and embedded archives. Retain third-party license
notices for every asset/code fragment still shipped. Keep current verification
results and their limitations without restating old sensor investigations.

Delete only the inventoried obsolete local evidence folders, after extracting any
values needed for retained geometry/configuration or the current verification
record. Candidate roots include old trials under `ROS1/build/warehouse-mission/`
and `ROS1/build/front-sensor-verification/`; confirm their actual contents first.
No evidence upload is required. Do not delete new milestone evidence, detector
weights/environments, Catkin workspace, unrelated personal files or active Unity
caches as collateral cleanup. Generic Unity cache deletion/reimport is not a goal.

Prune scene/prefab/asset dependencies using serialized references and Unity
inspection. Remove MainWarehouse and exclusive assets only after migrating build
settings and launchers. Inspect HDRP/URP, recorder and third-party dependencies
before removal; keep packages that the retained scene/camera/tooling actually uses.

**Verify:** no dangling imports, GUIDs, Resources lookups, launch/install entries,
document links or retired feature flags. Confirm retained Unity assets render
correctly and old local output directories selected for deletion are gone.

### 5. Final verification and self-review

Use `readable-code` during implementation and this one focused self-review. Use
`project-verification` for checks in the established environment. From the root,
run affected buffered unittest selections in sourced Noetic with the documented
package/tool/test paths; verify NumPy using ROS `/usr/bin/python3`. Parse affected
Python, run `bash ROS1/scripts/run_typecheck.sh`, and run `bash -n` on changed
shell scripts. Do not weaken diagnostics or remove surviving regression tests to
make the cleanup pass. Update CI paths while retaining its typecheck gate.

Compile Unity and inspect logs, serialized references, build-scene selection and
physical smoke results. Reuse unaffected checks, rerunning only invalidated checks
after fixes. Record exact executed checks and gaps. Source search is useful for
references but does not substitute for Unity compilation or a ROS/Unity trial.

Inspect the final diff as a maintainer: can a reader trace occupancy → map/search
→ clearance → command → physical feedback without entering sensor/dynamics code?
Can package perception run without the study framework? Do tests still protect
loaded geometry, command safeguards and package acknowledgements?

**Completion:** one documented warehouse entry point; no retired subsystem kept
as an inactive option; required camera/package behavior remains; no dangling
references; meaningful focused checks pass; actual loaded navigation result and
any limitations are reported. If occupancy integration is not yet complete,
report cleanup/refactor progress only, not a working navigation milestone.

## Recovery, boundaries and open decisions

Recover selected tracked files from the pushed source checkpoint if necessary;
do not reset unrelated work or switch branches automatically. Ignored evidence
selected for deletion has no Git recovery. This plan creates no new archival
copy, and does not authorize a commit/push by itself.

The implemented snapshot/topic, loaded fixture, B goal, transit height,
stopping/arrival tolerances and timeout are documented in data-contracts.md and
PLAN. Repeatability remains a later evaluation decision. No camera-layout or force-model research is required.
Keep the optional observer/dashboard, package vision and package mechanics; broader
UI redesign, detector retraining, force-driven reintegration, algorithm surveys
and dynamic obstacles are outside this cleanup.

## Execution checkpoint — complete locally

| Stage | Current state |
| --- | --- |
| 1. Inventory and protect surviving behavior | Complete; source backup remains on the old branch |
| 2. Remove experiments and simplify shared components | Complete; obsolete force-flight, obstacle sensors, studies and launchers removed; package camera/mechanics and neutral geometry retained |
| 3. Occupancy replacement and loaded navigation | Complete; run04 reached B with the real load, no reported contacts and a confirmed stop |
| 4. Docs/assets/evidence cleanup | Complete within the retirement scope; no deleted GUID references remain; shared art assets and referenced pipeline settings retained |
| 5. Final verification and self-review | Complete; affected Noetic tests, Pyright, Catkin, Unity compile/scene/occupancy checks, syntax and link checks passed |

[Verification](verification.md) owns exact results, failed attempts and limits.
run04: 83.692 m in 308.981 s, 7.7 mm goal error, zero contact/detachment samples,
stopped/empty queue. smoke03 passes the rendered package-camera, protocol and
actual attachment/release/reset controls. These physical results are reused;
wrap-up did not repeat the full flight. One run is not repeatability or pickup/place.

Final review added STOP confirmation and replanning on assembly changes, removed
unused separate mission command publishers, and corrected the stale template
scene. Unity occupancy controls now establish thin/boundary and convex-interior
behavior. Nonconvex meshes contribute surfaces, not filled interiors; solid
exclusion requires box/convex colliders. See verification.md for this boundary and
the non-fatal native asset-cache error observed during dependency inspection.

Old ignored roots deleted without upload: `warehouse-mission`,
`front-sensor-verification`, `fixed-sensor-verification`, `physics-verification`,
`course-delivery-verification`. Active workspace, environments and model weights
remain. Current evidence is under `ROS1/build/milestone2/`. Shared warehouse assets,
the scene-referenced Player prefab and GraphicsSettings-referenced URP settings
were retained deliberately; pruning every unused art asset is outside this result.

No commit or push has been made on `feat/milestone2`. Runtime/source/document
changes, new scripts, tests and Unity metadata remain local. See [HANDOFF](HANDOFF.md)
for workspace state and later mission boundaries.

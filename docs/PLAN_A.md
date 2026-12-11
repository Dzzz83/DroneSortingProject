# Plan A: checkpoint current work and integrate the updated warehouse scene

Status: **completed**, 2026-12-11.
Checkpoint `a947df0` is pushed. The pinned scene/assets are imported; fresh Unity
compilation/reference checks, 39 custom Play checks and stationary ROS integration
checks pass. [Verification](verification.md#plan-a-scene-integration--2026-12-11)
records exact scope, proposed transit band and remaining mission limitations.
Both checkpoints are published on `experiment/front-side-sensors`; use its Git
history for the final integration SHA. Sensor experiments remain deferred.

## Outcome and boundaries

Preserve the current implementation on GitHub, adopt the updated
`TwoWarehouseDelivery` scene from `feat/warehouse-map-update`, and establish a
verified scene/integration baseline. Repair concrete issues caused by adopting
the scene and report existing system limitations separately.

The eventual mission is a complete delivery on this updated scene: start in
Warehouse A, locate and physically pick up the package, carry it to Warehouse B
while avoiding static obstacles, then release it stably at the destination.
Environmental sensors must be mounted on the drone. Travel must stay within a
declared height band that requires going around the yard obstacles. Pickup and
placement require separately defined descent/lift phases.

This plan prepares that environment. It does not implement the missing guarded
physics mission, select a sensor arrangement, optimize the sensing pipeline or
claim autonomous delivery. [PLAN.md](PLAN.md) remains the unfinished physics and
sensor-study plan, with its requirements, progress and failures preserved.

## Grounded starting point

- Current branch: `experiment/front-side-sensors`; inspected HEAD:
  `c9978fa3bf6da6511fa1206aee0520f9d3f76f5b`. There is substantial modified and
  untracked physics, mapping, sensing, test and documentation work. Preserve the
  existing root `PLAN.md` deletion and the active `docs/PLAN.md`.
- Source branch: `feat/warehouse-map-update` in
  [Dzzz83/DroneSortingProject](https://github.com/Dzzz83/DroneSortingProject).
  Its observed head on 2026-12-11 is
  `a9ac1a62b00e340f9706bc4a58112b5ce63ae977`. The branch was absent from local
  refs during inspection; its contents were read through GitHub. It diverges
  from the current HEAD and includes launcher, sensor and dashboard changes in
  addition to the scene/assets. Fetch and pin the source before importing.
- Target path stays `Unity/Assets/Scenes/TwoWarehouseDelivery.unity`.
  Unity version is `6000.6.0f1`; preserve the existing render/package setup and
  installed Pipeline bridge unless a demonstrated integration issue requires a
  focused correction.
- The source [scene handoff](https://github.com/Dzzz83/DroneSortingProject/blob/a9ac1a62b00e340f9706bc4a58112b5ce63ae977/docs/scene-revision-handoff.md)
  records an earlier layout's dimensions and reference checks, without a live
  delivery. The branch also contains `WarehouseYardDetour.cs`, an Editor layout
  tool with a proposed S-detour. Establish what is actually saved in the pinned
  scene; neither that tool's existence nor the screenshot proves runtime layout
  or clearance. Do not apply the layout tool automatically.
- [HANDOFF.md](HANDOFF.md) and [verification.md](verification.md) record 574 Noetic
  tests, clean type checking and Unity compilation at the last checkpoint.
  These are historical results, not checks executed for this plan. Preserve the
  unresolved sensing-age failures and incomplete coverage/perception/motion gates.
- `PhysicsFlightProfile.Configure` currently relocates the aircraft to a clear
  bench at Unity `(-200,10,-200)`. Its successful checks do not validate warehouse
  flight. The saved warehouse workflow remains kinematic by default.

## 1. Review, commit and push the current checkpoint

Inspect Git status, staged/unstaged diffs, untracked files, remote identity and
upstream state again. Inventory the work to preserve before staging. Include
the coherent source, configurations, reusable tests, Unity assets with `.meta`
files, Flightmare attribution and project documentation, including this plan.
Preserve unrelated user-owned work and stashes; do not stage everything blindly.

Follow `.gitignore` and `.gitattributes`. Exclude generated ROS/Unity output,
local environments, credentials and disposable artifacts. Ignored captures and
reports remain local: a source push does not back up the evidence directories.
Retain those directories and link to their summaries in the checkpoint docs.

Review the staged diff and run checks proportionate to the checkpoint. Reuse
recorded results only where source/configuration/dependency identities justify
it; otherwise run the required Python checks and Unity compilation below. Record
failures honestly. Existing timing/coverage failures do not prevent preserving
an explicitly unfinished checkpoint and must not be relabeled as passes.

Commit on the current branch using Conventional Commits, then push that branch
without force. Record the checkpoint SHA and verify GitHub's branch tip matches
it. Ensure any checkpoint LFS assets are uploaded. If the remote advanced, inspect
the divergence before proceeding; do not overwrite remote work or automatically
switch branches, merge or rebase.

**Gate:** the intended implementation is recoverable from the remote checkpoint,
its known limitations are documented, and no scene replacement has occurred yet.

## 2. Fetch the source and integrate the complete scene dependency set

Fetch `feat/warehouse-map-update` without switching branches. Record its commit
SHA and compare it with the observed source above. If it advanced, review the
new changes and pin the chosen revision before importing.

Create an explicit import list from the saved scene's references and branch diff:

- The scene and any changed required prefab/scene metadata, preserving GUIDs.
- Referenced materials, textures, models and their `.meta` files, including the
  shipping-container and wrapped-pallet assets where referenced.
- Asset provenance/licences and relevant scene documentation/images.
- Any genuinely required script changes, reconciled with the local implementation.

Resolve Git LFS content for the selected revision before Unity import; verify
models/textures are actual assets rather than unresolved pointer files. Preserve
existing ThirdParty content, including the physics attribution and parent GUIDs.

Import the selected files into the current branch. Inspect differences in
`PhysicsObstacleDepth.cs` and other code on the source branch, but bring over only
changes needed for scene compatibility. Preserve current ROS/Unity protocols,
physics/sensor work, launch behavior and package versions. Do not replace whole
code/documentation directories or merge the source branch wholesale. Do not rebuild
the course from `TwoWarehouseCourseBuilder.Build`; the saved edited scene is the
target. Leave any deliberate layout redesign outside this integration.

**Gate:** all intended scene dependencies are present, the import diff is scoped,
and the saved layout corresponds to the pinned source, with any reconciliation
explained. The original checkpoint remains the recovery point.

## 3. Validate scene structure, geometry and mission locations

Use the installed Unity CLI/Pipeline workflow pinned to this checkout, after
reading its applicable skills. Open the saved scene in Unity 6000.6.0f1 and allow
asset import, shaders and compilation to settle. Inspect Console output, missing
scripts/references, render materials and model scale.

Check the `Warehouse A`, `Warehouse B` and `Static loading yard` roots; the drone,
package, gripper and sensors; `WarehouseCourse` references; delivery volume and
support colliders. Keep `HardcodedWarehouseFlight` disabled for ROS operation.
Check `DroneStart`, `PickupPoint` and `DeliveryPoint` against mission targets and
perception bounds in `ROS1/package/config/course_delivery.yaml` and the relevant
launch files. Confirm actual coordinates instead of copying the older handoff.
ROS world `(X,Y,Z)` equals Unity `(x,z,y)` metres; ROS Z is vertical.

Inspect colliders against rendered obstacles, including container height,
doorways, pallet/forklift bounds, overhead structure and placement supports.
Markings must not accidentally become solid obstacles. Check the full unloaded
and loaded assembly, including rotor/gripper/sensor geometry, at turns and doors.

Measure and document a proposed numerical transit band in ROS Z, including whether
its bounds refer to the root or assembly. Check full assembly clearance, permitted
attitude/margins and phase-specific pickup/drop descent. Demonstrate a geometric
route around the obstacles within that band. Do not permit overflight, shrink
clearance or move obstacles to obtain a pass. If the constraints are incompatible,
report the measured conflict for a scope decision. Autonomous band enforcement
belongs to the later mission work; a declared band alone is not enforcement.

Inspect `TwoWarehouseCourseBuilder.Verify` before use: its route and fixed box
are historical fixtures. A blocked old route does not establish that the revised
scene has no route. Correct an obsolete evaluator only against measured geometry
and retain meaningful collision checks. Surveyed routes/scene exports remain
evaluator-only and must never become planner input.

Export the validated saved scene with `CourseMapExporter.Export`, reviewing both
`Unity/Assets/Resources/CourseMap.json` and
`ROS1/package/config/course_maps/two_warehouse.json` for matching revision/layout.
These files serve display and evaluation only.

**Gate:** reference/render/collider checks pass; mission locations and geometric
feasibility are measured; the transit-band proposal and any limits are explicit.
This does not certify a dynamic stopping corridor or autonomous navigation.

## 4. Run bounded runtime checks and repair integration defects

Inspect existing fixtures and helper scripts before running them. Check current
Editor/process/port ownership; reuse only suitable sessions and stop only
task-owned services. Keep one endpoint and one selected motion-command publisher.

- In the actual warehouse scene, verify normal startup and reset, correct initial
  drone/package poses, sensor publication and package-action wiring. Use the legacy
  profile for its existing warehouse workflow and identify it in the report.
- Run bounded ROS/Unity checks for connection, matching sensor calibration/frames,
  course feedback/reset identity and normal physical pickup/attachment/release
  where safely achievable with existing workflows. Inspect the physical result;
  fixture setup or synthetic acknowledgements do not prove autonomous handling.
- Preserve the reference physics profile and run affected bench regression checks
  separately when the import affects shared runtime/package/sensor code. A bench
  relocation is expected for that profile and must be labeled in the report.

Choose bounded actions from the validated scene geometry; do not send an
unapproved route through obstacles. Do not start a full delivery merely to validate
scene loading. `CourseDeliveryVerification` observes existing ROS missions but
calls the historical route verifier; inspect that dependency before reuse.

Reproduce each issue before assigning a cause. Repair missing references,
incorrect imported colliders/materials, wiring or obsolete scene-specific fixtures
within this scope. Distinguish these from existing sensing HOLDs, timing failures,
navigation behavior and missing physics-mission integration. Carry the latter
forward without expanding into sensor selection or controller redesign.
Restore Play/profile/frame settings and remove temporary fixture objects on
success, cancellation and failure. Save only intended scene changes.

**Gate:** the updated scene starts, resets and communicates correctly; scoped
integration defects are repaired and checked. Existing system blockers remain
explicit. A blocked runtime check is reported, not counted as a pass.

## 5. Verification, documentation and final integration push

Use `readable-code` for any code repairs and `project-verification` for checks.
Perform one focused same-agent review of the integration diff and fixes; rerun
only checks invalidated by subsequent changes. Keep evidence in a fresh ignored
directory under `ROS1/build/scene-integration-verification/`, recording both commit
identities, imported paths, profiles, settings, commands, physical observations,
failures and fresh logs/screenshots. Keep recordings complete for their claims.

| Change or claim | Required verification |
| --- | --- |
| Scene/assets | Unity compilation, missing-reference/script inspection, visual/collider checks, saved scene/prefab diff review and the bounded runtime checks above |
| Python | Parse affected files; run affected tests with `/usr/bin/python3` in sourced Noetic and unittest `-b`; run `bash ROS1/scripts/run_typecheck.sh` |
| Shell | `bash -n` on affected scripts and relevant launcher tests |
| Shared ROS/Unity interface | Check both sides' topics/types, frames, sensor ordering, reset/expiry/STOP protocol and real package acknowledgements; run an affected ROS/Unity smoke |
| Physics behavior | Compile and run affected existing numerical/Play/ROS bench checks; report their isolated bench scope |
| Documentation only | Inspect content, local links and final diff; no mission run required |

Use the Noetic environment and source/PYTHONPATH setup in
[verification checks](verification.md#checks); confirm NumPy in ROS's system
Python. Use existing tests instead of adding redundant checks. Read CLI/Pipeline
and verification runner guidance before choosing commands. Unavailable Noetic,
Unity, LFS or remote access leaves the corresponding gate open.

Update relevant existing sections of README, operations, verification,
project context and handoff with the adopted source, measured layout/band,
supported commands, actual outcomes and remaining limits. Preserve PLAN.md and
historical evidence; make the immediate continuation under Plan A discoverable.
Remove disposable task artifacts, retain reusable tests/evidence, and confirm
there are no unintended scene/settings changes or task-owned running services.

Commit the reviewed integration separately from the original checkpoint, then
push the current branch and verify its GitHub tip and required LFS objects.
Record any remote CI result only if it actually ran; report pending/failed checks.

**Completion:** both checkpoints are on GitHub; the new scene and dependencies are
integrated; required scene/runtime checks pass; scoped defects are repaired; and
documentation states the remaining sensing/mission gaps. If a required check is
blocked, retain an explicitly incomplete checkpoint rather than declaring success.
After this, return to discussion of achieving the complete delivery objective.

## Recovery and execution record

Before the integration commit, restore only task-owned imported/edited paths from
the pushed checkpoint if rollback is needed, preserving later user changes. After
publication, prefer a scoped revert commit. Never reset the entire dirty tree,
force-push or delete the retained ignored evidence. Stop task-owned runtime work
and restore Editor settings before any recovery.

On execution, record the checkpoint/source/integration SHAs, numerical transit
band, imported dependencies, completed gates, check results and unresolved issues
in the existing verification/handoff documentation. Execution outcomes are recorded in verification.md and HANDOFF.md as work proceeds.

### Execution results

- Step 1: pushed checkpoint `a947df0`, verified matching remote tip before import.
- Step 2: imported 50 selected paths from pinned source `a9ac1a6`; LFS fsck passes.
- Step 3: zero missing references/scripts; revised geometric route/band checked;
  matching display maps regenerated. Saved scene matches source exactly.
- Step 4: live ROS sensors/reset and actual gripper acknowledgements pass;
  39 custom physical fixture checks pass. No autonomous delivery claimed.
- Step 5: focused review and evaluator boundary checks pass; scoped integration
  committed separately and pushed. Editor/services stopped, settings preserved.
  Remote CI and player builds were not evaluated.

Next: discuss the sensing/mission strategy on this scene. Keep the unresolved
freshness/coverage/stopping gates and the unenforced height-band proposal explicit.

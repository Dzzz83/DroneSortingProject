# README refactor plan

Updated 2026-12-05. **Status: implemented; capture limitations recorded.**
The README is now an illustrated guide of about 900 words outside code blocks.
Detailed operations, architecture and verification moved into linked references.
Actual Unity and live-dashboard images are included; their capture contexts
differ from the planned synchronized live pair, as recorded below.
The previous dashboard implementation and acceptance record is preserved in
[completed-course-dashboard.md](plans/completed-course-dashboard.md).

## Goal and audience

Make the root README a concise, illustrated introduction and operating guide for
people viewing, presenting or running the Unity + ROS project. Readers should
quickly understand the demo, how its main parts work together, where the source
lives and which command starts the current demo with its live map.

Target roughly 800–1,200 words, excluding command blocks and the directory tree.
Use about six main sections, short paragraphs and compact tables. Treat this as
a readability budget, not a reason to remove essential setup or limitations.
Keep protocols, test histories, diagnosis and advanced configuration in linked
documentation instead of reproducing them in the README.

## Planning baseline and constraints

- The current README combines an introduction with extensive topic catalogs,
  planner internals, historical verification, tuning and troubleshooting.
- Primary run instructions currently lead with `MainWarehouse`. Lead the revised
  README with combined delivery in `TwoWarehouseDelivery` and its live dashboard,
  while preserving the original delivery, pickup/hold and navigation workflows.
- Current combined-delivery access/carry requests and controller ceiling are
  **2.0 m/s**. Slower package handling remains separately configured. Full loaded
  delivery at this speed has not been verified by the agent; historical physical
  acceptance used **0.5 m/s** and must remain labelled accordingly.
- The live dashboard defaults to `http://127.0.0.1:10002/`. The temporary
  port-10003 saved-flight preview cannot establish a new live run.
- ROS owns mission decisions and movement commands; Unity owns execution,
  sensing and package mechanics. The dashboard observes without commanding.
  Exported display geometry is not a planner input.
- Preserve the existing stack, coordinates, units, launch behavior and safety
  contracts. This task covers documentation and screenshots, not flight tuning,
  UI redesign or runtime refactoring.
- Preserve current working-tree changes, including speed tuning, moved design
  documents, ignored Impeccable metadata and unrelated Unity settings. Commit or
  push only if separately requested.

## Proposed README structure

| Section | Reader's question | Planned content |
| --- | --- | --- |
| 1. Overview | What is this project? | Brief warehouse-delivery purpose, Unity/ROS ownership, live monitor and one-delivery scope. Place actual demo illustrations here. |
| 2. Project structure and components | Where is the code, and how does it work? | Compact directory tree, component table with source links and one small data-flow diagram. Explain responsibilities rather than enumerate classes or topics. |
| 3. Setup and commands | How do I run the latest demo? | Prerequisites summary, first-time setup, prominent combined-delivery-with-dashboard command, READY/Play/browser sequence, stop/restart and an alternatives table. |
| 4. Configuration and controls | What can I adjust or operate? | Correct workflow YAML, travel speed versus controller ceiling, restart requirements, map and spectator controls. Link detailed tuning instructions. |
| 5. Current status and limitations | What has actually been demonstrated? | Distinguish implemented behavior, historical physical acceptance and current-speed verification. Mention single-delivery scope and relevant remaining limits. |
| 6. Further documentation | Where are the details? | Labelled links to setup, operations/configuration, component index, Unity course guide, technical contracts and verification evidence. |

### Structure tree and component explanations

Use real paths and approximately 20–30 useful tree entries. Show ROS package
configuration, launch files, node entry points, Python modules and web dashboard;
scripts, tools, models and tests; Unity scenes, prefabs, runtime scripts and
Editor tools; and `docs/`. Explain generated build/cache directories in a short
note rather than expanding them.

The component table should explain these responsibilities and their connections:

- **Mission:** sequence travel, pickup, transport and confirmed dropoff.
- **Perception and host detector:** combine RGB/depth observations and YOLO
  detections to locate and select a package.
- **Mapping and navigation:** integrate local sensor evidence, check clearance
  and choose approved paths or intermediate goals; unknown space stays blocked.
- **Movement controller:** sole movement publisher, applying feedback,
  freshness, STOP/reset and command-lead checks.
- **Unity simulation:** warehouse, drone execution, sensors, gripper and physical
  attachment/release.
- **ROS–Unity transport:** existing sensor, command and feedback exchange through
  the TCP endpoint and connector.
- **Live dashboard:** observe physical telemetry and mission status; display
  course geometry, observed trail, measured motion and timers.

Use one compact Mermaid diagram covering sensing, perception, mission, planning,
controller and Unity feedback, with a separate observational dashboard branch.
Keep command authority clear; do not connect the display map to the planner.
Include a brief prose explanation so the relationship remains understandable
when a Markdown viewer does not render Mermaid.

## Real screenshot capture plan

### Required images

| Planned asset | Capture target | Required content |
| --- | --- | --- |
| `docs/images/warehouse-delivery.png` | Actual Unity `TwoWarehouseDelivery` Game view during a live ROS-controlled run | Visible drone and recognizable warehouse/route context; preferably an attached-package carrying phase. |
| `docs/images/course-monitor.jpg` | Actual port-10002 dashboard observing the same run | Legible warehouse/pickup/dropoff labels, physical marker, observed trail, legend and current telemetry. |

The table records the planned capture targets. Use genuine screen captures,
not generated artwork, mockups, synthetic telemetry or a recorded-preview page.
Prefer 1920×1080 or 1280×720 capture sizes, then check readability when GitHub
scales images down. Embed with ordinary relative Markdown paths, descriptive alt
text and short captions. Avoid a wide side-by-side layout that shrinks labels.

### Capture procedure

1. Inspect current services and repository changes. Save intentional Unity edits
   before a launcher reopens this project's Editor. Preserve unrelated services
   and do not silently interrupt a user-owned running demo.
2. Check Noetic, the Unity Editor/license, detector and dashboard dependency. If
   startup fails, record the concrete error; do not replace the environment or
   present old evidence as a fresh run.
3. Start combined delivery with the dashboard, wait for `[READY]`, then press Play
   in `TwoWarehouseDelivery`. Keep `HardcodedWarehouseFlight` disabled.
4. Open port 10002 and confirm fresh changing physical telemetry corresponds to
   Unity. Check for layout mismatch, stale data or recorded-preview warnings.
5. Frame the spectator camera to show drone, package when attached and warehouse
   context. Use dashboard fit/follow controls for legible landmarks and trail.
   Adjust only presentation controls.
6. Capture both interfaces during the same run, preferably during carried travel.
   Record capture order, phase, speed configuration and source revision in the
   existing handoff/review evidence notes. Do not imply simultaneous captures
   when they were taken at different moments.
7. If the full run completes, inspect physical attachment, detached settled
   placement inside the destination and reported contacts. Movement screenshots
   and `COMPLETE` alone do not verify a successful 2.0 m/s delivery. Record failed
   or incomplete outcomes honestly; do not tune the mission or repeat long runs
   solely to obtain a more favorable picture.
8. Stop Play and the launcher after the run when started for this task. Track
   only selected images; keep raw logs and additional evidence in existing
   ignored build/evidence locations.

If live rendering or capture is unavailable, report the blocker and leave the
image requirement pending. Do not substitute a preview and call the task complete.
Cropping window borders and lossless image optimization are acceptable; changing
scene contents, measurements or status badges is not.

## Content migration and ownership

Before rewriting, map each substantial README section to a destination. Preserve
unique supported instructions and evidence. Remove prose only when confirmed
duplicated or obsolete, and prefer updating existing documents over creating
parallel explanations.

| Current material | Destination and treatment |
| --- | --- |
| Introduction and workflow | Rewrite briefly around the current combined demo; preserve separate workflow identities. |
| Installation, containers, executable overrides, GPU and memory issues | Keep concise prerequisites/setup in README; consolidate details in [setup-and-troubleshooting.md](setup-and-troubleshooting.md). |
| Launch variants, tuning, coordinate examples, topics and transport | Preserve unique material in a linked operations reference under `docs/` if no current document owns it. Choose its filename after inventory; link existing contracts rather than duplicate them. |
| Detailed ROS/Unity file tables | Keep a role-based summary in README; use [project_context.md](project_context.md) for the source/test index. |
| Dashboard setup, metrics, lifecycle, quality warnings and export | Keep command, URL, basic controls and read-only role in README; retain details in the operations reference, [Unity course guide](../Unity/TWO_WAREHOUSE.md) and [dashboard acceptance record](plans/completed-course-dashboard.md), as appropriate. |
| Planner, depth geometry and movement internals | Use [depth-motion.md](depth-motion.md), [depth-planner.md](depth-planner.md) and [navigation-smoothness.md](navigation-smoothness.md); move only unique missing material. |
| Check commands, dated counts, results and performance history | Keep a qualified status summary in README. Preserve reproducible check commands in a linked verification reference if needed, and results/provenance in existing review, findings and completed plans. |
| Standalone recording and unresolved slowdown | Preserve instructions and limitations in a linked operations/troubleshooting reference; do not promote it as the primary verified delivery workflow. |
| Design/product context | Keep [DESIGN.md](DESIGN.md) and [PRODUCT.md](PRODUCT.md) in `docs/`; do not restore ignored Impeccable metadata to Git. |

Repair inbound links and heading anchors when sections move, especially in
`docs/HANDOFF.md`, `docs/project_context.md`, `docs/human-review.md` and
`Unity/TWO_WAREHOUSE.md`. Do not leave links pointing at removed README headings
or discard historical evidence to shorten the entry page.

## Commands and behavior to verify

Feature this command prominently, after checking it against the current scripts:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --dashboard
```

Explain that commands run from the repository root in a normal host terminal,
outside the ROS container and without `sudo`. Startup is `[READY]` → Unity Play
→ `http://127.0.0.1:10002/`. Stop Play → Ctrl+C, and save edits before restart.
Closing the browser does not stop flight. Dependency commands must identify when
they run inside Noetic rather than the host detector environment.

Keep Git LFS and first-time setup instructions. Provide a compact alternatives
table for original delivery, course pickup/hold, combined delivery without the
dashboard and navigation-only with the dashboard. Verify exact flags/scenes;
dashboard flags are not interchangeable across all launchers.

Point tuning guidance to `course_delivery.yaml` for the featured demo. Explain
requested mission speeds versus `motion_controller.speed` and restart after
YAML edits. Retain metres and ROS `(X,Y,Z)` ↔ Unity `(X,Z,Y)` in a short note or
immediately linked configuration reference.

## Execution steps and deliverables

| Step | Work | Completion condition |
| --- | --- | --- |
| 1. Inventory | Check README sections, inbound links and source/configuration; assign owners for detailed content. | Migration map with no unique supported instructions or evidence lost. |
| 2. Verify and capture | Run current ROS + Unity demo with live dashboard; capture both interfaces and record configuration/outcome. | Two genuine readable images under `docs/images/` and qualified evidence notes, or an explicit blocker. |
| 3. Rewrite | Build six-section README, tree, component explanations, diagram, setup and latest commands. | Concise illustrated entry page following the requested order. |
| 4. Consolidate | Move details to their owners and repair links/anchors and context-map descriptions. | Accessible details without duplicate manuals or dead references. |
| 5. Inspect and review | Render Markdown; check images, links and commands; perform focused same-agent review and fix concrete issues. | Verified documentation and no disposable tracked artifacts or unrelated edits. |
| 6. Report | Update this plan and relevant handoff/review notes with actual progress/checks. | Accurate completed/pending status and no unsupported runtime claims. |

## Verification and acceptance criteria

- A new reader can understand the purpose, see the real demo, locate components
  and copy the main launch command without reading implementation history.
- Overview, structure/component explanations and commands appear in that order,
  followed by concise configuration, status and further references.
- Both images render from tracked relative paths and remain readable in a
  GitHub-style desktop preview and narrow reading view. Captions identify the
  real interfaces and never describe recorded data as live.
- Tree entries and linked paths exist. Component roles, data flow, configuration
  and coordinates agree with executable code and saved settings.
- Check local links, image targets and heading anchors across README, changed
  references and known inbound links. Inspect tree, tables, code and Mermaid
  formatting in a rendered preview.
- Separate historical measurements from the capture run. Preserve the current
  speed verification limit unless fresh physical evidence resolves it.
- Run `git diff --check`, inspect new/moved documents and image sizes, and perform
  one same-agent review for correctness, readability, duplication and scope.
- Documentation changes do not require a full Python suite, Pyright or Unity
  compile. Live capture does require actual ROS + Unity operation. Any necessary
  runtime-code change needs separate justification and its applicable checks.
- Keep `.impeccable/`, build outputs, unselected captures and disposable logs out
  of Git. Preserve user changes and reusable tests. Complete only after the rewrite,
  real illustrations and checks, or explicitly report outstanding blockers.

## Progress

- [x] Inspect current README headings, commands and documentation owners.
- [x] Preserve the completed dashboard plan and repair its references.
- [x] Record this detailed README refactor plan.
- [x] Inventory all content and inbound anchors before rewriting.
- [x] Capture an actual Unity overview and live dashboard; record the difference from the planned image pair.
- [x] Rewrite README and consolidate detailed references.
- [x] Verify rendering, links, commands and evidence; perform focused self-review.
- [x] Update completion notes with actual outcomes and limitations.

## Implementation results

- README contains the six planned main sections, a real directory tree, seven
  component explanations, a rendered Mermaid diagram and the current delivery
  command with the dashboard. Detailed content moved to `operations.md`,
  `architecture.md` and `verification.md`; the existing context index retains
  detailed file/test lookup. Inbound links and anchors were repaired.
- `docs/images/warehouse-delivery.png` is a genuine Unity Game-view overview
  captured after stopping Play, cropped to the rendered scene (1903×902).
  `docs/images/course-monitor.jpg` is a genuine live port-10002 capture
  (1920×1080). These illustrate the interfaces at different moments; a paired
  carried-travel image set was not obtained. No data or scene content was altered.
- The user confirmed a successful manual demo at 2.0 m/s. The agent's capture
  attempts separately ended at pickup with camera sequence mismatches. Following
  the user's direction, work stayed on the documentation; no runtime diagnosis,
  tuning or production-source fix was performed. [Verification](verification.md#readme-illustrations)
  records provenance without treating either result as the other.
- Browser preview at 1280×900 and 390×844 rendered both images, all three tables,
  the tree, code blocks and Mermaid SVG. The narrow preview had no page-level
  horizontal overflow. Local links, image targets and heading anchors passed
  across 20 Markdown files. `git diff --check` passed.
- A same-agent review checked content migration, ownership, commands, evidence
  wording and links. Temporary capture/preview helpers were removed. No Python
  suite or new timed delivery acceptance was required for the documentation.

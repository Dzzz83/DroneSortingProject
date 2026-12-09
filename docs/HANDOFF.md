# Handoff for a fresh chat

Updated 2026-12-06. **Selectable heuristic delivery and 30-second preference
recovery are implemented; one fresh physical heuristic delivery passed.**
Repository readiness and documentation updates are complete. Further runs, scene
work and a matched algorithm comparison require a new request. Do not turn
historical failures or verification limits into automatic debugging tasks.

## Start here

1. Apply global/project `AGENTS.md`, inspect Git status and stay on the current branch.
2. Read [project_context.md](project_context.md) for components, source/test locations
   and the essential contracts.
3. Use [README](../README.md) for the illustrated quick start,
   [operations](operations.md) for workflow/tuning commands,
   [architecture](architecture.md) for data contracts, and
   [verification](verification.md) for checks and measured evidence.

## Repository state

- Shared baseline: `feat/depth-avoidance`; GitHub's default `main` still contains
  the older demo. Pickup recognition/public failure reporting was fixed in
  `3da4891`. Use Git status/log for the latest heuristic implementation and docs;
  do not assume a clean tree or switch branches automatically.
- Preserve the pre-existing generated Unity settings edits:
  `Unity/Assets/Settings/HDRP High Fidelity.asset` and
  `Unity/Assets/Settings/HDRPDefaultResources/HDRenderPipelineGlobalSettings.asset`.
  They are excluded from the heuristic commit. Unity may also have local recovery
  scenes under `Unity/Assets/_Recovery/`; preserve them without publishing them.
- `.agents/` contains user-added local skills. `.impeccable/` is ignored and
  untracked, with local copies retained. Do not delete either directory.
  Shared design/product documents are in `docs/`.

## Team workflow and upcoming work

- M1/M2 improve the Unity scene/course on work branches from the shared baseline.
- M3/M4 develop code against the current scene, then integrate and physically
  test the revised scene when it is ready. The presenter also keeps the current
  scene for their first runs.
- [Team checkout and scene handoff](setup-and-troubleshooting.md#team-checkout-and-scene-handoff)
  records prerequisites, included assets, component/coordinate contracts and the
  paired dashboard-map export required after scene changes.
- [Checkout verification](verification.md#teammate-checkout-readiness) records the
  fresh GitHub clone, corrected LFS attributes, model/asset/map checks and limits.
- Depth delivery has recorded physical passes. The first heuristic attempt stalled
  outside B; after adding preference recovery, a fresh run delivered successfully
  in 105.20 s, with 78.30 s loaded navigation and 137.49 m sampled distance
  explicitly marked partial. A right-to-left switch after 30 s without progress
  preceded doorway passage. No matched comparison or repeatability study was run.
- The three-tab team plan and proposed scene layout are in
  [Drone Delivery Team Plan](https://docs.google.com/document/d/1eXFapQNx3dT_JFVfot1wei__XViqn3mtFox2WXItdvE/edit).
  Existing warehouses are retained; M1/M2 redesign their interiors and loading yard.
- Live per-run metrics exist; an automated saved-run comparison is not a
  supported feature. Do not silently expand repository readiness into that work.

## Current project and demo

ROS 1 Noetic/Python owns mission decisions, local mapping/planning and movement.
Unity 6000.6.0f1 owns physical execution, sensors, package mechanics and rendering.
The combined course performs one pickup → obstacle-course travel → confirmed
delivery in Warehouse B. Original MainWarehouse delivery, course pickup/hold and
navigation-only remain separate workflows.

The combined profile in
[course_delivery.yaml](../ROS1/package/config/course_delivery.yaml) now requests
**2.0 m/s** for access and carried travel, with a **2.0 m/s** controller ceiling.
Slower approach/descent/lift/lowering and safety limits are unchanged. The user
confirmed the 2.0 m/s demo worked in a manual test; do not describe that test as
unverified or infer a speed regression from the separate screenshot attempts.

From a normal host terminal at the repository root, when the user requests a run,
choose one command (depth is the default):

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --dashboard
bash ROS1/scripts/run_demo.sh --course-delivery --avoidance heuristic --dashboard
```

Save Unity edits first; the launcher reopens this project's Editor. Wait for
`[READY]`, then press Play in `TwoWarehouseDelivery`, with
`HardcodedWarehouseFlight` disabled. Open `http://127.0.0.1:10002/`.
Stop Play, then Ctrl+C. For navigation without package handling, instead use
`bash ROS1/scripts/run_navigation.sh dashboard:=true` and open the scene manually.

The TCP endpoint is on 10000 and the host detector on 10001. The dashboard is a
loopback HTTP/WebSocket observer; closing it does not stop flight. Port 10003 was
a temporary saved-flight preview, not a supported live/replay workflow.
Do not assume services or Unity Play Mode are currently running. Recheck process
ownership before starting/stopping anything; preserve unrelated services.

## Contracts to preserve

- ROS `(X,Y,Z)` corresponds to Unity `(X,Z,Y)`, in metres: ROS X/Y horizontal, Z up.
- One existing mission/controller/endpoint graph; the controller alone publishes
  movement. Keep ordered trajectory expiry, STOP/reset acknowledgements and
  acquisition identity aligned across ROS and Unity.
- Full measured drone/carried envelopes, unknown/occupied blocking, 0.35 s plan
  freshness and 0.5 s observation freshness remain enforced for depth travel.
  Both modes preserve the 0.25 m command lead. Heuristic uses immediate point
  commands and seven-distance probes, not a full-envelope depth planner.
- Heuristic progress uses fresh physical X/Y distance: a 0.5 m improvement resets
  the 30 s timer; expiry alternates preference. Internal bypass clears retain that
  history; new travel legs reset it. Invalid/inactive intervals pause timing,
  valid clearance holds count, and preference never overrides clearance checks.
- Package acknowledgements and fresh physical attachment/delivery feedback remain
  distinct. `COMPLETE` alone does not prove physical placement or no contact.
- Dashboard telemetry uses physical pose and producer-owned clocks. Gaps remain
  explicit; static scene export is display-only and never planner input.

## Documentation cleanup completed

The following cleanup is the historical 2026-12-05 documentation-only task.
Later runtime changes and runs are recorded in verification; root `PLAN.md`
now records the completed heuristic recovery task.

- Kept the README concise and removed the specific status/verification paragraph
  the user requested removing. Detailed evidence remains in verification.
- Removed completed `docs/PLAN.md`; its useful README image/check results are in
  [verification](verification.md#readme-illustrations) and [human review](human-review.md#readme-refactor).
- Merged the dashboard acceptance table and follow-up limits into
  [verification](verification.md#dashboard-acceptance); deleted the redundant
  `docs/plans/completed-course-dashboard.md`. Current observer contracts are in
  architecture, not an obsolete implementation plan.
- Removed duplicate setup/history prose, shortened the context map, corrected the
  Unity guide's combined speed/ceiling and made PRODUCT describe the live service.
- Retained technical reports, model provenance, the team requirements document and
  the short completed performance record because they contain distinct evidence
  or constraints. [FINDINGS.md](FINDINGS.md) owns the slowdown diagnosis.
- No production code, saved scene, planner/controller setting or screenshot asset
  was changed by this audit. No new ROS/Unity run was performed.

## Verification context

Latest focused checks: 151 affected Noetic tests across mode-selection runs;
121 tests for preference recovery, followed by 71 affected tests after review;
final Pyright had zero diagnostics. These are focused checks, not a fresh full
suite. The recovery trial confirmed real attachment, release, settled containment
and no reported contact. ROS/detector were stopped; the observer exited Play and
left the Editor open. Evidence is local/ignored; exact identities, timings and
limits are in [verification](verification.md#heuristic-recovery-physical-trial--2026-12-06).

The remaining paragraphs retain earlier verification context.

Historical Noetic checks passed 394 tests before final observer fixes, followed
by 19 affected tests and clean Pyright afterward. The full expanded suite was not
rerun after those fixes. Timed physical deliveries at 0.5 m/s and the separately
reported manual 2.0 m/s success are qualified in [verification](verification.md).
Dynamic obstacles, repeated delivery cycles, automatic recovery, rebuilt standalone
delivery and controlled dashboard overhead remain outside recorded acceptance.

README images are genuine: an Editor course overview after stopping Play and a
live-map capture at a different moment. The agent's capture attempts ended at
pickup with sequence mismatches; no cause or runtime fix was established. Those
attempts do not override the user's successful run and are not an assigned bug task.
A temporary framing helper was removed. Capture logs are local ignored output in
`ROS1/build/readme-refactor/`; earlier evidence locations are indexed in verification.

The old `newuidmap` entry failure was environment-specific; Noetic entry worked
during the later capture session. No fresh full-suite/type-check success follows
from that. This audit only checks documentation, source/configuration consistency,
links and the final diff; it does not repeat runtime acceptance.

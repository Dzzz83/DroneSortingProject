# Handoff for a fresh chat

Updated 2026-12-05. **README refactor implemented and checked.**
The root README is now a concise illustrated guide; detailed operations,
architecture and verification are in their own documents. [PLAN.md](PLAN.md)
records implementation. Actual Unity and live-dashboard images are in
`docs/images/`; [capture provenance](verification.md#readme-illustrations) explains
their different moments and the capture attempts. The author reports a successful
manual demo at 2.0 m/s. The course dashboard and its
presentation redesign are implemented; the earlier combined-delivery performance
task is complete. Start dashboard review with [the latest review targets](human-review.md#course-map-presentation--latest-changes).
Two screenshot attempts were made; no runtime issue was investigated or fixed.
Do not treat the historical verification limits below as additional runtime work.
README rendering passed at desktop/narrow sizes, including its images, tables
and Mermaid diagram. Local links/anchors passed across 20 Markdown documents;
`git diff --check` passed. The task's launcher and preview server were stopped,
and disposable capture helpers were removed.

## Read first

1. Apply global/project `AGENTS.md`; inspect Git status and stay on the current branch.
2. Read [project_context.md](project_context.md) for source locations, ownership and contracts.
3. Use [README](../README.md) for the introduction and quick start;
   [operations](operations.md), [architecture](architecture.md) and
   [verification](verification.md) own the detailed references.
4. For review, start with [course map presentation](human-review.md#course-map-presentation--latest-changes),
   then use the separate [dashboard section](human-review.md#live-course-dashboard--separate-task-2026-12-05)
   or [previous delivery/performance section](human-review.md#combined-delivery-and-performance--previous-task)
   in `human-review.md`. Both list files, functions and concrete review points.
5. [PLAN.md](PLAN.md) is the active README refactor plan; the
   [completed dashboard plan](plans/completed-course-dashboard.md) preserves its
   implementation and acceptance record.
   [FINDINGS.md](FINDINGS.md#implementation-verification) and the
   [archived performance plan](plans/completed-delivery-performance.md) own the earlier task's evidence.

The pre-push documentation check updated stale UI/review descriptions and the
server test's obsolete all-caps header assertion. All 19 dashboard tests then
passed on host Python 3.14. No ROS/Unity run or production-code change was made
in that check; prefer saved evidence and focused checks for future work.

## Current system

ROS 1 Noetic/Python owns mission decisions, mapping/planning and movement commands.
Unity 6000.6.0f1 owns physical execution, sensors, package mechanics and rendering.
The endpoint uses port 10000; the host YOLO service normally uses 10001.
ROS coordinates are `(Unity X, Unity Z, Unity Y)` in metres: ROS X/Y horizontal,
Z up. Keep one mission/controller/endpoint graph. Preserve the movement-request,
ordered trajectory/STOP/reset/expiry, sensor acquisition, clearance and package
acknowledgement contracts in the context map.

The combined course delivers one package from A through the static obstacle
course into B with physical confirmation. Original MainWarehouse delivery,
course pickup/hold and navigation-only remain separate workflows. The earlier
performance task coordinated all 24 depth views and reduced map/clearance work;
its final runs took 243.776 s and 259.409 s without weakening speed/safety limits.

The new dashboard is an optional **read-only local observer**. Unity publishes
camera-independent stamped physical telemetry with per-Play/reset identity. ROS
producer metadata supplies milestone clocks; the observer accumulates measured
3D distance/speed, direction, trail and status. A deterministic scene export is
shown as an SVG course map; it is never fed into navigation. HTTP/WebSocket
serving is bounded, loopback-only and separate from movement authority.

Final observer fixes record physical completion on feedback without needing a
viewer, validate workflow metadata before replacing accepted state, and clear
old motion state across telemetry gaps. Browser refresh preserves service state;
service restart loses unrecorded history and is marked partial. A physical reset
starts a new dashboard trial; the combined ROS mission still requires its existing
restart procedure after a mid-mission reset.

## Run when requested

From a host terminal in the repository root, choose **one** workflow:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery --dashboard
```

Or navigation only:

```bash
bash ROS1/scripts/run_navigation.sh dashboard:=true
```

Wait for READY, then press Play in Unity's `TwoWarehouseDelivery` scene. Keep
`HardcodedWarehouseFlight` disabled. Open `http://127.0.0.1:10002`. Stop Play,
then Ctrl+C in the launcher. Omit the dashboard flag for the established workflows.

The dashboard requires `python3-aiohttp` in the selected Noetic environment;
Focal package 3.6.2-1ubuntu1 was used with Python 3.8.10/ROS NumPy 1.17.4.
The host detector environment is separate. See [dashboard operations](operations.md#live-course-dashboard)
and [setup/troubleshooting](setup-and-troubleshooting.md). Regenerate both map JSON
copies through Unity's **Drone Delivery > Export Course Dashboard Map** after
intended saved-layout edits; keep Unity `.meta` files with new assets.

## Verification and limits

Historical acceptance recorded 2026-12-05, not rerun during this documentation check:

- Full Noetic suite: **394 passed, no skips**, before the final observer review.
  After its three reproduced/fixed cases, **19 affected dashboard tests passed**,
  Pyright reported zero diagnostics and the two modified Python files parsed.
  The expanded full suite was not rerun after those observer-only fixes.
- Unity compilation/physical telemetry fixtures, shell/JavaScript syntax and two
  nearby real navigation arrivals with a physical reset/frozen timing passed.
- One full dashboard-observed ROS/Unity delivery passed in **243.090 s**, with
  real attachment, contained/settled detached delivery, zero final package
  velocity and no reported contact. Dashboard mission time was **239.742 s** and
  navigation **204.547 s**; their start boundaries differ from the physical observer.
  Sampled distance **90.72 m** was explicitly partial after a startup telemetry gap.
- HTTP snapshot source-age p95 was 0.1113 s. A synthetic 15-minute source fixture
  measured 0.0185 ms p95 sample processing, ≤4,999 display vertices and a
  67,526-byte snapshot. The 720p final navigation DOM/SVG update p95 was 7.2 ms,
  excluding GPU paint. These measurements predate the final observer review.

The full physical run preceded later observer/display-only corrections; affected
unit checks and Unity/navigation fixtures covered changes as recorded in PLAN.
No second full delivery was run after the final observer fixes. No controlled
5% dashboard-on/off GPU/frame/scan comparison, continuous source-to-paint p95,
full-route paint benchmark, wall-clock 15-minute browser soak, slow-client
saturation, active-flight service crash or combined mid-mission physical-reset
injection was performed. Standalone player, dynamic obstacles, other layouts,
repeated delivery cycles and general reliability remain unverified.

Local ignored evidence is indexed by `ROS1/build/dashboard-verification/EVIDENCE.md`.
Earlier performance evidence is in `ROS1/build/course-delivery-verification/`.
A Git clone does not include these recordings/logs; use the tracked documents for
results and distinguish fixture evidence from physical autonomous acceptance.

The later presentation-only dashboard redesign uses a course-atlas layout,
screen-sized labelled markers, a secondary telemetry rail and locally bundled
Source Sans 3. [PRODUCT.md](PRODUCT.md) and [DESIGN.md](DESIGN.md) record its
context/system; `ROS1/package/web/dashboard/` owns the implementation. Browser
checks covered 1080p, 720p and narrow layouts, map controls and disposable
empty/stale/layout-mismatch/long-status fixtures. The finish review scored its
three corrections resolved. JavaScript syntax passed; no live ROS/Unity run or
successful browser full-screen entry is claimed from this UI-only work.

The pre-push check passed all 19 dashboard tests on host Python 3.14, including
real local HTTP/WebSocket transport, after replacing the obsolete page-identity
assertion with the current title. This does not replace Noetic acceptance.
`bash ROS1/scripts/run_typecheck.sh` failed before Pyright ran because Noetic
container entry hit `newuidmap: Could not set caps`. A fresh Noetic suite/type
check remains unverified; the existing container was not replaced.

## Working tree and local services

- Branch: `feat/depth-avoidance`. Review base: `ddc59ee`, subject
  `optimize the time required to complete the demo.` The dashboard, generated
  display maps, presentation redesign and current documentation are the feature
  commit; use Git log/status for its final hash and current state.
- Preserve the pre-existing generated Unity settings edits:
  `Unity/Assets/Settings/HDRP High Fidelity.asset` and
  `Unity/Assets/Settings/HDRPDefaultResources/HDRenderPipelineGlobalSettings.asset`.
  The ignored `.agents/` directory contains user-added local skills; do not
  remove it or fold it into runtime work. The entire `.impeccable/` directory is
  ignored and kept locally; shared PRODUCT/DESIGN documents are in `docs/`. No saved
  course layout change was made.
- The supported live service is port 10002. A temporary saved-frame preview was
  used at port 10003, via `/tmp/drone-dashboard-preview.py`; it is not a tracked
  replay feature or a supported launch command. Do not infer current service or
  simulation liveness from this handoff. Recheck ownership before stopping any
  process and preserve unrelated services.

Wait for the user's next instruction in the new chat.

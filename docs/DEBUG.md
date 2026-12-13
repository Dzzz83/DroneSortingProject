# Warehouse startup clearance investigation

> **Scope update, 2026-12-13:** the investigations below concern the preserved
> sensing profiles. The [active plan](PLAN.md) uses ideal local collider occupancy
> for obstacle avoidance, first with a fixture-attached load. Do not resume missing
> ray/camera coverage diagnosis as a prerequisite. The new interface and loaded
> mission are not yet implemented; preserve all historical evidence.

## Kinematic clearance checkpoint

The [bounded trial results](verification.md#kinematic-surround-trials) separate
two issues. A command chain can break during a move. After stopping, a fresh
camera stream can still leave unknown cells when earlier rays expire.
In the eight-camera `stop2` trial, cells (129,198,7) and (129,198,11)
lay behind the root during +Y travel. Their physical visibility and whether
their overlap with the margin was continuously validated are separate questions.
The [matched replay and live continuation](verification.md#directional-clearance-results)
confirmed that the already validated rear overlap could be reused. In contrast,
`axis11` stopped on (131,216,9) ahead of the aircraft. Its Y interval
starts at 54.0 m. The aircraft margin ended at Y 53.91088 m. A 10 cm
advance would cross the boundary. Replay permits about 8.91 cm and leaves
the unknown blocked. The cause of the missing rays remains unresolved.
The earlier LiDAR diagnosis
below concerns a different sensor configuration.

## Current checkpoint — fresh causes diagnosed; proposals ready for discussion

Historical LiDAR checkpoint from 2026-12-12.

The user authorized execution of the diagnosis/proposal plan on 2026-12-12.
Retained-input diagnosis now covers the forward example, all four queries and both
resolutions. The original exact-mount/known-solid proposals below remain unselected;
the subsequent density experiment is recorded separately below. The camera repair is not reopened.

The user subsequently authorized the [vertical sampling-density experiment](PLAN.md)
for cause 4. The 16/32-layer comparison is complete: the final controlled loaded
pair clears 1,659/3,288 fine sampling-gap cells, with 2,094 total gains and 108
free-cell losses. All four queries still block. Three full passive repeats per
density show greater LiDAR integration cost and stale-input rejections in every
32-layer run (5–7), versus none at 16. Both existing mapping/inference timing
gates fail for both densities. [Results](verification.md#vertical-lidar-density-study--2026-12-12)
retain all costs, matched-pose witnesses and differing observation windows.
64 layers are not justified and were not tested; no active configuration is
changed or promoted. Subsequent discussion questions scan-model fidelity and
whether 10 cm cells are needed. Real scanners still take discrete measurements;
our generic grid is not a calibrated hardware model. See the
[research recheck](research/warehouse-drone-sensing.md#lidar-scanning-ray-gaps-and-current-project-suitability)
and [full Unity mission acceptance](PLAN.md#mission-acceptance-for-follow-up-work).
The subsequent [warehouse HOLD and camera trials](verification.md#warehouse-hold-and-camera-trials)
examined blind views and body, gear and load occlusion with surround RGB-D.
Interlacing is not selected. Real-camera material/texture limitations
are out of scope for now. Causes 3/5 remain intended limitations after the repaired
bugs; protective reserves and actual scene occlusion remain. Observed timing
blockers must be resolved before mission success can be claimed.

### Physics-range repair — implemented and verified

The user authorized the preceding physics-range repair plan. `StudySensorRig` now derives
LiDAR/ToF aperture checks, rays and source/root/body metadata from one current
physics snapshot. `StudyPhysicsSnapshot` transforms renderer local-bound corners
at the aircraft and separately jointed payload poses. The exported study assembly
also uses physics: moving controls measured its previous visual-root discrepancy
at 5.35–10.51 mm. Cameras keep their existing visual self bounds/render boundary.

The new independent moving regression fails against the old producer, then passes
after repair. Both LiDAR/ToF invalid, external, no-hit, self and adjacent-external
controls pass. Loaded live and unloaded warehouse runs each match all 204,800
independent ray queries across 100 acquisitions, including both exceptional beams;
all their edge returns are ordinary state 3. Payload bounds match independent
corners. Loaded physical attachment/no-contact checks pass. ROS receives all 166
published metadata/image pairs with no rejection/setup fault; 154 distinct accepted
integrations are visible in status snapshots. All 46 focused Noetic tests and 17
camera compatibility groups pass. See [verification](verification.md#physics-range-pose-repair--2026-12-12)
for commands, attempted-run failures, exact physical results and evidence hashes.

Fresh loaded replay: forward/yaw/pickup/descent unknowns 788/927/799/772 at 0.25 m,
11,717/16,122/11,673/11,558 at 0.1 m; unions 988/16,704. All four queries still block,
zero occupied required cells. These different hover poses/window and coherent
assembly basis are not a paired comparison to the older 893/14,838 inventory.
The five earlier causes remain useful explanations of those retained measurements;
no new coverage redesign, causal coverage gain or timing acceptance is claimed.
Keep real casing shadows, camera invalid semantics and reserves. The following
invalid-return subsection records the diagnosis **before** this implemented repair.

### Invalid-return follow-up — diagnosed; fixes proposed only

The user requested focused diagnosis and fix proposals for invalid camera readings
and the two exceptional LiDAR directions `(15,119)` and `(15,8)`. This follow-up is
complete within the limits below. No production source, configuration, geometry,
range limit, reserve or sensor policy changed. Legitimate downward casing blockage
remains an expected physical limitation. The preceding GPU camera repair is not
reopened; a distinct physics-ray pose mismatch is now demonstrated.

**Reproduction/evidence:** ignored root
`ROS1/build/front-sensor-verification/invalid-return-diagnosis/` retains
`InvalidReturnProbe.cs`, per-run configuration/operational arrays, raw camera depth,
`invalid-returns.json`, physical traces and `summary.json`, checked by
`analyze_results.py`. Physics ray/hit/pose arrays use Unity world XYZ metres;
capture metadata uses ROS XYZ = Unity x,z,y. Camera distances below are optical Z,
not Euclidean range. All same-acquisition details belong to the new probes; old
NaNs and hit identities are not retroactively reconstructed.

The retained fresh capture has ordinary self returns for both exceptional beams
in 32/33 acquisitions, with both invalid only in `top-000012.json`. Three new
unchanged-config loaded stationary probes used the supported render boundary:

| Probe | Result and limits |
| --- | --- |
| `stationary-01` | Physical `exit=0`, 386 regular captures, 1,073 physical samples, continuously attached/no contacts; maximum joint error 0.000024319 m. Three audits per camera, 32 top audits: both exceptional beams valid self returns throughout. |
| `stationary-02` | Exhaustive mesh checks in one callback block the main thread; containing fixture fails `stop_timeout`, three regular captures, only two physical samples. Static same-frame mesh comparisons are retained, but this is **not** a physical acceptance pass or timing result. |
| `stationary-03` | Lightweight top-only diagnostic, physical `exit=0`, 407 regular captures, 434 physical samples, continuously attached/no contacts; maximum joint error 0.000170231 m. Of 160 audited acquisitions, three reproduce invalid returns for both exceptional beams. |

**Camera conclusion: expected measurement limitations in these probes.** Target
pixels are the union of coarse/fine invalid-camera witnesses: 112 front and 628
package-view directions, sampled anew rather than presumed unchanged across poses.
`stationary-01` front targets contain 101 zero-depth/no-surface and 11 beyond-range
samples in each of its three audits; beyond-range optical Z is 8.677496–27.366875 m
versus a configured maximum of 6 m. Package-view targets contain 66 below-minimum
samples per audit, optical Z 0.126194–0.155843 m versus its 0.2 m minimum. Actual
first hits and independent mesh controls identify landing rails/skid rubber feet.
The rest are primarily raw zero-depth directions, with two valid measurements
across the three audits due to pose-dependent visibility. Invalid operational
values exactly follow the configured range conversion in every saved audited image.

Representative zero-depth mesh controls in the passing probe find no front-facing
or back-facing mesh within the capture near/far planes. The static exhaustive
comparison in failed `stationary-02` checks all 101 front and 562 package-view
zero-depth target directions at that acquisition, with zero mesh intersections on
either face. Some physics proxies (pedestal or landing rail colliders) intersect
these rays while their rendered meshes do not; a physics hit alone is not evidence
of a missing rendered surface. Thus no new camera renderer defect is demonstrated.
This is a bounded current-pose result, not proof of every historical NaN subtype
or all future camera poses/materials. Preserve zero/no-hit/NaN semantics.

**LiDAR conclusion: interpolation mixes two poses at acquisition.**
`StudySensorRig.Acquire` calls `Physics.SyncTransforms`, but still casts from
`mount.position`/`mount.rotation`, which inherit the Rigidbody's interpolated
visual Transform. Physics queries intersect colliders at the current physics pose.
In the three reproduced acquisitions (`top-000018`, `000020`, `000026`), visual and
physics body positions differ by 0.124–0.164 mm, with small rotation differences;
the casing physics-bounds centre also differs from its visual Transform centre.
These tiny offsets matter because the two rays just graze its edge.

All six invalid rays have an actual first hit on `Drone/Study_top/StudyHousing` at
0.029545–0.029600 m, below the 0.3 m minimum. The ideal box at the visual pose still
does not intersect them. Within each same acquisition, a diagnostic-only ray from
the current Rigidbody physics mount pose instead reaches the normal `Drone` self
return at about 0.938116 m; no casing edge hit remains. Both queries run without
moving the aircraft, casing or sensor, and the aperture-overlap tests are empty.
This distinguishes a pose mismatch from a floating optical origin or a need to
delete legitimate casing geometry. The comparison is not substituted into capture
data, integrated into a map or counted as a coverage gain.

**Proposed correct repair and later verification:**

- For physics-backed range acquisition, derive the ray origin/orientation from
  the sensor's existing rigid mount and the current Rigidbody physics pose, then
  use that same pose for published source/root/body metadata and self-geometry
  classification. Keep the optical origin fixed relative to the casing. Align
  body and attached-package geometry with the physics query snapshot; renderer
  bounds from the smoothed visual pose are not automatically that geometry.
  Inspect ROS mount/geometry validation and Unity acquisition together before
  implementation; do not merely change rays while leaving old pose metadata.
- Keep interpolation for visuals and the supported rendered-camera boundary.
  Do not disable interpolation globally, move colliders into visual poses, suppress
  casing returns or lower minimum range. After repair, a real self return still
  terminates the ray, so this does not establish free space behind the body.
- Verify nonzero translation/rotation interpolation, both edge beams, independent
  expected physics-ray hits, metadata/mount/self-geometry agreement, actual casing
  blockage below minimum, body/package/external/no-hit returns and loaded physical
  continuity. Include unaffected camera RGB/depth/order checks, required Unity
  compilation and affected ROS checks if decoder assumptions change. Re-capture
  before claiming any change to clearance; timing acceptance remains separate.
- No camera conversion repair is supported by these results. Keep operational
  limits. If camera coverage is inadequate, compare physically feasible views as
  a separate task. Optional diagnostic reason tags/raw-depth retention could make
  future invalid returns explainable without changing map evidence; this is an
  observability proposal, not permission to fill NaNs or treat sky as proven free.

The task launched the pinned Unity Editor because none was running. Fixture cleanup
restores Edit Mode, a clean scene, profile flags false, fps −1 / vsync 0 / background
false, PlayerSettings background false and GPU InstancedDrawing. No ROS graph or
detector was started. Dry-run compilation initially needed the `DroneDelivery`
namespace; corrected diagnostic scripts compile. The expected failed probe remains
in Console history; final ground truth reports no compiler failure or current
Console errors. The fix is **proposed, not implemented**.

The subsequent user-authorized implementation is complete as recorded above and
in [PLAN](PLAN.md). This subsection preserves the earlier diagnosis and its failed
probe limits. Coverage redesign and timing repair remain separate.

### Fresh evidence and a forward example

Reused input: synchronized `capture-synchronization/fresh-loaded-01`, exact
corrected-housing candidate, session `3b9326e85d424aedb5a2a892b75a9a72`, reset 0.
All 67 acquisitions fall inside the six-second window: UTC epoch
1797053330.113857–1797053335.173318, evaluated at 1797053335.175792.
New retained-input checks rehash 171 inputs and eight evaluator/scene files per
resolution, verify eight archived capture source/config/scene files, reconcile
every query/union and validate all 646/8,786 witness references against raw stored
samples and acquisition identities. No production source or input changed.

New reproducible analysis and inspected figure are under ignored
`ROS1/build/front-sensor-verification/unknown-space-diagnosis/`:
`analyze_retained.py`, `analysis.json`, `plot_forward.py`, `forward-explanation.png`.
This is analysis of old measurements, not a new sensor acquisition or solution
trial. The new static side/top rendering was visually inspected; the older HTML
viewer's browser layout remains uninspected.

For the **forward 0.25 m displacement at 0.25 m voxel resolution**, all 724 unknown
cells remain accounted for: 278 intersect the current conservative envelope,
86 more intersect the zero-margin conservative sweep, and 360 more belong only
to its geometric margin. These roles are exclusive for this query. The zero-margin
sweep still includes between-pose bounding padding; it is not exact solid geometry.
Required space surrounds the whole assembly, including its sides and rear, even
for forward translation. No cell is exempted by these diagnostic labels.

Start with the side figure, which shows 62 unknown cells in the central left
±0.125 m slice. Its top-view panel shows 180 at body up −0.375 ±0.125 m. Outlines and
sensor markers are projections; dots/squares show measured queried cells only
in those slices. The root is a reference point. Of the whole forward query,
645 unknown centres are below the root, but only 36 entire voxels are below the
package AABB. Across all four queries the fresh figures are 806/893 and 69/893;
the historical 817/905 and 74/905 are not reused as current statistics.

Examples below use zero-based inventory indices in `fresh-grid-025/diagnosis.json`.
Positions are body **forward, left, up**, metres from the final root. Stored ray
witnesses have their own acquisition poses; the figure projects them accordingly.

| Figure / inventory cell | Body centre (m) | Recorded evidence and supported explanation |
| --- | --- | --- |
| A / 474: `(135,203,10)` | `(−0.859,−0.106,−0.376)` | No sampled direction crosses this voxel across the window, even with diagnostic continuation to maximum range. Neither its centre nor corners enters a usable view. From the final top mount the centre is about 54.8° downward, beyond its 45° half-FOV. Camera view diagnostics also exclude it. This is missing coverage, not an observed obstacle. |
| B / 479: `(135,205,11)` | `(−1.359,−0.106,−0.125)` | `top-000000.json`, seq 0, beam `(13,124)`: state 3 self return at 1.225437 m; voxel entry is 1.653363 m. The solid red segment ends on the assembly; dashed continuation cannot clear B. Exact first component was not saved. |
| C / 472: `(135,203,8)` | `(−0.860,−0.107,−0.876)` | `package-view-000000.json`, seq 0, pixel `(176,0)`: stored NaN; hypothetical voxel entry 1.119303 m. No valid depth segment exists. Too-near, too-far and no-surface subtypes cannot be recovered from this NaN. |
| D: `(135,199,7)` | `(0.140,−0.107,−1.126)` | Current-envelope voxel wholly inside the exported package bounds; no sampled direction. It is a known-load-volume accounting question, not proof of an external obstacle or justification for labeling the surroundings free. |

The complete representative set in `analysis.json` also covers every other
forward combination: index 374 has invalid top beam `(14,96)` in seq 0;
399 has both self and invalid top returns; 458 has invalid camera and self
paths; 261 has invalid, self and endpoint-reserve paths. At 261, seq 1 beam
`(13,77)` returns at 1.147998 m, entry 1.083979 m; subtracting the 0.1 m reserve
stops before entry. Exact source/sequence/time/pixel, coordinates and roles are
retained for all seven combinations, rather than generalizing from four examples.

### Causes across the fresh inventory

Self/invalid/reserve counts **overlap**; the no-ray group is disjoint from them.
“No ray” means no sampled
direction crosses the voxel in the diagnostic trace, not merely that its centre
is outside an FOV. Invalid rays and rays extended beyond returns are not free
evidence. The full exclusive combinations and query memberships are in `analysis.json`.

| Grid / query | Unknown | Current / external | No ray | Self path | Invalid LiDAR | Invalid camera | Reserve |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 0.25 m forward | 724 | 278 / 446 | 324 | 193 | 281 | 33 | 3 |
| 0.25 m yaw | 834 | 278 / 556 | 339 | 210 | 343 | 51 | 3 |
| 0.25 m pickup | 724 | 278 / 446 | 304 | 196 | 281 | 47 | 3 |
| 0.25 m descent | 700 | 278 / 422 | 300 | 188 | 275 | 47 | 3 |
| **0.25 m union** | **893** | **278 / 615** | **365** | **229** | **347** | **67** | **3** |
| 0.1 m forward | 10,557 | 3,440 / 7,117 | 5,217 | 2,689 | 2,754 | 288 | 207 |
| 0.1 m yaw | 14,348 | 3,440 / 10,908 | 6,457 | 3,498 | 4,158 | 727 | 207 |
| 0.1 m pickup | 10,548 | 3,440 / 7,108 | 4,928 | 2,709 | 2,785 | 487 | 207 |
| 0.1 m descent | 10,567 | 3,440 / 7,127 | 4,854 | 2,743 | 3,031 | 352 | 207 |
| **0.1 m union** | **14,838** | **3,440 / 11,398** | **6,751** | **3,602** | **4,177** | **800** | **207** |

The coarse forward total reconciles exclusively as 324 no-ray + 86 self-only +
191 invalid-LiDAR-only + 87 self/invalid-LiDAR + 16 invalid-camera-only + 17
self/invalid-camera + 3 reserve/self/invalid-LiDAR = **724**. The coarse union is
365 + 114 + 255 + 89 + 44 + 23 + 3 = **893**, in the same order. Fine exclusive
combinations also sum exactly to 14,838 in the machine-readable report.

**Confirmed recorded facts:**

- The coarse 365 no-ray cells have no usable-view centres: 321 also have no usable
  corners; 44 have usable corners only. In the forward query those counts are
  287/37. This supports substantial angular gaps, with boundary ambiguity retained;
  point tests alone do not prove every point in a voxel lies outside all views.
- At 0.1 m, 514 no-ray cells have usable centres, all in the top LiDAR view. Per
  query: forward 167, yaw 463, pickup 131, descent 122, with overlap. Example
  `(323,483,31)` is at body `(1.665,−1.633,0.149)` and has all corners in a usable
  top view, but no sampled crossing. The ideal 128×16 grid spaces centres by
  2.8125° azimuth / 5.625° elevation; an FOV cone is not continuous measured coverage.
- Self paths are overwhelmingly top LiDAR: 203/229 coarse and 3,469/3,602 fine
  witness references, with the rest package-camera self classifications. A self
  filter removes occupied self endpoints; it never lengthens rays behind them.
- All invalid-LiDAR witnesses are stored state 0; all invalid-camera witnesses
  are NaNs. No external-return termination, `too_short_for_free_evidence` or
  `integration_trace_required` mechanism appears in either fresh union. Within
  this trace, no unexplained valid ray reaches an unknown voxel beyond the reserve;
  no map loss/history defect is demonstrated. This is not a general mapper proof.
- Query differences matter: yaw adds lateral swept space (556 coarse external
  unknowns versus forward 446); descent has 55 whole voxels below package bounds
  versus forward 36. Forward and pickup counts happen to match at coarse resolution,
  but their ray mechanisms and saved endpoints differ. Their sets are not assumed
  interchangeable. Unknown voxel volumes are 13.953125/14.838 m³ in the two unions;
  these discretized query volumes are not measured physical obstacle volumes or
  evidence of an improvement from changing resolution. Both unions extend around
  and below the assembly, but the fine grid also exposes upper holes: unknown
  body-centre bounds are forward [−1.860,1.892], left [−2.107,2.144], up
  [−1.876,0.374] m coarse, versus [−2.235,2.166], [−2.232,2.169],
  [−1.751,1.149] m fine. The cells are not paired one-to-one across grids.
- Four coarse unknown voxels are wholly inside conservative package bounds. Fine
  containment counts are 1,100 Drone, 180 gripper capture region, 125 Package,
  35 landing legs and 15 battery enclosure. Those bounds include non-solid regions;
  containment in them is not enough for a safe known-solid exemption. The current
  replay intentionally calls `local.integrate` without a self-volume free prior.

**Initial retained-input analytic support (before the follow-up above):** For the exact fixed-mount candidate
cuboid, 176/178 distinct coarse invalid-LiDAR witness beams and 280/282 fine beams
intersect the casing at 0.029781–0.059367 m, below the 0.3 m minimum. The model
therefore blocks those paths even if the exact nearest collider is unknown. The
two exceptions, `(15,119)` and `(15,8)`, miss the ideal cuboid; an initial attempt
to attribute every invalid witness to this cuboid was rejected by that check.
These two beams and camera NaN subtypes retain their missing first-hit/raw-depth
details. This is analytic geometry, not a new same-acquisition physical audit or
permission to relabel historical hits. Prior producer probes establish possible
subtypes only at their own poses.

At that initial checkpoint, no new Unity probe was needed to choose the proposal categories: blind directions,
terminated self rays and unusable measurements already establish the need for
different valid lines of sight. The missing subtype details prevent selecting an
exact new mount, minimum-range change or predicted gain. Resolve those during a
separately authorized design/validation task if they distinguish concrete options.

### Proposed solutions — discussion only

**User decision after discussion:** keep the current LiDAR sensing-point/casing
geometry. The earlier correction removed the erroneous horizontal blockage;
remaining downward casing occlusion is an expected physical limitation, not a
bug to remove. Do not raise the sensing point independently above the casing or
make the casing transparent to rays. Account for its blind region when comparing
complementary views. This decision does not identify the two exceptional invalid
LiDAR directions or the missing camera NaN subtypes.

Recommended direction: treat known assembly volume separately from external
observability, then design complementary lower/side views; use sampling changes
only for the genuinely sample-less usable-view group. No single sensor angle or
density change has been shown sufficient. No gain or clearance pass is claimed.

| Priority / proposal | Demonstrated target and rationale | Tradeoffs, residual gaps and later acceptance test |
| --- | --- | --- |
| 1. Validate known-solid accounting separately from external clearance | D and the four coarse package-interior cells cannot reasonably be solved by asking an environmental sensor to see through the load. Consider a collision-geometry proof for wholly internal cells, distinct from map free evidence. | This is a potential evaluator/admission design change, not a confirmed mapper defect. Conservative Drone/gripper bounds and mixed cells cannot be exempted. Preserve occupied evidence, package pose/attachment identity, full swept exterior and margin. Later test exact solids, partly overlapping voxels, detached/moved load and obstacles immediately beside it; reject any external space incorrectly exempted. It alone leaves the 615/11,398 external unknowns. |
| 2. Design complementary lower/side measurement origins | A/B and the invalid-return regions require an unobstructed, in-range path around body/gear/casing/load. Compare relocating/orienting the existing clearance camera with additional outward/downward near-field range/depth views, possibly on opposing sides. Select origins by complete external sweep coverage, not FOV width alone. | Reusing a head avoids added sensor mass but can move its blind region elsewhere. Reorienting package-view can lose the verified recognition view; prefer preserving it while comparing clearance-head options. Added heads increase mass/inertia, mount collision exposure and capture/readback/transport workload; ToF/ideal range cannot be assumed equivalent to validated hardware or RGB-D. Package-underneath and opposite-side shadows can remain. Later require measured valid rays for every previously blocked external query region in loaded/unloaded and boundary poses, plus unchanged recognition and a full passive freshness pass. Any residual unknown still blocks. No exact mount or number of heads is selected. |
| 3. Increase or vary sampled directions where coverage exists | The 514 fine usable-centre/no-ray cells, especially yaw's 463, justify comparing denser top beams or a validated interlaced pattern. `(323,483,31)` is a concrete witness. | Density cannot see outside the cone or through casing/body/load. Camera stride changes do not target this top-LiDAR-only group. Higher ray count adds processing/transport cost; interlacing must finish within history and freshness bounds and reflect actual sensor behavior. Later trace the targeted region at 0.1 m with retained identities, exact map equivalence and timing; count reduction alone is not acceptance. |
| 4. Correct the demonstrated physics-range pose mismatch; preserve expected camera/range limits | The follow-up above reproduces the two exceptional top beams: visual ray poses disagree with physics collider poses. A consistent physics snapshot for rays and metadata addresses that producer defect. Camera C-like invalids are explained by range/no-surface semantics at the inspected poses. | The repair is proposed only, with explicit verification above; corrected rays still stop on the body and do not prove new free space. Keep actual casing occlusion and all minimum/maximum ranges. The 207 fine reserve cells are expected protective behavior, not a defect to remove. Example `(327,489,32)` has a self return at 1.751316 m, entry 1.690746 m; the 0.1 m reserve correctly prevents clearing it. |

Waiting longer at the same fixed pose does not resolve persistent blind regions.
Increasing FOV, lowering minimum range, deleting shadows, disabling GPU drawing or
extending a ray behind a hit is not a supported standalone solution. Moving to
obtain another view requires an already safely admitted move; it cannot bootstrap
through these unknown cells. Timing repair, corrected-housing promotion and flight
remain independently blocked. Discuss the four proposal categories before any
implementation or candidate trial.

### Completed synchronization repair (reused evidence)

Camera repair execution was authorized on 2026-12-12. The supported `RenderedCaptureScheduler`
prepares before normal GPU scene processing, then acquires after a subsequent
player-loop generation and normal game-camera context. Sensor-only/nested contexts
cannot recursively drain work. Low-level immediate capture outside the boundary
fails; pending work coalesces, revalidates identity and cancels before disposal.
Missing render opportunities fail visibly after two seconds while the loop ticks.
Study physical supervision remains responsive independently of render completion.
Runtime package/clearance and optional rendered forward callers, plus Editor
fixtures, are migrated. Physics-only runtime sensing, GPU drawing, configuration,
message schema and motion safety limits remain unchanged.

**Renderer result:** original immediate path fails all 25 selected directions;
post-context capture matches all 25. Three independent loaded geometry/lifecycle
sessions (`final-03`–`final-05`) pass, including interpolated motion, opaque controls,
range/no-hit semantics, RGB alignment, own-body visibility restoration and physical
attachment/contact checks. Historical near-body maximum errors are below
0.000023 m. Missing-render timeout/recovery also passes. Final runtime transport
`runtime-03` has 16 complete package bundles, 30 clearance bundles, 14 shared
acquisitions, matching metadata and no acquisition during disabled/disconnected
intervals. Later initialization/deadline fixes are checked by affected sessions;
per-run hashes distinguish revisions.

The evaluator's initial dimension/static-batching errors and the rounded-projection
bias from the 1 mm near plane were investigated, not hidden by changed shaders.
Historical near-body samples retain the 0.1 mm bound; far controls additionally
state the projection-derived allowance before comparison. Failed attempts and
limits are retained in [verification](verification.md#camera-capture-synchronization-repair--2026-12-12).

**Remaining limits:** the complete passive run has one mapping age violation
(0.534530 s) and three unavailable inference samples, with no rejected inputs or
setup faults. Their cost contributions remain unresolved. Fresh 67-acquisition
loaded data replays and traces exactly at both resolutions: unknown query counts
724/834/724/700 (0.25 m) and 10,557/14,348/10,548/10,567 (0.1 m), unique unions
893/14,838. Every query still blocks with zero occupied required cells. Exact
query/union equality and all input hashes are checked. Historical counts and the
35-cell probe remain intact; recovered self hits do not establish free space.

**Continuation:** the fresh unknown-cell findings and proposals are recorded above.
[PLAN](PLAN.md) now scopes the separate physics-range pose repair as the next task.
The current findings supersede the earlier planning-only checkpoint;
implementation/trials of solutions are excluded. Keep live timing and
promotion blocked; do not enable flight or weaken thresholds. Evidence is under ignored `capture-synchronization/`; task-owned
services stopped and Editor settings restored. No commit or push requested.

Inventory execution authorized on 2026-12-12. `ROS1/tools/study_unknown_diagnosis.py`
reproduces every retained query cell/state for the corrected complete loaded case,
then traces all 67 acquisitions. Results and input hashes are under ignored
`ROS1/build/front-sensor-verification/loaded-clearance-diagnosis/`.
No sensor, mapper safety policy or movement behavior changed.

The four coarse unknown counts reproduce: **730 / 839 / 738 / 710**; fine counts
**10,674 / 14,343 / 10,658 / 10,681**. Unique unions are 905 / 14,868, including
279 / 3,437 current-envelope unknowns. Every query still blocks; occupied cells
are zero. Current-envelope intersections are conservative geometry, not a blanket
exemption or proof of missing external sensing.

For the coarse union, 817 centres are below the root, but only 74 voxels lie wholly
below the package AABB. These are all-four-query union statistics, including
current-envelope cells, not external-only or slice counts. Below the root means
below a reference point, not necessarily below the physical body. Unknown denotes
missing evidence, not an observed obstacle. Location alone does not prove a
package shadow; this is not simply unseen space under an attached load.
Recorded mechanisms overlap: 367 cells have no crossing sampled direction;
350 have invalid LiDAR directions, 231 nearer self returns, 73 invalid camera
directions, and 4 valid segments cut short by the endpoint reserve. At 0.1 m,
543 sample-less cells have centres inside some usable view, establishing sampling
gaps at that resolution. No traced valid ray reaches an unknown beyond the
reserve; no integration-loss mechanism is demonstrated here.

New attached-load probes save operational samples, same-acquisition raw camera
depth and actual first-hit identities. They establish remaining lower-casing
below-minimum hits, body/rotor/fitting shadows, package camera self returns and
camera no-surface / near-range / far-range invalidity. Historical NaNs/zero-state
samples cannot recover exact first hits; keep those per-cell detail gaps explicit.
Fresh snapshots validate mechanisms at their own poses, not every historical ray.

**Earlier diagnosis checkpoint, before the repair (2026-12-12).** The
35 unresolved cells in the separate `probe-04` snapshot have 25 distinct
package-camera pixel directions. Fresh loaded probes reproduce missing native
depth at nearest front-facing visible mesh intersections on landing rails, skid
feet and the attached package. The failure is upstream of metric conversion and
CPU readback: `probe-10` has exactly matching metric GPU/CPU arrays for both
cameras, and both native depth and `LoadCameraDepth` are far/zero at disagreement
pixels. A floor-marking control matches its nearest mesh optical Z.

The discriminating result is **out-of-date GPU Resident Drawer scene data at
on-demand capture**. `probe-18` disabling/reinitializing the actual GPU drawer
recovers representative depths; its containing fixture later fails with
`stop_timeout`, so it is not a physical acceptance pass. Successful independent
fixtures `probe-19/20` recover the surfaces without disabling GPU drawing.
`probe-20` invokes only the installed drawer's `WorldProcessor.Update` through
reflection as temporary instrumentation. Body, attached package and camera poses
remain bit-identical, in the same frame (247). All 25 selected directions then
match their nearest visible renderer/submesh/triangle optical depths within
**0.00002266 m**. In this fresh pose, 20 were zero before synchronization and five
had finite but inaccurate depth; all 25 have positive, matching depth afterward.
Unchanged repeat captures before and after are exactly identical. Across the
800×600 image, 23,587 values change (8,934 zero→positive, 20 positive→zero); do not
interpret this as a count of newly free cells.

The installed GPU drawer normally processes world changes in `PostLateUpdate`
before `FinishFrameRendering`; `StudySensorCaptureVerification.Tick` acquires
from `EditorApplication.update` and `RgbDepthCapture.Capture` submits an immediate
render request. `StudySensorRig.Acquire` calls `Physics.SyncTransforms`, which
synchronizes physics, not GPU scene data. These paths and the controlled update support a capture/data-update
ordering defect. The exact internal dispatch category (transform, renderer,
camera or material state) was not independently isolated. This is not proof of a
metric-depth shader defect or of identical behavior in every runtime producer.

Negative controls are retained: actual HDRP camera pose/projection agrees with
CPU calibration; sampling after postprocessing does not recover missing depth;
full deferred depth prepass and removal of motion-vector exclusions do not fix
it. Independent explicit-matrix rasterization recovers landing-gear surfaces.
Material substitution alone is inconclusive because changed depth persists after
immediate restoration. Earlier occlusion and property-block probes do not rule
out GPU scene freshness; the property block was not a direct GPU-drawer disable.
The original unreadable-mesh `probe-02` comparison remains invalid.

Evidence and reproducible temporary sources are under ignored
`loaded-clearance-diagnosis/depth-investigation/`, with `summary.json` checks/hashes,
and distinct `probe-10`…`probe-20` folders. The detailed measurements and failed
probe limits are in [verification](verification.md#camera-depthgpu-scene-synchronization--2026-12-12).
`probe-20` completes normally: 71 physical samples, continuously attached, no
contacts, maximum joint error 0.000894 m. Probe scripts compile/execute in Unity;
current Console ground truth has zero errors and no compile failure. The separate
`probe-13` JSON report failed to serialize Unity vectors after saving its arrays;
its settings were restored, but it is not a complete comparison report.

**Current next step:** the supported repair and fresh replay/inventory are complete;
see the active checkpoint and [repair results](verification.md#camera-capture-synchronization-repair--2026-12-12).
The private reflection call remains diagnostic only. Preserve the original 35-cell
report. Gear depths below the 0.2 m minimum remain invalid, and package self hits
terminate rays without revealing space beyond them. Live timing and further
coverage decisions remain open.

Loaded viewer and full per-cell cause tables are generated; controls/counts/script
are checked with a mock DOM, actual browser layout remains uninspected. See
[measured results](verification.md#loaded-unknown-clearance-inventory--2026-12-12)
and [operations](sensor-study.md#loaded-unknown-cell-diagnosis).
The earlier 60 focused Noetic tests and typecheck 0/0/0 are historical results;
they were not rerun for these diagnostic-only C# scripts/documentation changes.
That historical inventory task stopped at the renderer investigation. The repair
and fresh inventory followed; the fresh interpretation is now recorded above.
[PLAN](PLAN.md) now covers the physics-range repair. The static figure is inspected; the older HTML viewer's
actual browser layout remains uninspected.

## Latest checkpoint — housing verified; promotion blocked by live freshness

The user resumed execution on 2026-12-12. The idealized aperture-above-casing
candidate is implemented as `housing_model=below_aperture_box_v1`, center
`(0,-0.04,0)` in Unity sensor-local metres. Optical origin, lenses, beam grid,
ranges and masses are retained. The shared resolver drives rig construction and
COM/full inertia. Historical default rear casing remains reproducible.

Horizontal own-casing hits fall 1,431/3,600 → 0; grid casing hits 660/2,048 → 280.
Downward casing intersections remain. True loaded first-hit audit after attachment
also shows casing hits 656 → 276 at that hover pose. Actual apertures pass the
inside-solid check; saved casing bounds are available. No body/rotor filters changed.

All four old/new unloaded/loaded captures replay at 0.25 and 0.1 m. Every clearance
query still blocks. At 0.25 m, unloaded forward unknown cells fall 929 → 795 and yaw
1,075 → 892; these full-window counts include slight hover differences. Independent
three-source paired snapshots have identical root poses and query cell sets:
forward gains 176 free cells and loses 34; yaw gains 258 and loses 68. Every lost
cell has an old free-ray witness whose matching beam is now invalidated by the
lower casing. Both camera depth arrays and validity masks are exactly unchanged
in these snapshots. Real startup target recognition remains 17/17 per model;
all 25 pixels in each target-center patch are valid in all 17 frames per model.
This does not establish package 3D localization or all-phase perception.

Noetic access recovered on resume: 64 tests and project typecheck pass. The live
map's accepted prefix replays to identical bounds and zero differing cell states
at the same cutoff (81 integrations, native 0.1 m/4 m/3 m grid, 6 s history).

**Promotion blocker:** two complete passive ROS/Unity workload runs retain
inference health gaps. Instrumented run: mapping 3 unready samples, peak source
age 0.602726 s; inference 3 UNAVAILABLE samples. Standard uninstrumented run:
mapping passes at 0.486707 s maximum; inference still has 3 UNAVAILABLE samples.
At those standard-run gaps, the most recent processed acquisition is respectively
0.627779, 0.572922 and 0.552405 s old. This matches `StudyDetectionNode.health`'s
0.5 s guard. No identity rejections or setup faults occur; processed replies are
fresh, but continuity between them is not maintained. Source/transport/scheduling/
inference contributions to these gaps are not yet isolated; do not blame the
housing or change timer/safety thresholds without evidence. One run cannot prove
the snapshot recorder caused the first run's mapping outlier.

Active `warehouse-three.json` remains the yaw-0 baseline; the corrected housing
is a separate candidate. [Verification](verification.md#lidar-housing-validation-resumed--2026-12-12)
and [HANDOFF](HANDOFF.md) retain evidence and next investigation boundaries. No flight
was enabled. Historical "not implemented" wording below describes prior diagnosis.

## Problem and scope

Diagnose rejection of a 0.25 m body-forward move and +45 degree Unity yaw at the
saved warehouse start. Both are offline proposed-maneuver screens: the drone has
not attempted these movements. The initial pass was diagnosis only. Execution has since repaired replay and
added measured-cell export (update below); sensor settings and movement
authorization remain unchanged.

Package recognition is a separate repaired startup issue. Its original and fixed
results remain in [verification](verification.md#warehouse-package-recognition--2026-12-11),
active/frozen configurations and locally in `clearance-debug/recognition-debug.md`.
Phase recognition, localization, stopping, height-band and full delivery remain open.

## Reproduction

Existing complete unloaded captures under ignored
`ROS1/build/front-sensor-verification/`: original `warehouse-three-start-01` and
corrected `warehouse-three-fixed-01`. The corrected config is byte-identical to
active `warehouse-three.json`. Replay uses production decoding, self filtering,
voxel mapping and conservative component sweeps. No environment geometry or
startup clear-space prior is supplied. The geometric margin is 0.25 m, not a
measured stopping bound. Body forward at this start is -Unity Z (ROS -Y); it is
opposite the initial pickup displacement, which is +Unity Z. These screens do
not constitute a mission-directed route or descent test.

## Evidence and investigation

### Reproduction and a replay/live mismatch

`ROS1/tools/analyze_study_capture.py:analyze` constructs `MapSettings` without
`clear_range_evidence`; the default is false. `nodes/study_mapping.py` explicitly
sets it true. Therefore offline replay drops the LiDAR's declared maximum-range
clear rays while live mapping integrates them. Camera invalid depth must remain
unknown; it is not equivalent to a LiDAR clear-range measurement.

Controlled replays of the same corrected capture isolate that setting:

| Corrected capture replay | Forward unknown / outside current envelope | Yaw unknown / outside current envelope |
| --- | --- | --- |
| 0.25 m voxels, original replay policy | 1,040 / 681 | 1,221 / 862 |
| 0.25 m voxels, live clear-ray policy | 929 / 585 | 1,075 / 731 |
| 0.1 m voxels, live clear-ray policy | 11,893 / 8,389 | 16,525 / 13,021 |

All screens remain blocked with zero occupied required cells. Smaller voxels change
cell counts/volume discretization; the larger counts are not a direct measure of
worse safety. The original pre-camera-fix replay reproduces 900/1,096 unknown
cells, of which 580/776 lie outside its current envelope.

Thus the replay mismatch inflates the reported unknown region, but does not
explain away either rejection. The production-resolution replay also fails.
Source ages at corrected replay end are front 0.15536 s, package-view 0.05599 s,
top 0.09555 s: stale input is not the cause at this evaluated instant. All required
sources decode and are ready. Map history is 6 s, covering this ~5 s capture.
This is offline evidence, not a renewed combined live timing acceptance.

### Confirmed near-body view gaps

At 0.25 m resolution with live clear-ray policy, classify the centers of unknown
required cells outside the current envelope using the latest calibrated poses:

| Center classification | Forward | Yaw |
| --- | --- | --- |
| Outside every sensor's nominal angular view | 268 | 276 |
| In some nominal view and within its range | 317 | 455 |
| In a view but outside all corresponding ranges | 0 | 0 |

These are center diagnostics, not whole-voxel visibility proofs. A concrete
required unknown cell center ROS (34.875, 49.875, 2.625) remains outside every
sensor's angular view across all 70 acquisitions of the corrected run. It is
outside the conservative current envelope and appears in both maneuver checks.
It lies beside and below the root (roughly 0.87 m laterally and 0.375 m below).
Waiting at the same pose cannot observe this point with these angular views.

The front camera is ahead of the body, tilted down 30 degrees, with 0.6 m minimum
optical depth. It does not surround the near-body clearance shell. The corrected
package view looks down/toward the pickup behind the model's forward axis; it
restores target recognition, not all-around clearance. The top LiDAR is 0.85 m
above the root with 360-degree horizontal but only 90-degree vertical coverage
(approximately +/-45-degree elevation), leaving a steep downward near-body cone
unseen. Thus horizontal 360 coverage does not mean full-volume coverage.

### Recorded-ray diagnosis — 2026-12-11

The new investigation traces all 70 retained acquisitions, every sampled camera
pixel (stride 4) and every LiDAR beam. For unknown required cells outside the
current envelope, counterfactual rays extended to declared maximum range identify
which sampled directions could cross each voxel. Actual unshortened measured rays
are traced separately; counterfactual extensions never enter the evidence map.
Filter to centers inside at least one recorded frustum AND its declared range:

| Mutually exclusive recorded-ray explanation | Forward | Yaw |
| --- | --- | --- |
| Only rays ending on recorded self returns | 123 | 152 |
| Only invalid LiDAR return directions | 157 | 257 |
| Only invalid camera depth directions | 9 | 13 |
| Overlap: self + invalid LiDAR | 24 | 28 |
| Overlap: self + invalid camera | 4 | 5 |
| Total in-view unknown centers | 317 | 455 |

No cell in these two in-view sets lacks an intersecting sampled direction. Thus
sparse sampling ALONE does not explain this particular in-view remainder. Across
the traced external-unknown union, no unshortened valid measured ray reaches an
unknown cell: the 0.1 m endpoint reserve, downstream self-hit masking, map expiry
or voxel integration is not shown to be discarding a ray that reached these cells.
Self filtering removes occupied endpoint labels; it correctly does not extend rays
through the vehicle. Out-of-view/whole-cell-boundary cases remain separate.

The stored LiDAR has valid samples in each capture, ruling out the producer's
whole-aperture-inside-solid branch. Its zero-state beams therefore follow the
`Physics.Raycast` hit-distance-below-minimum branch. This establishes their
pre-map rejection mechanism, rather than an unspecified invalid transport return.

Four new stationary Unity diagnostics check actual collider identities and raw
camera depth without changing active configuration or enabling flight. In each,
660/2,048 top-LiDAR directions hit `StudyHousing` inside its 0.3 m minimum range.
The range simulator gives every head a box behind the aperture, including a
360-degree head; this box obstructs part of its nominal horizontal view. Other
valid hits include Drone (262 beams), Physics rotor swept region (100), Radio
antenna (2), and scene geometry. These are new nearby-pose probes, not exact
retrospective hit identities for every old beam; old captures have approximately
658 invalid top beams per frame. The repeated mechanism is confirmed, while
boundary-count differences are retained. Rotor regions are conservative colliders
added by FlightGeometry, not a proven physical LiDAR response of spinning blades.

The camera remainder is investigated using additional captures with diagnostic
readout bounds widened to 1 micrometre–10,000 m and clear-range reporting enabled;
operational head/lens settings stay unchanged. This distinguishes rendered zero
(no depth-writing hit within camera clipping) from too-near and too-far depth.
The shader emits zero for far-clip depth; normal camera capture converts it to NaN,
and study decoding drops it. Original invalid-ray directions linked to the remaining
cells reproduce mostly rendered no-hit, some package-camera measurements below
0.2 m, and a few front-camera measurements above 6 m. Counts and exact candidate
pixels are in camera-unclipped-remainder.json. New poses differ slightly from the
retained frames; these checks validate mechanisms, not historical pixel equality.

A third probe cross-checks camera rendered no-hit pixels with physics raycasts:
front 18,219 also have no collider hit within camera clipping; 328 hit colliders
instead. Package view has 22,184 matching no-collider-hit pixels and 179 with a
collider hit. Hits include Pedestal, scene boxes/pallets and Landing rail. Collider
bounds, non-depth-writing rendered surfaces, clipping and pixel/ray alignment are
not equivalent: those discrepancy pixels are NOT yet proven shader defects or
assigned exact mesh/material causes. The camera pipeline-level reason is now
known; this smaller rendering/collider discrepancy remains an explicit unresolved
sub-investigation. No sensor solution is selected in this diagnosis turn.

Evidence and per-cell source/sequence witnesses are under ignored
`ROS1/build/front-sensor-verification/ray-diagnosis/`: trace.json,
in-view-trace.json, unity-hit-audit.txt, unity-unclipped-audit.txt,
unity-nohit-collider-audit.txt and camera-unclipped-remainder.json. The
required-cells-with-reasons.html viewer adds per-cell diagnosis to the actual
recorded slices; its browser rendering has not been inspected.

AssemblyShape still uses conservative geometry and 0.25 m margin. This ray
investigation does not validate a dynamic stop bound or remove the independently
confirmed angular blind regions.

## Current conclusion

The in-view remainder now has recorded-ray explanations, rather than an unranked
list of self-shadow/sampling/invalid-depth hypotheses. Main causes are self-hit
termination and LiDAR rejection of too-close hits, with a smaller camera no-return/
out-of-range contribution. The new Unity probes identify the sensor housing as a
large near-field LiDAR blocker and expose the rotor-collider simulation assumption.
No evidence here identifies A*, freshness or downstream loss of valid reaching rays
as the cause. Nominal FOV means a possible direction, not an unobstructed valid ray.

A fourth probe tests collider-hit/no-depth rays against actual child meshes using
Unity Editor mesh intersection. All such rays miss those meshes: front 327 and
package-view 179 in that probe. Thus the apparent discrepancy is explained by
collider bounds enclosing empty mesh space for these tested rays; it is not a
demonstrated depth-shader/material failure. Count differences from the third
probe reflect separate nearby hover poses and are retained, not silently merged.

The pipeline-level diagnosis is established for the recorded in-view remainder and
these replicated startup mechanisms. Original NaNs collapse several upstream causes,
so exact historical raw-depth subtypes cannot be recovered pixel-for-pixel from
those saved NaNs alone. New diagnostic captures expose the distinctions; they do
not retroactively add data to the old frames. Results apply to saved-start
unloaded cases, not all poses, loads or hardware. This turn changes no sensor or
movement policy. The user explicitly requested diagnosis before further solutions;
the earlier recommendations below are historical and are not being advanced.

## Historical repair directions, before housing implementation

1. Correct the LiDAR-specific aperture/casing model before interpreting housing
   shadows as a need for more sensors. Reconcile sensing surfaces/ray origins,
   collision geometry, self filtering, COM/full inertia and source identity. Preserve
   original evidence and compare a separately identified corrected model at the
   same saved poses. No exact hardware design is selected from the image alone.
2. Keep rotor collision proxies and sensing-surface assumptions explicit. Diagnose
   their effect without deleting required collision clearance or suppressing real
   body/obstacle returns. No such change has been implemented.
3. Preserve camera invalid/no-return distinctions and confirmed out-of-view gaps.
   Do not fill NaNs, shadows or unsampled space. Further coverage changes need
   evidence after the housing-model correction, not an unstructured mount sweep.

Replay consistency is already repaired; its historical reports remain intact.
Any model change must repeat affected calibration, geometry, recognition and live
workload checks before accepting useful motion. No startup prior or movement
permission was added. That diagnosis/handoff update performed no repair or new experiment.

## Verification and continuation

Four bounded replay variants completed; corrected baseline replay independently
agrees with the diagnostic reproduction. All 34 existing sweep, local map and
capture-analysis tests pass in Noetic. No production Python/C# or active sensor
settings changed; no new Unity/ROS live run was needed because retained inputs
and relevant executable sources are unchanged. Fresh offline replay is not fresh
physical flight. No services were started for the initial replay diagnosis.

Evidence root: `ROS1/build/front-sensor-verification/clearance-debug/`:
`diagnosis.json`, `shadow-diagnosis.json`, `blind-point.json`, `corrected-replay.json`
and the bounded diagnostic sources `diagnose.py`/`shadows.py`. Frustum/shadow
classification approximations above constrain interpretation. Older sensing timing
failures remain in verification.md; package recognition remains repaired only at
saved startup. Replay consistency was subsequently repaired; the current next-work discussion
concerns the LiDAR-specific housing/aperture model.

### Execution update — replay repair and first measured viewer

The replay/live clear-ray mismatch is now repaired in analyze_study_capture.py.
Reports declare map settings/configuration hash, and --clearance-output exports
actual query cells plus a standalone top/side slice viewer. A new clear-ray
regression and unknown-preserving export regression pass with 34 existing checks
(36 total). Historical replay reports remain unchanged.

All four corrected-capture queries remain blocked; forward/yaw agree with the
previous live-policy diagnostic at 929/1,075 unknown. Pickup-directed travel and
startup descent also block (972/877 unknown). See verification.md for the evidence.
Analytic FOV/mount/additional-head proposals are retained separately, without
claiming angular inclusion proves an unoccluded sampled return. Physical source
calibration, live snapshot equivalence, full ray/frustum visualization and changed-
sensor captures remain unfinished. The later recorded-ray investigation above
resolves the previously suspected in-view termination/invalid-return mechanisms.
No movement has been enabled. Earlier statements about pending replay repair
above describe the pre-execution diagnosis; this update records the limited repair.

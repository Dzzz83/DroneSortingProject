# Warehouse startup clearance investigation

## Latest interpretation — LiDAR housing model mismatch

After the ray diagnosis, the user supplied a Livox MID-360 product image showing
an optical dome above the main casing, with horizontal viewing around that casing.
The generic box behind our single emitting point does not represent that intended
360-degree aperture layout correctly. The 660/2,048 blocked-beam probe is valid for
our current simulator geometry; it is not a demonstrated limitation of the real
sensor. The image does not establish vertical FOV, near range, beam pattern, mass,
dimensions or precise internal origins. Our current 128x16/90-degree ideal grid
must not be described as calibrated MID-360 behavior.

Discussion identified correcting aperture/housing layout as the next candidate
work: keep casing mass and collision geometry, preserve genuine drone occlusion,
and rerun identical cases. Merely hiding the mesh cannot change physics raycasts;
ignoring housing would be an idealized diagnostic, not hardware fidelity. No model
fix, sensor-setting change or flight has been performed. Current user request is
handoff/documentation; await their next task before resuming experiments.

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

## Repair direction discussed; not implemented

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
permission was added. This handoff update performs no repair or new experiment.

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

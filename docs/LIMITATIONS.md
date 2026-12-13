# Fixed LiDAR and RGB-D sensing limitations

> This page records limitations of the preserved sensing workflows. The
> [current plan](PLAN.md) instead proposes ideal local collider occupancy and
> loaded A-to-B navigation first. That profile is not implemented or validated;
> its results will apply to ideal perception, not camera-based obstacle sensing.

Checked on 2026-12-06 against the current two-warehouse course. This records the
**one fixed top LiDAR + existing package RGB-D camera** experiment. Earlier depth
delivery passes used moving camera viewpoints and do not validate this layout.

## Result

Follow-up [front-only moving tests](verification.md#front-only-closed-loop-placement-experiments)
record controlled navigation passes with a single front range sensor and body
yaw, plus placement/additional-camera comparisons. The working prototype uses a
surveyed start and retained static evidence. Its loaded warehouse follow-up
travelled 79.34 m without reported contact, then reached the 540 s (nine-minute)
test limit while still progressing, 4.34 m short of the endpoint. It exceeded
the allowed time rather than stopping because of a collision. There were 114
sensor-data freshness holds; the processing bottleneck has not been isolated.
Endpoint arrival remains unverified, and autonomous pickup/drop was not tested.
Those results do not change
this production fixed-LiDAR baseline or establish full ROS delivery/real flight.
[Historical front-sensor study](plans/front-sensor-direct-executor-study.md) records the remaining work and ideal-sensor assumptions.

The sensors produce usable measurements, and combining them improves coverage.
**The tested arrangement does not yet provide enough observed free space for the
current full-envelope planner.** All 20 recorded cases held on
`start_envelope_not_observed_free`. A later explicitly requested 120-second live
delivery attempt also held before pickup; it did not complete delivery.
A subsequent eight-heading yaw study also failed the coverage gate. Timing fixes
are independent of this geometric limit; autonomous turning and a repeat mission
were therefore not implemented/run.
This is a result for the tested mounts, sampling and conservative planner, not
proof that every drone needs more sensors.

An unknown cell is a 25 cm cube without enough usable evidence to classify it as
free or occupied. The planner requires all cells intersecting the surrounding
vehicle/load clearance box, including its margin, to be free before moving. This
is a local full-volume check, not a requirement to see the whole warehouse.
The later count of 449 unknown cells measures missing clearance evidence; it is
not an obstacle count. Body yaw improves some views but leaves vertical FOV gaps
and self-occlusion, as the experiment below shows.

The fixtures cover eight route/handling positions, unloaded and with a physically
attached package, plus two small translated samples in each loading state. They
include a yaw change, the yard, the Warehouse B entrance and the drop approach.
These are controlled captures, not autonomous flights or a continuous moving scan
validation. A separate stationary ROS/Unity check tests live transport and ageing.

## Tested arrangement

- LiDAR optical origin: fixed Unity-local `(0, +0.85, 0)` m. The same body-relative
  origin/orientation is used for all directions. Profile: 360° azimuth, ±45°
  elevation, 32 uniformly spaced elevation channels, 512 azimuth samples,
  0.3–15 m range. Four instantaneous 90° sectors make a revolution.
- Package RGB-D camera: unchanged Unity-local `(0, -0.55, -0.60)` m, 55° downward
  tilt, 800 × 600 resolution, 110° vertical field of view. Camera-relative depth
  is transformed through the calibrated mount into the ROS warehouse frame.
- Full vehicle/load clearance and existing freshness limits remain enforced.
  The added housing is included in collision sweeps and the upper planner margin.

## Measured coverage gaps

At ROS root `(34, 55, 3)` in Warehouse A, after pickup:

| Navigation evidence | Unknown cells in the 2,352-cell clearance volume |
| --- | ---: |
| LiDAR only | 1,368 |
| Package-camera depth only | 1,948 |
| Both sensors | 1,012 |

Combined evidence contains no occupied cells in this particular volume, but its
unknown cells still prevent approval. Similar combined unknown counts were 905
at yard root `(42, 104, 3)` and 909 at drop-zone cruise root `(34, 119.5, 3)`.
Counts depend on grid alignment and do not equal a continuous visibility fraction.

- **Overhead coverage is incomplete.** The LiDAR's 360° specification applies
  horizontally. Its ±45° vertical scan does not observe the full column directly
  above the aircraft. The probe 1.25 m above the cruise-height root remained
  unknown in representative pickup and yard captures.
- **Body and load shadows remain.** In a 16,384-beam revolution at pickup,
  3,774 returns hit the drone itself. These rays stop there; they do not establish
  that space behind the drone is clear. Low side/rear probes also remained unknown.
- **The package reduces camera coverage without hiding all the floor.** At the
  pickup cruise pose the sampled external returns below ROS Z = 0.25 m decreased
  from 12,266 unloaded to 10,165 loaded. That height bin includes floor/pad surfaces;
  it is not semantic ground recognition. The central package and legs are visible
  in the RGB image. Visible floor elsewhere does not prove clearance directly
  beneath the gripper or around every side of the load.
- **A visible distance is not full-volume clearance.** Some low probes become
  free when camera depth is added, but the planner must check the entire inflated
  vehicle/load volume and the proposed movement. At the low release pose, floor
  or support evidence also occupies part of that inflated volume; precise package
  positioning remains a separate mission-controlled operation.

## Simulation and integration limits

- This is geometric range sensing. Uniform channel spacing and simple housing
  geometry are approximations, not an exact OS0 or other purchased device model.
  Material response, measurement noise and realistic rotating-propeller returns
  are not modeled. Invisible solid collision proxies still obstruct LiDAR rays.
- Each sector uses its actual acquisition timestamp/pose but samples that sector
  instantaneously. A continuously rotating scanner's per-beam motion distortion
  and hardware timing have not been validated.
- Sector scheduling is now capped at 10/s (2.5 complete revolutions/s), retaining
  all 32 × 512 beams across each revolution. The earlier 40-sector/s ceiling
  produced about 28 sectors/s and overloaded mapping under the RGB workload.
  The rate reduction bounds work; it does not model exact physical spin timing.
- Package perception remains approximately 2 Hz. Navigation depth now has a
  separate 5 Hz deadline and sends 200 × 150 original pixel selections rather
  than full images or additional RGB. This exactly matches the mapper's prior
  stride-four grid; it adds no visibility and cannot recover thin obstacles that
  fall between those sampled rays. Full-resolution readback still costs GPU time.
  The first overloaded post-split check still had 0.612 s p95 input age, so rate
  separation alone did not solve the worker bottleneck. Final timing evidence is
  recorded in [verification](verification.md#fixed-sensor-timing-and-yaw-gate--2026-12-06).
  Per-source acquisition timestamps remain independent, with the original 0.5 s
  freshness hold enforced. Good stationary timing does not prove moving or
  loaded-flight throughput.
- Camera self-return classification uses known vehicle-renderer bounding boxes.
  It conservatively suppresses candidate self endpoints while preserving ray
  termination and unknown shadows; it never fills those boxes with free space.
  Tight calibrated vehicle geometry is needed for a real hardware adapter.
- Unity supplies the drone's pose. Real localization, flight dynamics, hardware
  drivers, calibration, payload capacity, power and total sensor cost are outside
  this validation. There has been no real flight with this setup.

## Bounded live delivery attempt

On 2026-12-06, the rendered Editor ran the actual depth mission with dashboard,
detector, controller and a passive 120-second physical observer. The drone stayed
at ROS `(34,50,3)` while trying to reach pickup observation `(34,55,3)`.
No physical attachment, delivery or collision was observed in 114 physical samples.

Restricting analysis to active Play, planner records contained 230
`start_envelope_not_observed_free` holds and 299 `map_stale_observation` holds.
The original 231/396 totals also counted shutdown records.
Fresh clearance diagnostics eventually stabilized at 890 unknown, 1,266 free
and zero occupied cells out of 2,156. Unknown sample locations included
`(32.375,48.375,1.625)` and the same lower/rear region at higher Z. Thus the stall
occurred even with valid fresh sensor input; transport timing alone does not
explain it. The planner deliberately refuses movement when its starting vehicle
volume is not observed free. This is not evidence of a detected blocking obstacle.

The Unity log contained ten queue-full warnings during the captured attempt.
Sensor transport/freshness under the complete mission workload is an additional
issue to investigate alongside coverage. A subsequent mission failure,
`position_feedback_unavailable`, followed automatic Play shutdown at the time
bound; it did not cause the preceding stationary hold. ROS and detector were
stopped after capture; the Editor was left open outside Play.

Evidence: `delivery-attempt-1/` beneath the evidence directory below, including
`physical-observer.jsonl`, `observations.jsonl`, `summary.json`, dashboard snapshots,
`unity.log` and archived `ros-run/`. No sensor mounts or safety limits were changed
for the attempt, and no second delivery attempt was started.

## Body-yaw coverage experiment

The new fixture measured eight headings, 45° apart, at ROS `(34,50,3)`,
`(34,55,3)` and `(42,104,3)`, both unloaded and attached. These 48 static captures
retain real timestamps; a provisional 30°/s budget plus capture took 11.5–13.5 s
per heading sequence. They are fixture pose changes, not certified rotations.

| Pose / loading | Unknown after heading 0 | Unknown at final heading with normal ageing | Optimistic union without ageing |
| --- | ---: | ---: | ---: |
| Start, unloaded | 890 | 577 | 449 |
| Pickup cruise, unloaded | 813 | 515 | 404 |
| Yard entrance, unloaded | 681 | 417 | 350 |
| Start, loaded | 1,213 | 749 | 567 |
| Pickup cruise, loaded | 1,032 | 603 | 434 |
| Yard entrance, loaded | 925 | 423 | 348 |

The optimistic union is an evaluation upper bound, never production approval.
Yaw replay deliberately does not fill the old world-axis attached-package box:
that box is unsuitable for arbitrary yaw. These loaded counts therefore differ
from the earlier single-heading replay, which uses the legacy box.

At the unloaded start, the 449 optimistic remaining unknown cells classify by
voxel-centre diagnostic rays as 184 outside both FOV/minimum-range bounds,
194 self-occluded and 71 sampling/missing/pruned evidence. No whole unknown voxel
fits in one known vehicle box collider there. The initial loaded capture has only
eight whole-cell collision-solid candidates; filling those cannot resolve its
hundreds of external unknowns. Direct scene rays are evaluation only; centre-ray
labels are explanations, not a proof of full-cell observability. Pruned history
cannot distinguish previously expired cells from never observed cells.

A conservative all-yaw enclosing envelope also fails at the first heading:
1,352 unknown cells unloaded at the start. Its clearance cannot authorize the
first turn. Even an unchecked full scan would leave the optimistic gaps above,
so adding an autonomous yaw controller would not solve this tested arrangement.
The existing translation-only movement contract remains unchanged.

Evidence: `yaw-study-1/`, `yaw-study-1-summary.json` and
`yaw-study-1-unity.log` in the local evidence directory below. Geometry, mounts,
course targets, clearance margins and freshness limits were preserved.

## Decision before further changes

Keep these mounts as the measured baseline. Before changing them, compare:

1. Repositioning/tilting the existing camera or selecting a different fixed LiDAR
   orientation/profile: identify the blind region gained and the package or other
   coverage lost. Tilting the camera may compromise pickup alignment.
2. Adding a fixed sensor aimed at a demonstrated gap: state the extra coverage,
   mass, power and cost. Another sensor is not automatically the right solution.
3. Improving geometric classification or sampling where the hold comes from
   conservative map representation rather than a physically unobservable region.
   Do not shrink safety margins or treat unknown cells as free to force a pass.

Discuss the measured gaps before selecting one of these options. No additional
sensor, camera repositioning or warehouse redesign has been applied.

Evidence is retained locally under
`ROS1/build/fixed-sensor-verification/20261206/` (ignored by Git): `coverage-2/`
contains raw scans, RGB/depth, calibrated poses and `surfaces.svg` projections;
`coverage-2-summary.json` contains separate/combined replay and planner diagnostics.
The earlier `coverage-1` predates housing/self-return corrections and is diagnostic
history only. See [verification](verification.md) for live checks and test results.

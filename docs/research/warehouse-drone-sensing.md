# Sensing and sensor placement for warehouse package drones

## Answer and scope

The evidence supports experimenting with **sensor configurations and observation
behavior together**. Forward depth plus body yaw is a credible candidate; it has
research precedents. Published systems also use distributed cameras, elevated
3D LiDAR and short-range directional sensors. None establishes the sensor count
needed by this project's larger aircraft, rigid gripper and carried package.
Evaluate the complete pickup–transport–drop-off job under declared conditions.

Recommended initial comparison families are depth vision, 3D ranging, sparse
near-field ranging, and combinations of them. Include different mounts, angles
and counts without assuming that one family must fail before another is tested.
Research radar and event vision as further candidates for dynamic/degraded-view
questions; they need different simulation and processing paths from ideal depth.
These are engineering recommendations, not locally verified capabilities.

This investigation covers static and dynamic obstacles, real/research drone
layouts, manipulation visibility, active perception, timing, localization and
experiment design. The immediate implementation plan remains static-world first;
researching moving obstacles does not enable or validate dynamic avoidance.
No hardware purchase, dependency installation, code integration or flight test
was performed. Prices and a purchasing shortlist were not investigated.

## What the sensors must support

Judge sensing by the information needed for each action, including safe stopping
or aborting. Treat the following as experiment requirements:

| Job phase | Required information and important blind spots |
| --- | --- |
| Unloaded approach | Observable travel/turn corridor, body/rotor clearance and position estimate |
| Package observation/alignment | Package identity and grasp geometry, camera minimum range, gripper occlusion, neighboring objects |
| Descent and pickup | Clearance around the complete assembly, intended capture contact, fresh alignment and physical grasp confirmation |
| Lift and loaded travel | Changed collision shape/dynamics, package shadow, low obstacles, overhangs, turning and braking space |
| Lowering and release | Support surface, available placement space, nearby obstacles, detachment and stable physical placement |
| Withdrawal | Space clear of the released package and surroundings, with unloaded geometry restored |

**Localization and obstacle sensing are separate roles.** Position/attitude lets
measurements be registered, but does not establish free space. The Bitcraze Flow
deck illustrates the distinction: its optical flow measures ground-relative motion
and its ToF sensor measures ground distance. A range or depth map needs a separate
pose estimate. [Flow deck v2 datasheet](https://www.bitcraze.io/documentation/hardware/flow_deck_2/flow_deck_2-datasheet.pdf).

Count physical modules, sensing heads and roles separately. One stereo RGB-D module
contains multiple imagers; one multi-ranger board contains five range sensors.
Record navigation, grasp, placement and localization sensors, plus illuminators,
IMU, computation, power and mass. Holding a grasp camera fixed across trials is
acceptable if it remains in the reported complete-system count.
[Multi-ranger datasheet](https://www.bitcraze.io/documentation/hardware/multi_ranger_deck/multi_ranger_deck-datasheet.pdf),
[RealSense D455 components/specifications](https://www.realsenseai.com/products/real-sense-depth-camera-d455f/).

## Sensor families and their experimental value

The assessment column is a recommendation for this project. Specifications and
limitations in the other columns come from the linked sources; they are not a
common independent hardware benchmark.

| Family | Useful information | Material limitations to test | Assessment for this project |
| --- | --- | --- | --- |
| Monocular RGB/fisheye | Appearance, package recognition, image motion; multiple views/estimation can recover structure | A single image does not directly provide metric range; pose/depth estimation is additional work | Useful perception/localization channel; RGB-only ranging is a separate pipeline, not a replacement for metric depth. [RPG vision navigation](https://rpg.ifi.uzh.ch/research_mav.html) |
| Passive stereo depth | Dense depth from calibrated image correspondences | Low texture, repetitive patterns, lighting, occlusion and minimum disparity/range | Strong comparison baseline, including plain walls and repeated warehouse racks. [Luxonis stereo configuration](https://docs.luxonis.com/hardware/platform/depth/configuring-stereo-depth) |
| Active stereo depth | Stereo aided by projected IR texture | Projection can help plain surfaces but does not remove occlusion or near-range limits; illumination conditions matter | Compare passive and active validity, not just two different FOVs. [Luxonis depth methods](https://docs.luxonis.com/hardware/platform/features/depth), [D455](https://www.realsenseai.com/products/real-sense-depth-camera-d455f/) |
| Structured-light depth | Depth inferred using a projected pattern | Overlapping emitters can interfere; this differs from stereo with projected texture | Relevant alternate model when comparing active depth techniques; do not assume interference-free multi-camera operation. [Shake'n'Sense paper](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/shake27n27Sense.pdf) |
| Optical ToF depth camera | Active per-pixel ranging, useful without visual texture | Reflective/transparent surfaces, multipath, device interference and resolution/range tradeoffs | Worth comparing for near-field/low-texture coverage; requires its own validity/error model. [Luxonis ToF](https://docs.luxonis.com/hardware/platform/depth/ToF-depth), [multipath study](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/chr_mpi_cvpr_15.pdf) |
| 2D scanning LiDAR | Angular ranges within a scanning plane | A clear plane does not establish free volume above/below it; yaw alone keeps a level plane level | Useful sparse baseline or complementary view; challenge it with package-height hazards and overhangs. [Hokuyo UST-10LX](https://www.hokuyo-usa.com/products/lidar-sensors/ust-10lx) |
| 3D LiDAR / 3D range head | Spatial geometry across multiple elevations; some models offer full horizontal coverage | Finite vertical FOV, beam gaps, self-occlusion, scan timing and model-specific near range | Main comparison family against depth vision, including front-limited and surround coverage. [Ouster OS0 Rev7](https://docs.ouster.com/sensor-docs/hardware/os0-overview) |
| Single-zone / multizone ToF rangefinder | Short-range distances in a few directions/zones | Sparse measurements; range/FOV depend on reflectance, light and configuration | Useful for a measured package/side/up/down blind spot; not automatically dense 3D free-space evidence. [ST VL53L5CX Rev13](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf) |
| Ultrasonic | Acoustic range, complementary to optical sensing | Surface response, off-axis targets, mechanical noise and sensor-to-sensor interference | Secondary candidate for a specific near-field question; measure behavior with motors running. [MaxBotix troubleshooting](https://maxbotix.com/pages/maxsonar-troubleshooting-guide), [multiple-sensor operation](https://maxbotix.com/pages/sensor-selection-set-up-and-troubleshooting-overview) |
| mmWave radar | Range, angle and Doppler motion information; TI documents 3D object/people tracking | Must test angular separation, clutter, false detections and ego-motion; no basis here for treating output as dense optical depth | Valuable dynamic/degraded-visibility research branch, with radar-specific detection/tracking. [TI drone applications](https://www.ti.com/en-us/applications/industrial/aerospace-defense/drones-uas), [area-scanner reference design](https://www.ti.com/tool/TIDEP-01010) |
| Event camera | Asynchronous brightness changes and low-latency motion cues | Different output/algorithms; brightness change is not direct metric depth or a complete static map | Optional fast-dynamic-obstacle branch; preserve a separate static-geometry solution. [Event vision survey](https://rpg.ifi.uzh.ch/docs/EventVisionSurvey.pdf), [event avoidance](https://rpg.ifi.uzh.ch/research_mav.html) |

### Specification details that can change the conclusion

- The inspected D455 page gives 87° × 58° depth FOV, an ideal 0.6–6 m range and
  approximately 0.52 m minimum depth at maximum resolution. Minimum usable distance,
  mode and actual intrinsics matter during grasping; the manufacturer's maximum
  frame rate is not this project's ROS/rendering throughput.
  [D455 specification](https://www.realsenseai.com/products/real-sense-depth-camera-d455f/).
- ST's VL53L5CX datasheet supports 4×4/8×8 zones, but its range tables vary with
  zone, reflectance, light and integration time. Treating every zone as a perfect
  4 m ray would overstate coverage. Use the mode-specific tables, not only the
  headline range. [Datasheet pp. 4, 21–24](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf).
- OS0 revisions differ. Rev7 documentation offers different beam counts and
  spacings; an older Rev D datasheet specifies 360° horizontal × 90° vertical FOV
  and a 0.3 m minimum range. These identify example models, not one timeless OS0
  specification. Record revision and beam calibration. Horizontal 360° coverage
  is not spherical coverage. [Rev7 manual](https://docs.ouster.com/sensor-docs/hardware/os0-overview),
  [Rev D/v2.5 datasheet](https://data.ouster.io/downloads/datasheets/datasheet-revd-v2p5-os0.pdf).

For all families, distinguish measured free space, measured surfaces, invalid
returns and unobserved space. A missing optical return can be a sensing failure;
it does not automatically establish an empty ray to maximum range. This is a
required experiment contract, not a claim that every device uses the same encoding.

## LiDAR scanning, ray gaps and current project suitability

Substantive recheck: **2026-12-12**, after the vertical density experiment. This
section answers how scanning works and which sensor families remain credible for
our static warehouse drone with a rigidly carried package. It is research and
source inspection, not implementation, a hardware purchase recommendation or a
new physical acceptance result.

### What a LiDAR measurement establishes

Pulsed time-of-flight LiDAR emits light, measures the round-trip delay of a return,
and calculates range as `distance = speed_of_light × delay / 2`. The measured
range and calibrated direction locate a surface point. Other LiDAR technologies
exist; this describes the pulsed ranging principle relevant here.
[NOAA explanation](https://oceanservice.noaa.gov/geodesy/lidar.html).

Range accuracy, angular sample spacing, field of view and revisit time are
separate quantities. A precise distance to one object does not establish that a
thin object between measurement directions was detected. A finite laser footprint
is also not proof that its entire cross-section is empty before the reported
return: partial hits and return selection need device-specific treatment. Our
conservative mapper's measured-line rule is a policy, not a model of a continuously
filled laser sheet. Keep invalid/missing returns distinct from measured free space.
Ouster documents zero range for no detection; Livox warns that close thin/dark
objects may be unreliable. These semantics preclude treating every missing real
return as a clear maximum-range ray without a justified model.
[Ouster firmware 3.2 range format](https://docs.ouster.com/sensor-docs/firmware/3.2/lidar-data),
[Livox limits and specification notes](https://www.livoxtech.com/mid-360/specs).

### A horizontal sweep still has discrete samples

A rotating scanner traverses azimuth while recording discrete measurements. It
does not measure every intervening angle. Ouster firmware 3.2 documents scans with
finite column counts and per-column timestamps, plus 32/64/128 channels; its mode
tables include 512×10, 1024×10 and 2048×10. Repeated sweeps can revisit approximately
the same angular locations. Rotation alone does not imply intentional interlacing
or guarantee that all persistent gaps disappear. A fixed angular grid can therefore
be a useful simplified spinning-scanner model; repetition alone does not prove a
bug. Timing, calibrated beam angles and spacing determine its fidelity.
[Ouster firmware 3.2 data and modes](https://docs.ouster.com/sensor-docs/firmware/3.2/lidar-data).

Livox MID-360 is a different case. Its April 2024 v1.2 manual describes
non-repetitive scanning and increasing coverage with integration time, showing
0.1/0.2/0.5/1-second examples. Its manufacturer-defined illuminated-FOV coverage
approaches 70% at 0.5 seconds, not guaranteed complete coverage. That metric is
not our required-free-voxel fraction or an independent obstacle-detection benchmark.
The manual also describes average angular gaps; accumulation reduces them rather
than making every point continuously observed.
[MID-360 manual, printed pp. 3–4](https://terra-1-g.djicdn.com/851d20f7b9f64838a34cd02351370894/Livox/Livox_Mid-360_User_Manual_EN.pdf#page=5).

A scan is acquired over time. Correct moving-drone registration needs acquisition
poses at the relevant measurement times; treating a whole real scan as simultaneous
can distort geometry. Ouster's column timestamps and SDK staggered representation
make this temporal structure explicit. Densifying a stationary static scene for
one second does not establish one-second-old evidence is suitable for a moving
or changing scene. The existing [freshness report](sensing-freshness-budget.md)
couples observation age, clearance and stopping; its contracts remain unchanged.
[Ouster SDK 0.15.0](https://docs.ouster.com/sdk-docs/0.15.0/python/api/core.html),
[PX4 v1.16 delay handling](https://docs.px4.io/v1.16/en/computer_vision/collision_prevention#delay-tuning).

### What our current model represents

Source inspection confirms that `StudySensorRig.Beam` depends only on head
configuration, row and column. Each acquisition casts the full grid using one
physics snapshot/stamp. It has no per-beam scan phase, calibrated hardware beam
angles, real return-intensity/noise behavior or scan-time motion distortion.
It is a generic instantaneous ideal range grid, not a validated Ouster or Livox.
[Beam and acquisition implementation](../../Unity/Assets/Scripts/Sensors/StudySensorRig.cs),
[current candidate configuration](../../ROS1/package/config/sensor_study/warehouse-three-lidar-housing-v1.json).

Our 128 columns across 360° give 2.8125° horizontal spacing; 16 uniformly spaced
layers across 90° give 5.625° vertical spacing. For two ideal directions separated
by angle `a`, equal-range endpoints are separated by `2 × range × sin(a/2)`.
These calculations are illustrative centre spacings, not guaranteed missed-object
sizes, physical beam widths or exact voxel-traversal predictions:

| Ideal sampling example | Angular spacing | Endpoint spacing at 2 m | At 5 m |
| --- | ---: | ---: | ---: |
| Current 128 horizontal columns, near horizontal | 2.8125° | 9.8 cm | 24.5 cm |
| Current 16 vertical layers | 5.625° | 19.6 cm | 49.1 cm |
| Illustrative 1024 horizontal columns, near horizontal | 0.3516° | 1.2 cm | 3.1 cm |

Increasing vertical density alone leaves the coarse horizontal spacing unchanged.
For MID-360, current manufacturer specifications list 200,000 first-return points/s,
10 Hz typical output, vertical FOV −7° to +52°, 265 g and 6.5 W average. Our 128×16
head has only 2,048 rays/acquisition, nominally 20,480/s if 10 Hz were achieved,
90° symmetric vertical FOV and an assumed 150 g mass. Point rate is not a uniform
angular resolution or guaranteed return count. Neither the geometry nor the
sampling/mass assumptions reproduce MID-360, and rotating its mount transforms
its actual asymmetric FOV. Exact timing/pattern and aperture geometry still need
calibration or representative recorded data.
[Livox specifications](https://www.livoxtech.com/mid-360/specs).

The [completed 16/32 study](../verification.md#vertical-lidar-density-study--2026-12-12)
establishes coverage/cost for that generic model and this implementation. It does
not establish that a real 32-channel LiDAR is too slow or that LiDAR is unsuitable.
The simulation's synchronous raycasts, transport, mapping and CPU inference are
not hardware laser acquisition. Conversely, adopting a real scanner's much larger
point budget could require substantial simulator/mapper work; fidelity does not
automatically cure the measured freshness failures. The study's recommendation
against promoting its 32-layer configuration remains valid for that workload.

### Which sensing approach fits this drone?

The following is an engineering assessment based on the sources and local
constraints, not a new comparative flight benchmark:

| Approach | Potential role in this project | Main condition or unresolved weakness |
| --- | --- | --- |
| Calibrated 3D LiDAR plus existing RGB/package depth | Credible main navigation/geometry candidate, including broad surrounding views | Finite vertical/near coverage and package/body shadows require mount assessment; point timing, return validity and compute budget must be represented |
| Distributed stereo/active-stereo RGB-D views | Credible alternative for dense local geometry and manipulation views | Requires overlap/calibration and usable texture/illumination; invalid depth, near limits and inference/matching cost remain |
| ToF depth camera or directional range heads | Complementary lower/side/near-field sensing where another head is obstructed | ToF has reflectance/multipath/interference limits; sparse zone sensors do not automatically prove full-volume clearance |
| One 2D LiDAR alone | Useful planar baseline or complementary direction | A plane cannot establish clearance above/below it for rotors and the rigid package |

Luxonis documents stereo matching, invalid depth and near-range configuration;
its ToF comparison lists texture/occlusion limitations for stereo and reflective,
transparent, interference and multipath issues for ToF. A depth image also has
finite pixels and holes; it does not provide mathematically gap-free coverage.
[Luxonis stereo](https://docs.luxonis.com/hardware/platform/depth/configuring-stereo-depth),
[Luxonis ToF](https://docs.luxonis.com/hardware/platform/depth/ToF-depth).

Both main families have aerial precedents: Flyability describes LiDAR plus VIO on
its indoor inspection drone, while Skydio specifies six top/bottom navigation
cameras. These are vendor-described architectures, not independent proof that
either solves our rigid-load pickup/delivery job or is superior on common tests.
[Flyability Elios 3](https://www.flyability.com/elios-3),
[Skydio X10 navigation cameras](https://www.skydio.com/x10/technical-specs).

### Recommendation and evidence required before selection

Latest user clarification: the acceptance target is a full delivery in the actual
TwoWarehouseDelivery Unity scene. Cell size need only provide enough detail for
reliable obstacle avoidance and usable passages; 10 cm is not a validated design
requirement. Sensor fidelity and map resolution must be evaluated together, then
judged through recognition, actual pickup, loaded travel, placement and withdrawal.
The completed density study evaluated both 10/25 cm grids, but did not select
a mission resolution or demonstrate full delivery. See [mission acceptance](../PLAN.md#mission-acceptance-for-follow-up-work).

The user's subsequent decision selects **surround RGB-D in place of LiDAR** for
the simulated delivery task. Add drone-mounted sensors, preferably RGB-D cameras,
to cover blind views and observe around body/gear/load occlusion. Determine the
layout and clearance-cell size through course coverage, performance and full
delivery checks. Real-camera material/texture limitations and hardware selection
are out of scope for now. Preserve the package-recognition view. This is a chosen
engineering direction, not a demonstrated performance gain or completed migration;
see [the current plan](../PLAN.md#agreed-direction-for-the-long-running-task).
The broader sensor-family comparison above remains research background.

For any future LiDAR work outside the selected RGB-D direction, specify a candidate's actual angular
sampling over the permitted time window, minimum target size and distance, near
and vertical coverage, mount/load occlusion, and full processing/stop budget.
Use representative recorded point clouds/official timing or an explicitly bounded
physical model. Validate smallest relevant posts/rack edges, high/low obstacles,
dark/glossy/transparent challenges and loaded/unloaded boundary poses. Test the
whole swept assembly, not just point-cloud appearance or total free-cell count.
Sensor scan motion and safely admitted aircraft motion are distinct; do not rotate
the aircraft through unknown space to obtain initial evidence.

A defensible simulated model need not reproduce every photon, but must represent
the sampling, time, range and failure mechanisms material to the task and state
what it omits. Keep unknown-space blocking, endpoint reserve and physical shadows;
do not add arbitrary angular offsets, cone filling or free-volume exemptions just
to obtain clearance. No new scan algorithm, configuration or acceptance change
was implemented by this research. The later RGB-D direction is recorded separately
above; its implementation and mission acceptance remain pending.

## How other drones place their sensors

These examples establish documented layouts and purposes. They do not demonstrate
safe warehouse package handling with our vehicle or establish a minimum count.

| System / inspected evidence | Documented arrangement | Lesson and qualification |
| --- | --- | --- |
| DJI Mavic 3 Enterprise, 2025 manual pp. 14–15 | Separate upward/downward camera pairs plus four cameras serving forward/backward/lateral vision; infrared sensing underneath | Distribute views around maneuver directions and support downward positioning. The manual lists texture, lighting, reflective/transparent and moving-object limitations. Omnidirectional marketing is not an unconditional guarantee. [User manual](https://dl.djicdn.com/downloads/DJI_Mavic_3_Enterprise/20250916/DJI_Mavic_3_Enterprise_Series_User_Manual_EN.pdf#page=14) |
| Skydio X10, inspected 2026 Cayley manual pp. 19, 22 and safety section | Three top and three bottom navigation cameras; also a ToF sensor; navigation cameras are distinct from the mission sensor package | Overlapping distributed views reduce dependence on body scanning. **The same manual says obstacle avoidance is for stationary obstacles and moving objects may not be avoided.** This directly limits inference from sensor count. [Operator manual](https://support.skydio.com/hc/article_attachments/48924056567067) |
| Flyability Elios 3, manual v1.3 pp. 6–8, 20–21 | Drone-mounted Ouster OS0-32 assembly plus three optical stabilization sensors and inspection sensing | LiDAR and visual stabilization have complementary roles; mapping/inspection and collision-tolerant design are different from collision-free package delivery. Do not assume the newer optional surveying payload matches this older configuration. [Manual](https://www.flyability.com/hubfs/Knowledge%20Base%20Files/Documents/Manuals/E3%20and%20equipments/Elios%203%20User%20Manual%20v1.3.pdf) |
| Bitcraze Crazyflie with Multi-ranger and Flow decks | Top deck has front/back/left/right/up ToF sensors; bottom Flow deck measures floor range and optical flow | Small directional sensors can complement motion estimation. Five directions are sparse observations, not continuous volumetric coverage; this microdrone differs greatly in scale/load. [Multi-ranger](https://www.bitcraze.io/documentation/hardware/multi_ranger_deck/multi_ranger_deck-datasheet.pdf), [Flow](https://www.bitcraze.io/documentation/hardware/flow_deck_2/flow_deck_2-datasheet.pdf) |
| PANTHER research platform | Authors report IMU, forward depth camera and downward monocular camera | A limited front view can participate in dynamic avoidance when pose, tracking and perception-aware motion are supplied. This is not one sensor overall or a package-handling result. Layout is supported by the abstract; full published PDF was inaccessible in this investigation. [Paper record](https://arxiv.org/abs/2103.06372), [published-version record](https://dspace.mit.edu/entities/publication/40bcea9b-ae7e-475f-bc00-fb9a4446a95b) |
| Onboard aerial-grasping research, Ubellacker et al., 2024 | Downward-facing D455 target perception and T265 visual-inertial estimation, with a soft underslung gripper | The paper explicitly handles fingers occluding camera views. It separates target pose estimation from vehicle pose estimation. Its soft gripper and targets differ from ours; moving-target demonstrations used motion capture. [Paper, system overview and methods](https://www.nature.com/articles/s44182-024-00012-1) |

Warehouse deployments also need careful interpretation: Maersk's 2023 account of
Verity describes pallet/barcode inventory imaging using onboard cameras. It does
not disclose enough navigation layout detail to copy, and inventory inspection
does not demonstrate grasping and carrying packages.
[Maersk deployment account](https://www.maersk.com/news/articles/2023/01/30/maersk-north-america-taps-technology-solution-from-verity-for-warehouse-inventory-management).

An elevated sensor is not inherently invalid: documented aircraft use distributed
or elevated mounts. For this experiment, the question is whether the mount is
physically attached, mechanically plausible, modeled in collision/dynamics, and
retains real body/package occlusion. A camera relocated through world-space scan
positions without a physical mechanism does not meet that requirement.

## Navigation and dynamic-obstacle research that matters here

### Active observation and safe progress with a partial map

**RAPTOR** couples perception-aware path refinement with yaw planning to obtain
useful information about unknown space. Its full paper describes a D435-equipped
quadrotor, onboard estimation/mapping/control and comparisons with heading tied
to velocity. This supports experimenting with deliberate looking rather than
requiring all-around instantaneous sensing. Its replanner and vehicle experiments
do not validate our carried geometry or prove that downward-only yaw covers every
necessary volume. [Paper, sections VI–VIII](https://arxiv.org/pdf/2007.03465).

**FASTER** maintains a committed trajectory with a safe backup in known free
space while also planning more optimistically. Its full manuscript's safety
assumption explicitly includes a noise-free map and static world; it uses a
spherical vehicle model in the cited comparisons. Borrow the stopping/backup
principle, not an unconditional guarantee for noisy sensing, moving people or an
offset rigid package. This research does not justify relaxing our unknown-space
or freshness rules. [Full manuscript, sections III-F and IV-C](https://ar5iv.labs.arxiv.org/html/2001.04420).

### A moving obstacle needs a time-dependent treatment

**PANTHER** jointly considers motion and keeping dynamic obstacles in view while
reducing blur for tracking. Its abstract supports those objectives, and its
repository documents Noetic testing; neither is a local integration result.
Detailed implementation/evaluation claims were not reconstructed from the
inaccessible full paper. [Paper abstract](https://arxiv.org/abs/2103.06372),
[repository and dependencies](https://github.com/mit-acl/panther).

**RAST** uses a particle-based dynamic map and predicted risk corridors, including
sensing/localization uncertainty. Its real tests use a D455 and initially
OptiTrack pose, with further onboard T265 tests noted. The reported 43-test result
is 0.67 success, 0.12 freezing, 0.12 static collision and 0.09 dynamic collision
rates. These author-reported outcomes are useful contrary evidence to claims
that sensing plus prediction automatically solves dynamic safety; they are not
a benchmark against our project. [Full paper, sections III–V](https://autonomousrobots.nl/assets/files/publications/23-chen-ral.pdf).

**Falanga et al.** demonstrate low-latency event-based dynamic avoidance; the lab
describes asynchronous event processing rather than conventional image algorithms.
The related 2019 paper analyzes sensing latency together with range and actuator
limits under simplifying assumptions. These motivate measuring end-to-end delay
and evasive capability. They do not establish full static mapping, warehouse
mission completion or load clearance.
[2020 author project description](https://rpg.ifi.uzh.ch/research_mav.html),
[2019 full latency analysis, assumptions in section I-C](https://rpg.ifi.uzh.ch/docs/RAL19_Falanga.pdf).

For our later dynamic stage, the engineering implications are:

- Compensate for the drone's own motion before inferring obstacle motion. With
  radar, Doppler measures a radial component; sideways crossing motion still needs
  tracking/prediction. Detection and tracking success must be measured separately.
- Associate repeated observations or use a dynamic occupancy representation, then
  predict possible occupied space over the maneuver/abort horizon. Include missed
  detections, uncertain velocity and reappearance from occlusion.
- A space observed clear during an earlier turn may later contain a person or
  forklift. Revisit time becomes a design variable. More simultaneous views may
  reduce blind intervals even when a single turning view passes static trials.
- Stopping protects against a static wall when the corridor is clear. A moving
  object can still hit a stopped drone; assess a feasible avoidance/retreat option
  and state the bounded obstacle-motion assumptions.

These implications are recommendations derived from the cited methods, not a
proposal to implement a new dynamic planner during the current static study.

## The downward-tilted front-camera hypothesis

Tilting down can put the ground and low obstacles into view, which may improve
package-height observations. It also trades away distant or high coverage.
Yaw changes azimuth; it cannot correct a vertical blind region of a fixed tilt.
Test ground, low obstacles, upper body/rotors and ceiling clearance together.

For an ideal point camera over a flat floor, let actual camera height be `h` and
the optical axis be tilted `theta` below horizontal. Its central ray reaches the
floor after slant distance `h / sin(theta)`, at horizontal distance
`h / tan(theta)`. This is geometric analysis, not a device measurement:

| Downward tilt | Central-ray floor distance at h = 3 m | Horizontal floor distance |
| --- | --- | --- |
| 15° | 11.59 m | 11.20 m |
| 30° | 6.00 m | 5.20 m |
| 45° | 4.24 m | 3.00 m |
| 60° | 3.46 m | 1.73 m |

Thus a nominal 6 m model may have no central-ray ground return at 15°, while 30°
is already at that boundary. Other pixels have other angles and ranges. Optical
depth and Euclidean ray distance differ off-axis. Use actual acquisition attitude,
intrinsics and valid-range semantics, including tilt during acceleration/braking.
The existing 848×480/87° horizontal pinhole profile has about 56.5° vertical FOV;
at 45° down its highest ray is still about 16.7° below level when the body is level.
This is not the complete vertical FOV of every physical D455 mode.

Seeing the floor through a ray establishes neither that neighboring rays are
clear nor that a high object is absent. Nor does viewing one side of a carried
package establish the far-side clearance. Maintain the full body/rotor/gripper/load
swept geometry, including intermediate turns, intended contact exceptions and
post-release withdrawal. These are project safety requirements.

## Additional research topics to include in the experiments

| Topic | Why it can change the answer | Focused test / record |
| --- | --- | --- |
| Spatial and temporal calibration | Correct geometry with the wrong pose/time corrupts fused evidence | Wall/floor checks during yaw/pitch/roll; actual acquisition pose, per-source timestamp and reset identity. Kalibr explicitly calibrates spatial and temporal camera–IMU parameters. [Documentation](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration) |
| Surface and lighting effects | Ideal visibility may not produce valid real measurements | Plain/repetitive walls, dim lighting, dark wrap, shiny racks, clear wrap and glass. Stereo/ToF limitations are documented; do not assign unsupported exact failure probabilities. [Stereo](https://docs.luxonis.com/hardware/platform/depth/configuring-stereo-depth), [ToF](https://docs.luxonis.com/hardware/platform/depth/ToF-depth) |
| Multi-sensor interference | Adding emitters may change validity and latency | Overlapping views, simultaneous versus scheduled acquisitions and resulting age; structured-light interference has direct experimental evidence. [Study](https://www.microsoft.com/en-us/research/wp-content/uploads/2016/02/shake27n27Sense.pdf) |
| Thin objects and angular sampling | A geometric object may fall between pixels/beams | Posts, shelf edges, wires/mesh at varied sub-pixel positions and distances; evaluate the complete perception-to-map path rather than a single favorable ray hit |
| Gripper/load visibility | Approach, grasp and carry have different occlusion | Phase-specific views and retained target confidence; the soft-drone study explicitly considers camera blockage by fingers. [Manipulation paper](https://www.nature.com/articles/s44182-024-00012-1) |
| Localization error | A locally correct observation can be inserted at the wrong world pose | Keep perfect-pose results labeled, then introduce declared pose/time offsets; RAST's tests show localization uncertainty matters. [RAST](https://autonomousrobots.nl/assets/files/publications/23-chen-ral.pdf) |
| Revisit and processing time | Nominal FOV union hides sequential-scan blind intervals and stale evidence | Age distribution, maximum unseen interval by direction, acquisition-to-command latency, render/processing load, stop and observation-turn time |
| Algorithm versus sensing failure | A sensor layout can be blamed for a route or geometry-model failure | Replay identical observations with fixed policy/settings; classify occupied, unknown, stale, routing, dynamics and contact failures separately |

Test-design rows without citations are engineering proposals, not
claims of a published validation protocol. Existing independent physical observers
remain evaluators; they must not supply obstacle geometry to navigation.

## Recommended comparison structure for this project

### Candidate families

The following defines useful experiment branches, not selected hardware or a
fixed progression of one sensor, then two. The number of sensors remains a variable.

| Family | Candidate configurations | Main question |
| --- | --- | --- |
| Depth vision | Front level/downward cameras; raised/lowered/lateral mounts; multiple complementary depth views; passive/active/ToF models when separately validated | Can usable depth cover travel and manipulation, and how much turning is needed? |
| 3D ranging | Forward limited-FOV head; body-mounted horizontal-surround LiDAR; different elevation patterns and mount poses | Does changing type/coverage remove the gap without creating load or overhead shadows? |
| Sparse near-field ranging | Directional or multizone ToF; 2D scan plane; selected ultrasonic branch | Can measured local blind spots be covered efficiently, and what remains unobserved? |
| Combined systems | Depth + ranging; 3D LiDAR + task camera; same-type overlapping views; near-field supplements with shared perception sensors counted | Which channels contribute to whole-job performance, and what cost/latency do they add? |
| Dynamic/degraded-view follow-up | Radar + geometric/appearance sensors; event vision + static mapping; more simultaneous views versus turning | Which tracking, revisit or illumination limitation warrants the extra modality? |

Keep a bounded staged matrix with isolated changes and targeted combinations.
Record why candidates were retained or rejected and use sensor-removal tests on
promising combinations. Continue comparisons beyond the first success. Compare
completion, safety, speed, observation cost and computation, not sensor count alone.

### Separate ideal geometry from sensor realism

The current [RgbDepthCapture](../../Unity/Assets/Scripts/Sensors/RgbDepthCapture.cs)
reads rendered optical depth; it does not perform stereo matching or simulate
ToF light transport. [FixedLidar](../../Unity/Assets/Scripts/Sensors/FixedLidar.cs)
uses calibrated geometric rays with ideal hit/clear/self states, a fixed mount and
instantaneous sectors. [fixed_sensors.py](../../ROS1/package/python/drone_sorting/mapping/fixed_sensors.py)
validates that specific beam/mount profile. The earlier moving trial's ideal range
heads and direct motion are a separate workflow. These are source-inspected facts.

Use three clearly labeled levels:

1. **Ideal geometric feasibility:** correct physical mounting, FOV, self/package
   occlusion, sampling and acquisition timing. Conclusions concern that ideal model.
2. **Sensor-model stress tests:** validated or explicitly assumed dropout, range
   errors, surface effects, blur/latency and interference. Record the basis and
   sensitivity of each model; a generic random-noise slider is not hardware validation.
3. **Hardware-informed validation:** when data is available, compare real device
   measurements/modes with simulation on the relevant scenes. Until then leave
   hardware sufficiency unresolved.

A passive and active stereo label on the same perfect depth renderer cannot
answer whether IR texture solves a low-texture failure. Likewise, radar cannot be
evaluated by relabeling optical rays. Mark such comparisons unsupported until
their observation models exist. No new simulator or upstream planner is required
merely to document this limitation.

### Acceptance and useful measurements

Start with calibrated captures, then bounded physics flight, loaded obstacle
courses and complete pickup–transport–drop-off missions. Preserve the existing
physics readiness gates and production movement/freshness contracts in
[the plan](https://github.com/Dzzz83/DroneSortingProject/blob/b73021d03c89b1c15eeaf442f1bdcd3e4380ea5e/docs/PLAN.md#planned-next-study-sensor-types-mounts-and-combinations).

For static screening, an illustrative one-dimensional requirement is
`usable clear distance >= v * T + measured stopping distance + margin`, where
`T` bounds the relevant sensing/processing/command-loss delay without double
counting it. Apply the check to the entire assembly's swept volume. This relation
is an engineering screening aid, not a certified bound or an instruction to use
constant setpoint deceleration instead of measured dynamics.

For every configuration report:

- Total modules/heads, roles, mounts, model/revision, mass/power assumptions,
  intrinsics/beam pattern, range, rates and required input health.
- Usable clearance for each maneuver and mission phase, not total free voxel count.
- Contact and minimum separation by aircraft/rotor/gripper/load; phase transitions,
  real attachment, release and stable placement; all failures and safe holds.
- Sensing age, maximum revisit gap, acquisition-to-control latency, braking/abort
  distance/time, scan/turn time, real-time factor and computational load.
- Complete-job success and phase-specific success on paired obstacle/package
  placements; preserve failed trials and test held-out placements. Three repeats
  are an initial repeatability check, not a reliability guarantee.

Dynamic work needs additional crossing, approaching, following and occlusion-entry
scenarios, including appearance while the drone looks elsewhere. Measure missed
detections, tracking loss, prediction uncertainty and time to first usable avoidance
decision. Use ground-truth actors only for evaluation. Do not extend a static
surveyed-start/free-space prior to a moving world without new justification.

## Uncertainty, source quality and research limits

- Manufacturer documentation establishes claimed specifications/layouts and stated
  limitations; it is not an independent comparison under warehouse conditions.
  Research experiments establish reported outcomes for their own platform and task.
  No independent replication of those complete systems was established here.
- FASTER's inspected full text, RAPTOR's paper and RAST's paper provided methods
  and limitations. PANTHER's abstract/repository and MIT publication record were
  accessible, but repeated attempts to retrieve its full published PDF failed.
  The 2020 event-avoidance full paper was inaccessible; the author project account,
  survey and related 2019 full paper support the limited claims used here.
- The aerial-grasping article's system/methods text was returned by web search;
  direct page/PDF retrieval failed. No uninspected supplementary data or code is
  claimed as reviewed. Its onboard static-target and motion-capture moving-target
  results must remain distinct.
- No inspected example demonstrates our complete rigid-load warehouse job. The
  gripper study uses a different soft mechanism; suspended-payload research cannot
  silently substitute for our rigid-joint load. Final count/type/placement remains
  an experimental question.
- This is a focused selection of useful established work and current reachable
  documentation, not an exhaustive survey of all papers through 2026. Newer
  products or headline demonstrations do not by themselves resolve these gaps.

## Sources and research metadata

Sources are linked at the relevant claims. The core methodological references are
RAPTOR (active perception), FASTER (static-world backup trajectories), RAST
(dynamic uncertainty), the Falanga latency/event work, and Ubellacker et al.
(manipulation visibility). DJI, Skydio, Flyability and Bitcraze manuals provide
layout examples; RealSense, Luxonis, ST, Ouster, Hokuyo, TI and MaxBotix provide
modality/specification detail. Kalibr provides calibration guidance. Maersk's
account bounds what the warehouse deployment example actually establishes.

Initially researched: **2026-12-09**. Last substantive recheck: **2026-12-12**
for LiDAR scan semantics, model fidelity and sensor-family suitability. Original
external sources were inspected on the initial date;
older paper/specification dates are preserved where they affect interpretation.
Local context: Unity 6000.6.0f1, ROS 1 Noetic, assumed 4 kg aircraft and 1 kg rigidly
attached package. Documentation/source inspection only; no new runtime result.

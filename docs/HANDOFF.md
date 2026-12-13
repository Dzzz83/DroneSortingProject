# Handoff — obstacle avoidance with ideal local occupancy

## Current checkpoint — 2026-12-13

The user selected a simpler project scope. **Documentation rewritten; runtime
implementation has not started.** Follow [PLAN](PLAN.md). Do not automatically
resume the camera-clearance access trial or sensor optimization.

The immediate goal is loaded autonomous navigation from warehouse A to B in
`TwoWarehouseDelivery`, with a real package attached by fixture setup before the
trial. Pickup and drop-off are excluded from this first milestone. The later full
mission discovers the package from a known pickup-area hover point using downward
RGB-D/YOLO, picks it up, carries it, places it in B and withdraws.

## Decisions to preserve

- Unity provides an ideal, collider-derived local free/occupied grid. This profile
  deliberately permits local scene-derived obstacle observations, including behind
  walls. It does not use obstacle cameras, LiDAR or sensor coverage reconstruction.
- Starting grid: 8 × 8 × 6 m, 0.25 m cells, 32 × 32 × 24 cells, requested 10 Hz.
  These are agreed starting settings, not measured or accepted performance.
  ROS coordinates are `(Unity x, Unity z, Unity y)` metres, Z up.
- ROS owns map/search, obstacle avoidance, mission decisions and the sole movement
  publisher. Unity owns occupancy acquisition, execution, collision checks and
  package mechanics. No Unity-generated route or diagnostic waypoints.
- Keep kinematic fixed-heading, axial movement initially. Check the whole loaded
  stopping envelope and retain STOP/reset/expiry/feedback safeguards. Outside the
  fresh local grid is not movement-authorized free space. Memory aids route search.
- Exclude the owned assembly and attached package from occupancy. Resting/released
  packages remain obstacles. Retain conservative rectangular geometry and margin.
- Later pickup: ROS knows the pickup area, not the package position. YOLO identifies
  the package; matching camera depth supplies precise localization. Occupancy cells
  are for clearance, not precision grasp depth. Begin with visibility from hover;
  search patterns are deferred. Keep physical acknowledgements and scoped contact.
- Preserve all existing workflows and historical evidence. Force-driven integration
  and dynamic-obstacle evaluation come later. Do not modify reusable planning skills.

## Next implementation work, when requested

Start at PLAN stage 1: validate the actual loaded fixture/start and feasible transit
height, freeze the snapshot contract and arrival/stop criteria, then add the Unity
publisher and ROS adapter in an opt-in profile. No new launch command or topic
schema is implemented yet. Existing `kinematic_surround.launch` still selects the
camera trial and is not the new profile. Its Unity rig currently rejects loads.
See [architecture](architecture.md#ideal-local-occupancy-profile--proposed) and
[operations](operations.md#ideal-occupancy-navigation--planned).

## Existing evidence and workspace

The former eight-camera approach stopped after 2.30 m at unknown cell
(131,216,9); the subsequent 8.91 cm shortening result is offline only. Those
results do not validate the new occupancy design. Retain [directional results](verification.md#directional-clearance-results)
and [historical handoff](historical-kinematic-handoff.md). Earlier LiDAR/camera
repairs and studies remain in [historical sensor handoff](historical-sensor-handoff.md).

Branch `experiment/front-side-sensors`, HEAD
`e5df72f13aff64994e8fe34e2c256fa9a74f18b6` at this checkpoint. Substantial tracked
and untracked local changes, including Unity `.meta` files, are required. Preserve
them. No commit, push, runtime change or trial was requested in this rewrite.
The preceding handoff reports trial services ended; recheck live state before
running anything. No services were started or inspected during this rewrite.
Keep ignored evidence under `ROS1/build/warehouse-mission/` and the historical
sensor evidence roots. Documentation inspection establishes consistency only;
loaded navigation and the new full mission remain unverified.

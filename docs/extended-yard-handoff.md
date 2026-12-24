# Extended loading yard — scene authoring handoff

Base: uploaded archive from `4f18fec9a9d6a7171321675706365d5cb52f4479` on
`feat/milestone2`. This is a scene integration change, not a navigation-policy
change. Historical benchmark results refer to the old course and do not prove
this layout works.

## Intended changes

- Move the whole Warehouse B root and its three independent delivery objects
  (DeliveryPoint, Delivery inside B, Delivery observation volume B) and
  WarehouseBEntrance +24 m on Unity Z. A, pickup, drone and package are unchanged.
- Yard door-to-door distance: 40.3 -> 64.3 m. Asphalt depth: 42 -> 66 m; centre
  Z 99.2. Extend existing visual lane markings and spectator framing.
- Keep Cargo A/B, tall box stack and all old static obstacles. Cargo C is one
  stack of two existing blue shipping containers (6.13 x 2.44 m footprint,
  total 5.18 m high), centred at X=37, Z=112, to intersect the nominal route
  at loaded altitude. Existing model/material assets are reused.
- Keep original crossing forklift unchanged: X 43 -> 33, Z 85, hold and return.
- Add `Longitudinal forklift` and `Longitudinal forklift collision` under
  `Static loading yard`. Same model and box, rotated together 90 degrees.
  Collider centre travels (30.5, 2.2321763, 124) -> (30.5, 2.2321763, 105)
  in Unity XYZ. Forklift speed 1.5 m/s, one-way; park until course reset.
- Second trigger uses measured positive drone Z motion, 20 m max trigger range,
  estimated arrival <= half travel duration + 14 s or distance <= 9 m.
  Both movers provide independent signed world velocity through the existing
  IObstacleVelocity contract; static siblings remain zero. No path is scripted
  for the drone. No speed/controller/profile/ONNX/PPO changes.
- New ROS destination (34,143.5,2.8); mission dropoff_y 143.5. Use the current
  launch mode/settings; the base warehouse launch explicitly uses constant
  motion_profile, so do not claim we added or changed adaptive cruise speed.

## Apply

1. Close Play mode. Use the existing branch, not a new branch. Verify the local
   repository root, branch, and status. Apply the accompanying patch with
   `git apply --check` then `git apply`. If check fails, don't force it.
2. Open Unity and the saved TwoWarehouseDelivery scene. Wait for compilation.
3. Select **Drone Delivery > Extend Yard and Add Second Forklift**. The tool is
   undoable, checks the expected snapshot, rolls back its edits on failure and
   does not save. Do not run in Play mode.
4. Confirm the Console says EXTENDED_YARD_READY, inspect layout; save Ctrl+S.
   Run **Drone Delivery > Validate Extended Yard**; expect EXTENDED_YARD_GEOMETRY_OK.
5. Run **Drone Delivery > Export Course Dashboard Map**. Commit the two
   generated maps only after export, along with the saved scene, scripts and ROS
   target changes. Both maps represent initial obstacle positions for display,
   not a dynamic planner map. Do not reuse stale exported JSON.
6. Run the existing `DynamicForkliftVerification.Run` batch Edit Mode control
   (see docs/operations.md; DYNAMIC_FORKLIFT_OUTPUT must point to a new file),
   then a live ROS mission using the team's established launch instructions at
   the same algorithm and nominal speed before/after. For a first comparison,
   docs/HANDOFF.md recommends 0.6 m/s. Stop Play and ROS between runs.
   Use the local PPO demo for a visual preview only; it can teleport on failure.

## Acceptance / evidence

Offline in the supplied archive: all proposed cargo/traffic AABBs are clear of
each other and exported static shapes after the B translation. The 0.676 m
lateral separation of Cargo C and the second forklift sweep is intentionally
not a flight passage; the drone must go around, wait if supported, or choose a
different safe route. AABB clearance is not proof of drone swept-volume safety.
ROS Python 3.8 parse, launch XML parse and delivery config checks passed.
Unity compilation, actual physics and live ROS flight were NOT run here.

- Scene validation: correct target, both solid moving proxies, static C, no
  intersection of forklift swept boxes with other solids. Fail on red errors.
- Traffic test: stationary drone does not trigger; advancing drone triggers
  each encounter; first crosses/returns; second moves south and parks. Compare
  named FORKLIFT_START/COMPLETE markers and local occupancy velocity.
- End-to-end: compare the SAME saved scene with **only the second forklift**
  in Parked vs Approach (set Inspector before Play; restore Approach, save
  initial layout for final handoff). Compare actual path/speed logs and contact
  observations. Acceptance: no collision, no false arrival/teleport, drone
  reaches ROS (34,143.5,2.8) stopped. Course reset restores both traffic starts.
  An actual route difference is not guaranteed before running these comparisons.
- Check remaining repository files outside the supplied archive for any active
  hardcoded old destination (git grep -n '119.5'); do not rewrite historical
  benchmark evidence or change model/training sources merely to replace a value.

The old scene and dashboard maps are intentionally **not** included as
replacement files in this patch: Unity generates the scene edits using the
real prefab assets and exports its own verified revision hash after saving.

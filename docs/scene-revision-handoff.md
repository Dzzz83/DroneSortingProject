# Scene revision handoff: yard, warehouse zones

Branch `feat/warehouse-map-update` (from `feat/depth-avoidance`). Scene: `Assets/Scenes/TwoWarehouseDelivery.unity`.
Unity (X, Y, Z) maps to ROS (X, Z, Y). All figures in metres, measured from the exported collider map
(`CourseMap.json`, box projection), not from live swept-volume checks.

## Integration note — 2026-12-11

The sections below describe the earlier branch layout. The adopted saved scene
at `a9ac1a6` has the later S-detour placements. [Plan A verification](verification.md#plan-a-scene-integration--2026-12-11)
records actual placements, new measurements and runtime checks. Earlier measured
gaps/turning areas below must not be treated as current clearance.

## What changed

- **Loading yard (Static loading yard root)**
  - Cargo group A at (20, 72) and cargo group B at (47, 104): two 6.13 x 2.59 x 2.44 containers each, 0.4 apart. Each container keeps its 6.13 x 2.59 x 2.44 box collider; the visible model is the Grab3D shipping container (group A blue tint, group B red tint).
  - Existing pallet stack and palletised cargo shifted 1.2 west (x 25 to 23.8) so the gap to the tall box stack is 6.0 instead of 5.0.
- **Warehouse A (Zone markings):** pickup station frame 5 x 5 at (34, 55); rack aisle edge lines x=27 and 33.5; cross aisle edge lines y=50.6 and 59.4.
- **Warehouse B (Zone markings):** drop-off frame 5 x 5 at (34, 119.5); receiving bay (28, 114.5) with two wrapped pallet loads; inspection bay (48, 119) with two benches 2.4 x 0.9 x 0.9; rack aisle edge lines x=33.8 and 40.0.
- No racks, doors, walls, drone, package, sensors, ROS components or landmarks were moved. Start, pickup and drop-off positions are unchanged.
- Floor markings are thin cubes with their BoxCollider disabled; none appear in the map export.

## Measurements (collider map)

| Item | Value |
|---|---|
| Doorway A and B clear width | 6.00 (wall edges x 31.00 and 37.00) |
| Doorway A and B clear height | 4.50 (lintel underside) |
| Cargo A to parked forklift | 6.71 |
| Cargo B to tall box stack | 7.62 |
| Cargo A to door A / door B frame | 8.25 / 33.96 |
| Cargo B to door B / door A frame | 7.07 / 34.71 |
| Pallet cargo to tall box stack | 6.00 |
| Pallet cargo to forklift | 12.65 |
| Forklift to tall box stack | 13.00 |
| 6 x 6 turning area free at (34,72), (34,89), (34,103) | yes |
| Warehouse A route corridor x 28-40, y 45-67, solids in 1.49-3.77 band | none |
| Warehouse B corridor x 28-40, y 107.5-125, lowest overhead above 3.77 | 3.99 (steel frame, Bldg_SteelFrame_L) |
| Container size | 6.13 x 2.59 x 2.44 each |
| Pallet load | 0.80 x 1.30 x 1.20 (W x H x D) |

Caveats:
- Warehouse B `Bldg_SteelFrame_Bottom` and `Bldg_SteelFrame_S_001` appear in the 1.49-3.77 band only because the map projects whole building meshes to one box; they are existing geometry and were not changed.
- Gaps are bounding-box distances. Final acceptance still needs swept-volume and live runs.
- The yard forklift collider is 9.07 x 5.52 (world x 29.46-38.54, z 77.24-82.76).

## Assets and licences

| Asset | Source | Licence | Where |
|---|---|---|---|
| Shipping container (FBX + textures) | https://grab3d.com/models/city/shipping-container-proz/ | CC0 1.0 | `Unity/Assets/ThirdParty/ShippingContainer/` |
| Wrapped pallet load (GLB LOD0, converted to OBJ) | https://tevy.dev/models/wrapped-pallet-load | CC0 1.0 | `Unity/Assets/ThirdParty/WrappedPalletLoad/` |

- Each folder has a `SOURCE.md` with the download URL, date, size and conversion notes; the container folder also keeps the publisher's `LICENSE.txt`.
- Checked in Unity: container imports at 6.12 x 2.60 x 2.44 (matches its collider within 1 cm), pallet load at 0.80 x 1.30 x 1.20. Both render with HDRP/Lit; no extra packages were added.
- The pallet GLB uses meshopt compression and KTX2 textures. It was decoded with gltf-transform and exported to OBJ; textures were dropped and the project material `WrappedLoad` is used.
- Vinish warehouse props (CC BY 4.0) were not added: the site has no direct download links, and the plan lists them as optional. If added later, credit "<model name>" by vinish.dev (https://vinish.dev/free-3d-models/), CC BY 4.0.
- Other new materials: `CourseContainer`, `CourseMarking*`, `CourseContainerRed`, `CourseContainerRib*`, `CourseSteelGrey`.
## Not done / needs the team

- No live drone run recorded (missing-reference check and screenshots: see Visual pass).
- ROS flight-height policy and M3/M4 walkthrough pending.
- Racks inside both warehouses were not moved: the existing rows already form the rack aisle and cross aisle, and moving them would change the routes ROS has tested. Zones are defined by floor markings.
- The Unity-Skills package reference in `Packages/manifest.json` is local to one machine and was not committed.

## Visual pass and check (second commit)

- Containers: group A blue, group B red, with corrugation ribs, top/bottom rails, door ends and steel corner posts.
- Inspection benches now render as tables (wood top, steel legs, lower shelf). Each keeps its original solid 2.4 x 0.9 x 0.9 box collider, so planning bounds are unchanged.
- All visual detail has its collider disabled; the map export stayed at 3164 shapes. After the asset swap it is 3155, because each pallet load is now one collider instead of two box colliders.
- Editor check after the pass: 0 missing references, 0 missing scripts, 0 console errors.

![Yard](images/scene-revision-yard.jpg)
![Cargo group A](images/scene-revision-cargo-a.jpg)
![Cargo group B](images/scene-revision-cargo-b.jpg)
![Inspection bay](images/scene-revision-inspection.jpg)

## Removed after review

- The pedestrian walkway and the 7 yard staging bays with their pallet loads were removed at the team's request. The wrapped pallet load model is still used in the Warehouse B receiving bay.


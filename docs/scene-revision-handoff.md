# Scene revision handoff: yard, warehouse zones

Branch `feat/warehouse-map-update` (from `feat/depth-avoidance`). Scene: `Assets/Scenes/TwoWarehouseDelivery.unity`.
Unity (X, Y, Z) maps to ROS (X, Z, Y). All figures in metres, measured from the exported collider map
(`CourseMap.json`, box projection), not from live swept-volume checks.

## What changed

- **Loading yard (Static loading yard root)**
  - Cargo group A at (20, 72) and cargo group B at (47, 104): two 6.13 x 2.59 x 2.44 containers each, 0.4 apart. Placeholder boxes at real container scale, material `CourseContainer`.
  - Existing pallet stack and palletised cargo shifted 1.2 west (x 25 to 23.8) so the gap to the tall box stack is 6.0 instead of 5.0.
  - 7 marked staging bays (4 west at x=7, 3 east at x=64), each with a pallet load 1.34 m tall (below the 1.49 m carried envelope, scenery).
  - Pedestrian walkway x 54.5-57.0, z 70-106, painted only.
- **Warehouse A (Zone markings):** pickup station frame 5 x 5 at (34, 55); rack aisle edge lines x=27 and 33.5; cross aisle edge lines y=50.6 and 59.4.
- **Warehouse B (Zone markings):** drop-off frame 5 x 5 at (34, 119.5); receiving bay (28, 114.5) with two pallet loads; inspection bay (48, 119) with two benches 2.4 x 0.9 x 0.9; rack aisle edge lines x=33.8 and 40.0.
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
| Pallet load | 1.06 x 1.06 x 1.34 |

Caveats:
- Warehouse B `Bldg_SteelFrame_Bottom` and `Bldg_SteelFrame_S_001` appear in the 1.49-3.77 band only because the map projects whole building meshes to one box; they are existing geometry and were not changed.
- Gaps are bounding-box distances. Final acceptance still needs swept-volume and live runs.
- The yard forklift collider is 9.07 x 5.52 (world x 29.46-38.54, z 77.24-82.76).

## Assets and licences

- Everything added uses project prefabs (`Pallet`, `Cardboard_A1`, `Cardboard_C1`) or Unity cubes with project materials. No external asset was imported.
- Not imported, still to test: Grab3D shipping container (CC0), tevy wrapped pallet load (CC0), Vinish warehouse props (CC BY 4.0, credit required). The container boxes are stand-ins for the Grab3D model.
- New materials: `CourseContainer`, `CourseMarkingYellow`, `CourseMarkingGreen`, `CourseMarkingWhite`.

## Not done / needs the team

- No live drone run recorded (missing-reference check and screenshots: see Visual pass).
- ROS flight-height policy and M3/M4 walkthrough pending.
- Racks inside both warehouses were not moved; zones are defined by markings and the existing layout.
- The Unity-Skills package reference in `Packages/manifest.json` is local to one machine and was not committed.

## Visual pass and check (second commit)

- Containers: group A blue, group B red, with corrugation ribs, top/bottom rails, door ends and steel corner posts.
- Inspection benches now render as tables (wood top, steel legs, lower shelf). Each keeps its original solid 2.4 x 0.9 x 0.9 box collider, so planning bounds are unchanged.
- Walkway colour toned down to a muted safety green.
- All visual detail has its collider disabled; the map export stays at 3164 shapes, the same as before this pass.
- Editor check after the pass: 0 missing references, 0 missing scripts, 0 console errors.

![Yard](images/scene-revision-yard.jpg)
![Cargo group A](images/scene-revision-cargo-a.jpg)
![Cargo group B](images/scene-revision-cargo-b.jpg)
![Inspection bay](images/scene-revision-inspection.jpg)

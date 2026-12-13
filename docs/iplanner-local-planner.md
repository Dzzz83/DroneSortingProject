# Optional learned local planner (iPlanner)

`local_planner_backend: iplanner` lets a pretrained learned planner propose the
local route. The A* planner stays in place as the fallback, and **every route is
still approved by the same observed-clearance checks**: the full carried envelope
must sweep through voxels observed free. The default remains `astar`.

## Model

[iPlanner](https://github.com/leggedrobotics/iPlanner) (Yang, Wang, Cadena and
Hutter, RSS 2023, MIT licence) maps one depth image and a goal in the robot frame
to five waypoints and a collision-risk value. It was trained for ground robots in
simulation: a camera about 0.7 m above a flat floor, tilted down 0.2 rad, with a
body radius of roughly 0.5 m. Weights and provenance: `ROS1/models/README.md`.

## How the drone uses it

`drone_sorting/mapping/iplanner_backend.py` wraps the existing `LocalPlanner`:

1. The mapping node passes each integrated depth observation to the backend. It
   keeps the latest level view (camera pitch under about 17°) in each of eight
   compass directions while the map keeps its evidence.
2. For a goal at the current height, within 10 m and within 50° of a kept view,
   the observation is converted into the training geometry. Points inside the
   vehicle's vertical envelope become walls on a flat floor, widened by the extra
   clearance the drone needs (envelope half-width minus 0.5 m), and rendered from
   a 0.7 m-high camera tilted down 0.2 rad. Carried-package points and points
   inside the drone's own footprint are removed.
3. The ONNX network proposes five waypoints at the current height. The route is
   accepted only if it ends within 0.75 m of the goal, the collision risk is at
   most `iplanner_fear_threshold` (0.5), and `ObservedClearance` confirms the
   start, the goal and every swept segment.
4. Otherwise the request goes to A* unchanged. The plan status JSON reports
   `planner_backend` with the backend used and, for fallbacks, why iPlanner's
   proposal was not used.

Inference runs in Noetic's Python through `onnxruntime` (no PyTorch in the ROS
environment). Results are cached while the observation, start and goal are
unchanged.

## Enable it

```bash
bash ROS1/scripts/setup_demo.sh          # once: detector environment with PyTorch
bash ROS1/scripts/setup_iplanner.sh      # download, verify, export ONNX
/usr/bin/python3 -m pip install --user onnxruntime==1.19.2   # inside the ROS environment
```

Then set `local_planner_backend: iplanner` in
`ROS1/package/config/course_delivery_depth.yaml` and run the course as usual.
onnxruntime 1.19.2 is the last release with a Python 3.8 (Noetic) build.

## Results so far (offline, not yet a live Unity run)

Measured outside ROS on 2026-12-13 with depth rendered from the exported course
collider map (`ROS1/package/config/course_maps/two_warehouse.json`) through the
forward camera model (320x240, 90° vertical field of view, 0.2-15 m), carried
envelope 1.55 x 1.55 m, 3.0 m flight height:

| Check | Result |
|---|---|
| ONNX export vs original PyTorch weights | max waypoint difference 1e-6 m |
| Inference time, 2 CPU cores | about 0.13-0.18 s per plan |
| Real `LocalDepthMap`/`LocalPlanner`/`ObservedClearance`, 6 local goals in view and observed free | iPlanner route approved for all 6 (5 waypoints each; A* used 17-37) |
| Goals not observed free | both backends `HOLD`, same as A* alone |
| Whole course, evaluation harness (true collider clearance), 5 m local goals along the A* route | 72 of 73 cycles flew iPlanner's route, 1 fell back; same 36.5 s as A* only |
| Closest approach beyond the envelope (same harness) | 0.06 m with iPlanner, 0.25 m with A* only |

Limits:

- iPlanner refines a route; it does not search around a blocking obstacle.
  With a goal directly behind a wide obstacle (for example the parked forklift),
  its proposal goes through the obstacle, is rejected, and A* takes over.
- Its routes pass closer to obstacles than A*'s while staying inside the
  approved clearance. Treat it as an experiment until live runs confirm it.
- At the course profile's 8 Hz map rate the ~0.15 s inference does not fit every
  cycle on a slow CPU; the cache and fallback keep planning responsive, but the
  proposal rate drops.
- Still to do: live Unity runs with the full mission, and the M3/M4 review.

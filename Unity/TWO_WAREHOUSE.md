# Two-warehouse course

The saved `Assets/Scenes/TwoWarehouseDelivery.unity` is the supported simulation.
ROS world `(X,Y,Z)` equals Unity `(X,Z,Y)` metres. The saved root starts at ROS
`(34,50,3)`. Pickup and delivery areas are in A and B; navigation uses local
occupancy rather than a saved route through them.

Run ROS with `bash ROS1/scripts/run_warehouse.sh` from the repository root, open
the scene and enter Play. The default loaded fixture attaches the package before
occupancy publication. Use keys 1/2/3 for spectator views. Do not manually reset
or move objects during acceptance. Stop Play and ROS between runs.

See [operations](../docs/operations.md), [architecture](../docs/ARCHITECTURE.md)
and [verification](../docs/verification.md) for commands, contracts and evidence.

## Timed traffic

The three movers estimate arrival from the active camera target in physics time.
In the Inspector, Prediction > Approach contains Unity (X,Z) points measured
from the dashboard trace. The last point marks the crossing. Outside a one-metre
corridor the predictor extrapolates the observed heading. A positive Arrival
Offset starts the obstacle earlier by that many seconds. Once started, each
mover completes its path even if the drone stops or changes course.

| Mover | Speed | Centre path (X,Z) | Arrival offset |
| --- | --- | --- | --- |
| Forklift 1 | 2.5 m/s | (43,85) to (47,85), hold 5 s and return | 0 s |
| Forklift 2 | 2 m/s | (30.5,124) through a 4 m radius turn to (34.5,120), then park at (43,120) | 1 s |
| Worker flag | 1.5 m/s | (39.32,129.36) to (29.32,129.36) | 0 s |

The first truck reaches the outer lane with its body extending past its centre.
The worker's flag intersects the flight altitude. The route is an estimate and
a different planner path can miss these crossings. The offline PPO simulator
assumes straight travel and cannot reproduce the second truck's turn.

Run the Unity Editor in batch mode with -executeMethod DynamicForkliftVerification.Run
and DYNAMIC_FORKLIFT_OUTPUT set to a new report filename. The edit-mode replay
continues through contacts deliberately to test all three in one pass. It does
not run a ROS planner or measure avoidance success.

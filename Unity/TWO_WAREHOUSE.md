# Two-warehouse course

The saved `Assets/Scenes/TwoWarehouseDelivery.unity` is the supported simulation.
ROS world `(X,Y,Z)` equals Unity `(X,Z,Y)` metres. The saved root starts at ROS
`(34,50,3)`. Pickup and delivery areas are in A and B; navigation uses local
occupancy rather than a saved route through them.

Run ROS with `bash ROS1/scripts/run_warehouse.sh` from the repository root, open
the scene and enter Play. The default loaded fixture attaches the package before
occupancy publication. Use keys 1/2/3 for spectator views. Do not manually reset
or move objects during acceptance. Stop Play and ROS between runs.

See [operations](../docs/operations.md), [architecture](../docs/architecture.md)
and [verification](../docs/verification.md) for commands, contracts and evidence.

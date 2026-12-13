# Assembly-transition command invalidation

## Problem and scope

Final cleanup review checked whether load/geometry changes retire pending motion.
The loaded baseline uses a fixed assembly; later pickup changes that assembly.
The repair is within the authorized occupancy/movement safety contract.

## Evidence and repair

`OccupancyMap.ingest` cleared memory when load or boxes changed, but
`MotionController._update` could rebuild its planner and extend a queue approved
for the previous assembly. Map clearing alone does not cancel Unity commands.

The controller now tracks `(loaded, boxes)`. On transition it clears the route,
issues STOP and waits for the matching acknowledgement before reanchoring at the
confirmed physical position. Ordinary fixed-assembly updates are unchanged.

## Verification

`test_occupancy_controller.py` covers queued motion followed by changed boxes and
changed load with identical boxes. Both require STOP, reject the old feedback as
an acknowledgement, and resume only after matching confirmation. The final
71-test affected Noetic selection and required Pyright passed. These are transport
regressions, not proof of autonomous physical pickup; the existing run04 remains
the fixed-assembly physical acceptance result. See [verification](verification.md).

Status: repaired and verified at the controller boundary; no open investigation.

# Verify the focused depth sensor fix with a full delivery

Status: completed and physically verified on 2026-12-07. The experimental 4 mm
volume-coverage gate and scan-density/resolution changes have been withdrawn. The established mapping,
planning and scan profiles are restored. Existing CI and package-camera
synchronization fixes are preserved.

## Scope

Keep the confirmed range-sensor correction: opaque mesh surfaces must be detected
from either viewing side. Per-query backface hits must leave global flight physics
unchanged. Preserve the existing sparse ray positions, depth convention, range
limits, package occlusion, mission speeds, clearance envelopes and trajectory
safety protocol. ROS continues to plan from sensor measurements; no scene-derived
obstacle coordinates or collider lists enter navigation.

The previous coverage experiment prevented navigation before it had a viable
sensor profile. Its code/configuration changes are removed rather than weakened
to force a pass. Ignored evidence from that experiment is retained separately.
This focused fix does not claim detection guarantees for arbitrarily thin objects.

## Execution

1. Preserve the failed doorway run and previous observer results before launcher
   cleanup. Inspect process ownership and stop only this project's previous demo
   services. Preserve unrelated processes and local changes.
2. Restore established ROS mapping, scan protocol and YAML profiles. Retain the
   backface range regression and actual sensor query fix, with no extra coverage
   or resolution requirement. Run relevant Noetic tests and type checking.
3. Start the normal combined depth-delivery launch with dashboard. Run the saved
   TwoWarehouseDelivery scene using the existing CourseDeliveryVerification passive
   observer. It may start/stop Play and record outcomes; it must not supply routes,
   package actions or synthetic acknowledgements.
4. Follow the run until success or first failure. Record real pickup, retained
   attachment, contact observations, release, settled containment and mission state.
   Preserve ROS, Unity, dashboard and physical-observer evidence. Do not claim
   delivery from COMPLETE alone or from a collision safeguard stopping an impact.
5. Perform one focused self-review, inspect fixes and rerun only invalidated
   checks. Update verification with actual results and remove disposable artifacts.

## Acceptance

Require a full ROS/Unity run with real attachment, retained carry, release,
settled containment in Warehouse B and no observed/reported contact. Stop and
report the first failure if this condition is not met. Unit tests and the isolated
range regression support diagnosis but do not establish full delivery success.
No commit, push, branch switch or unrelated redesign is included.

## Verification results

The restored ROS modules passed 207 buffered Noetic tests and zero Pyright
diagnostics. The focused production sensor and its exact doorway regression
compiled and passed in an isolated Unity 6000.6.0f1 project. Fresh ROS/detector/
dashboard services reached READY in `camera-demo-20261207-182703-tJmoQM`. The old
project Editor was stopped and a fresh rendered batch Editor started the existing
passive physical verifier. A normal physical trial reset cleared the previous
failed trial's startup guard. The full observer passed after 158.68 seconds
(including startup/reset wait): real pickup, retained carry through the B doorway, release, settled containment and
mission COMPLETE, with no observed contact. Final package position was ROS
(34.0, 119.5, 0.44) m with zero velocity. The batch Editor exited successfully;
remaining demo services were stopped. Evidence is retained in
`ROS1/build/backface-full-demo-20261207-vje5op6_/`.

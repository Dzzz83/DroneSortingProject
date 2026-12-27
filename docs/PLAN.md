# Warehouse recovery plan

Use the [13-flight traces](DEBUG.md#follow-up-flights--2026-12-27) in
`ROS1/build/followup-20261227/`. Analyze the early emergency stops and
the later Transformer stall in `transformer-dynamic-wait` separately.

Preserve the [movement contract](../README.md#shared-movement). Only the
controller authorizes motion, with fresh full-load clearance, a 2 m/s
total speed ceiling and a confirmed empty STOP before measured restart.

## 1. Verify Transformer recovery

The [replays](DEBUG.md#recovery-replay--2026-12-27) and regression tests
cover the blocked reversal fallback. Check sampled `turn_review` decisions
for actual progress without oscillation. Constant pair 1 still prefers
Wait in reconstruction. Preserve deliberate Wait and inspect live scores
if the stall recurs.

## 2. Verify emergency stops during Wait

The controller now checks proposed escape segments before publication.
Compare the new Wait crossing with [the prior 90 stops](DEBUG.md#recovery-replay--2026-12-27).
Check STOP acknowledgements, displacement, separation, altitude recovery
and the first normal proposal. Distinguish necessary stops on new evidence
from immediate restarts into the same hazard.

## Verify both changes

From the repository root in [Noetic](HANDOFF.md#next-action), run
`/usr/bin/python3 -m unittest -b test_transformer test_occupancy_controller test_movement_safety test_trajectory_execution`
and `bash ROS1/scripts/run_typecheck.sh` after Python changes.

Use fresh output directories and occluded sensing in `TwoWarehouseDelivery`.
Run both Transformer profiles in both orders and repeat the safe, queued
and Wait crossings with the [same fixtures](HANDOFF.md#next-action).
Confirm each intended encounter occurred. A flight that bypasses the
failure site cannot demonstrate recovery.

Require no unnecessary escape on the safe crossing, timely escape and
stable resumption under threat, continuous attachment, no observed contact
and stopped arrival with an empty queue. Report timeouts, rejections,
starvation and missing evidence. Update [DEBUG](DEBUG.md), this plan
and the [handoff](HANDOFF.md) with the verified results.

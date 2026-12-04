# Handoff for the next chat

Updated 2026-12-05. **The combined-delivery performance task is complete.**
Two final autonomous Unity + ROS deliveries passed in **4 min 4 s** and
**4 min 19 s**, versus the earlier 21–24 minute baseline. Do not restart the
completed implementation or run another long baseline without a new reason.

## Read first

1. Apply global/project `AGENTS.md`; inspect `git status` and stay on the current branch.
2. Read [project_context.md](project_context.md) for source locations, ownership and contracts.
3. Use [README](../README.md) for supported commands/current behavior.
4. Read [FINDINGS.md](FINDINGS.md#implementation-verification) for diagnosis, failed
   development attempts, final evidence and limits; [human-review.md](human-review.md)
   indexes changed files/functions. [PLAN.md](PLAN.md) is the completed acceptance record.

The user values concise updates and bounded experiments. Use saved evidence and
focused checks before committing to another full simulation.

## What changed

- ROS owns explicit requests for all 24 depth direction/mount/pixel-grid views.
  Unity repeats a requested view until ROS validates and integrates it; discarded
  captures cannot skip complementary views.
- Exact acquisition timestamps and request/session/reset identities join capture
  metadata to images and poses. Obsolete responses do not revoke a fresh approval.
- The next capture overlaps planning. Batched surface integration, window-bounded
  rays and a fresh shared read-only evidence grid reduce repeated map work.
- Earlier integration fixes cover endpoint registration, startup feedback,
  partial-frame trajectory execution, loaded self filtering and grasp tolerance.

ROS remains the sole movement authority; Unity owns sensing, physical execution
and package mechanics. Speed remains 0.5 m/s for approach/carry. Measured envelopes,
physical occlusion, unknown/occupied blocking, freshness, STOP/reset and expiry
limits were preserved. Detailed contracts belong in the context map and README.

## Run the accepted workflow

From a host terminal in the repository root:

```bash
bash ROS1/scripts/run_demo.sh --course-delivery
```

Wait for `[READY]`, then press Play in Unity's `TwoWarehouseDelivery` scene.
Keep `HardcodedWarehouseFlight` disabled. Stop Play, then Ctrl+C in the launcher.

Requirements: activated Unity **6000.6.0f1**, ROS Noetic (local container
`ros-noetic`), host detector environment and ROS system NumPy. Setup and recovery
instructions are in [setup-and-troubleshooting.md](setup-and-troubleshooting.md).
The original delivery, `--course` pickup/hold and navigation-only commands remain
separate workflows; do not run two mission/controller graphs together.

## Verification and evidence

Recorded on 2026-12-04: **376 Noetic tests passed, no skips**, zero type diagnostics,
10 changed Python files parsed, Unity compilation/focused sensor/executor checks,
physical loaded-coverage fixtures and both full autonomous acceptance runs.
Both final deliveries confirmed real attachment, carry, detached/contained/delivered
placement in B, zero final package velocity and no reported contact.
Coverage HOLD was zero in both; every stated performance threshold passed.

Local ignored evidence: `ROS1/build/course-delivery-verification/`, especially
`perf-grid-final{1,2}.bag`, matching observer/summary files and
`perf-grid-source.sha256`. FINDINGS.md explains replay and provenance.
A Git clone does not include these recordings. The source/configuration manifest
still matched during the 2026-12-05 documentation check; no runtime rerun was made.
All task-owned test services were stopped after acceptance.

A rebuilt standalone player, dynamic obstacles, other layouts, repeated delivery
cycles and general reliability remain unverified.

## Repository state

Branch: `feat/depth-avoidance`. The performance changes follow `96adbaf`.
Commit subject: `optimize the time required to complete the demo.`
Use `git log -1`, `git status` and the remote branch to confirm the checkout state.

Two generated Unity settings changes are deliberately excluded from that commit
and preserved locally: `Unity/Assets/Settings/HDRP High Fidelity.asset` and
`Unity/Assets/Settings/HDRPDefaultResources/HDRenderPipelineGlobalSettings.asset`.
No saved scene or obstacle-layout change was required. Preserve Unity `.meta` files.
There is no outstanding implementation step; wait for the user's next task.

# Handoff — PPO Directions (`feat/arrows`)

## Current task and state

The dedicated live **PPO Directions** page at `/ppo` is implemented. The user
reports that the corrected arrow layout works as intended. The requested documentation cleanup now leaves only HANDOFF, ARCHITECTURE,
PLAN and PLAN_A under `docs/`. Setup and trial guidance live in README.
No further feature task is assigned; await user direction.

Branch: `feat/arrows`, HEAD `76d1e09` (`update the arrows`). The documentation cleanup is uncommitted; pre-existing README and
documentation edits were present when it began. This commit includes the previous
Unity fan/material removal, project cleanup and web feature implementation.
Do not describe those changes as uncommitted or switch branches.

## Supported behavior

Launch with `algorithm:=ppo dashboard:=true ppo_visual:=true`, then open
`http://127.0.0.1:10002/ppo`. `ppo_visual` defaults to false; the user's missing
percentages were resolved by enabling it, without a telemetry repair.

The drone faces upward. LEFT points horizontally from its left side, RIGHT
horizontally from its right side, and STRAIGHT upward from above it. The
former diagonal fan/cone and explanatory page footer are removed. Labels and
percentages sit beside their arrows. Probabilities aggregate the retained five
sectors into three and round to 100%; they describe the policy distribution,
not measured execution odds. Intentional Wait shows **WAIT** with percentages
suppressed; inactive/stale data shows `—`.

Read [the feature plan](PLAN.md#ppo-web-direction-plan),
[setup](../README.md#setup-and-commands), [architecture](ARCHITECTURE.md), and
[essential contracts](ARCHITECTURE.md#contract-implementation-references) as needed. The ROS display-only
`reason` field feeds trial-scoped validated dashboard state and the existing
10 Hz WebSocket. No movement authority belongs to the page.

## Verification and limits

- After the layout correction, the user tested the feature and reported it
  working as intended. Contract, viewport and full-trip coverage were unspecified.
- An earlier documentation session reran `node ROS1/tests/test_dashboard_ppo.mjs`:
  passed, including horizontal/vertical geometry, rounding, Wait, stale/reset
  behavior and routing assertions.
- Earlier independent review passed 80 affected Noetic Python tests, ROS
  typecheck and all three dashboard JS suites before the layout-only correction.
- Earlier implementation reports covered browser fixtures and bounded coupled
  checks across all four PPO contracts; live Wait used a scripted action schedule.
  Natural Wait, full A-to-B and live PostgreSQL/history-server coverage remain
  unestablished by those checks. Do not infer them from the user's latest report.

## Preserve

Keep ROS movement authority, loaded clearance, STOP/reset/queue rules, package
mechanics, frozen ONNX models and existing training runs unchanged. Keep the
unrelated [PPO recovery plan](PLAN_A.md#ppo-recovery-and-generalization-plan).
`feat/milestone2` retains its separate i9 context. Existing ROS runtime packages
are `onnxruntime`, `numpy`, `google.protobuf` and stdlib `math.erf`; do not add
`onnx` or `scipy` to the runtime for this display.

# Shared sensing with occlusion

**Implemented and smoke-tested on 2026-12-27.** All live algorithms receive
the same filtered observations. Shared-grid PPO uses the same capture.
See [configuration](../README.md#shared-visibility) and
[contracts](ARCHITECTURE.md#data-flow-and-essential-contracts).

Unity 6000.6.0f1 passed the visibility reference and moving collider checks.
A fully hidden mover left the serialized grid unchanged and its velocity
appeared after clearing the wall. All 36 Unity and ROS projection fixtures
matched. Noetic ran 230 affected tests successfully and Pyright was clean.

Warehouse Editor capture time in milliseconds, median / p95 over 20 samples
per mode at Unity (30, 2.8, 75), excluding serialization.

| Grid | Ideal | Occluded |
| --- | ---: | ---: |
| 32×32×24 | 1.96 / 2.03 | 5.62 / 5.75 |
| 48×48×24 | 3.95 / 4.09 | 14.36 / 14.65 |
| 64×64×24 | 8.20 / 9.72 | 30.09 / 32.27 |

The coupled A* smoke test used the default 48 grid at 2 m/s. It recorded
327 consecutive grids, 104 ms median interval and 118 ms maximum. There
were loaded turns, 51 grids with mover samples, no recorded contact and no
stale occupancy stop during flight. The isolated recorder hit its 36 s
limit before delivery. The endpoint logged disconnect errors at shutdown.
Mover emergence was verified separately in Unity. Full-route performance
and the effect on existing policies remain unverified.

Local logs and fixtures are under `ROS1/build/visibility-check/`. Reproduce
the grid checks with Unity `SharedSensingVerification.Run` and
`SHARED_SENSING_OUTPUT` pointing to a fresh JSON file, then run
`Training/ppo_avoidance/verify_shared_sensing.py` in Noetic with that file
and an output JSON path. Use the default occluded mode.

---

<a id="ppo-web-direction-plan"></a>

# PPO direction page

Implemented in `76d1e09`. The user confirmed the corrected arrow layout.
The page uses display-only `/drone/ppo/visual` telemetry. Earlier coupled
checks did not establish natural Wait behavior or full A-to-B travel.
See [HANDOFF](HANDOFF.md) for current integration and verification limits.
The separate [PPO recovery and training plan](PLAN_A.md) retains its existing
review gates and constraints.

## Outcome and agreed behavior

- Add `/ppo` on the existing live dashboard (`http://localhost:10002/ppo`),
  titled **PPO Directions**, linked from existing dashboard navigation.
  Use `algorithm:=ppo dashboard:=true ppo_visual:=true`; both optional launch
  switches retain their existing defaults. Support `traffic_v1`,
  `shared_move_wait_v1` and `shared_move_wait_v2`.
- Show a fixed drone graphic facing upward with three arrows and only these
  directional labels: **LEFT / STRAIGHT / RIGHT**. LEFT is directly left of the
  drone and points horizontally left; RIGHT mirrors it horizontally right;
  STRAIGHT is directly above and points upward. Labels/percentages sit beside
  their arrows. No diagonal fan or decorative cone. Upward means the current
  PPO decision heading, not north. Side arrows represent steering within the
  next decision's turn cone, not an immediate 90-degree turn.
- Use real probabilities: LEFT = `slice_probs[0] + slice_probs[1]`, STRAIGHT =
  `slice_probs[2]`, RIGHT = `slice_probs[3] + slice_probs[4]`. Verify the sign
  convention against actual steering before accepting the mapping.
- Display integer percentages totaling exactly 100%, using largest-remainder
  rounding with a stable tie order. Arrow emphasis reflects unrounded probability;
  keep arrow geometry fixed and labels readable at 0%. No fabricated steering
  weights, selected-direction marker, extra probability charts or map.
- Keep the drone/arrows visible when inactive, but show `—` instead of percentages.
  Show a concise status for waiting for PPO data, inactive/paused movement,
  reset, terminal state, disconnected transport or delayed updates. Do not imply
  a specific cause when available telemetry cannot distinguish it.
- During intentional policy Wait, show **WAIT** and suppress all three directional
  percentages. Do not infer Wait from low speed, zero turn or `wait_prob` alone.
- Keep the page focused on the graphic, labels, percentages and status; the
  explanatory footer was removed in the accepted layout. Document in README
  that these are policy distribution probabilities; execution uses deterministic
  steering and safety checks, not sampled movement odds or route predictions.

## Existing components and constraints

`dashboard/observer.py` subscribes to ROS; `dashboard/metrics.py` owns validated
thread-safe live state; `dashboard/server.py` streams snapshots at 10 Hz on `/ws`.
Paths are relative to `ROS1/package/python/drone_sorting/`. The buildless web
assets live in `ROS1/package/web/dashboard/`; `connection.js` already handles
reconnect and snapshot revisions. Reuse these components and existing styling.

The five-sector payload, launch wiring, policy extraction and tests are retained.
Unity fan removal, project cleanup and this feature are committed in `76d1e09`;
preserve their behavior.
No Unity assets, ONNX models, training runs, policy behavior, trajectory approval,
loaded clearance, STOP/queue/reset rules or package mechanics should change.
The page is an observer and must never create command publishers or services.

## 1. Complete the minimal display contract

Inspect the existing publisher, dashboard identity rules and
[essential contracts](ARCHITECTURE.md#contract-implementation-references). Confirm left/right action signs
in ROS and Unity without modifying either movement implementation.

The current visual payload has `active` and Move/Wait probabilities but does not
explicitly identify intentional Wait. Add a display-only `reason` string from the
publisher's existing reason argument, including it in its change-detection key so
Wait/Move transitions publish immediately even if distribution values are equal.
Use `reason == 'ppo_wait'` for WAIT. Preserve `active` gating and publisher silence
when disabled or a non-PPO planner is selected. Keep the existing five probabilities
unchanged; do not alter inference or use cross-topic timing guesses for Wait.

Document the additive field and the three-sector aggregation. Test publication
on Wait/Move transitions, disabled/non-PPO silence and unchanged trajectory output.

Done when the consumer can distinguish current intentional Wait from inactive or
moving states using one identity-scoped payload.

## 2. Bridge telemetry into dashboard snapshots

Extend `observer.py` and `FlightMetrics` with bounded latest-value PPO state,
using existing validation helpers or a small focused decoder. Validate identity,
finite timestamps, exact boolean `active`, reason, and active-state probability
shape/ranges/sum. Reject malformed active payloads rather than silently normalizing
them. Accept the existing inactive all-zero payload without displaying percentages.
Validate optional Move/Wait fields when present.

Bind PPO data to the authoritative telemetry session/reset; it must not change the
current trial. Reject retired sessions, older resets and regressing timestamps;
clear state on trial/service reset. Data received before a matching trial must not
appear as current. Allow recovery on a later valid update.

Expose an optional `ppo_visual` snapshot object with freshness/status information,
retaining compatibility for existing pages and consumers when absent. Expire active
data after 0.5 s without a valid update using monotonic receipt time; also respect
existing live-source stale gates. ROS stamps are not UTC: never subtract them from
wall time. Preserve inactive state without inventing an updates-delayed error just
because the publisher sends inactive transitions only once.

Done when observer/metrics tests cover validation, ordering, resets, inactive state,
Wait, expiry, and recovery, with existing dashboard behavior preserved.

## 3. Implement the dedicated web page

Add `/ppo` routing, page assets and navigation alongside existing pages. A focused
SVG renderer can own the fixed drone, arrows, percentages and concise status.
Reuse the same-origin WebSocket client and existing bounded client limit; no new
service, dependency, build system or polling feed is needed.

Integrate navigation in both `index.html` and `workspace.html`. If using workspace
routing, update `workspace.js` and `server.py` coherently. The history server on
port 10003 must link/redirect users to the live `/ppo` page rather than imply saved
probability playback. Preserve current history/analysis/diagnostics routing.

Use the existing typography, colors and responsive layout. Keep labels and numbers
legible on a presentation screen and narrow viewports; probability must not rely
on color alone. Preserve keyboard focus and reduced-motion behavior. Use small
optional transitions only; displayed values must stay current.

Expire the displayed data locally after 0.5 s if the feed stalls, even if no new
snapshot arrives. Disconnect, reset, terminal, inactive and WAIT must promptly
clear old percentages. Reconnect starts from a fresh authoritative snapshot.

Done when a real page-rendering test exercises grouping/rounding, one-sided and
symmetric distributions, Wait/Move transitions, missing data, silent stalls,
disconnection, reset and recovery. Keep existing render tests passing.

## 4. Verify and document

From the repository root, follow the configured Noetic setup in README and
[setup](../README.md#setup-and-commands). Planned checks:

- Run affected buffered Python tests: `test_dashboard_observer.py`,
  `test_dashboard_metrics.py`, `test_dashboard_server.py`, and the relevant
  controller/worker tests covering the additive display field. Require actual
  discovery and inspect skips (especially missing aiohttp).
- Run `bash ROS1/scripts/run_typecheck.sh` after Python edits.
- Run `node ROS1/tests/test_dashboard_render.mjs` and the new page's renderer
  tests. HTTP/WebSocket tests must exercise `/ppo`, optional snapshot data,
  reconnect and the retained client limit.
- Inspect the page in a browser with deterministic fixtures at desktop and narrow
  widths; fixtures must be clearly synthetic and separate from live mode.
- Run a bounded coupled ROS–Unity smoke check with the page open. Confirm actual
  left/right ordering, live probabilities and stale/reset behavior. Exercise
  intentional Wait with a Move/Wait contract; synthetic fixtures alone do not
  establish live Wait integration. Verify enabled and disabled/non-PPO behavior.
  Record any unsupported contract coverage explicitly; do not claim physical
  delivery or collision-free travel from a dashboard display.
- Update README with launch/page access and architecture with component ownership
  and essential display contracts. Update HANDOFF after implementation and run
  `python3 scripts/check_handoff.py`. Run `git diff --check` and inspect links.

No retraining, deployment, commit, push or merge is part of this feature. If live
verification is blocked, report the prerequisite and leave that coverage open;
do not mark the feature fully verified from fixtures alone.

## Windows and Linux setup

Provide one Docker Compose runtime with pinned PPO inference requirements;
keep Unity 6000.6.0f1 on the host and detector/training environments optional.
Root `setup.sh` and `setup.ps1` check tools/Editor availability, retrieve required
LFS assets, build ROS and run the image's dependency/model check. Keep native
Linux launchers available. Bind the container dashboard explicitly and publish
both ports only on host loopback. README owns prerequisites, setup and four
launch commands (2.0 m/s grid/heuristic, 1.6 m/s Round 7 PPO with visualization).

Original setup verification covered shell/PowerShell syntax, six mocked setup
success/failure scenarios, Compose resolution, image build and runtime check,
29 Noetic dashboard tests and ROS typecheck. On the existing Linux host using
Podman's Docker API, both dashboard pages returned HTTP 200, endpoint TCP 10000
was reachable and both published ports were loopback-only. The ROS-only smoke
container was stopped. Fresh Windows/Linux installations and coupled Unity
operation remain unverified. No training or physical flight behavior changed.

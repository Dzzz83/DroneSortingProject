# Dashboard diagnostic logging plan

Status: implemented and locally verified on 2026-12-07. The user reviewed the
report and requested publication with commit message `add loggings to debug`.

## Goal and evidence

Produce one durable log file that the collaborator can send after reproducing
`ERR_CONNECTION_REFUSED`. The remote root cause is still unknown.

Confirmed from the code and supplied output:

- The command requested the dashboard. Preflight passed, but preflight only
  validates the map and briefly binds the port; it does not start the ROS node.
- `internal/start_ros.sh` checks flight nodes and the endpoint, not the dashboard's
  HTTP service. Its READY signal and printed URL do not prove the map is available.
- The supplied log shows the dashboard process launching and the run eventually
  shutting down. It contains no dashboard-ready message or explanatory traceback.
- `dashboard.py` imports dependencies before its exception handler and only catches
  OSError/ValueError, logging their messages without tracebacks. Some failures can
  occur before its logging starts, so roslaunch output must also be preserved.
- Normal restart cleanup can delete previous `camera-demo-*` directories. This
  could explain the missing old path, but remote deletion was not verified.

Do not assume sudo, spaces in the checkout path, networking or dependencies caused
this incident. Preserve loopback binding, read-only observation, both avoidance
modes, mission logic and safety settings. A later dashboard failure must continue
to leave flight running.

## 1. Create a durable diagnostic file

- Write `ROS1/build/dashboard-diagnostics/<run-id>.log`, outside the run directories
  removed during restart. Keep reports ignored by Git. Print the absolute path at
  startup and shutdown, with an instruction to send that file.
- Create it before dashboard preflight so dependency/map/port failures are captured.
  Preserve the same run identity across systemd launcher re-execution without
  truncating the file. Explicitly pass its path into the selected ROS environment
  and dashboard process rather than relying on inherited container/sudo variables.
- Record timestamped, flushed events: run ID, Git revision/dirty status, selected
  workflow and avoidance mode, native/Distrobox selection, user ID, Python path and
  version, relevant dependency versions, resolved package/map/assets paths and
  configured bind address/port. Do not dump the environment or high-rate telemetry.
- Make failures to write diagnostics visible. Keep logging low volume and avoid
  introducing a general logging framework.

## 2. Capture dashboard startup and failures

Primary files: `ROS1/package/nodes/dashboard.py`,
`ROS1/scripts/internal/config.sh`, `ROS1/scripts/internal/start_ros.sh` and
`ROS1/scripts/run_demo.sh`; inspect callers before changing interfaces.

- Establish diagnostic handling before third-party imports. Log dependency import,
  ROS initialization, package/map lookup, asset validation, observer setup, HTTP
  setup and successful listening as distinct startup stages.
- Record unexpected exceptions with full tracebacks and preserve nonzero exits.
  Distinguish normal ROS shutdown and interruption from failure. Clean up resources
  acquired before a partial startup failure. Reuse Python/ROS logging and avoid
  recording the same traceback twice in the shared report.
- Flush ROS child output promptly. Preserve relevant roslaunch output for errors
  that prevent the node from executing, including interpreter/permission/import
  failures. Attach bounded ROS/supervisor log excerpts with source paths and
  explicit truncation markers, both on startup failure and final shutdown.
- Record shutdown reason and available child exit statuses. Logs must remain useful
  while the run is active and after Ctrl+C; earlier events must not depend on a
  clean exit to reach disk.

## 3. Verify dashboard readiness

- When `--dashboard` is requested, require a bounded local HTTP probe before
  announcing dashboard readiness. Validate a dashboard-specific response rather
  than accepting an arbitrary listener on port 10002.
- Log the probe URL, timestamp, response or connection error, and available ROS
  node/process status. On startup failure, print the report path and exit through
  existing cleanup. Do not announce a working dashboard solely from flight-node
  registration or preflight success.
- During the demo, check HTTP health at low frequency with bounded timeouts. Log
  transitions between reachable and unavailable and warn once per transition.
  Later observer failure must leave flight running; do not continuously spam logs.
- Keep native and Distrobox behavior explicit. A successful probe inside ROS proves
  availability there, not reachability from a browser in a different environment.

## 4. Add focused regression coverage

Extend existing launcher/dashboard/process tests and reuse their fixtures. Cover:

- Successful HTTP startup and accurate ready reporting.
- Import failure, occupied port, invalid/missing map or web assets, and early node
  exit: the report contains the actual error and traceback where applicable.
- An unrelated HTTP listener, or ROS registration without working HTTP, does not
  count as dashboard readiness. Startup timeouts remain bounded.
- Later dashboard loss warns without stopping flight; normal shutdown is labelled
  correctly.
- Checkout paths containing spaces, explicit report-path propagation, no truncation
  on launcher re-execution, and report survival through normal restart cleanup.

Use controlled local HTTP/ROS fixtures for failures. Tests must not stop unrelated
services, require root or start a full Unity mission.

## 5. Verify, document and publish

- Update existing README/dashboard troubleshooting sections with accurate readiness
  behavior, the durable log location and the reproduce/send procedure below.
  Update the context map only if reusable files or entry points are introduced.
- Run affected buffered Noetic tests and `bash ROS1/scripts/run_typecheck.sh` for
  Python changes. Run `bash -n` on changed shell scripts. Perform one focused
  same-agent self-review and inspect the final diff and cleanup behavior.
- Smoke-test the real dashboard in the configured Noetic environment, confirming
  HTTP response and saved diagnostics. Exercise a controlled startup failure and
  confirm its report survives normal restart cleanup. A full delivery mission is
  unnecessary for logging changes; report any unverified integration behavior.
- Commit and push the reviewed diagnostic change on the current branch for the collaborator
  to pull. Preserve existing unrelated documentation cleanup edits. Inspect
  overlapping documentation hunks and stage only relevant changes; do not silently
  discard or include the earlier cleanup in this commit.

## Collaborator reproduction after publishing

1. Pull the published branch. Run as the regular user:
   `UNITY_MODE=manual bash ROS1/scripts/run_demo.sh --course-delivery --dashboard`.
   If earlier sudo use causes permission errors, diagnose the specific paths;
   do not prescribe recursive ownership changes without evidence.
2. Keep the launcher running and open `http://127.0.0.1:10002/`.
3. If the report shows successful HTTP readiness but the browser still refuses,
   run `curl -I http://127.0.0.1:10002/` in the browser host's terminal and send
   that output too. Server logs cannot infer a remote browser's environment.
4. Stop normally with Ctrl+C and send the one printed diagnostic file. It must
   survive a subsequent demo restart. Share it directly rather than committing it;
   it contains local paths and machine details. Manually delete it after diagnosis.

## Acceptance

One durable file records preflight, startup, verified readiness, observed service
loss and shutdown, including relevant tracebacks and launch errors. Failure to
start the requested dashboard is visible before READY; later observer failure
continues to leave flight running. Logs remain available after restarting.

Report only verification actually performed and the pushed commit. The original
remote failure remains unresolved until the collaborator's evidence identifies
its cause; local logging tests do not establish that the remote bug is fixed.

## Execution results

- Added `dashboard/diagnostics.py`, a standard-library report writer and HTTP
  probe CLI. The combined launcher creates the report before dashboard preflight,
  passes its path through systemd/ROS explicitly and prints it for sharing.
- Added dependency/runtime metadata, startup stage events, full node exception
  tracebacks, map/asset paths, HTTP readiness/health transitions and shutdown
  events. Final bounded ROS/supervisor excerpts retain errors from a node that
  could not execute. Reports are outside disposable run directories.
- Added `/api/health` and startup validation of required HTML/CSS/JavaScript.
  HTTP readiness now gates combined dashboard startup; later observer failure
  warns without stopping flight. Partial observer startup cleans subscriptions.
- Updated README, operations, troubleshooting and the component/test index.
  Existing unrelated documentation cleanup remains in the working tree.
- Passed 69 focused Noetic tests: 30 dashboard tests, 22 launcher tests,
  11 process/cleanup tests and 6 launch-graph tests. The dashboard group includes
  a real HTTP/map/asset smoke test against an isolated ROS master, normal shutdown,
  occupied-port and missing-map failures. The launcher group exercises startup
  rejection and later observer loss without stopping its flight-process fixture.
- Verified import/preflight tracebacks, service identity, bounded log excerpts,
  health transition suppression, paths containing spaces, explicit scope-path
  propagation and report survival through actual normal cleanup logic.
- Pyright passed with zero diagnostics. Changed shell scripts passed `bash -n`.
  Performed one focused same-agent review; final content/diff checks passed.
- The initial isolated ROS fixture lacked Noetic's CMake package prefix/library
  paths, causing rosout startup failure. Correcting the fixture environment made
  the real smoke tests pass. This does not diagnose the collaborator's machine.
- No full Unity delivery run, remote-machine reproduction or actual systemd/
  Distrobox re-execution of a full demo was performed. Those launcher boundaries
  use fixtures; actual dashboard execution was tested in the Noetic container.
  Temporary test reports/services were cleaned up. Publication follows the user's
  separate request after reviewing the implementation report.

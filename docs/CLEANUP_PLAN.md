# Project cleanup plan

## Outcome and scope

Status: scoped execution applied locally on `feat/arrows` (uncommitted); host
Unity `6000.6.0f1` compile verification and explicitly deferred items below
remain open. This replaces the completed milestone-2 cleanup plan. Its
historical results remain in
[verification](verification.md#earlier-cleanup-checkpoint--2026-12-13).

Reduce stale instructions and duplicate documentation, and selectively reclaim
reproducible local artifacts. Preserve current behavior and the evidence needed
to interpret it. This plan does not authorize implementation, deletion, commits,
pushes, branch changes, training, or dashboard feature development by itself.

Use AGENTS.md and the project-cleanup skill during execution. Apply the relevant
documentation skills when substantially rewriting their owning documents.

## Preserve

- Stay on the current branch (`feat/arrows` at audit time). Preserve existing
  uncommitted Unity fan-removal and documentation edits; do not reset them.
- Keep the web direction feature and PPO recovery/generalization sections in
  [PLAN](PLAN.md). Do not interpret cleanup as permission to advance training.
- Keep frozen models, training results, manifests, hashes, pinned environments,
  source snapshots, published `artifacts/ppo/` evidence, and necessary licenses.
- Preserve ROS movement authority, Unity execution, sensing, coordinates,
  loaded clearance, STOP/reset/queue contracts, package mechanics and visual
  localization. Keep retained PPO probability telemetry and its tests.
- Do not delete `ROS1/build/` as a whole. Ignored material can contain the only
  copy of evidence. Age, size, filenames and low reference counts are not proof
  that something is disposable.

## 1. Confirm the deletion boundary

Inspect current Git status and diffs, and check which projects/processes are
active before touching local artifacts. Reuse the audit findings, confirming only
facts needed for deletion. Keep the candidate inventory in the execution update;
do not create another permanent cleanup report or archive.

For each candidate identify its consumers, unique information, recoverability,
and proposed action. Retain uncertain material and state what evidence is missing.

Done when tracked edits are understood and each proposed deletion has a concrete
reason and known preservation boundary.

## 2. Retire stale documents and repair navigation

- Remove `GEMINI_PROMPT.md` after confirming its completed cleanup assignment is
  fully represented by current code and docs. Remove its handoff reference.
- Retire `extended-yard-handoff.md`: check its unique scene-authoring and
  acceptance requirements against operations, contracts, and verification first.
  Preserve only requirements still needed in their authoritative locations.
- Reduce `CHECKPOINTS.md` to acceptance criteria still used by retained workflows,
  or remove it if nothing unique remains. Remove obsolete execution directives;
  never manufacture acceptance for previously unaccepted checkpoints.
- Update incoming links in README, operations and other retained documents in the
  same change. Keep this new cleanup plan only while it is actionable; remove its
  prominent README link when cleaning the documentation navigation.
- Correct the Editor-availability statement in HANDOFF using actual execution
  evidence. Keep HANDOFF focused on continuation, within 600 words.

Done when current navigation leads to current instructions and no removed document
is the sole source of a necessary requirement.

## 3. Consolidate current guidance

- Shorten README's extended historical results discussion. Keep supported setup,
  commands and meaningful operating limits; link existing reports for trial detail.
- Update `cpu-benchmark.md` to distinguish the original benchmark from the later
  v2 benchmark and recorded i9 selection. Replace stale current-state claims.
- Keep `verification.md` and `DEBUG.md` as evidence and investigation references.
  Do not delete failed attempts, limitations or results merely to shorten files.
- Check the design tooling's expectations before changing `DESIGN.md` and
  `.impeccable/design-full.md`. Their matching token frontmatter is confirmed,
  but the linked summary/full-guide arrangement may be intentional. Consolidate
  only if tooling and the authoritative source remain clear.
- Establish whether the team still uses `plans/team-overview-plan.docx` before
  retiring it. It describes an older two-algorithm/full-delivery proposal; preserve
  it if ownership or continued use is unresolved.

Done when setup, operations, contracts, active plans and measured evidence have
clear owners, with no contradictory current-state claims introduced.

## 4. Reclaim only confirmed reproducible artifacts

Audit measurements: `ROS1/build/` about 58 GB; main Unity `Library/` about 6.1 GB.
These are total sizes, not promised reclaimable space; remeasure before acting.

Start with `ROS1/build/ppo-uv-cache/` (about 5.2 GB) and generated caches inside
inactive staged Unity projects. Inspect the `i9-control-preflight*`, release and
`i9-control-clean` directories individually. Separate regenerable `Library`, Temp,
and build output from frozen source, reports, logs, manifests and checkpoints.
Never delete an entire staged project just because it contains a large cache.

Only remove caches after confirming no active consumer and that regeneration
remains feasible with retained dependencies. Keep original evidence paths intact.
Close the relevant Unity instance before deleting its caches. Leave the main
Unity Library in place unless its reimport cost is explicitly part of the agreed
cleanup. Report actual reclaimed space and any deferred candidates.

## 5. Investigate optional asset candidates without broad pruning

Some materials have no incoming serialized asset references in the initial scan.
Before removal, check GUIDs across Assets and ProjectSettings, Editor generators,
Resources/string loading, prefabs, scenes, shaders and build registration. Preserve
asset/meta pairs and required third-party notices. Remove only proven unused
assets; otherwise defer. Do not expand this into runtime refactoring or deletion
of Windows/Linux helpers serving different environments.

## Verification and completion

From the repository root:

- Run `git diff --check`, inspect the final diff, and check relative Markdown
  links/anchors and dangling references to removed files or GUIDs.
- Run `python3 scripts/check_handoff.py` after editing HANDOFF.
- For documentation/cache-only changes, do not launch a mission or rerun unchanged
  training tests. Confirm retained environments and evidence remain available.
- For Unity asset/C# changes, compile in Unity 6000.6.0f1 and inspect compiler logs
  and affected scene/prefab references. If unavailable or locked, report the gap.
- If Python changes become necessary, run affected buffered Noetic tests and
  `bash ROS1/scripts/run_typecheck.sh`; shell changes require `bash -n`.

Stop on missing evidence or an unsafe deletion boundary and complete unaffected
work. Report material changes, retained/deferred items, actual checks and limits.
Do not claim physical flight success from static checks. No rollback from Git is
available for deleted ignored files; preserve uncertain material before deletion.

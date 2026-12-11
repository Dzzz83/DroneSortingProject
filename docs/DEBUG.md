# Reference sensing freshness: historical repair and open recheck

## Paused study continuation — 2026-12-11

Implementation is paused again at the user's request. The shared occupied-cell mapper
now avoids duplicate-coordinate sorting with a tightly bounded bitmap, preserving
exact cells, timestamps/order and expiry results against reference/replay checks.
The fresh original combined run still fails at 0.6041 s. Later mount candidates
also fail live timing: downward-ranges 0.7410 s; four heads 1.0176 s and never ready,
with two stale decode rejections. These do not resolve the older refactor outlier.
See [verification](verification.md#occupied-map-throughput--2026-12-11) for details.

The 25 static phase cases distinguish view gaps from timing. A steeper camera
pitch supplies package-region depth in the five tested poses, but no recognition,
full surface coverage or moving clearance is established. The metadata I/O failure
probe confirms settings/session cleanup. The 5 m approach check now finds no
package-region returns from downward-85, but finds returns from side-oblique.
Oblique wall/floor calibration and all five pose checks pass. Calibration parking
now bounds camera optical-depth far corners rather than assuming Euclidean range.
Short loaded camera-only passive runs remain below 0.5 s: downward 0.3217 s and
oblique 0.3401 s, without RGB/detection. Both miss the body-height bar and overhang
in new geometric checks, leaving those regions unknown; the existing top LiDAR
sees both. The oblique-camera/top-LiDAR combination is therefore being tested as
an unranked candidate. No complete workload or moving acceptance is claimed.
[HANDOFF](HANDOFF.md) gives the exact continuation point and evidence paths.

The side-oblique live replay exposed an evaluator error: a valid floor ray
parallel to the wall had an infinite candidate wall-intersection distance.
`calibration_errors` substituted zero only when building its diagnostic endpoint,
then admitted that point using rectangle bounds without requiring a finite
intersection. The resulting wall maximum was infinity, not a sensor error.
Selection now requires a finite positive plane intersection; the existing
independent floor/support test also checks that its parallel wall sample count
is zero. Regenerated side-oblique replay passes (wall 0.000698 m, floor
0.007400 m maximum error); sensor/map code and
freshness thresholds are unchanged.

Live single-head runs also logged connector queue-full warnings around startup,
with 49 metadata/images received from 53 saved captures each. Their sampled steady
freshness results do not establish lossless transport. Keep these warnings and
check subsequent startup separately. Inspection confirms that normal telemetry
publishes during the ten-second disconnected warm-up, and the connector stores
overflow counts to emit warnings when it finally sends. The fixture now registers
study topics and connects before warm-up; setup/capture still wait for physical
settling/attachment. This avoids deliberately accumulating that backlog without
changing the connector or weakening queue bounds. Three new runs receive every saved study capture (155/155/153) and reduce the
cohort's queue warnings to 27, not zero. They still fail at
0.7217/0.7271/0.7104 s, so startup backlog does not explain the steady failure.
Only 38/38/38 camera and 38/38/37 LiDAR sequences appear integrated; the bounded
latest-frame slots replace work the mapper cannot keep up with. A separate
declared 4 m window experiment retains all rates/resolution/deadlines but still
fails at 0.5832/0.5912/0.5911 s. No universal connector repair or complete
workload acceptance is claimed.

### Added RGB/inference workload and recorder cost

A real CPU detector pilot with native 4 m mapping passes observed map freshness
at 0.4655 s, but vision has one unavailable health sample despite completed
inferences under 0.200 s. At that hold the previous processed acquisition is
0.5272 s old; the next completes 16.7 ms later. That is a real availability gap,
not permission to widen the limit or omit health messages. No detector boxes
appear in this partly occluded held-package view, so recognition is unverified.
3D localization/grasp processing is not yet included.

A serializer-only probe confirms 51–62 ms to save same-size depth/RGB buffers
with one `BinaryWriter.Write` per depth float. An endian-correct block write
reduces that probe to 0.86–4.72 ms. All 15 before/after artificial depth/RGB/JSON
file pairs match exactly; 17 Unity wire assertions include the old BinaryWriter
reference and duplicate-file CreateNew rejection. The artificial files were
removed after preserving hashes/timings, not counted as flight evidence. Three
fresh live runs were started before the user's stop. Run 17 has no vision
health holds (0.3353 s maximum), but map timing now fails at 0.5795 s (9/33
unready). The faster recorder increases achieved capture load; its component
speedup does not establish coupled timing success. Run 18 finishes physically
after its transport recorder ended early and cannot count as a workload trial;
run 19 never starts. No deadline, source interval, resolution or source activation
changed. Native 4 m depth/range-only earlier passes remain a distinct workload.

## Live study pairing and workload — 2026-12-11

The new passive study path initially received both native Image and JSON parts
without producing observations. A fresh run counted 255 of each part, with four
incomplete pairs per head and no decode rejections. Inspection of installed
Noetic `rospy.msg.serialize_message` confirmed that it overwrites top-level
Image header sequences with the publisher's shared-topic sequence. Matching that
field to each head's capture counter therefore cannot work. The receiver now
joins source optical frame + exact integer seconds/nanoseconds, and validates
source capture sequence separately from metadata. A regression executes Noetic
serialization and verifies that a rewritten header still joins correctly.

The earlier no-connection explanation was incorrect: retained endpoint logs show
connections and topic registration. Another retry reused a mapper pinned to a
different Unity session; its latched setup fault was expected. Start a fresh
mapper per run. An initial loaded attempt also hit a registration JSON error and
reconnected. The installed connector queues registration commands from both its
connection callback and main-thread registration through a shared serializer.
The fixture now completes study registration before starting its connection;
subsequent probes have no such startup error. This avoids the observed overlap,
but is not proof of a universal connector-race repair. No package code was edited.

Once joined, combined-head live workload still violates the unchanged 0.5 s age
limit. Initial publication maxima are 0.6411 s unloaded / 0.7437 s loaded. A small
offline component probe identifies about 53 ms of camera decode cost; most floor/
wall points were tested against every self box. Restricting exact inclusive box
tests to the enclosing self region reduces that probe mean to about 4.1 ms while
retaining endpoint positions, component-box gaps and shadows. During that review,
a regression also confirms and repairs the study decoder's accidental inheritance
of the production camera's fixed 0.2–15 m range; study limits now come from its
configuration, while production behavior is unchanged.

That decoder revision's loaded live check still fails at 0.7872 s (15 of 19 evaluated
publications unready). A processing sweep reaches 511 ms and the snapshot/count
step 39.3 ms; substantial integration cost remains. This is evidence against
claiming that the decode optimization solves throughput. Per-source decode/
integration and sweep/snapshot costs are now published for further investigation.
Source-loss probing confirms that newer camera/LiDAR observations cannot refresh
the withheld near-field source. Offline calibration/physical replay passes, so
those capture results alone do not establish live timing acceptance.

See [live verification](verification.md#live-study-transport--2026-12-11) and ignored
`ROS1/build/front-sensor-verification/live-transport-20261211/` for exact windows,
failures and reports. These new graph results omit detector/perception and do not
diagnose the older refactor's separate 0.5442 s outlier. Continue with bounded
timing experiments and phase visibility checks; do not change the deadline or
grant moving admission from this evidence.
Short loaded component probes then stay within the age limit: front camera alone
0.3127 s over 77 publications, LiDAR + near ToF 0.2967 s over 56, with no unready
samples or input rejections in either window. These support combined processing
load as a contributor, without isolating every delay or proving repeatability.
No sensor configuration is selected as sufficient from these probes.

## Problem and scope

The reference physics bench must retain the existing 0.5 s acquisition-age limit
under normal detector, passive mapping and perception workload. Earlier loaded
and unloaded runs passed physically but exceeded that limit. Implementation was
authorized on resumption; the legacy heuristic collision repair remains deferred.
The pre-refactoring reference workload passed three fresh runs per load state.
The [refactoring recheck](#refactoring-recheck--2026-12-10) records one later
publication-age failure; current strict timing acceptance remains open. These are
bounded bench results, not autonomous navigation or hardware validation.

## Reproduction and retained evidence

Use the normal host detector, `physics_demo.launch start_intent:=false
sensing_workload:=true`, `PhysicsFlightRosChecks.BeginSensing` or
`BeginLoadedSensing`, and the checker/observer commands in
[physics flight](physics-flight.md). Do not run tests/profiling concurrently.
Evaluate after five ready seconds and before intentional reset, as in the earlier
checkpoint. Preserve original acquisition timestamps and all stale-input holds.

Evidence roots under ignored `ROS1/build/physics-verification/`:

| Revision/evidence | Result |
| --- | --- |
| `resume-2026-12-10/sensing-{unloaded-1,loaded-2}/` | Original publication maxima 0.5851/0.5477 s; physical checks pass |
| `freshness-2026-12-10/` | Voxel-mask cost reduction alone still fails; unloaded/loaded maxima 0.6189/0.5333 s |
| `freshness-worker-2026-12-10/` | Live inbox passes three unloaded/two loaded trials, then loaded-4 fails at 0.6173 s; loaded/ retains a separate setup timeout |
| `freshness-budget-2026-12-10/` | Budget alone still fails loaded publication age at 0.8264 s |
| `freshness-fair-2026-12-10/` | Fair source selection alone still fails loaded throughput at 0.7782 s |
| `freshness-throughput-2026-12-10/` | Final three loaded and three unloaded runs pass physical checks and freshness |

Each revision retains source snapshots/identity, failed runs and timing/physical
traces. Final `summary.json` records intervals, counts and p95/max;
`sector-and-load-summary.json` records sectors, rejection deltas and load audits.

## Evidence and conclusion

The original worst samples took 224–336 ms waiting in the worker, with batches
near 296–303 ms. The detached batch froze queued captures while newer ones waited.
A live inbox fixed replacement, but count-only passes still delayed publication:
loaded-4 integrated camera evidence at age 0.3398 s, then finished a 343.77 ms pass
and added 46.74 ms snapshot/diagnostic work, reaching 0.6173 s at publication.

Pure oldest-timestamp selection can starve the camera slot: newer frames replace
it before it becomes older than waiting LiDAR sectors. Alternating ready sources
fixes this regression while retaining timestamp order within LiDAR. Throughput
was also necessary: the fair loaded failure had 441.55 ms LiDAR wait plus 85.21 ms
integration, with regular captures and no large physical frame gaps.

Earlier isolated recordings also had a 0.6043 s gap between camera capture
messages. Capture stalls versus missing transport messages were not conclusively
isolated. The final repeatability result does not establish a universal latency
bound or explain every historical outlier.

## Repair

- Select from the live five-slot inbox; alternate ready camera/LiDAR sources and
  preserve timestamp order among LiDAR sectors. Same-slot replacement remains bounded.
- Yield between integrations after 100 ms or five captures to provide publication
  opportunities. Individual integrations remain atomic and can exceed the budget.
- Mark free voxels in a bounded boolean mask rather than storing/sorting duplicate
  ray visits. Use explicit XYZ operations and compact traversal arrays only when
  enough rays finish. Retained finished rays stay fixed; repeated marks are idempotent.
- Copy self-filter candidate points once and union the same inclusive boxes before
  masking hits. Endpoints, ownership, self shadows and unowned returns are preserved.

Focused Noetic probes preserve exact results: reduced compaction changes medians
29.67→22.39 ms for 4,096 rays and 138.86→96.11 ms for 30,000 rays; a 300-box decode
changes 156.48→24.32 ms with identical points/hits. These are synthetic cost probes.
No acquisition retimestamping, TTL extension, reduced beam/pixel sampling or
unknown/occupied relaxation was used.

## Verification and continuation

The final sourced Noetic suite passes **495 tests without skips** (26.910 s),
including replacement, fair source service, publication budget, bounded arrivals,
multi-box self classification and existing ray-equivalence/expiry/reset checks.
Configured type checking has zero diagnostics. AST parsing and diff checks pass.
Focused same-agent code review found no remaining correctness/readability issue.

All six final ROS benches and independent physical observers pass hover, position,
yaw, intent loss, command expiry and moving reset. The 2,181 map/publication pairs
in the declared intervals have no age over 0.5 s. Maximum map/publication age is
0.3760/0.4206 s unloaded and 0.3642/0.4083 s loaded. All four LiDAR sectors are
recorded in every run, with zero new rejected captures in those intervals.
All loaded self-geometry audits pass; maximum joint error is 0.00003058 m.

Host-terminal `podman unshare id` restored Noetic namespace access; rospy and
NumPy 1.17.4 imports succeeded. CLI keyring delays caused a retained readiness
setup timeout; final fixtures used the documented direct Editor launch. Console
reads during final runs reported zero errors; fixtures exited normally afterward.
No scene, prefab, C# or Unity project-setting change was made in this repair.

The next plan work is configurable sensor capture and its geometry/admission
checks. World-axis masks do not authorize arbitrary-attitude navigation; no
sensor arrangement is selected as sufficient for the complete warehouse job.
The failed legacy heuristic repair remains deferred. Task-owned services are
stopped; failed evidence and source manifests remain available.


## Refactoring recheck — 2026-12-10

Using the debugging skill to investigate final refactoring acceptance. The
rendered 36-trial matrix and lifecycle cancellation/assertion/report-failure
probes now pass after the competing GPU workload was closed. No limits changed.
The first unloaded sensing run passes (maximum publication age 0.3732 s).
The second passes physical checks but fails freshness once at 0.5442 s, with
zero new rejected captures. Evidence: ignored
`ROS1/build/refactor-verification/live-resume2/`.

At the outlier, map age is 0.4704 s. The latest package observation was integrated
at age 0.0906 s; a later LiDAR integration took 182.35 ms, then snapshot and
clearance diagnostics took 59.19/13.90 ms. This explains the observed age growth;
it does not yet establish why that integration was slow or whether refactoring
introduced a regression. The completed repetitions and baseline comparisons are
recorded below; they do not resolve the cause. Retain the failure. Do not
retune freshness limits or add algorithm changes to mask a structural regression.
The historical six-run acceptance above applies only to its earlier revision.


The completed refactoring series has six passing physical benches, three passing
loaded freshness runs and two passing unloaded freshness runs. One unloaded
publication sample fails at 0.5442 s among 2,156 map/publication pairs; no accepted
window has new rejected captures. Two saved-baseline mapping comparisons pass at
0.3613/0.4491 s. They do not establish the spike's cause or rule out a regression.
The checker's last pre-RESET velocity sample defines the end of evaluation;
using the first observed reset packet incorrectly included reset-era callbacks.
Correcting that boundary removes a baseline reset-related rejection, while the
refactored publication failure remains. No production algorithm, scheduling rule
or limit was changed in this investigation. Functional/rendered/lifecycle and
one physical legacy delivery check pass; strict sensing acceptance remains open.

The user agreed to resume original-plan capture/test-area development with this
issue retained. No performance repair or threshold change is part of that
decision. Original-plan implementation has since added a separate stationary
[study capture/replay path](sensor-study.md), without closing this full-pipeline
timing failure. Moving readiness still
requires the applicable freshness and stopping/clearance evidence. The
[freshness-budget research](research/sensing-freshness-budget.md) found no validated
replacement for the provisional 500 ms cap.

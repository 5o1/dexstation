# B1/B2 implementation notes

Current evidence eligibility follows [EVID-FIX](evidence-unknown.md). That
contract supersedes historical statements below about inferred penetration
coverage, numeric metadata sentinels, or credit from incomplete episodes.

This implementation targets the B0 draft at `945ad12`. The specification and
three schemas are unchanged. Neither the implementation nor its synthetic
fixtures freeze the benchmark or establish simulation/hardware performance.

The package is `src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark`.
It depends only on Python and NumPy. `revelation.Event`, `Condition`, and
`Revelation.visible(now_s)` implement the fixed shared interface. Visibility is
cumulative, sorted by `(start_s,id)`, independent of poll history, and closes
whole groups. The caller delivers the first eligible cue tick, records nominal
and delivered times, and sends only visible Events to a controller. Never give
a controller the evaluator's Revelation object, task files, manifests, or seeds.

`legacy.events_from_legacy(doc)` reproduces `Timeline` and `task_steps` floating
addition order. Evaluator metadata `benchmark_clock.origin_s` and `cycles`
select a finite clock. The named `legacy-clock-v1` defaults are origin zero and
one cycle, with the legacy missing-gap default of one second. A looping
controller's readiness-dependent real epoch is not derivable from its relative
task catalog. The scorer never discovers a task or establishes success from
controller labels.

`scorer.score_episode(events,times,values,*,end_s,y_down,physics_rate_hz,...)`
accepts normalized `[N,32]` source arrays, explicit Y convention and source
rate. Real callers must supply immutable `available` and `task_mask`; omitted
masks are permitted only with explicit `fixture=True`. Production omissions
remain unknown and prevent official credit. The task mask
never suppresses available unwanted channels. `angles` preserves exact task-file
radians beyond the shared cue interface's sector names. `tasks` supplies task
windows and step IDs. Initial idle belongs to the first task, gaps to the
preceding task, and the final tail to the last task.

`EpisodeScorer.append(times,values)` accumulates contiguous chunks without
resetting state. `finalize()` runs the same saved-log scorer. Every synthetic
F fixture is compared against replay across seven cuts. This proves equivalence
of chunk ingestion and saved-log replay; it is not an independent second scorer
or acceptance of a live evaluator/clock path. Prefix finalization can report
unverified steps while the remaining log is absent. This accumulator retains
arrays in memory and is not a bounded-memory realtime service.

Telemetry is an evaluator-owned dictionary. `coverage` declares detector names
`engine_clamp`, `non_finite`, and `penetration`. `fields` maps available physical
field names to numeric arrays; optional unavailable fields can be `None`.
`times` supplies their timestamps. `clamps` contains `{time_s,joint,velocity,
engine_cap}` records. `qdot` and `engine_caps` enable the proximity fallback;
`explicit_clamp_flags_available=True` gives explicit clamp flags precedence.
`penetrations` contains `{pair,times,depth_m,observed,exempt}` records; depths are positive
penetration in meters from signed distance, not contact force. Exempt pairs
must be declared upstream. `diagnostics` accepts scalar metric objects with
value/unit/source/unavailable_reason. A coverage name cannot certify required
penetration pairs or intervals. No supported production certificate exists yet;
penetration coverage stays unknown. Masked depths cannot witness failures.
Observed numerical failures still prevail over unknown coverage.
Missing samples/tails remain incomplete. No hardware force or speed cap is
invented; large finite force/speed is diagnostic only.

The report follows the existing structural schema. Expected/actual ledgers,
correct/wrong/timing substitutions, one-to-one matching, edge/cycle totals,
phase/owner/affected-step ledgers, persistent-state overlap durations, scheduled
occupancy/interruption, analog errors, residual jitter/TV, raw diagnostics,
release persistence, groups, tasks, and disjoint/multi-tag strata are emitted.
Unavailable telemetry uses null metric values with reasons. Source logs remain
the evidence; the report is not evidence of a successful plant rollout.

Profiles live in `data/benchmark/profiles`. Every O1–O11 record has an ID,
version, status and values. Values inherit their record's status. The default
`owner-same-group-draft-v1` uses `same-group-only-v1`: other-group false presses
are still counted and flagged, while the step can pass. The separate
`all-false-draft-v1` selects `all-press-post-false-v1`. F24 explicitly selects
that stricter fixture profile. Both policies count global FP exactly once.
Other open choices remain `draft-default`. These names do not imply owner
approval or a frozen release.

`generator.generate(seed,suite=...,split=...)` and lazy `iter_suite` use PCG64.
The manifest pins NumPy's version and publishes exact counts. Atomic generation
is exhaustive over controls/actions/levels/directions/durations. Transitions
are every ordered atomic-template pair times the gap grid. Combos declare all
184 unordered inventory pairs except D-pad pairs, at both common durations;
analog directions/amounts are seeded representatives, not a full Cartesian
product of analog members. The five game-like templates compose movement and
action, aim and trigger, menu/item, mash, and mixed tempo. Continuous movement
spans multiple primitive intervals; sequence length and timing choices are draft
profile parameters. `realization_labels` recovers evaluator-owned tempo/split/
transition labels from the generator record. The explicit compositional split
reserves three-control simultaneous groups, absent from development groups.
Fresh random seeds alone are not called compositional generalization.

Twelve development files are archived: ten disclosed game-like seeds plus one
exhaustive atomic and one declared-combo file. The 177,504 transition cells are
available lazily and through the CLI; they are not duplicated in the repository.
No held-out seed or task file is archived. The generation CLI refuses to write
held-out files inside this repository. Hidden task files and manifests belong
only in evaluator storage outside controller access.

CLIs, with `PYTHONPATH=src`:

```sh
python scripts/tasks/xbox_gamepad_v3_4/benchmark_generate.py \
  --seed 2026112000 --suite atomic --output /tmp/development-atomic.json
python scripts/tasks/xbox_gamepad_v3_4/benchmark_score.py \
  --signals /tmp/episode/signals.npy --task /tmp/development-atomic.json \
  --adapter /tmp/episode/adapter.json --source-rate-hz 1000 --y-sign down \
  --telemetry /tmp/episode/numerical-telemetry.json --output /tmp/episode/score.json
```

The adapter file contains `available[32]` and `task_mask[32]`. The saved signal
array contains time plus 32 channels. `--metadata` accepts explicit protocol,
observation, version/artifact and attempt records. Legacy CLI conversion requires
explicit `--legacy-origin-s`, `--legacy-cycles`, and `--end-s`. A catalog alone
is insufficient to establish an archived episode's absolute clock.

Owner Ruling 1 authorizes additive registry edits. Four serialization constants
(task, revelation, score report, and signal interpretation) and their inventory
entries are added to `src/dexstation/contracts/versions.py`. Twelve new benchmark
module entries are added as separate lines to the import-layer JSON. Existing
entries retain their order and text. Owner Ruling 2 confirms that the profile/policy/build IDs are also serialized
and must satisfy the repository inventory invariant. Their 21 existing literal
values are preserved and registered as named constants and `VERSIONS` entries
in clearly delimited blocks marked “benchmark draft identifiers pending freeze
(B4)”. The format reference adds rows for all 25 benchmark constants, each
marked as a draft pending B4 freeze. Existing constants, registry entries,
documentation rows, and checks are unchanged.

Ruling 1 also authorizes the N1 archives' reconstructed origin, 4.466 s. Reports
label it exactly as “legacy controller-started timeline origin (startup ready +
0.5 s), reconstructed; not an evaluator-owned clock”. The optional report field
`official_validity` is constrained to `not official`; its schema annotation was
added explicitly for this ruling. Event counts and numerical validity keep their
original meanings, and retrospective runs receive no official success credit.
`versions.cue_clock.source` and the timeline-origin diagnostic carry the label;
an artifact contains every archived start/end consistency check at 1 ms tolerance.

The named `legacy-n1-replay-r1` profile records the ruling and a draft prefix
policy: retain every step of every task that started before capture ended,
including the incomplete final task, and extend the reference horizon through
its release tail. Thus these 130 s captures retain 90 expected steps, including
three from the final task omitted by the 87-result legacy inclusion set. Their
reference horizon ends at 132.28266666666667 s; no observations are synthesized
past 130 s. Startup origin is supplied by the ruling, never fitted from labels.
Archived labels only check the reconstructed clock, independently of scoring.

B3 runner requirement: the evaluator owns the future episode/task origin,
records it in the episode together with the finite schedule and termination,
and supplies the clock to the controller. A controller must not set, restart,
or readiness-delay that origin. The legacy reconstruction is not a substitute
for that evaluator-owned clock or for complete physics telemetry.

Proposed specification/schema clarifications, not semantic edits:

- Add an evaluator-owned absolute clock and finite schedule/termination artifact
  for legacy migration. Do not infer it from controller completion labels.
- Permit explicit unknown/nonconforming legacy information conditions in reports;
  current-plus-next-task preview is not the draft one-second rolling condition.
- Completed by EVID-FIX: absent wall elapsed time and missing counters are null
  with unavailable reasons. Historical profile sentinel values remain archived
  configuration only; the production scorer no longer uses them.
- Review the O11 absolute floating comparison tolerance of `1e-12`. Timestamps
  are not rounded; this numerical convention applies to inclusive time/accuracy
  comparisons. Sector boundaries follow the stated formula without hysteresis.
- Review exact sequence counts/lengths and the declared pair-product scope after
  coverage/runtime review. Current development choices are reproducible drafts.
- A strict hold/interruption profile can fail every delayed short press even if
  the legacy scorer passes it. Such disagreement is not evidence of a mechanical
  cause. B3 numerical-resolution/live-clock studies and independent replay remain
  outstanding before freeze.

## B3 integration preflight: stopped at the physical-evidence gate

The B3 audit of base commit `e4a289452f2babed2d7af34cd82159eb244d4ce3`
found incomplete signed-distance coverage. No runner, physical logger, external
clock adapter, or official baseline is implemented or executed by this change.
The task explicitly requires stopping if required evidence needs an upstream
backend change; backend and collision-policy changes are outside B3 ownership.

`backends/sapien_physics.py:250-253` assigns every collision shape on a given
robot the same self-collision ignore bit. The corresponding policy is also
documented in `backends/sapien_render.py:10-11,191-197`. This is broader than
the specification's authored rigid-overlap and explicit coupled-link exemptions.
Neither the benchmark nor the backend declares a complete, approved exemption
list that turns all nonadjacent same-arm body intersections into exempt pairs.

The available contact reader is `scene.get_contacts()`. Its contact points
expose signed `separation` and `impulse`, and contacts expose `bodies` and
`shapes`. These are useful measurements for generated contact manifolds. An
absent manifold for a filtered pair supplies no signed distance and must not be
recorded as zero penetration. `contact_force()` and `_has_robot_contact()` both
consume this same contact list; neither fills that gap. The backend contract
has no arbitrary collision-shape-pair distance query. Installed SAPIEN
`PhysxCpuSystem` exposes contact retrieval and closest-hit raycasting, but no
arbitrary shape-pair signed-distance query. Raycasting is not such a query.

This conclusion is a source/API coverage finding, not a measured penetration
or an assertion that a particular episode self-intersects. The installed
station API was inspected under the shared measurement lock, without creating
or stepping a scene: SAPIEN `3.0.3+concon.physx5.6.1.a3`, gamepad physics
`0.4.3`. `PhysxCollisionShape.set_collision_groups` documents the ignore-bit
filter. `PhysxArticulationJoint.get_max_velocity` **is** available; an absent
engine-cap getter is not the blocker. Actual cap values and the proximity
detector still require live validation. No threshold was selected or tuned.

The intended runner/evidence contract remains pending implementation:

- Declare held-neutral pre-roll before execution; the evaluator fixes the task
  origin, finite schedule, and release-tail endpoint before controller polling.
  Readiness, restart requests, and controller labels cannot move those times.
- Deliver only the cumulative Events returned by `Revelation.visible()` at
  each declared cue tick. Keep task files, hidden schedule, and the Revelation
  object evaluator-only. Log each first delivery, nominal reveal boundary,
  delivered lead, and strict preview-boundary behavior.
- Retain all 32 raw channels, immutable availability/task masks, joint states,
  body poses, non-finite indicators, engine-cap evidence, and signed contact
  separations/impulses on every 1 kHz physics step, from pre-roll through the
  endpoint. Retain the separate 60 Hz game stream without interpolation.
  Compact arrays belong outside source control. A final array schema is not
  claimed here.
- Give shape pairs stable IDs and explicit upstream exemption/coverage records.
  Preserve missing distance evidence as missing. Log robot-to-gamepad force
  summaries with the force/impulse sign convention and timestep.
- Preserve the external schedule and denominator on abort; record planned and
  captured ticks separately. Missing samples make evidence incomplete, not
  proof of a physical miss or numerical invalidity.
- Bind source/task/profile/scorer/controller hashes, applied physics/mechanics
  snapshots, origin and termination, wall elapsed time, realtime factor, and
  compute/command latency to each run. Keep legacy behavior unchanged unless
  the optional external-clock adapter is explicitly selected.

Upstream must provide read-only signed-distance coverage for required filtered
pairs, with stable shape identities and an explicit exemption/coverage ledger.
Adding observation must preserve the applied collision response. Re-enabling
self-collision would change the plant and is not a logging fix. Alternatively,
the owner must explicitly revise the required pair scope; B3 does not silently
exempt all self-collision-filtered pairs or assert penetration coverage.

The minimum proposed upstream verification compares a known separated and
overlapping pair with the same filter settings, checks signed distance against
analytic geometry, and confirms that filtered overlap remains observable.
An enabled-contact pair is the control. Then audit the actual episode pair
inventory against the supplied exemption ledger at every recorded substep.
These physical checks have not been executed. B3 resumes only after that
evidence gap is resolved; the three repeats and all scorecards remain pending.

## B3 Ruling 1 and resumed integration

The owner confirmed the original stop and resolved the §8 ambiguity: only
engine-resolved, collision-enabled pair manifolds contribute penetration to
numerical validity. Same-arm self pairs filtered by the unchanged station
collision policy are physical-plausibility diagnostics, computed offline from
every recorded 1 kHz actual joint state and never invalidating a run. This is
a proposed §8 pair-scope clarification for owner review, not a new physical
threshold or an edit to the scorer/profiles. It follows issue 9 item 3: only
numerical distortion invalidates runs. Collision-response filtering is not a
solver failure. No collision policy or backend change is needed under this
ruling. Read-only use of the contact library's geometry utility is authorized.

`benchmark/runner` owns finite lockstep tick counts. A declared held-neutral
pre-roll ends at the fixed evaluator origin. Catalog start offset and complete
endpoint are evaluator metadata. The controller cannot move them. Only
`Revelation.visible()` output crosses the cue interface; each first delivery
records nominal boundary, actual simulation time, and delivered lead. Polls
occur at the first physics tick at or after each 60 Hz control deadline;
preview's right boundary remains strict. Legacy catalog conversion is one
finite cycle. The default preview window is the existing draft 1.0 s; a
no-preview condition requires explicit lead. Pre-roll and legacy start offset
must be explicitly supplied. The CLI's legacy endpoint rounds upward to the
next 1 ms physics endpoint after both the last task and release tail, without
rounding any event timestamp. Wall time, compute latency, and realtime factor
describe lockstep only.

`IkAutopilotSource(..., external_clock=None)` preserves the original default
code. Its opt-in timeline consumes delivered cues only and ignores legacy
recording restarts. Mode zero per side is the cue-independent initial play
pose; hidden first-task instructions do not select startup pose. Current-main
IK, gains, mechanics, goal admission, collision policy, and observation path
are unchanged. Legacy outcome labels do not determine evaluator inclusion.

`benchmark-physical-draft-v1` uses NPY arrays outside the repository. Arrays
have planned length; `execution.json.captured_samples` is the only populated
prefix. Never treat preallocated abort tails as observed data. Row zero is
the reset state; subsequent rows cover the requested 1 ms call grid through the
endpoint, including pre-roll (negative episode timestamps). Actual substep
coverage is verified separately by the clock-integrity records; an intermediate
state omitted by the current backend's double-step call remains missing.
`signals.npy` is
float64 `[N,33]`: episode time followed by all 32 unmodified channels.
`adapter.json` fixes availability, task mask, and Y-down convention.
`game-stream.npz` contains the separate causal 60 Hz `times`, `values`, and
source timestamps. `qpos.npy`, `qvel.npy`, and `reference.npy` are float64
`[N,J]`, with actual engine coordinate order in `physical-layout.json`.
Positions use rad or m per joint type; velocities use rad/s or m/s.
`engine_caps.npy[J]` records applied engine maximum velocities, never hardware
or motor-reference limits. `body_pose.npy[N,B,7]` records world xyz and wxyz.
`numerical.npy[N,3]` records physics tick, any non-finite flag, and any
near-engine-cap flag under unchanged draft O3 epsilon parameters.

`contacts.npy[M,12]` contains physics tick, pair ID, signed separation (m),
world impulse xyz (N*s, on body zero), contact world position xyz (m), and
normal xyz. `contact-pairs.json` maps IDs to stable body/shape IDs;
`physical-layout.json` records all shape filter groups. Contact rows include
every reported point, including positive contact-offset candidates and zero
impulses. `force.npy[N,5]` contains resultant world force xyz **on the gamepad**,
sum of point-force magnitudes, and maximum point-force magnitude (N), for
robot/gamepad contacts. `contact_min_separation.npy[N]` is minimum reported
separation, or NaN when no manifold point was observed. Historical writers
used zero for absent manifolds; the loader never uses those zeros to certify
pair coverage. Per-pair depth samples are explicitly masked when unreported.
The sparse contact log remains evidence only of reported contacts. Required bad-state values remain raw, and aborts retain the full
schedule and denominator.

Offline `left/right-self-distance.npy[N,P]` stores every complete convex
shape-pair signed distance (m), in `self-pair-ledger.json` order. Separate
`left/right-offline-covered.npy[N]` masks distinguish computed rows from
uncomputed NaNs. FK keeps actual mimic coordinates independent, matching the
plant rather than reimposing commanded coupling. Each chunk records FK versus
observed body errors. The read-only geometry utility and every hull's complete
triangle content are hashed. No sampled surface-distance proxy is used.

An exemption requires a universal-overlap certificate: a fixed relative
transform with strictly negative distance, or a positive-radius ball inside
both convex hulls whose center lies on their common invariant hinge axis.
Intersecting hinge axes can instead share an invariant interior pivot; the
same positive-radius-ball proof applies to arbitrary rotations about that point.
Convex halfspaces give the open axis interval and interior radius; such a ball
survives the entire admissible angular range. Machine-roundoff guards derive
from floating-point precision and geometry scale, not a selected physical
threshold. Zero/reference and individual relative-joint endpoint checks are
recorded. A separating admissible witness disproves universal overlap; absent
a proof, a pair stays non-exempt with explicit unresolved status. Endpoint
overlap alone is never promoted to a universal proof. All pairs are still
measured, including exempt pairs. Filtered-pair values never enter the scorer's
numerical-penetration input.

`load_evidence` also passes the recorded per-step non-finite flag through a
numeric witness field for the scorer, so a non-finite contact normal/position
cannot be lost merely because that pair contributes no gamepad force. The raw
offending contact values remain in `contacts.npy`.

The integration preflight exposed a §4.2 contract error: declaring 0.5 s of
pre-roll was insufficient for a 1 s preview. The runner now rejects pre-roll
shorter than the selected information horizon and first onsets before
`max(horizon,1 s)`, before stepping physics. Baseline execution uses explicit
1 s pre-roll and 1 s legacy catalog offset; task event offsets are unchanged.
Earlier preflight series remain archived and score with `not official` status,
with every scheduled step retained. Existing generated files with only 0.5 s
initial idle need an owner-reviewed task/profile update before this execution
protocol can accept them; the runner does not silently retime those files.

Preview calls `Revelation.visible()` on the nominal 60 Hz cue grid and records
that first eligible cue tick as nominal availability, plus the strict window
boundary, actual first physics delivery tick, and both lead measurements.
No-preview queries availability at the actual poll and retains the exact
fixed-lead mailbox time. Neither delivery delay is subtracted from the schedule.

The offline ledger additionally supports a swept-interior-ball certificate
for one- and two-hinge ancestor pairs. For two hinges, the ball center is
constrained to the second hinge axis, making that rotation irrelevant. Each
fixed-hull halfspace evaluated along the remaining hinge arc is
`c + a*cos(q) + b*sin(q)`. Its maximum is computed at the interval endpoints
and analytic stationary angles `atan2(b,a)+2*k*pi`. A linear-program exchange
method finds a center; the certificate accepts only when the analytic maxima
over the full interval and the moving-hull planes give a strictly positive
interior radius. Endpoint samples and optimizer success alone cannot certify
an exemption. The optimizer chooses a geometric witness, not a physical
parameter. Geometry and analysis-source hashes accompany the ledger.

If no invariant/swept interior witness is found, ancestor-pair classification
can instead use an adaptive sign certificate over the complete joint box.
For each hinge, the downstream vertex radius is bounded by the sum of intervening
joint-origin distances and the terminal mesh radius. An angular perturbation
`h` moves vertices by at most `2*r*sin(min(abs(h),pi)/2)`. Signed convex distance
is 1-Lipschitz under this Hausdorff motion. A box is certified only when its
center distance plus all analytic motion bounds and arithmetic guard is strictly
negative. Otherwise the largest motion contribution selects a split; a
nonnegative admissible witness disproves an exemption. The ledger retains the
complete covering boxes and upper bounds. This proves a geometric predicate;
it neither sets physical parameters nor accepts a sampled grid as proof.
The 8192-node computational budget leaves unresolved cases explicitly non-exempt.

Saved-log score reports bind the populated-prefix execution record and all raw
array/metadata artifact hashes. `benchmark_run.py score --asset-manifest PATH`
also binds the maintained external asset clone's complete file inventory.
Realtime factor uses total integrated duration, including neutral pre-roll;
the scorer's `simulated_s` denotes the scored interval. Both total duration
and pre-roll are explicitly carried in physical diagnostics.

## B3 Ruling 2: backend clock ownership and read-only integrity flags

The substep audit found that repeated `backend.step(0.001)` requests accumulate
floating-point time: over 113867 calls, two calls integrate zero substeps and
two integrate two. The owner assigns this defect to the backend owner, who
will fix integer substep counting for every caller after reproduction. The
required contract is exactly N substeps for each request `dt=N*physics_dt`.
The B3 caller compensation introduced in `06069b9` is reverted. The runner
continues to call the existing backend with exactly the original duration;
it never compensates, re-requests, or changes the plant's stepping policy.

`physics_clock.npy[N,3]` records runner call tick, actual backend tick, and
backend requested time on each capture. The runner compares `_ticks` before
and after every call, records every unexpected executed count in
`execution.json.clock_integrity`, and continues the finite schedule. These
are clock-integrity flags, separate from O3 numerical validity. Score reports
carry the anomaly count and each call's time, requested cumulative time,
executed tick count, and substep count as physical-diagnostic metrics, with a
hashed full audit artifact. Missing intermediate physical states are never
interpolated. Declared-call-grid completeness and actual-substep completeness
remain distinguishable.

The existing three-repeat baseline remains the record of the current plant.
Historical Ruling 2 did not authorize rerunning it or disqualifying it solely
for clock anomalies. EVID-FIX now withholds official credit whenever native
clock coverage is incomplete; observed measurements remain diagnostic. A rerun follows the upstream backend fix and new provenance.
The fake-scene regression compares direct backend calls with runner calls and
injects unexpected counts to verify detection without changing requests or
turning a clock flag into a controller abort. It will also pass when the
backend owner fixes the underlying accumulator. No backend source is edited.

The three pinned current-plant `game_combos_v1` episodes retain 80 operations
each and are bit-identical in signals, game events, joint states, references,
body poses, and numerical flags. Both unchanged O6 drafts give TP/FP/FN
57/223/103 (event F1 0.2590909091); the unchanged public and failure-category
legacy evaluators give 49/80 and 42/80. Each run has two recorded right-trigger
hinge near/above-cap samples (78.238 s and 103.569 s, absolute speeds above the
effective 100 rad/s cap), so existing O3 marks numerical validity invalid.
The four clock anomalies are reported separately and do not supply another
numerical-invalidation rule. The observed onset-error median is 66.667 ms;
neither task times nor the origin are fitted to that delay. These are draft
current-plant records, not a frozen valid-run or hardware-transfer claim.

## TIERS: delegated O1 event timing, November 23, 2026

`owner-same-group-tiers-v1` derives from `owner-same-group-draft-v1`; neither
historical profile nor the default profile selection changes. Its O1 record
identifies **Claude decision under owner delegation, 2026-11-23**. Section 6.2
of the specification pins both verified StepMania sources at
`7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e`: `Player.cpp` lines 109–128
(default values at 115/118/121/124/127) and `03 Gameplay.lua` lines 191–200
(default dance/pump/beat W3, with dance Oni W2). These are source defaults,
not measurements or a claim that the benchmark reproduces StepMania gameplay.

O1 `event_tolerance_s` is now 0.180 in the new profile. `event_tiers_s` contains
W1/W2/W3/W4/W5 = 0.0225/0.045/0.090/0.135/0.180 seconds;
`edge_on_time_tier` selects W3. The scorer reads all widths and the on-time
selector from the profile, and uses the existing absolute floating tolerance.
`matching.timing_tier` selects the tightest inclusive window without rounding.
The ordered one-to-one matching algorithm is unchanged.

**Ruling 1:** the original TIERS task's “release within 0.35 s” came from the
legacy column and was incorrect for B0. B0 uses its event tolerance for the
release deadline. In the new profile the deadline and start of release
persistence are scheduled end + W3; onset and release W4/W5 matches remain TP
but add the existing step failure category `timing_error`. An observed release
after the deadline can also carry `not_released`, following existing precedence.
Both historical profiles keep their 0.050 s behavior. The tier profile applies
the same absolute floating tolerance to the release persistence boundary and
the inclusive release-edge test, preventing a sub-tolerance overlap from being
labeled `not_released` after the edge was accepted as on time.

Every B0 epsilon use in `scorer.py` maps to Ruling 1 as follows:

| Use | Role and value in the new profile |
|---|---|
| Official game-stream matching; unmatched wrong-sector diagnostic matching | Association, W5; wrong-sector substitutions remain diagnostic only |
| Context bounds' pre-onset start; ownership, discovery and diagnostic attribution using those bounds | Association/attribution, W5 |
| Local coverage start, missing-sample intersection and finite-sample preguard | Evidence coverage for association/attribution, W5 |
| Local required coverage end's scheduled end + epsilon term | Evidence coverage through the release deadline, W3; the existing post-release bound can require a longer tail |
| Release persistence tail start; offset deadline upper bound | Edge on time, W3 |
| Offset search lower bound at scheduled onset minus epsilon | Attribution preguard, W5 |
| Raw-stream extra-edge matching and raw target-extra matching | Association, W5 |

There are no unclassified uses. Matched onsets are included in activation
discovery even when floating tolerance puts them just beyond the exact preguard
boundary. At the Ruling 1 checkpoint, scheduled occupancy/interruption and
angle/amount checks were unchanged; Ruling 2 below supersedes the new-profile
hold criterion only;
500 ms simultaneity with overlap and 60 Hz sampling are unchanged. Remaining
draft choices require separate research. Legacy target discovery end + 0.25 s
and other-control 0.35 s tail stay in their existing legacy implementation.
O6 remains `same-group-only-v1`; other-group false activations remain in global
metrics and flags.

Additive optional schema fields are `actual_events[].timing_tier`,
`matches[].timing_tier`, and `timing.tier_counts` with separate `onsets` and
`releases` histograms. Matched edges receive W1–W5; unmatched actual edges get
null. Historical profiles omit all new fields, so their output shape and scores
remain unchanged apart from the scorer source provenance. The existing
`timing_error` category needs no new enum or required field. The schema ID stays
unchanged because this is an optional extension of the draft contract.

Fast acceptance tests are in `tests/test_benchmark_tiers.py`: signed tier
boundaries including W3/W5, within and beyond floating tolerance, 60 Hz
quantization, matched W4/W5 failures for buttons and sticks, profile-driven
thresholds, release deadlines, changed deterministic one-to-one assignments,
and old/new report schema validation. The task report outside the repository
records failing old-code runs, passing checks, the exact profile diff, and
read-only B3-R rescoring under the station measurement lock. B3-R remains
numerically invalid under O3; its rescored metrics are diagnostic.


## TIERS Ruling 2: judged-head hold life (historical, superseded for v2)

Owner Ruling 2, November 23, 2026, corrects a definition inconsistency found
while reading legacy results: at `885a7fd`, repeat 1 has 76/80 `not_held`
flags (38 primary). Sampled +66.667 ms onsets have the same `max_bad_s`, zero
internal interruption, and occupancy 0.444444 on a 0.12 s step or 0.944444 on a
1.2 s step. Scheduled occupancy charges an accepted W3 head a second time.
This observation concerns the scorer definition, independently of the controller.

Section 6.4 pins the verified StepMania `Player.cpp` lines at
`7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e`: `TW_Hold` 0.250 s at 132–134;
judged/initiated heads at 1294–1320 and 1357–1375; full-life reset at 1389–1393;
ordinary hold decay at 1410–1414; LetGo and body completion at 1451–1460 and
1513–1530. This is the specified full-life, non-checkpoint model. The gamepad
intentionally retains the W3 release check to detect an extended press;
StepMania does not separately judge a release edge here.

The tiers profile records `hold={policy: stepmania-life-v1, window_s: 0.250,
sampling: game_stream}`. Its old `occupancy_min` and `interruption_intervals`
keys are removed. Historical profiles are unchanged. `measure` retains its
scheduled diagnostics by default; an optional start clips a second measurement
from the actual matched head to scheduled release, using exactly the existing
button/trigger/stick required-state predicate. `metrics.hold_life` starts at
one, resets on good state, decays by interval duration/window while absent,
and latches LetGo at zero with the existing floating tolerance. Life is updated
on clipped causal 60 Hz game intervals, never raw physics samples. A body with
no positive duration has no absent time; other edge checks remain applicable.

Scheduled angle/amount measurements and under-actuation/direction flag detection
are unchanged. As before, brief angular/level deviations can remain diagnostic
flags when the hold criterion passes; that criterion now uses life, without
reading either retired occupancy parameter in the new-profile path. Wrong-sector
head substitution cannot initiate hold life. An unmatched head receives `miss`
and no `not_held`. Extra edges/chatter, O6, simultaneity and W3 release remain
independent checks; a re-press can restore life without excusing extra edges.

New metrics use the existing extensible `continuous` metric dictionary:
`hold_start`, `hold_end`, `hold_game_rate`, `hold_final_life`, `hold_min_life`,
`hold_absent_max`, and `hold_let_go_time`. Missing heads give unavailable start
and life metrics with explicit reasons. No score schema change is needed.
Tests in `test_benchmark_hold_life.py` cover the short late-head double penalty,
249/250/251 ms gaps, life reset and latched depletion, unmatched heads, retired
parameters, profile-driven windows, and game-versus-physics sampling. The exact
249/251 ms body gaps use a scheduled end between ticks to clip the final game
interval; a free-running 60 Hz stream otherwise quantizes gap edges to ticks.
The task report records the failing run on `885a7fd`, final fast tests, and
before/after B3-R distributions with the same historical and repeat gates.

## RUNFIX: explicit runner profiles and finite clock horizon

`benchmark_run.py simulate` and `score` accept repeatable `--profile ID`.
Omitting the option selects only `owner-same-group-frozen-candidate-v1`.
An explicit list replaces that default; historical profiles must be requested
by name. Generated B0 task files are validated against every selected profile
before execution or scoring. Legacy catalog endpoint tails use the maximum
required tail among the selected profiles. No task times are shifted.

Execution `provenance.json.profiles` records each selected profile's ID and
canonical JSON SHA-256 (the scorer's `digest` convention). Saved-evidence
scoring records its independently selected IDs/digests in `scoring_profiles`,
preserving the execution selection. Each selected profile receives its own
scorecard, including legacy comparison references where applicable.

Task validation requires scored duration `end_s < 8192` seconds. Binary64
spacing in a binade `[2**e, 2**(e+1))` is `2**(e-52)` seconds: immediately
below 8192 seconds it is `2**-40 < 1e-12`; at 8192 seconds it doubles to
`2**-39 > 1e-12`. This bounds use of the existing O11 absolute clock floor;
the floor, timestamp construction, and scoring judgments remain unchanged.
Long unpartitioned transition censuses must be partitioned by the evaluator.

Required before freeze: regenerate the development suite. The checked-in
development files and manifest were generated with the historical profile
and start at 0.5 seconds. They fail the candidate's 2-second initial-idle rule
and the runner's independent 1-second first-onset rule. RUNFIX leaves those
files unchanged. Its station preflight regenerates only the seed-2026112000
`game_like` development episode with the unchanged candidate into station
scratch storage, as authorized by RUNFIX Ruling 1.

## HOLD-C: every physics sample, candidate v2

Owner issue 28, November 23, 2026: “先把这个按照C实现” (“Implement option C
now”). `owner-same-group-frozen-candidate-v2` copies v1's rules and changes
only the hold policy and its provenance. `O1.value.hold` is
`{policy: physical-every-sample-v1, sampling: physics_stream, rate_hz: 1000}`.
It has no life window, occupancy fraction, or minimum bad duration. The v1-only
`require_analog_attainment` field is omitted because every physics sample must
now satisfy the joint required-state predicate. All existing profiles remain
unchanged. Runner defaults remain as implemented by RUNFIX; select v2 explicitly.

`score_episode` receives raw `times` and `[N,32]` normalized `values`. The
existing `physical.evidence.load_evidence` bridge separates the timestamp column
in the station's stored `signals.npy` (the file has 33 columns) from its 32 signal
channels. FREEZE-B already passed these 1 kHz arrays directly to `score_episode`.
No runner, physical adapter, controller, or backend change is needed.

Event matching remains on the unchanged causal 60 Hz game stream. The physical
body starts at its actual matched head and ends just before scheduled release.
`metrics.required_state` shares the existing button/trigger/stick predicate with
scheduled measurements. `metrics.physical_hold` checks each recorded sample,
without filtering, hysteresis, debounce, or ZOH reconstruction of missing samples.
It requires declared 1 kHz sampling, complete local grid coverage, available
channels, and finite target signals; missing evidence yields explicit `unknown`
and an unverified supported step. Unavailable asset controls retain the existing
`unsupported_asset` outcome without changing episode recording completeness;
their hold verdict remains `unknown`. Missing heads remain misses without `not_held`.

Only v2 emits the additive `hold_result` step field and `hold_judgment` report
field. `hold_result.status` is `held`, `not_held`, `unknown`, or `not_initiated`,
with a reason when unavailable. Existing profile reports keep the same shape.
The optional fields are added to the score schema without changing requirements.
The report and spec record exactly: "hold judged on the physical signal; switch hysteresis/debounce of the real device not modeled (to be supplied by the gamepad model, not by a scoring tolerance)".

Continuous diagnostics `hold_bad_max/start/end` describe the longest required-state
violation, and `hold_release_max/start/end` describe its inactive subset. Times
are absolute episode seconds; maxima are seconds, not milliseconds. Bad runs
are clipped at scheduled release. Ties select the first occurrence. One bad
sample fails independently of the diagnostic duration. `hold_sample_count`,
`hold_start/end`, and `hold_physics_rate` identify the inspected body and clock.
An empty body passes the hold check while retaining all independent edge checks.

The TW_Hold life text above is superseded for v2: the 0.250 s allowance had no
valid basis for robot signal quality and was influenced by controller defects.
Only its independently justified matched-head start survives. W1–W5, W3
on-time onset/release, W5 association, ±22.5°, ±0.125, O3, and O6 are retained.
The independent audit of those rules is outside HOLD-C.

## QTE benchmark

The QTE implementation lives in `benchmark/qte/` under the Xbox gamepad task
plugin. `score_trials` uses the raw 1 kHz asset stream and the declared signal
contract. Its timing checks use the rational game-read period and the same
minimum number of samples for a press and its preceding release. The runner
records cue delivery at controller polls, with the original response window
and the actual delivered lead preserved in the execution record.

`qte-v1-dev` describes disclosed development episodes. The loaded asset
determines which controls are scheduled. PCG64 generates a schedule before the
first cue is delivered. The controller receives public cue fields and plant
observations. Paired comparisons use `paired_cluster_bootstrap` with matched
episode and trial IDs.

`scripts/tasks/xbox_gamepad_v3_4/qte_run.py` runs one simulated development
episode. It accepts a null controller or a controller factory in
`module:factory` form. Provide the workbench, asset resources, seed, and a new
output path. The output includes the profile, generated schedule, raw signals,
cue transcript, provenance, and score.

### QTE legacy development baseline

Select the legacy IK autopilot with `qte_run.py --controller legacy`. Its
external-clock timeline starts at evaluator time zero and learns each cue at
delivery. A repeated press uses half-period pulses spaced by `T_w / n`. A
single press lasts the greater of half the window and 0.2 seconds. Holds run
from `t_c` through `t_c + T_w + t`. Trigger steps use full amount. Stick holds
use the cue radius and the cosine and sine of its angle. Positive Y matches the
legacy catalog's up direction.

The adapter checks the translated steps against the existing legacy catalog
constraints, including its 0.08-second same-finger gap. The validation horizon
can include a late release. The evaluator recording horizon stays fixed.
The run records the result for each delivered cue in `legacy-actuation.json`,
keyed by opaque cue ID. A scheduled cue was submitted to the source. The raw
device evidence determines its physical outcome. Unsupported, rejected, and
source-error cues remain in the QTE score.

### Owner-reviewed QTE schedule

`qte-v1` is the default as of the November 30, 2026 owner review. The Python
profile loader and the QTE command's omitted `--profile` both select it.
To reproduce a disclosed development schedule, explicitly load
`qte-v1-dev.json`. Canonical schedule hashes for seed 242 and seeds 1–30
match the public `main` baseline at `8833a1c`.

Ruling 1 gives the shared timeline validator two checks. IDs must be unique,
and each next window must open strictly after the preceding requirement end.
The generator checks each profile's exact spacing. The recording still covers
the last decision point, and the scorer can evaluate a final press across the
next opening using the raw samples and window-specific rising edges.

The selected episode gap is recorded on the schedule and on trials after
the first. The first trial has no gap condition (`gap_before_s` is empty).
When a later window's preview would reveal before one second, the generator
shifts the entire schedule by whole physics ticks to preserve the trial
spacing. The 30-episode pilot size is recorded for statistical planning.

## Declared gamepad signal contracts

Legacy rhythm scoring requires an explicit `contract_id` of
`sdl3-gamepad-core-v1`, including for the chunk accumulator. The v1 contract
contains continuous digital-button travel. The scorer rejects v2, unknown,
and missing declarations before signal processing. Saved-run scoring reads
`gamepad_signals.gamepad.layout_id` from `provenance.json`. Standalone
`benchmark_score.py` reads the same field from the provenance file beside
the signals or from an explicit `--provenance` path. For archives with
confirmed provenance, the adapter JSON can supply `layout_id` alongside
the two masks. Both declarations must agree when present. Offline geometry
diagnostics carry the recorded layout in their output.

The legacy IK autopilot observes the loaded asset's canonical signal,
including exact digital bits under v2. Its offline evaluation reads both
composed and flat recording rows and reports the task layer's declared
`layout_id` when available. The gamepad overlay renders the same canonical
values under the layout declared by the loaded asset.

### QTE sessions

The November 30, 2026 owner decision starts each experiment with one
positioning segment. `qte-v2` is the loader and CLI default. Use
`qte_run.py --session-seed` for the full session, or select a single-episode
profile explicitly with `--profile`. The `--seed` spelling remains an alias.
The schedule records 10.0 seconds of positioning and five consecutive
13-trial episodes on one physics clock. The seed determines an independent
lead-in and gap draw per episode. The runner reports episode outcomes and
uses the scorer's outside-window button-edge diagnostics for the positioning
segment. For paired inference, pass `cluster="session"` and
session-to-episode-to-trial outcome maps to `paired_cluster_bootstrap`.

The two legacy profiles retain their original bytes and canonical schedule
hashes for seed 242 and seeds 1 through 30 against main at `6c5cc79`.

## QTE specification freeze (qte-spec-1.0, 2026-11-30)

`docs/benchmark/qte-benchmark.md` is frozen as `qte-spec-1.0`, and
`benchmark/qte/` implements it. The default profile is `qte-v2`: a 10 s
positioning segment, then five back-to-back scored episodes with lead-in
strata of 2.0, 6.273 and 8.543 s, and session-cluster statistics. The asset
is xbox_gamepad_physics v0.5.0 with contract `sdl3-gamepad-core-v2`. The
historical profiles `qte-v1` and `qte-v1-dev` reproduce their schedules
unchanged. Any change to a predicate, a stratum, the schedule structure or
the statistics needs a new spec version id.

## QTE specification freeze (qte-spec-1.1, December 2, 2026)

`qte-spec-1.1` maps to `qte-v3`, the loader and CLI default. It retains
the `qte-v2` session design and adds the owner-set target controls and stick
click misoperation exclusions. In-window L3 and R3 rises are recorded as
`excluded_control_edges`. View, Menu, and Guide remain wrong-control failures.
`qte-spec-1.0` maps to the historical session profile `qte-v2`.

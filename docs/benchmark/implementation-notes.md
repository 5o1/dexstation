# B1/B2 implementation notes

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
masks are an explicitly recorded synthetic-trace convention. The task mask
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
`penetrations` contains `{pair,times,depth_m,exempt}` records; depths are positive
penetration in meters from signed distance, not contact force. Exempt pairs
must be declared upstream. `diagnostics` accepts scalar metric objects with
value/unit/source/unavailable_reason. Coverage is an evaluator assertion that
all required pairs and physics substeps were checked, not something the scorer
can establish from an empty list. Missing detector coverage remains unknown.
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
- Permit null for absent wall elapsed time and missing counters. The existing
  schema requires numbers; offline default sentinels are recorded in the profile
  and cannot support latency or zero-overrun claims.
- Review the O11 absolute floating comparison tolerance of `1e-12`. Timestamps
  are not rounded; this numerical convention applies to inclusive time/accuracy
  comparisons. Sector boundaries follow the stated formula without hysteresis.
- Review exact sequence counts/lengths and the declared pair-product scope after
  coverage/runtime review. Current development choices are reproducible drafts.
- A strict hold/interruption profile can fail every delayed short press even if
  the legacy scorer passes it. Such disagreement is not evidence of a mechanical
  cause. B3 numerical-resolution/live-clock studies and independent replay remain
  outstanding before freeze.

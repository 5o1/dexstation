# Hand-labeled gamepad scoring fixtures

**Status: draft for owner review; not frozen.** B0, November 20, 2026.
These are manually reasoned input traces and expected outputs for the future B1
scorer/B2 revelation tests. **They have not been executed.** They are synthetic
signal traces, never instructions to move a robot finger in a particular way.
Normative definitions are in [the specification](gamepad-benchmark.md), Sections
5–8. Physical and revelation cases appear separately to avoid hiding clock or
validity effects in signal-event counts.

## Trace notation and common profile

Unless a row overrides it: game samples occur at integer ticks n, t=n/60 s;
active intervals [a,b) include tick a and exclude b. Values hold until the next
sample. Digital high=1, low=0; all unmentioned available signals are zero.
The initial state immediately before tick 0 is neutral, and an initial high
emits an event at tick 0. The episode is [0,181/60 s), with a final sample at
181/60 s; all physics validity evidence is complete/valid. A default operation
is A held on [60,120), i.e., [1,2) s, expected `A↓60,A↑120`. The default
matching tolerance is 3/60 s=0.050 s inclusive; good occupancy ≥0.95 and longest
bad interval ≤2/60 s. `X` means face button X, never stick x-axis.

`TP/FP/FN` counts all game events, including deactivations, once globally.
`false` counts unrequested activations only; releases are still FP but not a
second false press. A row's named flags are required assertions, not an
exhaustive list of every occupancy or missing-edge consequence. Each actual
event ledger shown is complete for that row. An unmatched event is not erased
by calling it wrong, chatter, idle or late. Rows use literal case-insensitive
semantic controls from the task inventory; a future serializer uses lowercase.
Event lists at identical timestamps are sets for this table; the scorer assigns
IDs in the specification's channel/kind order.

## Event matching, holds, accuracy, and chatter

| ID | Requested trace | Actual input → actual game events | Expected TP/FP/FN | Expected metrics and outcome |
|---|---|---|---|---|
| F01 | Default A hold | A high [60,120) → A↓60,A↑120 | 2/0/0 | P=R=F1=1; h=1, D=0 s; step succeeds. |
| F02 | Default | A high [60,80) and [81,120) → A↓60,A↑80,A↓81,A↑120 | 2/2/0 | Match ↓60 and ↑120. Extra target edges ↑80,↓81, h=59/60, D=1/60 s. Failure `extra_on_target` despite adequate occupancy; cause irrelevant. No complete unmatched down→up cycle: ↑80 precedes the unmatched ↓81. |
| F03 | LS right, radius 0.75, [60,120) | LS=(0,0.75) [60,120) → enter(U)60,exit(U)120 | 0/2/2 | Two wrong-sector substitutions, not four distinct errors; h=0. `wrong_direction`, step fails. Angular error +π/2 rad throughout active interval. |
| F04 | Default | A high [116,120) → A↓116,A↑120 | 1/1/1 | Only up matches. h=4/60, D=56/60 s. `not_held` and late `timing_error` (+56/60 s onset); no claim of mechanical miss. |
| F05 | Default | A high [60,181] → A↓60 only | 1/0/1 | h=1; `not_released`, with observed high through complete tail. A missing up is FN, not a phantom extra edge. |
| F06 | Default | A always 0 → no events | 0/0/2 | P=null, R=0, F1=0, h=0. `miss`; observed state stayed released. |
| F07 | A+B simultaneous [60,120) | A,B high [60,120); X high [75,76) → A↓60,B↓60,X↓75,X↑76,A↑120,B↑120 | 4/2/0 | One X false activation, `same_group`, `during_press`; both requested steps fail `same_group_false`. FP remains 2 globally, not 4 for two affected steps. |
| F08 | A+B simultaneous [60,120) | A,B high [60,120) → A↓60,B↓60,A↑120,B↑120 | 4/0/0 | Neither requested key is false. h_A=h_B=1, onset span=0 s, overlap=1 s; both steps/group succeed. Class ABXY adjacent. A+Y is the diagonal variant with identical event expectations. |
| F12 | Default | A correct; X high [125,126) → A↓60,A↑120,X↓125,X↑126 | 2/2/0 | X is one same-group false activation, `post_release` (5/60 s after scheduled release); A fails `same_group_false`. |
| F13 | A [60,120), B [132,144) | A,B correct; X high [135,136) → A↓60,A↑120,B↓132,X↓135,X↑136,B↑144 | 4/2/0 | A tail truncates at next same-group onset 132. X belongs to B, `during_press`, not A's post-release window. A succeeds; B fails `same_group_false`. |
| F14 | Default | A correct; X high [151,152) → A↓60,A↑120,X↓151,X↑152 | 2/2/0 | X begins after post-release cutoff tick 150: `idle`, owner=null. A step succeeds; task/episode cleanliness fails; global F1=4/6. |
| F15 | Default | A=0.5 [60,120), 0.49 afterward → A↓60,A↑120 | 2/0/0 | Equality at 0.5 is pressed; <0.5 releases. New profile succeeds; legacy's <0.3 release would not pass this trace. |
| F16 | LT target 0.5 [60,120) | LT exactly 30/255 [60,120), 0 otherwise → no events | 0/0/2 | Strict trigger threshold: equality is off. h=0, `miss`; reaching the threshold is insufficient. |
| F17 | LT target 1 [60,120) | LT=0.2 [60,120) → LT↓60,LT↑120 | 2/0/0 | Event F1=1, level error=−0.8, h=0; `under_actuated`, step fails. This label proves low observed level, not low available force. |
| F19 | LB+LT simultaneous, LT target 1, [60,120) | LB=1,LT=1 [60,120) → LB↓60,LT↓60,LB↑120,LT↑120 | 4/0/0 | Separate bumper/trigger zones, one false-press group; neither requested member false. Onset span 0 s, overlap 1 s; group succeeds. |
| F20 | A taps [60,66),[72,78) | A high on both literal intervals → A↓60,A↑66,A↓72,A↑78 | 4/0/0 | One-to-one matching preserves both requested taps and neutral gap; no chatter, both succeed. One long A high [60,78) instead gives TP=2,FP=0,FN=2 and fails both steps' required pulse/release pattern. |
| F21 | Default | A correct; X high from tick 0 to 130 → X↓0,A↓60,A↑120,X↑130 | 2/2/0 | X onset is `idle`, owner=null, false count 1. Its state overlaps A's entire hold, so A fails `same_group_false`; no new X onset at tick 60 is invented. |
| F22 | Default, expected tail to 181 | A correct through tick 120, recording ends at tick 121 → A↓60,A↑120 | 2/0/0 observed | Tail evidence incomplete; step release persistence unverified, official success credit 0. Numerical validity is not invalidated by log loss. Do not claim confirmed stuck-high. |
| F23 | Default | Recording ends at tick 90 while A still high → A↓60 | 1/0/1 observed | Abort/incomplete; release FN has `unobserved` evidence, remaining interval unverified, official success credit 0. All scheduled steps retained. |
| F24 | Default | A correct; RB high [75,76) → A↓60,RB↓75,RB↑76,A↑120 | 2/2/0 | One `other_group` false activation, `during_press`. Under the draft all-false-press policy A fails `other_group_false`; same-group-only alternative remains O6. |
| F25 | Default | A high [63,120) → A↓63,A↑120 | 2/0/0 | Onset is exactly at allowed +0.050 s boundary. h=57/60=0.95, but D=3/60 s>2/60 s; `not_held`. Event timing and occupancy alone cannot rescue it. |
| F26 | LS right radius 0.75 [60,120) | LS radius=0.75 at +20° [60,120) → enter(R)60,exit(R)120 | 2/0/0 | Correct 45° sector and F1=1, but 20°>10° tolerance: h=0, `wrong_direction`, fails. Continuous accuracy catches what the sector alone misses. |
| F27 | LT target 0.5 [60,120) | LT=0.8 [60,120) → LT↓60,LT↑120 | 2/0/0 | Over-level error +0.3, h=0, `wrong_level` plus `not_held`; no `under_actuated`. Primary failure follows specified precedence (`not_held`). |
| F28 | Default plus no other request | A correct; X high [120,121) → A↓60,A↑120,X↓120,X↑121 | 2/2/0 | Exact scheduled release belongs to `post_release`, not `during_press`; A fails same-group false. |

For F02, an alternative full extra cycle inside the hold, A high [60,80),
[81,90),[91,120), has six actual edges, TP=2,FP=4,FN=0 and one complete
unmatched ↓81→↑90 cycle; the remaining ↑80 and ↓91 are extra edges too.
Counts of cycles and edges must not be confused.

## Synchronization boundary cases

To isolate the owner's synchronization rule, these rows use a declared
**fixture-only** ε_t=1.00 s event profile; all other criteria remain unchanged.
Their episode ends at 241/60 s with a sample there, preserving a full release
tail even for the longer [60,180) requests.
This is not a proposed production default. Both requested members have the same
scheduled onset and release. Event TP does not imply hold or group success.

| ID | Request and actual pressed intervals (ticks at 60 Hz) | Actual events / TP/FP/FN | Expected synchronization and outcome |
|---|---|---|---|
| F09 | A+B request [60,180); actual A [60,180), B [90,180) | A↓60,B↓90,A↑180,B↑180 / 4/0/0 | Span=30/60=0.500 s passes inclusive boundary; common overlap=90/60=1.5 s>0. Simultaneity passes. B h=0.75, so group still fails hold criteria. |
| F10 | A+B request [60,120); actual A [60,78), B [90,108) | A↓60,A↑78,B↓90,B↑108 / 4/0/0 | Span=0.500 s passes, but overlap=0 s. `not_simultaneous`; both also fail holds. A then B without overlap does not count as simultaneous. |
| F11 | A+B request [60,180); actual A [60,180), B [91,180) | A↓60,B↓91,A↑180,B↑180 / 4/0/0 | Span=31/60 s>0.500 s fails despite overlap 89/60 s. Both receive `not_simultaneous`; B also fails hold. |
| F29 | A+B request [60,120); actual A [60,90), B [90,120) | A↓60,A↑90,B↓90,B↑120 / 4/0/0 | Intervals only touch at tick 90: common overlap=0 s, so `not_simultaneous`. |

Under the ordinary ±0.050 s event profile, delayed B onsets in F09–F11 and F29
also fail timing matching. The 500 ms rule is retained; it is not replaced by a
tighter synchronization tolerance inferred from event matching.

## Translator boundary and high-frequency cases

| ID | Input | Exact expected interpretation / accounting |
|---|---|---|
| T01 | LS radius δ_L=7849/32767, then δ_L+10⁻⁵, then δ_L; θ=0 rad | Neutral, enter(R), exit(R). δ equality is neutral. Right stick uses its separate 8689/32767 constant. |
| T02 | LT value τ=30/255, then τ+10⁻⁵, then τ | Off, down, up. Equality is off in the strict XInput trigger profile. |
| T03 | Active stick θ=+π/8, then +π/8−10⁻⁶ rad; constant radius 0.75 | First enter(UR); then exit(UR),enter(R) together. At −π/8 the sector is R. Exact ties use the mathematical profile before float implementation tolerances are frozen. |
| T04 | Integer stick −32768/0/+32767, before frame conversion; trigger SDL=32767 | Normalized stick −1/0/+1; trigger 1. If Y-down adapter, negate the normalized Y only. No 255 divisor for SDL triggers. |
| T05 | A request [60,120); A actual high [58,120) | A↓58,A↑120; TP=2,FP=0,FN=0; onset error −2/60 s, h=1. Permitted early match, not false press; step succeeds. |
| T06 | No requests; two actual X edges [30,31) | TP=0,FP=2,FN=0; P=0,R=null,F1=0; one idle false activation. No-reference interval does not earn perfect F1. |
| T07 | No requests and no events | TP=FP=FN=0; P=R=F1=null. No free score from empty output/target. |
| F18 | Default A correct at game ticks; raw physics stream briefly releases A at t=80.25/60 s and re-presses at 80.50/60 s, before next game sample | Game ledger A↓60,A↑120: TP=2,FP=0,FN=0, game step succeeds. Raw ledger additionally has A↑(80.25/60 s),A↓(80.50/60 s): raw target extras=2 and raw interruption=0.25/60 s. Publish both, no debounce claim. |

## Numerical validity and evidence status

All injected numerical cases are hypothetical physical-log fixtures, not
experiments that ran here. Thresholds are the Section 8 draft values.

| ID | Input / changed condition | Expected status and score behavior |
|---|---|---|
| V01 | Valid finite logs; speed above a sourced hardware cap but below effective engine clamp | Numerically valid; hardware-speed diagnostic with peak/duration. Do not invalidate or reduce a clean signal score solely for speed. |
| V02 | Same signal trace, backend reports numerical velocity clamp at tick 80 | Numerically invalid with timestamp, joint and engine cap; preserve event counts, official episode success credit 0; never drop scheduled denominator. |
| V03 | Available physical channel/body/joint/contact field is NaN at one physics substep | Numerically invalid with field/time. Unavailable optional field=null is not this case. |
| V04 | Non-exempt pair p=0.005 m at one substep; alternative p=0.002 m continuously 0.020 s | Either reaches its inclusive threshold: numerically invalid. p=0.0019 m at all times is diagnostic only under this draft; initial intended contact at p=0 is permitted. |
| V05 | Same finite signal trace; large contact force; hardware force cap unknown | Numerically valid if all three failure detectors clear; force/impulse logged, transfer validity unknown. No invented force cap. |
| V06 | Required clamp telemetry or signed-distance pair coverage absent | Numerical validity unknown; no official valid-run claim. Do not call the unknown state an observed physical failure. |
| V07 | No numerical failure; realtime physics deadline overruns | Numerical validity valid; realtime measurement unverified, separate clock status. Do not pool it with verified realtime latency studies. |
| V08 | Controller abort at tick 90, finite logs until then | Evidence incomplete/aborted; observed event accounting retained, later references FN/unobserved, scheduled denominator unchanged; numerical invalidity not inferred. |

## Revelation and isolation fixtures

These use exact seconds, not the signal fixture tick shorthand. Delivery ticks
are at k/60 s; group timestamps are never rounded to those ticks.

| ID | Schedule/condition | Expected delivered information |
|---|---|---|
| R01 | Groups at 1.0 and 1.2 s; QTE L=0.5 s | First group becomes available/is delivered at 0.5 s, second at 0.7 s. At 0.7 both are visible. “One next group only” would violate fixed lead. |
| R02 | Preview t=1 s,W=1 s; groups at 1.000,1.999,2.000 s | First two groups visible, group at 2.000 excluded at this tick. At next delivery tick it enters; original onset remains exactly 2.000 s. |
| R03 | Preview at t=1 s,W=1 s; group onset 1.5 s, release 3 s | Entire instruction including release 3 s is revealed. It persists when onset later falls behind t. It is not truncated to t+W. |
| R04 | A+B common onset 2 s, releases 2.2/2.5 s | Reveal both together under either condition, including both exact releases; never split the pair into sequential single-key cues. |
| R05 | Hidden schedule suffix changes while visible prefix/observations/initial state/RNG remain fixed | Cue transcripts and deterministic commands identical until permitted reveal divergence. Any earlier difference refutes isolation; no controller-side schedule hash/seed/ID is available. |
| R06 | QTE group onset 1.013 s,L=0.1 s | Nominal reveal=0.913 s; delivered at 55/60≈0.916667 s; event onset remains 1.013 s. Log both times, do not silently pretend delivered lead was exactly 0.1 s. |

## Future acceptance procedure

On authorized compute, B1 must assert these ledgers/metrics/flags both offline
and incrementally across arbitrary log-chunk cuts (including during high state,
across sector switches and before a missing tail). Replaying chunks cannot add
onsets or drop release/idle errors. Run both new and unchanged legacy scoring
where legacy input labels permit it; publish incompatible/unsupported cases.
B2 must check grammar coverage, IDs, exact timestamps, common-group closure and
R01–R06. An independent saved-log replay must agree with online results before
freeze. These are planned validations, not completed tests or robot performance
claims.

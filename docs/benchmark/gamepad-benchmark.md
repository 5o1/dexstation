# Gamepad benchmark specification

**Superseded by [QTE benchmark specification](qte-benchmark.md), for owner review.** The QTE document replaces this document's proposed task timing, hold rules, observer, strata, statistics, and ownership boundaries under issues 28–38. This document and its profiles remain historical references for reproducing earlier results; its freeze-candidate status and benchmark-side physical-validity rules do not govern the QTE proposal. This documentation update does not change the existing implementation or declare the replacement frozen.

**Status — freeze candidate**, November 23, 2026. Specification ID
`gamepad-benchmark-freeze-candidate-v2`. Owner option C in §6.4 governs
`owner-same-group-frozen-candidate-v2`; Section 12 retains v1 decisions wherever they differ from
the historical B0 and TIERS text below. Claude decides release after review.
Gross-penetration calibration and the scope of the schedule population remain open.

## 1. Authority, scope, and principles

Authority, in descending order: the present B0 request; issue 9's consolidated
owner decisions; the other owner decisions and corrections in issues 1–8;
`2026-11-20-plan-followup-1.md`; `2026-11-20-plan-report.md`; and
`2026-11-20-benchmark-draft.md`. Current code is reference evidence, not the
standard. Source paths and verified external references are in Section 13.

**Decided** identifies owner requirements. **Draft choice** identifies the
specified, reviewable B0 proposal where the inputs do not settle implementation
or a number. All draft choices remain subject to Section 12; none silently
replaces a decided requirement. A frozen release must resolve all score-affecting
choices and assign immutable versions.

The subject is any controller that physically operates the gamepad: human
teleoperation, the existing autopilot, an agent-designed controller, or a learned
policy. Tasks specify controls, requested signals, and times. They never prescribe
a robot hand, finger, contact patch, pose, or motion. The score reads evaluator-owned
gamepad signals and physical logs only. Controller commands and internal state
may explain a result but cannot establish success, suppress an error, or excuse a
failure. A failure label is an observable outcome, not a proven mechanical cause.
Controllers receive their separately declared observations (Section 4.3), in
addition to the permitted task cues.

### 1.1 Owner decisions quoted and rendered in English

The identifiers below are used in the requirements matrix. Quotations retain the
Chinese original; the accompanying English is a rendering, not a second quote.

| ID / issue | Owner's Chinese original | American English rendering and consequence |
|---|---|---|
| Q1 / 2 | “首先我主张不约束灵巧手的手指分工，因为灵巧手确实和人类的手存在比较大的gap；但是这和任务的设计无关。” | Do not constrain the dexterous hand's finger assignments; its gap from human hands does not change task design. Zones classify tasks, not solver resources. |
| Q2 / 2 | “我们应该使用符合这种分工分区的方式对任务建模，但是不代表必须应用到autopilot求解约束上” | Model tasks using these conventional divisions and zones without imposing them on the autopilot solver. |
| Q3 / 3 | “不归我们测试啊，我们在设计benchmark，这种目标是一次操作但是发生多次开关应该被记入benchmark的评估中” | We are designing a benchmark, not testing a prescribed finger motion. When one requested operation produces multiple on/off transitions, the evaluation must count them. |
| Q4 / 4, 9.5 | “50ms太短了，两键同时增加到500ms” / “是的，必须重叠” | Increase the two-button onset tolerance to 500 ms, and require overlapping pressed intervals. Both conditions apply. |
| Q5 / 4 | “事实上十字键在游戏里的应用有限，通常用来作为菜单切换或者道具使用，不会出现同类型的组合键” | D-pad use here is primarily menu or item selection; exclude D-pad diagonal combinations from this suite. This is a suite boundary, not a universal claim about all games. |
| Q6 / 4 | “算的，而且我前面说过我用中指按扳机，不和肩键冲突，就是因为这个” | Same-side bumper plus trigger counts as a combination; the owner's conventional middle-finger trigger use permits it. No method is required to use that assignment. |
| Q7 / 5 | “1. 提前时间为一个超参数，在这个固定提前时间告诉，这是qte游戏机制的原理 2.和现有vla通常的设计对齐 3.滚动” / “pi系列” | Reveal each no-preview group at a fixed, tunable lead; align preview duration to the π series and use rolling revelation. |
| Q8 / 6 | “如果轨迹生成验证可用，那么会用来训练VLA。在那之前，我还需要轨迹来证明我的手柄、我的仿真有意义，这是很好的可视化结果” | Validated trajectories will later train a VLA; first they should demonstrate the value of the gamepad asset and simulation. A demonstration is not a transfer claim. |
| Q9 / 7 | “尽可能在安全的关节角度去完成任务，并且这不会成为一项硬约束来反过来干扰任务完成” | Prefer safe joint angles without making that preference a hard constraint that interferes with task completion. |
| Q10 / 9 | “其余的是用你的推荐” / “依然按照约定的顺序做” | Adopt the remaining recommendations in the consolidated list and preserve the agreed order: freeze the benchmark before the Astra pilot and formal comparisons. |
| Q11 / delegated timing decision | Owner delegation, rendered in English: "so this is a question you could have researched and decided yourself" | **Claude decision under owner delegation, 2026-11-23**: O1 uses StepMania default W1–W5 grades, W5 association and W3 onset/release on-time checks in `owner-same-group-tiers-v1`. Ruling 1 corrects the legacy 0.35 s release reference: the new release deadline is scheduled end + W3. O6 retains `owner-same-group-draft-v1` same-group step semantics and global false-activation reporting. Remaining criteria stay draft. |
| Q12 / hold Ruling 2 (hold tolerance superseded by Q13; historical profiles preserved) | Owner Ruling 2, November 23, 2026; found while reading legacy results | In `owner-same-group-tiers-v1`, start hold life at the actual matched head and stop at scheduled release. Full life resets on required state and decays to LetGo after 0.250 s of continuous absence on the 60 Hz game stream. Scheduled occupancy 0.95 and two-interval interruption no longer decide this profile's hold; historical profiles stay unchanged. W3 gamepad release checks remain, unlike StepMania's ungraded tail. Angle/amount and their draft semantics stay unchanged. |

| Q13 / issue 28, HOLD-C | Owner, November 23, 2026: “先把这个按照C实现” | “Implement option C now.” In candidate v2, retain the matched-onset start and scheduled release end. Every recorded 1 ms physics sample in that interval must satisfy the required state; any violation is `not_held`. Missing per-physics-step signals give `unknown`. Withdraw the unsupported 0.250 s TW_Hold tolerance, without changing v1 or historical profiles, timing tiers, angle/amount precision, O3, or O6. |

Issue 9 additionally decides: controller improvements and benchmark development
proceed in parallel; normalized generalized-Gaussian joint preference starts at
p=4 with p=2 and p=6 controls; only numerical distortion invalidates physical
runs; button threshold is 0.5 and analog interpretation uses XInput defaults;
post-release false presses use a 0.5 s truncated window; demonstrations use a
predeclared continuous segment plus the full scorecard; Astra starts as an
algorithm designer with baseline plus at most three revisions and one final
held-out check; reusable benchmark/controller code belongs in public, hardware
integration/internal reports in private, and run outputs outside both repositories.
These are adopted decisions, not reopened questions.

### 1.2 Separation from controller design

Collision and authoritative joint range remain the only hard optimizer
admissibility constraints. Intended surface contact is permitted. Dynamics and
coupling define the plant. No benchmark rule adds a hard speed, force, friction,
readiness, posture, assignment, or exact-timing constraint to the optimizer.
Scoring thresholds classify results; they do not act as runtime admission gates.
Inherited system safety behavior remains recorded and unchanged.

The p=4 preference and p=2/p=6 comparisons belong to controller experiments, not
the benchmark objective. Naturalness, fingertip force transmission, pad versus
knuckle contact, and joint-margin preferences are diagnostics or method choices.
No causal claim that straight fingers caused a failure is made here. A causal
study must change one candidate mechanism with matched task/physics controls and
state what measured result would support or refute it. Such studies are outside B0.

## 2. Controls, spatial zones, and combinations

Controls use stable semantic IDs independent of robot assignment. Face-frame +x
is right and +y points toward the bumpers. Left/right refers to the gamepad side,
not the robot hand used. Human thumb/main-face, index/bumper, middle/trigger, and
ring/pinky/support conventions are reference context only. The mounted gamepad
requires no support role from any robot finger.

| Spatial zone ID | Controls (semantic ID → SDL3 channel) | Reference convention |
|---|---|---|
| `face` | `a→south`, `b→east`, `x→west`, `y→north` | Right main face cluster |
| `dpad` | `dpad_up`, `dpad_down`, `dpad_left`, `dpad_right` → identically named channels | Left directional cluster |
| `left_stick` | `ls→(left_x,left_y)`, `l3→left_stick` | Left stick tilt and click |
| `right_stick` | `rs→(right_x,right_y)`, `r3→right_stick` | Right stick tilt and click |
| `left_bumper`, `right_bumper` | `lb→left_shoulder`, `rb→right_shoulder` | Upper shoulder clusters |
| `left_trigger`, `right_trigger` | `lt→left_trigger`, `rt→right_trigger` | Trigger clusters, separate from bumpers |
| `center` | `view→back`, `menu→start`, `guide→guide`, `share→misc1` | Low-frequency center controls; `share` is capability-dependent |

**Draft choice:** center buttons are included in the target inventory but use
explicit capability strata. The inspected legacy geometry asset has no center
button targets. An unsupported physical asset/channel is `unsupported_asset`,
with counts exposed; it is never silently removed or filled with zeros. An
unsupported controller on a supported asset records failure. A complete-inventory
claim requires all mandatory asset capabilities; Section 12 resolves which center
buttons are mandatory. Optional SDL paddles/touchpad/misc2–6 are not target tasks
in this draft, but available channels are monitored for unwanted activity.

Combination tags are derived, can overlap, and never select robot effectors:

| Class | Definition / required coverage |
|---|---|
| `cross_hand` | Conventional left- and right-side clusters together, e.g., LS+RS, D-pad+A, LB+RB. The historical name denotes human convention only. Center controls have no side. |
| `cross_zone_same_hand` | Different zones on the same conventional side, e.g., RT+RS or LB+LS. Retain combinations that the current controller cannot perform. |
| `same_zone_simultaneous` | Two ABXY buttons, plus separately tagged stick tilt+its click. ABXY adjacent: A–B, A–X, B–Y, X–Y; diagonal: A–Y, B–X. All six pairs remain. |
| `same_side_adjacent_zones` | LB+LT and RB+RT; also tagged `cross_zone_same_hand`. These are not ABXY same-zone tasks. |

A group may have multiple tags. Primary class for disjoint macro statistics is:
same-zone ABXY, same-side adjacent zones, other same-zone, other same-side
cross-zone, cross-hand, center-mixed, atomic, in that precedence. Publish all
multi-tags too. No D-pad diagonals or opposing D-pad directions are generated as
simultaneous requests. An accidental second D-pad direction still counts as a
same-group false press. Two-stick diagonals remain legitimate stick directions.

**False-press groups differ from zones.** Freeze the following disjoint groups:
`{a,b,x,y}`, the four D-pad directions, `{ls,l3}`, `{rs,r3}`, `{lb,lt}`,
`{rb,rt}`, and, as a **draft choice**, `{view,menu,guide,share}`. Other available
SDL button channels each form a singleton. These groups preserve the legacy
bumper/trigger grouping while distinguishing the spatial zones for reporting.

### 2.1 Canonical signal transport

Use `sdl3-gamepad-core-v1`, float32[32], in the exact `signals.py` order below,
with immutable `available[32]` and `task_mask[32]` metadata. Availability controls
whether a physical signal exists; the task mask does not suppress false-event
monitoring on other available channels.

| Indices, zero-based | Channels in order |
|---|---|
| 0–5 | left_x, left_y, right_x, right_y, left_trigger, right_trigger |
| 6–12 | south, east, west, north, back, guide, start |
| 13–20 | left_stick, right_stick, left_shoulder, right_shoulder, dpad_up, dpad_down, dpad_left, dpad_right |
| 21–31 | misc1, right_paddle1, left_paddle1, right_paddle2, left_paddle2, touchpad, misc2, misc3, misc4, misc5, misc6 |

Stick axes are normalized fractions in [-1,1]; triggers and button-like travel
are fractions in [0,1]. Already-digital bits remain bits. Adapter metadata must
state Y sign; this profile converts to face-frame +y up. The inspected geometry
asset negates `left_y` and `right_y`; `signals.py` explicitly forbids guessing
this convention. Do not use its optional `>0.5` output conversion as the benchmark
translator: the decided press rule below includes equality.

## 3. Task model, grammar, and suites

Times are finite decimal seconds on the episode simulation clock; durations and
gaps have units s, angles rad (display degrees), and signal levels unit fraction.
Preserve exact schedule timestamps without rounding to control ticks or preview
bins. Comparisons at boundaries are inclusive only where explicitly stated. The
serialization is drafted in [task.schema.json](schemas/task.schema.json).
A semantic validator must additionally check the relations below; JSON Schema
alone cannot enforce sums, unique IDs across objects, or derived zone tags.

An episode has a scored interval [0,T_end), a neutral initial plant state, a
predeclared task list and empty gaps, observation/physics/profile IDs, generator
version and seed provenance. A step is

\[
s_i=(id_i,c_i,a_i,t_i^{on},t_i^{off},v_i^*,g_i),\qquad
0\le t_i^{on}<t_i^{off}<T_{end}.
\]

Actions are `tap`, `hold`, `pull` (trigger), and `tilt` (stick). Tap/hold differ in
requested duration, not in whether holds are measured: **all** active intervals
are checked. For buttons the target is 1; pull uses scalar amount in (30/255,1];
tilt uses face-frame direction θ and raw radius r in (δ_control,1]. No field
names `hand`, `finger`, `pose`, or actuator instructions are allowed. Robot
annotations must be stored separately from task files and revelation messages.

The initial grammar uses piecewise-constant active targets and neutral outside
[t_on,t_off). It requires exactly one activation and return per operation. Mash
is a series of explicitly separate tap steps, never a license for extra toggles.
Direction/level trajectories are future profile extensions, not unspecified
scoring behavior. Different controls may overlap arbitrarily. Two steps on one
control must have a positive neutral gap; zero-gap repeated holds are coalesced
into one operation. No minimum finger-switch gap is imposed.

A simultaneous group has a single common **scheduled** onset and at least two
members; every member is revealed together with its own release time. Require a
positive common scheduled interval. Overlapping steps with distinct onsets are
not automatically a simultaneous group. Step IDs and group IDs are unique;
IDs are opaque and carry no hidden semantic schedule information to controllers.

### 3.1 Generation grammar and reproducibility

The generation grammar is:

```text
Episode := initial_idle ; (Atomic | Transition | Combo | GameSequence)+ ; tail
Atomic := Zone × CompatibleControl × Action × AmountOrDirection × Duration
Transition := ordered(Atomic_i, Atomic_j) × ReleaseToNextOnsetGap
Combo := zone_tuple × distinct_controls × simultaneous_group × Tempo
GameSequence := composition(Atomic, Transition, Combo, overlap, idle)
Tempo := duration_s × gap_s × onset_spacing_s
Instance := grammar_version × inventory_version × split × seed × index
```

**Draft grids:** taps {0.10,0.20} s; holds/pulls/tilts {0.50,1.00} s;
trigger/stick amounts {0.50,0.75,1.00}; stick directions kπ/4 for k=0,…,7;
transition gaps {0.05,0.10,0.25,0.50,1.00,2.00} s, measured from first release
to next onset. Combo common durations {0.50,1.00} s. Sequence tempo multipliers
{0.5,1,2} multiply durations and gaps together; no event is shortened or removed
to accommodate a controller. Any generator extension is versioned.

Freeze a deterministic generator algorithm and PRNG, not merely a seed. Proposed
PRNG is PCG64 with implementation/version pinned in the generation manifest;
archive each realized canonical task file and its SHA-256. Development example
seeds are 2026112000–2026112009. Held-out seeds are separately generated and
escrowed by the evaluator; no concrete held-out seed or complete schedule goes
into controller-visible files. Publish split commitments before candidate
selection, reveal seeds after the final evaluation, and retire exposed seeds
from future hidden evaluations. Counts and ordering are fixed before runs.

| Suite | Required construction and outputs |
|---|---|
| Atomic | Every supported control × compatible action × specified direction/amount/duration; all center capabilities reported. Include initial idle, release, and tail. |
| Transitions | Every ordered pair of atomic templates, including repeated controls, × gap grid. Report a matrix cell (source template, destination template, gap) with N, step-pair success, event/timing errors and false events; do not infer robot pose-switch time without separate controller logs. |
| Combos | All six ABXY pairs, both bumper+trigger pairs, both sticks together, stick+click, and declared cross-side and same-side cross-zone products, including RT+RS. Inventory pruning is only by unsupported asset or explicit D-pad exclusion, never controller feasibility. |
| Game-like | Predeclared movement+action, aim+trigger, menu/item, mash, and mixed-tempo compositions, with literal controls and timestamps; no claim these reproduce a particular game's input rules. |
| Held-out | Unseen seeds/timings and compositions drawn from the declared grammar, plus a separately reported compositional split (unseen combinations of known primitives). Do not claim that a new random seed alone proves compositional generalization. |

Freeze suite manifest counts before comparisons; a final default sample count
and sequence length remain open in Section 12. Development tasks and fixed demo
segments may guide improvements. Held-out scoring occurs only after selecting a
frozen revision. Unsupported-by-controller and difficult combinations remain in
the denominator and are failures. Failed search is not proof of impossibility.
A later physics-perturbation suite has a separate model version and leaderboard.

## 4. Information conditions and observations

### 4.1 No-preview: fixed-lead QTE revelation

For onset group g (including a singleton) at t_g, first reveal at

\[
r_g=t_g-L,\quad L\ge0\ \mathrm{s},\qquad
\mathcal I_Q(t)=\{g:r_g\le t\}.
\]

The message includes the entire group, exact onsets, releases, controls and
amounts/directions. The lead L is a benchmark hyperparameter; proposed scan is
{0,0.10,0.25,0.50,1.00,2.00} s. L=0 reveals at the press time. “No-preview”
means this per-group protocol, not a promise that no future instruction exists.
If L exceeds group spacing, multiple groups will already be visible; do not
serialize them into a queue that violates the fixed-lead rule.

### 4.2 Preview: rolling timestamped window

At time t, reveal every event with scheduled timestamp in **[t,t+W)**, W>0 s.
Events at the right boundary wait until it opens. If any event of an unrevealed
group enters the window, reveal its complete instruction group, including its
release times beyond the window. Retain previously revealed instructions until
completion, so long holds and active groups cannot disappear at a window edge.
Releases of already revealed steps are included in the window's event view but
do not duplicate instructions. Group closure is an explicit exception to the
window's information bound; it discloses no next group outside the window.

Default W=1.00 s, aligned with **π0.5's 50 predicted actions at 50 Hz**:
RTC, *Real-Time Execution of Action Chunking Flow Policies*, arXiv 2506.07339v2,
[Section 4.2](https://arxiv.org/html/2506.07339v2#S4.SS2) states H=50 and
Δt=20 ms. This is a nominal one-second action horizon. It does not imply a
one-second open-loop execution prefix: the paper's synchronous baseline executes
25 actions, and RTC's real-world minimum execution horizon is 25 (Appendix A.5).
The citation verifies the timing convention, not equivalence between schedule
preview and a policy predicting its own actions. Proposed W scan: {0.50,1.00,2.00} s.

The benchmark task/cue update rate is proposed at 60 Hz, preserving current
station timing; W=1 s corresponds to 60 station intervals, or 50 **reference**
π intervals. Do not play a 50 Hz policy at 60 Hz without timestamp adaptation.
No cue bin may erase multiple events or within-bin timestamps.

**Draft delivery rule:** let H_max be the largest L or W (s) in the predeclared
paired information sweep. Evaluator time has a pre-roll beginning at −H_max;
the same neutral plant is held there, commands cannot change the plant before
t=0, and cues follow their time rules. Choose first scheduled onset
at or after max(H_max,1 s) for that sweep. Log pre-roll wall time
and available cues. QTE groups become available in an evaluator-owned mailbox
at exactly t_g−L; a controller polling at 60 Hz receives a newly available group
on its first tick at or after that time. Preview groups become available at the
first cue tick whose half-open window includes an event in the group. Record
nominal reveal/availability time, actual delivery time, and tick index separately;
for preview, nominal reveal is that first eligible cue tick. Mailbox availability
preserves the fixed-lead rule even when polling introduces delivery delay.
At a tick boundary deliver cues before controller polling/physics advancement.
This fixed delay is measured, never subtracted from task times.
Within each preview message all newly eligible groups are delivered; at least
one event of each group must lie in that tick's window. A semantic validator
must reject a partial simultaneous group or a remapped ID containing schedule
metadata. The two official-condition schemas do not cover full-information
reference runs, which require a separately labeled report extension.

Freeze the same realized tasks and initial state for paired L/W studies. Preview
is rolling regardless of the controller's inference cadence. Record task rate,
cue rate, W and L separately from controller command rate f_a (Hz), prediction
length N (actions), execution prefix s (actions), replanning rate (Hz), inference
delay (s), and observation history (s). The irrelevant L or W is null, not zero.
Full-schedule access is a separately labeled privileged reference condition,
never a QTE or one-second-preview result.

[revelation.schema.json](schemas/revelation.schema.json) defines group delivery.
It exposes no split seed, schedule hash, task count, future group list, or global
schedule ID to the controller. Evaluator-only provenance maps opaque delivery
IDs to the external schedule.

### 4.3 Observation tracks

| Track | Explicitly permitted observations, besides revealed instructions |
|---|---|
| `vision_proprioception` | Declared camera frames/calibration and robot proprioception; enumerate fields, resolution, frame rate, delay and noise. No exact hidden scene poses/contact forces. |
| `instrumented_gamepad` | Above plus measured gamepad signals available in the real target interface; declare their rate and latency. |
| `privileged_simulation` | Explicit list of exact simulated body/contact/force state available to the controller. Existing autopilot use of such state belongs here. |
| `human_teleoperation` | Declared displayed cameras, overlays, cue presentation and teleoperation feedback; use realtime for reaction/latency claims. |

These are draft track names; freeze actual field-level contracts. Do not pool
controllers with unequal observations as an equal-information ranking. Later
VLA generation must either give the teacher the student's information/revelation
or declare privileged-teacher distillation. That dataset decision is still open;
it does not block near-term demonstrations.

## 5. Fixed, versioned signal interpretation

Proposed profile ID: `xinput-reference-8way-draft-v1`. The owner selects the
button threshold and XInput constants; radial geometry, sector boundaries,
release equality and sampling below are explicit draft choices. They freeze
with the scorer, never per controller or per run.

### 5.1 Sampling and thresholds

Keep unfiltered evaluator-owned physics-rate signals and timestamps. The game
stream is sampled at 60 Hz at t_k=k/60 s by causal zero-order hold of the latest
physics sample at or before t_k; preserve source timestamps. No interpolation,
debounce, temporal smoothing, or hidden edge suppression occurs. State persists
through tasks, gaps, log chunks and release tails. The episode starts from
known neutral state just before t=0; an already-high t=0 sample emits an onset
at 0 and is scored. Physics-rate events are additionally reported as raw
chatter diagnostics, including pulses missed by the game stream. Freeze physics
rate and sensor adapter with the model. Missing samples are handled as evidence
incompleteness (Section 8), not padded by fictitious neutral values.

Microsoft defines these constants in the official
[XInput SDK header](https://raw.githubusercontent.com/microsoft/win32metadata/main/generation/WinSDK/RecompiledIdlHeaders/um/Xinput.h).
The [XINPUT_GAMEPAD documentation](https://learn.microsoft.com/en-us/windows/win32/api/xinput/ns-xinput-xinput_gamepad)
defines signed stick ranges −32768…32767, trigger range 0…255, and an optional
strictly-greater-than trigger threshold. The
[XInput guide](https://learn.microsoft.com/en-us/windows/win32/xinput/getting-started-with-xinput)
shows radial dead-zone processing. These are application reference constants,
not a claim of automatic firmware filtering or a universal game's settings.

| Quantity | New profile | Inspected legacy / failure-category scorer |
|---|---|---|
| Button down / up | Down at y≥0.5; up at y<0.5; equality stays pressed, no hysteresis | Down ≥0.5; up <0.3; target first crossing only |
| Left stick dead zone | `XINPUT_GAMEPAD_LEFT_THUMB_DEADZONE=7849`; δ_L=7849/32767 ≈0.23954 unit fraction | No fixed XInput dead zone for target scoring; onset projected amount ≥0.5×requested amount |
| Right stick dead zone | `XINPUT_GAMEPAD_RIGHT_THUMB_DEADZONE=8689`; δ_R=8689/32767 ≈0.26518 unit fraction | Same relative onset as left stick |
| Trigger down / up | `XINPUT_GAMEPAD_TRIGGER_THRESHOLD=30`; τ=30/255=2/17≈0.117647 unit fraction; down y>τ, up y≤τ | Target onset ≥0.5×requested amount; peak reach ≥0.85×requested; release <0.3 |
| Stick direction and reach | Correct 45° sector AND angular error ≤10° AND absolute radial error ≤0.05 (draft hold criteria) | Angle ≤25°, projected reach ≥0.75×requested amount; holds good ≥50% of samples after first onset |
| Trigger level accuracy | Absolute requested-level error ≤0.05 (draft); crossing τ alone is insufficient | Peak ≥85% of requested; a `hold` uses on-threshold occupancy ≥90% after first onset, not target-level occupancy |
| Other-control activation | Same interpretation as target controls across the full episode | Button ≥0.5/<0.3; trigger and stick radius ≥0.3/<0.15 |
| Timing / release | `owner-same-group-tiers-v1`: symmetric W1/W2/W3/W4/W5 half-widths 0.0225/0.045/0.090/0.135/0.180 s; W5 association/attribution/preguard; W3 onset and release on time, release deadline t_off+0.090 s (decided, Ruling 1). Candidate v2 retains the matched-head start and requires the required state on every 1 ms physics sample; no absence allowance. Ruling 2 life with a 0.250 s absence window is historical and superseded for v2. Release persistence remains draft. Historical profiles retain ±0.050 s and scheduled occupancy/interruption holds. | −0.050 s preguard; target discovery through step end+0.25 s; release within 0.35 s; other-control allowed window has 0.35 s tail |
| Chatter and task selection | Every unmatched target edge counts; external schedule, full episode | Does not count target repeats independently; controller-authored labels discover tasks; incomplete task recordings skipped |

For integer adapters, **draft normalization** is n/32767 for n≥0 and n/32768
for n<0; normalize before Y inversion. Thus both signed endpoints map to ±1;
XInput constants above still use their stated positive denominator. SDL trigger
integers divide by 32767; XInput trigger integers divide by 255. The official
[SDL3 axis documentation](https://wiki.libsdl.org/SDL3/SDL_GetGamepadAxis)
confirms positive-down Y and nonnegative 0…32767 triggers. Already-normalized
simulator signals are not re-quantized through an invented integer interface.
Input range violations are logged as adapter/physical diagnostics and cannot be
silently clamped away; non-finite physical data trigger Section 8 invalidity.

### 5.2 Radial and sector interpretation

For raw face-frame stick vector v=(x,y), r=||v||₂. Neutral iff r≤δ; active iff
r>δ. No sector is defined at neutral. For display/interpreted amplitude only,

\[
\tilde r=\begin{cases}0&r\le\delta,\\
(\min(r,1)-\delta)/(1-\delta)&r>\delta.\end{cases}
\]

Continuous accuracy uses **raw normalized** vectors/radii; interpreted amplitudes
may also be reported with both target and measurement transformed identically.
Do not compare a rescaled measurement with an unscaled target.

Let θ=atan2(y,x), in rad, and

\[
k=\left\lfloor\operatorname{wrap}_{[0,2\pi)}(\theta+\pi/8)/(\pi/4)\right\rfloor\bmod8.
\]

Sectors 0…7 are R, UR, U, UL, L, DL, D, DR. Each width is π/4 rad (45°), with
half-open boundaries: +π/8 belongs to UR, −π/8 belongs to R. No angular hysteresis
is applied. Emit `enter(k)` on neutral→sector, `exit(k)` on sector→neutral, and
`exit(old), enter(new)` at the same timestamp on sector change. A boundary
recrossing is therefore visible. This quantizer is a benchmark choice, not a
Microsoft-mandated eight-way rule, and does not authorize D-pad diagonal tasks.

## 6. Expected events, matching, and metrics

### 6.1 Expected sequence per operation

Compile the external task trajectory through the same profile; do not infer it
from controller event labels. IDs point back to steps, not robot commands.

| Operation | Expected game events | Required scheduled state |
|---|---|---|
| Button/D-pad/click tap or hold | `down(c,t_on)`, `up(c,t_off)` | Pressed throughout [t_on,t_off), then released |
| Trigger pull | `down(c,t_on)`, `up(c,t_off)` using τ | Requested raw level throughout active interval, then y≤τ |
| Stick tilt | `enter(c,k*,t_on)`, `exit(c,k*,t_off)` | Requested sector/direction/radius throughout interval, then neutral |
| Mash / repeated taps | Separate down/up pair for every literal tap | Each scheduled pulse and neutral gap separately |
| Combo | Union of all member sequences | Each member's state plus group synchronization/overlap |

Target-level entry/exit times for analog controls are supplementary accuracy
measurements, not invented XInput game events. A trigger at the wrong level can
have TP=2 and still fail its step. Report `wrong_level` explicitly (Section 7).

### 6.2 One-to-one matching

R is the expected game-event list and A the actual list over the **entire**
scored episode. A candidate pair must have identical control, event kind and
sector (if any), and |t_a−t_r|≤ε_t. In `owner-same-group-tiers-v1`,
ε_t=W5=0.180 s for association, attribution and the pre-onset preguard;
historical draft profiles retain ε_t=0.050 s. Do not reset the
translator at a step boundary or permit a physical event to match two references.
Choose the matching lexicographically by (1) maximum cardinality, (2) minimum
sum of absolute timing error, (3) smallest ordered list of (reference ID, actual
ID) pairs. Preserve temporal order of repeated events on each control. Reference
IDs order by timestamp, control in Section 2.1 channel order, exit/up before
enter/down at ties, then step ID; actual IDs follow the same timestamp/control/
kind ordering. Step IDs break only exact ties, never alter eligibility.

The new profile grades every matched down/up/enter/exit by the tightest inclusive
window containing |error|: W1 0.0225 s, W2 0.045 s, W3 0.090 s, W4 0.135 s,
and W5 0.180 s. Comparisons use the profile's `floating_comparison_atol`, with
no timestamp rounding. W4/W5 are TP but fail the step with `timing_error`.
Every required onset and release must be within W3 to be on time. Association
remains ordered, one-to-one, maximum-cardinality and minimum-error as above;
a competing edge is never counted twice. Matched actual events and match records
carry `timing_tier`; `timing.tier_counts` separates onsets and releases. These
schema fields are optional so historical reports remain valid.

Sources verified November 23, 2026, at StepMania branch `5_1-new`, commit
`7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e`:
[`src/Player.cpp`, lines 109–128](https://github.com/stepmania/stepmania/blob/7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e/src/Player.cpp#L109-L128)
defines `TimingWindowSecondsInit` with those defaults (values at lines
115/118/121/124/127).
[`Themes/_fallback/Scripts/03 Gameplay.lua`, lines 191–200](https://github.com/stepmania/stepmania/blob/7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e/Themes/_fallback/Scripts/03%20Gameplay.lua#L191-L200)
uses W3 for default dance/pump/beat `ComboContinue()`; dance Oni mode uses W2.
This default combo threshold motivates W3; the benchmark adopts only the stated
timing windows, not StepMania's complete scoring system.

\[
TP=|M|,\quad FN=|R|-TP,\quad FP=|A|-TP,
\]
\[
P=TP/(TP+FP),\quad R_e=TP/(TP+FN),\quad
F_1=2TP/(2TP+FP+FN).
\]

A zero denominator yields null, not a perfect score. If R is empty but A is
nonempty, P=0, R_e=null, F1=0. If R is nonempty and A empty, P=null, R_e=0,
F1=0. Report onset, offset and combined counts. Signed timing error is
Δt=t_actual−t_expected (s); negative is early. Report matched count, unmatched
count, signed median, absolute median/p90/p95/max and the empirical error list.
Use nearest-rank quantiles (ceil(pN), sorted ascending), null for empty lists.
This prevents missing events from silently improving timing statistics.

After correct matching, assign diagnostic substitutions among unmatched events:
same control and onset/offset kind but wrong sector within ε_t, using the same
one-to-one tie rules. A wrong-sector substitution remains **one FP and one FN**;
its label never reduces totals. Wrong analog level is measured in continuous
state, since level is not a game-event category in this profile. Pair unmatched
same-label events outside ε_t with nearest unmatched reference on that control
within its Section 6.3 ownership interval to report `timing_error`; FP/FN remain.

### 6.3 Extras and deterministic ownership

Each unmatched actual event is counted once in global FP. Its diagnostic
partition is wrong substitution, target extra, or other-control extra. Correct
matched events have priority, so requested mash pulses or requested combo members
are never chatter or false presses. A target extra is an unmatched edge on a
control requested by its owning step; a single-operation step with extra on/off
transitions has target chatter **regardless of cause**, including premature up
edges. Count extra edges and complete unmatched down→up cycles separately.
Sector switches during a constant tilt likewise produce extra target edges.

For step i define its attribution interval

\[
B_i=[\max(0,t_i^{on}-\epsilon_t),\ b_i),\quad
b_i=\min(T_{end},t_i^{off}+0.5\,\mathrm{s},n_i),
\]

where n_i is the next **scheduled onset in the same false-press group**, or +∞.
Do not truncate at a member of i's own simultaneous group. If a later same-group
step starts during i's hold, the later step owns subsequent extras, but i's
hold/accuracy is still measured to its scheduled release. When B intervals
overlap, choose the active interval first, then most recent onset, then step ID.
Ownership for an event on a requested control first considers steps requesting
that control; otherwise prefer a step in its false-press group; otherwise choose
among all eligible steps with the same ordering. A no-owner event is an episode
idle extra. The associated deactivation inherits its activation's owner and
phase if unmatched; a new sector entry is a new activation. Wrong diagnostic
substitutions take ownership from their reference. Attribution never deletes FP.

False presses are **unrequested activations**, not a second count of their
release edges. Each activation (down or stick enter) is allowed only when a
step on that control is active or the event correctly matches a reference onset.
For stick entry, the wrong sector on an active target is `wrong_direction`, not
a press on another control. Requested second ABXY/bumper-trigger members are
excluded from other-control false presses; an unrequested third ABXY key is not.

For each false activation, report `same_group` or `other_group` relative to its
owner and classify its phase against the fixed schedule:

1. `during_press`: t lies in any active step interval of its owning context.
2. `post_release`: t∈[t_off,min(t_off+0.5 s,next same-group onset)); this
   attribution uses the scheduled release, **never** the controller's late release.
3. `idle`: otherwise, including prepress guards, gaps beyond the tail, and initial idle.

Active intervals take precedence over post-release intervals; exact release is
post-release and exact next onset belongs to the next press. Cross-group events
use the same context attribution. For a false activation with no owner report
`other_group`, `idle`, and owner=null. Also record every affected active step:
one event can fail multiple steps but is counted only once in FP/false totals.
An already-held unrequested state overlapping a step is a false-state violation
of that step even if its activation was earlier in idle; report its original
phase and overlap duration, without inventing another edge.

### 6.4 Occupancy, interruption, accuracy, and stability

Measure over scheduled I_i=[t_on,t_off), using causal piecewise-constant game
samples and duration weighting, not averages beginning at first attainment:

\[
h_i=|I_i|^{-1}\int_{I_i}1[\mathrm{good}_i(t)]dt,\quad
D_i=\max\{\text{length of a contiguous not-good interval in }I_i\}.
\]

Good button state means pressed. Good trigger state means activated and
|y−amount|≤0.05. Good stick state means active, correct sector, wrapped absolute
angular error ≤π/18 rad (10°), and |r−amount|≤0.05. These required-state
and under-actuation/direction definitions are unchanged and still draft.
**Historical-profile draft hold thresholds:**
h_i≥0.95 and D_i≤2/60 s (33⅓ ms), with no edge allowance removed from I_i.
Also report longest internal interruption separately from initial/final lag.
Those historical criteria can fail late brief attainment despite an event match.
They do not decide the tiers profile's hold under Ruling 2 below. Release requires
the control to be neutral/off throughout [t_off+δ_t,b_i) when nonempty, where
δ_t=W3=0.090 s for the tiers profile and δ_t=ε_t for historical profiles, and a
matched up/exit; a missing release cannot be excused by an empty tail.

**Ruling 2 (November 23, 2026), historical; TW_Hold tolerance superseded by owner option C below:** the double penalty was found while reading
legacy results. Repeat 1 at scorer `885a7fd` has 76/80 `not_held` flags, 38
primary: sampled +66.667 ms heads have that same initial bad duration and zero
internal interruption, including occupancy 0.444444 for a 0.12 s step and
0.944444 for a 1.2 s step. An on-time W3 head was being charged again by the
scheduled hold test. This inconsistency is independent of the controller.

**Current owner option C (HOLD-C, November 23, 2026):**
`owner-same-group-frozen-candidate-v2` judges [actual matched onset, scheduled
release) on every recorded physics sample at 1 kHz, including samples invisible
to 60 Hz game polling. The matched onset is the existing matched game-stream
head; association and all edge judgments remain unchanged. An unmatched head
remains a `miss`, with no initiated hold. The interval is empty if that head is
at or after scheduled release; edge/release checks still apply.

Every button sample must meet its existing press threshold. Every trigger
sample must exceed its existing press threshold and lie within the requested
amount ±0.125. Every stick sample must be active, in the required sector and
within the profile's ±22.5° angular tolerance, and within requested raw amount
±0.125. Existing O11 numeric comparison precision is retained for angle/amount;
it is not a temporal allowance. A single bad physics sample gives `not_held`,
regardless of duration or whether the game stream sees it. There is no life
model, TW_Hold window, occupancy threshold, or minimum-duration allowance.
The FREEZE-B one-positive-duration-tick analog attainment special case is
subsumed and removed in v2 only. Scheduled and game-stream accuracy measurements
remain diagnostics; they do not replace the physical hold verdict.

Absent, incomplete, non-finite, or non-1-kHz physical evidence produces an
explicit `hold_result.status=unknown`, an unverified step, and no silent 60 Hz
fallback. Unavailable asset controls retain their existing `unsupported_asset`
classification and do not make a complete recording incomplete; their hold
result is still `unknown`. `held`, `not_held`, and `not_initiated` distinguish the other cases.
Hold diagnostics report the longest required-state violation and the longest
inactive/released run, with absolute episode start/end timestamps. A stick can
be out of band while still active; these two diagnostics must not be confused.

The profile records `hold={policy: physical-every-sample-v1,
sampling: physics_stream, rate_hz: 1000}` and omits
`require_analog_attainment`. Old profiles are immutable and continue to replay
under their old semantics. Signal switch hysteresis and debounce both remain
zero. The score report and this specification record:
"hold judged on the physical signal; switch hysteresis/debounce of the real device not modeled (to be supplied by the gamepad model, not by a scoring tolerance)".

The 0.250 s tolerance was imported from human dance-game hold judgments without
a valid basis for this robot benchmark. Controller releases are defects, not a
reason to relax the scoring rule. Ruling 2's removal of the late-onset double
penalty has an independent basis and is retained. The historical explanation
and source references below document the withdrawn rule; they do not justify
v2 tolerance. W1–W5, W3 onset/release, W5 association, O3, and O6 are unchanged.

For `owner-same-group-tiers-v1`, the hold interval is
[actual matched onset, scheduled release). An unmatched head is a `miss`;
no hold starts and it does not receive `not_held`. A matched head initializes
normalized life L=1. On the causal 60 Hz game stream, required good state resets
L to 1; absent required state decreases L by dt/0.250 s. At L=0 the step gets
`not_held` (LetGo), irreversibly for that hold even if state returns later.
The comparison uses the existing floating tolerance. Thus continuous absence
of at least 0.250 s fails, while re-acquiring before depletion restores the
entire budget. Scheduled occupancy and bad-duration diagnostics remain reported,
but neither occupancy 0.95 nor two-interval interruption is used for the new
profile. The profile removes those two parameters and records
`hold.policy=stepmania-life-v1`, `hold.window_s=0.250`, and game-stream sampling.
Only the first/last segment is clipped to the body boundary; no 1 ms physics
life update or interpolated crossing is used. A head at/after scheduled release
has an empty body; event timing and release checks still apply.

Source: StepMania `Player.cpp` at the commit pinned in Section 6.2:
[`TimingWindowSecondsInit`, lines 132–134](https://github.com/stepmania/stepmania/blob/7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e/src/Player.cpp#L132-L134)
sets `TW_Hold` to 0.250 s;
[`UpdateHoldNotes`, lines 1294–1320 and 1357–1417](https://github.com/stepmania/stepmania/blob/7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e/src/Player.cpp#L1294-L1417)
provides judged/initiated-head gating, held-state reset at 1389–1393 and decay
at 1410–1414. The ordinary non-checkpoint hold branch uses `TW_Hold`;
[`LetGo`, lines 1451–1460 and 1513–1530](https://github.com/stepmania/stepmania/blob/7cbaff8ce2dcbede32dd3d6f3f2d8fafeafd674e/src/Player.cpp#L1451-L1530)
uses life depletion and resolves the hold body at its end. StepMania has no
separate up-edge/tail timing judgment here. **Intentional gamepad difference:**
we retain Ruling 1's W3 release check because an extended press is an observable
gamepad error. This benchmark adopts the specified full-life, non-checkpoint
model, not StepMania's theme-dependent roll/checkpoint alternatives.

For sticks, define

\[
e_\theta=\operatorname{atan2}(v_x^*v_y-v_y^*v_x,v^{*\top}v),\quad
e_r=\|v\|_2-\|v^*\|_2.
\]

Report signed and mean absolute/max/p95 angle error (rad, optionally labeled °),
raw radial error and vector RMSE (unit fraction), and wrong-sector dwell (s).
At neutral angle is undefined: report angle-observed duration and missing-active
duration, never turn undefined angles into zeros or omit them from occupancy.
Triggers report signed/absolute/max level error and target-level occupancy.

For residual e(t)=y(t)−y*(t), duration mean \bar e over I, define

\[
RMSE=\sqrt{|I|^{-1}\int_I\|e(t)\|^2dt},\quad
J=\sqrt{|I|^{-1}\int_I\|e(t)-\bar e\|^2dt},\quad
TV=\sum_{k\in I,k-1\in I}\|e_k-e_{k-1}\|/|I|.
\]

Units are fraction, fraction, and fraction/s; stick vector norm is Euclidean.
These report residual accuracy and jitter without threshold crossings. Do not
include intended onset/release jumps in TV; piecewise-constant targets make the
active-window definition unambiguous. Report both physics-stream and game-stream
versions with their actual rates. Chatter rate is extra target edges divided by
sum of scheduled active-control durations (edges/control-s); affected-step rate
is steps with target extras divided by scheduled N. State the denominator even
for simultaneous groups. Also report sector switch and threshold recrossing counts.

## 7. Step success, failure categories, and simultaneity

A fully observed step succeeds iff it has all expected events matched, no
wrong substitutions or target extras, its profile's hold criterion and analog accuracy,
clean release, no attributed unrequested activations during press/post-release,
no unrequested state overlapping its active interval, and (if grouped) successful
simultaneity. This deliberately includes other-group false presses in step
failure as a **draft choice**; same-group failure is the owner's requirement.
Idle extras always reduce episode event precision and clean-task/episode results;
a step's historical success need not be retroactively changed by an unrelated
idle event with no affected interval.

Report all applicable failure flags; choose a primary label with the following
precedence. The six established category names remain stable. Additional flags
prevent a timing or chatter failure from being forced into a causal category.

| Priority / flag | Observable definition |
|---|---|
| 1 `same_group_false` | An unrequested member of a step's false-press group activates during its press or truncated post-release window, or remains unrequested and active during its press. Any such event fails that step, including a third ABXY key. |
| 2 `wrong_direction` | An active stick enters an incorrect sector or exceeds angular tolerance during the scheduled interval. Report dwell and any wrong-event substitutions; incidental short direction errors can remain flags when the profile's hold criterion passes. |
| 3 `miss` | No actual activation on the requested control in B_i (for a stick, in any sector). If the expected edge is missing solely because of time, use `timing_error` too and report the actual crossing; never call a completed but late activation a mechanical miss. |
| 4 `under_actuated` | An analog control activates, but never reaches the lower acceptable target level/radius during I_i in the correct direction. Historical name means insufficient **observed level**, not a force diagnosis. |
| 5 `not_held` | Candidate v2: any physics sample in [matched onset, scheduled release) violates required state; missing physics evidence is `unknown`. Historical profiles: h_i<0.95 or D_i>2/60 s. Tiers profile under Ruling 2: judged-head hold life reaches zero after at least 0.250 s of continuously absent required state. An unmatched head is a miss, with no hold failure. Scheduled occupancy remains diagnostic. |
| 6 `not_released` | After an observed activation, no actual up/exit by t_off+δ_t (Section 6.4), or released state does not persist through the defined tail. A control observed neutral throughout is not physically stuck, although its expected up remains FN. A missing log tail is incomplete evidence, not confirmed stuck-high. |
| 7 `extra_on_target` | Unmatched target edges remain after matching, including chatter. Requested repeated taps are separate references. |
| 8 `other_group_false` | Unrequested other-group activation/state violates the step as defined above. |
| 9 `timing_error` | Expected edge has no correct time match but a corresponding observed edge exists; early and late remain signed errors, FP and FN. In the tiers profile, a matched W4/W5 onset or release also fails on-time timing while remaining TP. |
| 10 `wrong_level` | Trigger or stick raw amount exceeds upper tolerance, or other analog accuracy fails without under-level. Always report the quantitative error. |
| 11 `not_simultaneous` | Group onset-span or overlap requirement fails. |

A flag such as a brief `wrong_direction` need not fail a step by itself if the
profile's hold and event criteria all pass; the primary **failure** is the
first applicable flag that violates a success condition. A matched event with
nonzero timing error inside the on-time threshold (W3 for the tiers profile,
ε_t for historical profiles) is not itself a timing failure. Every unsuccessful, fully
observed step has a primary label and all evidence flags. Incomplete evidence
instead uses an explicit `unverified` outcome, with zero official success credit.

`arm_not_ready` is a nullable **controller-side annotation only**, with its source
and definition. It never affects TP/FP/FN, step success, failure priority,
validity, or denominators, and is null when unavailable. Do not infer it from
misses or require it from controllers without arm-state instrumentation.

For group g, choose each member's matched onset when available, otherwise its
first correct activation during its B interval, preserving actual timestamps. A wrong-sector
entry does not count as correct activation. Simultaneity requires

\[
\max_{i\in g}\hat t_i^{on}-\min_{i\in g}\hat t_i^{on}\le0.500\ \mathrm{s}
\quad\mathbf{and}\quad
\left|\bigcap_{i\in g}P_i\right|>0\ \mathrm{s},
\]

where P_i is the pressed/active interval containing that chosen activation;
for sticks it is the interval in the requested sector. A mere shared endpoint
of half-open intervals is not overlap. More than two members require a common
intersection, not just pairwise overlap. Report onset span and common-overlap
duration (s) even when matching fails. Missing correct activation makes
simultaneity false. Continuous level/hold requirements remain separate.

**The decided synchronization tolerance is 500 ms.** The proposed ±50 ms
per-event timing tolerance can fail an otherwise simultaneous group; it does
not redefine simultaneity as 50 or 100 ms. Fixtures isolate these tests using
an explicitly wider event-tolerance profile where necessary. Shorten neither
scheduled holds nor task times to accommodate an asynchronous controller.
Group success requires all member steps plus simultaneity; if simultaneity
fails, every member receives the group failure flag.

For scheduled N steps, official valid-success rate is

\[
S_{official}=\frac{\sum_i1[\text{numerically valid episode}]\,
1[\text{complete evidence for }i]S_i}{N_{all\ scheduled}}.
\]

Invalid/aborted/unverified episodes and unsupported controllers stay in the
scheduled denominator with zero affected success credit. Report valid-only
success separately, never as the headline. Unsupported-asset strata are exposed
and prevent a complete-inventory comparison; they cannot be used to prune the
common supported test in one controller's favor. N=0 yields null.
Task success requires all member steps, complete task evidence/release tail,
and no unrequested game events in the task-owned interval. Assign inter-task
gaps to the preceding task and initial idle to the first task for this purpose.
Episode success additionally requires no unrequested events anywhere in [0,T_end).
Report step, group, task, and clean-episode success separately.

## 8. Numerical validity, evidence completeness, and diagnostics

**Decided:** only numerical failure invalidates a physical run. Do not restore
the older draft's joint-real-speed/force-cap validity gate. A contact force
spike, actual speed above a hardware limit, joint-range excursion, controller
abort, collision warning below gross-penetration criteria, or poor posture is
not another numerical invalidation rule. Existing safety stops remain visible;
any uncompleted scheduled actions get zero credit.

Separate three statuses: `numerical_validity` (valid/invalid/unknown),
`evidence_status` (complete/incomplete), and `clock_status`
(lockstep/realtime_verified/realtime_unverified). Unknown means a required
numerical diagnostic is missing, not an observed numerical failure. It cannot
support an official valid-run claim. Invalidity always carries timestamps,
measured values, thresholds and affected bodies/joints.

The following **draft measurable criteria** make the owner's three invalidating
conditions operational; thresholds require the B3 resolution study before freeze.

| Numerical failure | Predicate, measurement and units |
|---|---|
| Engine velocity clamp reached | At any physics substep, the backend reports an engine **numerical velocity saturation/clamp**; or abs(actual qdot_j)≥v_engine,j−ε_v,j, with ε_v,j=max(10⁻⁶ rad/s,10⁻⁶×v_engine,j) for revolute coordinates (m/s for prismatic). Freeze the finite, backend-effective v_engine,j and detector semantics. A motor reference/rate limiter or hardware speed bound is not this engine clamp. If telemetry can distinguish a clamp from coincidence at the limit, use the explicit clamp flag and record the near-limit samples as diagnostics. |
| Non-finite physical values | Any NaN or ±∞ in available physical gamepad channels, joint position/velocity, body pose, or contact distance/force/impulse fields sampled by the evaluator. Missing/null metadata is not NaN; unavailable optional fields stay null. Check every physics substep, not only game ticks. |
| Gross penetration | For non-exempt collision-shape pairs, d_ab is signed surface separation (m), p_ab=max(0,−d_ab). Invalid if p_ab≥0.005 m at any substep, or p_ab≥0.002 m continuously for ≥0.020 s. Use collision geometry, record pair IDs and maximum depth/duration; do not infer penetration from contact force. |

Freeze a pair list that excludes authored overlap inside a rigid assembly and
explicit coupled-link collision exemptions. Evaluate hand–gamepad and forbidden
robot/table/body intersections; intended contact is allowed at zero distance
but does not exempt gross overlap. State whether distance queries or signed
contact depths cover every required pair and whether swept checks exist. A
backend without sufficient clamp/penetration logging has unknown validity until
instrumented; do not invent a universal engine cap or pronounce it valid.

Report diagnostic peak/distribution of actual and commanded joint speeds
(rad/s), fraction/duration above sourced hardware limits (s, fraction), joint
margin/range excursions (rad), contact peak force (N), impulse (N·s), penetration
(m), forbidden-contact duration (s), drive tracking error (rad/m), and parameter
availability/source. Naturalness and appearance may be supplementary diagnostics,
never task-score components. Null hardware caps mean unknown, not infinite
capability. Use [the mechanics API](../dev/mechanics.md) for authoritative
command limits, hand mass and arm gains; do not apply its 13° inset a second time.
Hand gains/velocity/effort and contact laws must be sourced from their effective
upstream settings; the inspected API is not a complete hand/contact-parameter API.

**Evidence completeness:** require monotonic time, fixed declared sampling grid,
known initial state, complete external schedule, all required available signals,
physics validity logs, and a final sample covering T_end. A missing expected
sample or unexplained translator reset makes the affected evidence incomplete;
do not bridge it with a success-producing interpolation. Preserve observed FP,
all expected events and the scheduled denominator. For an aborted recording,
match only observed events, count unmatched references as FN with `unobserved`
evidence labels, and mark later steps unverified rather than claiming a physical
miss. Missing up data is unverified release, not proven `not_released`.
No numerical invalidity is inferred solely from log loss or abort.

**Draft tail rule:** T_end≥last scheduled release+0.5 s+one game interval, with
at least 0.5 s initial idle. Collect raw evidence from pre-roll through T_end;
score [0,T_end). Tail pulses count even when every requested step already passed.
A task may cross file/log chunks; no complete-task-only filtering is allowed.

## 9. Execution, versions, reporting, and demonstration

### 9.1 Clocks and official runs

Official quality comparisons use lockstep: poll on the fixed simulation clock,
wait for the controller, apply commands, advance the fixed physics substeps.
Never advance task time based on `arm_ready`, task completion or controller
labels, and never pause it selectively during a transition. Wall compute can
pause physics uniformly in lockstep; record it separately. Report wall elapsed
time (s), simulated duration (s), realtime factor, controller compute and
observation-to-command latency quantiles (s). Do not present lockstep timing as
wall-clock reaction time. Repeatability across backends/hosts is a verification
obligation, not an untested determinism guarantee.

The latency-study track follows [Realtime as an explicit session switch](../design/realtime-mode.md):
physics advances on wall-clock deadlines; the previous command holds until a
new command arrives and is applied at the next tick. Record command age,
observation/inference/arrival/application timestamps, deadline misses, network
latency and physics overruns. That document currently says **plan, not
implemented**. The existing `realtime=True` throttle is still lockstep and does
not satisfy this track. Physics overruns make a run unverified as a realtime
measurement, without inventing a fourth numerical-physical invalidation reason.
Human reaction comparisons require a verified realtime observation/cue path.

### 9.2 Frozen releases and provenance

Every score binds immutable IDs/hashes for specification, scorer, interpretation
and thresholds, task files/generator/split, physics engine/build/settings, robot
and gamepad assets/collision geometry, applied mechanics snapshot, signal
adapter/layout/Y convention/masks, observation contract, cue/clock protocol,
controller revision/configuration, seeds and complete log artifacts. Hashing
provides provenance; it is not a new runtime motion gate. Keep held-out
schedule IDs/hashes/seed values evaluator-only until disclosure.

If physics, limits, signal interpretation or tasks change, create a new release
and rerun/re-score the baseline as appropriate. A historical legacy score from
another model is not a current baseline. Publish unavailable archived metrics
as null with reasons and rerun where needed. No frozen comparison or Astra
search is authorized by calling this B0 draft a release.

### 9.3 Score report contract

[score-report.schema.json](schemas/score-report.schema.json) is a structural
Draft 2020-12 JSON Schema proposal. Register all three sibling schemas under
their declared URN IDs to resolve cross-schema references; these IDs are not
hosted web addresses. The following semantic requirements also
apply. Scores are untrusted until independently replayed from evaluator logs.
No schema validation or scorer execution was performed for B0.

| Report area | Required content / units |
|---|---|
| Identity | run ID, draft/frozen status, all Section 9.2 version IDs/hashes, artifacts and source paths; evaluator-only schedule provenance |
| Protocol | lockstep/realtime status; task/cue/game/physics rates (Hz), condition, L or W (s), reference π convention, controller prediction/actions and execution prefix, command/replan rates (Hz), observed delays (s); observations as a separate contract |
| Validity and coverage | numerical status/reasons/times/criteria; evidence and clock status; scheduled/observed/unsupported/aborted counts; required-capability coverage |
| Event score | R, A, TP, FP, FN, onset/offset counts, precision/recall/F1; matched/substitution/unmatched event ledger and signed timing errors (s), exact ownership and phase labels |
| Outcomes | Every scheduled step/group/task including unobserved ones; all flags, primary failure, h, D (s), release evidence, extra edges/cycles, analog error/jitter, nullable controller annotations |
| Aggregation | Micro event totals, official and valid-only step rates, group/task/clean-episode rates; macro by predeclared disjoint strata, with N and availability |
| Stratification | Zone, control/action, combo primary and multi-tags, ABXY adjacent/diagonal, transition pair×gap, tempo, observation track, L/W condition, development/held-out split; no pooling across information/clock/model versions |
| Physical/transfer | Physical diagnostics with units and sources; engine criteria; unresolved finger speed, actuator lag, force/friction/compliance calibration, installation and sensing gap; `simulation_only`, `measured_hardware`, or `unknown` transfer declaration |
| Reproducibility | Attempts and budget, seed commitments/disclosure, complete logs and legacy comparison; null metrics with explicit reasons |

For schema semantics, each metric-map entry is a scalar with a unit and source;
distribution summaries use separate keys (for example `force_peak`,
`force_p95`, `angle_abs_mean`, `angle_abs_p95`, `angle_abs_max`,
`raw_jitter`, `game_jitter`) and link the complete series as artifacts. An
unavailable scalar is null with an explicit reason. Required telemetry absent
from both maps and artifacts fails report completeness, even if the structural
schema accepts it. Non-finite physical values use a textual reason plus null
in JSON, since JSON cannot encode NaN or infinity.

Micro rates pool counts only inside a comparable track. Macro step success is
the unweighted mean of nonempty predeclared primary strata; publish excluded
empty/unsupported strata and their counts. For event F1, per-stratum reference
events follow their step; actual unmatched events follow Section 6.3 ownership.
Episode idle events form a separate `idle` bucket so their FP cannot disappear
from micro totals. Multi-tag summaries can overlap and must not be summed into
global counts. Publish raw counts before rounded rates; display rates as unit
fractions or explicitly labeled percentages. Confidence intervals, if used,
resample independent episode instances with a preregistered method, never claim
independence from repeated deterministic replays of one schedule.

Legacy comparison reports the unchanged public and/or failure-category scorer
revision, code/config IDs, its task/recording inclusion set and counts alongside
new scores. Never modify its thresholds under the name “legacy,” or pretend
its ignored chatter/idle/incomplete tasks are passes under this benchmark.
Where controller labels are unavailable, legacy may be null; new scoring still
runs from the external schedule. Legacy metrics do not change official outcomes.

### 9.4 Demonstration and later trajectories

Predeclare the **continuous** demonstration interval, schedule, controller,
physics, camera views, preview/observation condition and selection policy before
recording the presented attempt. Publish the entire suite scorecard, failed and
aborted attempts, full raw signals and the segment's own score. Disclose any
best-take selection. No hidden cuts, playback speed changes or repeated frames
may be presented as continuous realtime reliability. A labeled edited montage
may supplement the continuous segment. Report video/signal synchronization,
unique source-frame rate, panel age, encoded fps and playback speed separately.
No universal 95% or visual-naturalness acceptance threshold was owner-approved.

Controller diagnosis/improvements and this benchmark may proceed in parallel,
using the same fixed development clip before/after; frozen rescoring follows.
Near-term demonstration does not wait for the full planner redesign or VLA data.
After benchmark freeze, Astra's first pilot is algorithm design, baseline plus
at most three revisions, one final held-out evaluation of the selected revision.
No direct-control pilot is implied. Later VLA datasets use explicit observation,
revelation, diversity, split and transfer policies; accepted-trajectory filtering
must expose rejected counts and cannot replace the full benchmark scorecard.

## 10. Anti-gaming and evaluator ownership

The evaluator runs outside controller write access and owns schedule generation,
revelation, initial state, clocks, physics, signal/physical capture, termination,
and scoring. Controller output is robot commands plus optional diagnostics.
Controller-emitted task IDs, completion/readiness labels and requested signal
values are never scoring evidence. Keep hidden schedules out of controller file
mounts, environment variables, logs and source packages until their cues release.
Do not make the controller choose the test schedule or episode end.

Score the full episode, including initial idle, transitions, gaps, release tails,
incomplete tasks and all attempts. Do not delete hard combos, lower requested
trigger amount, change thresholds, replace physical signals with target reports,
filter chatter only in the scored stream, or exclude unsuccessful trials.
No schedule-ID/seed-specific behavior, memorized held-out schedules, or special
case keyed to a scoring omission is allowed. General control-/geometry-aware
planning and tuning on disclosed development tasks are legitimate.

Use held-out timing/composition and escrowed seeds; public schedules alone cannot
establish information deprivation. Causal-prefix acceptance test (future, not
run): hold all visible observations/cues and initial state identical while
changing only the hidden suffix. Before first differing permitted revelation,
the cue transcript must be identical; deterministic controller commands must
also be identical (or stochastic commands under paired RNG state). A difference
before that boundary refutes information isolation. Record trial budgets and
report all candidate revisions, not only a winning result.

## 11. Requirements matrix

Every numbered consolidated decision and each distinct issue-level requirement
is mapped below. Mechanism proposals are mapped to boundaries/diagnostics rather
than smuggled into task semantics. The input report's work packages are future
acceptance plans; B0 fulfills its document/fixture portion only.

| Owner issue/item | Implementing sections / deliverable |
|---|---|
| 1: straight-finger observation; axial/transverse qualification and force-model uncertainty | 1.2, 8, 9.3: diagnosis/conditional modeling outside score; no unverified causal inference |
| 1: optimize contact patch/pad and force/compliance/friction/buckling terms, preserve hard constraints | 1.2, 8: permitted method experiments, not task prescriptions or score terms |
| 1: APR naturalness discussion and corrections; appearance is not task outcome | 1.2, 8, 9.4: optional diagnostics and visual evidence |
| 2: zones based on human convention; free robot hand/finger assignment | 1 Q1–Q2, 2, 3 and task/revelation schemas |
| 2: mounted fixture needs no back-support role; center low-frequency controls | 2, 3.1: explicit inventory/capability coverage |
| 2: difficult human-feasible combos retained, failure is a result | 2–3, 7, 10: RT+RS and supported-asset controller failures retained |
| 3: attainment, timing, false presses, direction/amount and oscillation | 5–7; fixtures F01–F17 |
| 3: one operation producing multiple toggles counts regardless of cause; no prescribed rubbing test | 1 Q3, 6.3–6.4; F02 |
| 3: raw and interpreted oscillation, frozen interpretation; no unsupported firmware-debounce assumption | 5–6; F18 |
| 4: same-zone ABXY pairs, adjacent versus diagonal, third-key false press | 2–3, 6.3, 7; F07–F08 |
| 4: 500 ms onset span AND pressed overlap | 7; F09–F11 |
| 4: exclude D-pad diagonals, include LB+LT/RB+RT in separate class | 2–3, 7; F19 |
| 5: fixed-lead hyperparameter for no-preview; reveal simultaneous groups together | 4.1–4.2 and revelation schema; R01, R04 |
| 5: π alignment, rolling preview, exact times, horizon separation | 4.2 and verified RTC source; R02–R04 |
| 5: teacher/student information consistency and unknown-next-action fairness | 4.3, 9.4, 10; controller ready-posture objective remains method choice |
| 6: visualization first, VLA training later; demonstration/full results | 9.3–9.4 |
| 6: future data observability, diversity, quality and transfer | 3.1, 4.3, 8, 9.3–9.4 |
| 7: safe angles as finite soft preference; generalized-Gaussian discussion | 1.2; no naturalness score or extra hard optimizer constraint |
| 8: research/model/algorithm planning converted to B0 mathematical interfaces and fixtures | 3–9 and fixtures; later numerical verification is unexecuted |
| 8: follow-up supersedes report on π timing, p=4, parallel demo and repository placement | 1, 4.2, 9.4, 13 |
| 9.1: parallel development, matched fixed clip, freeze before Astra/formal comparison | 9.2, 9.4 |
| 9.2: normalized p=4; p=2/p=6 controls, measured selection | 1.2, 9.4: controller experiment metadata, not benchmark score |
| 9.3: only engine clamp/non-finite/gross penetration invalidate | 8 and score-report schema; V01–V05 |
| 9.4: button 0.5, XInput analog defaults, old scorer alongside | 5.1, 9.3 and official URLs; F15–F17 |
| 9.5: 500 ms with overlap; 0.5 s post-release truncated at next same-group onset; phase labels | 6.3, 7; F09–F14 |
| 9.6: predeclared continuous demo plus complete scorecard | 9.4 |
| 9.7: algorithm-designer Astra baseline+≤3 revisions+one final held-out; after freeze | 9.4, 10 |
| 9.8: public benchmark/controller, private hardware/reports, external outputs | 13; B0 writes public docs only, separate requested handoff report |
| Draft framework: atomic/transitions/combo/game-like/held-out | 3.1; matrix cells and coverage exposed |
| Draft framework: failure categories and controller-only arm annotation | 7; report schema separates annotations |
| Draft framework: lockstep, realtime study, freeze, transfer gaps | 8–9; planned-versus-implemented boundary explicit |
| Draft framework's earlier broad physical gate | Superseded by 9.3, implemented in 8; no speed/force invalidation |
| Planning B0/B1–B4: independent matching, full episode, held-out isolation, reviewable thresholds | 5–10, 12 and fixtures; no executable implementation claimed |

## 12. Freeze candidate decisions

These rows apply to the named candidate. The authority and measurements behind
each decision take precedence over controller performance. The public development
manifest and earlier score profiles retain their original definitions.

| Row | Candidate rule and basis |
|---|---|
| O1 | Candidate v2 replaces hold life with owner option C (§6.4); analog attainment is subsumed by every-sample compliance. The following records candidate v1 only: keep W1–W5, W5 association, W3 onset and release, and judged-head hold life as specified in §§6.2–6.4 (issues 21, 23). The eight equally spaced direction labels have nearest-center half-width π/8. Require the target sector and wrapped angular error ≤π/8, including for off-center directions. Use absolute raw amount error ≤0.125 for sticks and triggers, half the minimum spacing of {0.5, 0.75, 1}. Both adjacent targets admit the exact amount midpoint. The same fixed precision applies to continuous external requests. For an analog activation observed in the scheduled interval, require at least one positive-duration game sample jointly satisfying direction and amount. This implements §6.1's distinction between a down edge and observed analog attainment, including short pulses whose hold life survives. See [input derivation](#candidate-input-resolution). |
| O2 | Game reads at k/60 use the latest available sample, with no debounce or hysteresis. Count raw edges separately. Half-open angular ties and complementary down/up predicates give one state per sample. Follow the owner’s 0.5 button and XInput constants. See [input sources and endpoint rules](#candidate-input-resolution). |
| O3 | In absence of an explicit solver flag, compare the magnitude of recorded native velocity directly to its effective native cap (absolute and relative cushions both zero). Test every available physical field for nonfinites. Retain the historical 5 mm instantaneous and 2 mm for 20 ms predicates provisionally for replay. These three numbers still lack a separating bound. Issue 16 keeps filtered same-arm intersections diagnostic. See [contact derivation and outstanding evidence](#candidate-contact-resolution). |
| O4 | Use View/Menu for core center coverage (mapped Back/Start). Report Guide/Share separately according to asset availability. Monitor other available channels. This is a reference-device scope based on the [XInput button mask](https://github.com/MicrosoftDocs/sdk-api/blob/5d197ffe140fb9477c0546a34f85a6cac2a530cd/sdk-api-src/content/xinput/ns-xinput-xinput_gamepad.md#L52-L139) and §2 inventory. |
| O5 | Retain the published development grammar for reproducibility. For formal held-out sampling, one independently seeded schedule contains one task of 16 operations in each respective split (16 or 48 steps). The generator takes one seed per call. Set common initial idle to 2 s, the maximum of the declared L/W conditions and the runner’s 1 s minimum. Use the 0.5 s attribution tail plus one polling interval for terminal evidence. Tempo, duration, gap and level grids define an artificial task population. Its representativeness is open. See [development manifest](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/data/benchmark/development/manifest.json) and [sampling design](#candidate-sampling-design). |
| O6 | Apply the owner's same-group step rule and report every unrequested activation globally (issues 4, 9.5, 21). §6.3 assigns each FP once and lists every affected step. At scheduled release + W3 the state must be off through the truncated attribution tail where nonempty. This checks continuing neutral state using §6.1’s neutral target outside the scheduled press. The §7 all-group draft sentence applies only to the all-false profile. |
| O7 | First eligible poll, held-neutral pre-roll and complete-group delivery preserve the information bound in issue 5. Use §4.2's one-second π reference for preview. Keep the published L/W scan as declared development conditions, without attributing an optimality claim to the scan. See [RTC v2 §4.2](https://arxiv.org/html/2506.07339v2#S4.SS2) and the [runner clock](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/runner/episode.py). |
| O8 | Compare within a declared observation contract. Separate the four §4.3 information tracks and identify privileged distillation. Dataset track remains unspecified until a target deployment contract exists (issues 5–6 and §9.4). |
| O9 | Report micro counts, primary-stratum macro, empirical nearest-rank timing quantiles, both available legacy reports and three reproducibility replays. Use a two-sided schedule-level Hoeffding interval for a prespecified official step rate and a paired schedule difference for comparisons. Report each split separately. See [sampling design](#candidate-sampling-design) and [empirical quantiles, Definition 1](https://robjhyndman.com/publications/quantiles/). |
| O10 | Predeclare the continuous segment and publish the full scorecard (issue 9.6, §9.4). Selection, timing, frame rate and failures are required disclosures. Appearance and later dataset acceptance have no score weight. |
| O11 | Retain the B0 wire schemas and semantic checks, including independent replay (§9.2–9.3). Preserve the existing absolute comparison floor of 1e−12 for compatibility. Its adequacy for unrestricted long schedules remains open. Validate exact edge ties and sample-grid spacing at the largest planned timestamp against an integer-clock reference before a long-suite claim. See [TIERS boundary implementation](implementation-notes.md) and [binary precision](https://docs.nvidia.com/cuda/floating-point/index.html#formats). |

### Candidate input resolution

The protocol scores whether a game reading realizes a requested symbol and
level. Separate transport resolution, target resolution and hold duration.
For directions spaced by 2π/8 the angular bisectors lie π/8 from each center.
The existing floor quantizer assigns +π/8 to UR and −π/8 to R. The independent
angular check limits error for a literal direction inside a sector. The three
task levels are separated by 0.25. Equal costs for deviations toward either
neighbor give a midpoint at distance 0.125. Apply the same width at the exterior
levels to bound overshoot and undershoot. These are grammar-derived tolerances
conditional on the declared cue alphabet. XInput describes 256 trigger codes
and signed stick axes. It supplies no task-level accuracy band. HID describes
discrete compass directions on a hat as well as continuous axes. The stick
quantizer is the evaluator’s mapping. [XInput fields](https://github.com/MicrosoftDocs/sdk-api/blob/5d197ffe140fb9477c0546a34f85a6cac2a530cd/sdk-api-src/content/xinput/ns-xinput-xinput_gamepad.md#L134-L167) · [HID Usage Tables 1.5, §§4.2–4.3, pp. 38–39](https://www.usb.org/sites/default/files/hut1_5.pdf#page=39)

Normalize signed endpoints separately (32767 positive, 32768 negative), SDL
trigger by 32767 and XInput trigger by 255. Apply Y convention after conversion.
Use radial stick entry strictly above δ and trigger entry strictly above 30/255.
Button down includes equality. Release is the complement in each case. These
total predicates preserve every observed transition under issue 3. A current
reading at each game tick implements frame polling, and causal hold preserves
the last observation. An arbitrarily short pulse between ticks can be invisible
on this track. The physics stream discloses it. The Microsoft fixed-step example
and this station use a nominal 60 Hz update. [SDK constants, lines 100–102](https://github.com/microsoft/win32metadata/blob/beb18b9d045371cb1374a721be5f9d50fcdd4f45/generation/WinSDK/RecompiledIdlHeaders/um/Xinput.h#L100-L102) · [radial example, lines 101–130](https://github.com/MicrosoftDocs/win32/blob/d4d9b83e8a450b1fbc2bd0442b272da0a1045468/desktop-src/xinput/getting-started-with-xinput.md#L101-L130) · [SDL axis contract](https://github.com/libsdl-org/SDL/blob/531acc0a76cf910b7616b2c5f63de2c5b3a4ba0a/include/SDL3/SDL_gamepad.h#L1277-L1282) · [GameInput GDK 2610, input stream](https://learn.microsoft.com/en-us/gaming/gdk/docs/features/common/input/overviews/input-fundamentals?view=gdk-2610) · [state differences](https://github.com/microsoft/DirectXTK/blob/83e4cfb9f0f0dce0e942abcb5b83d94b93af2b16/Src/GamePad.cpp#L1699-L1713) · [reference clock](https://github.com/microsoft/Xbox-ATG-Samples/blob/31e482c9e23def36073542ce614a0f0b145d7112/PCSamples/IntroGraphics/DirectXTKSimpleSamplePC/StepTimer.h#L20-L30)

The +0.25 s discovery and +0.35 s other-control allowance in §5.1 describe the
legacy comparator. Candidate expected edges come from the external schedule.
Only W5 associates them. Diagnostic activation discovery uses §6.3’s B interval
and the matched-onset exception in §7. Other controls have no blanket allowed
tail. A new unrequested activation remains visible during the owner’s truncated
0.5 s post-release window and afterward. [Legacy code](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/autopilot_eval.py) · [TIERS implementation audit](implementation-notes.md)

### Candidate contact resolution

For rigid TGS with outer collision refresh Δ=1 ms, ten position iterations,
one velocity iteration, zero rest offsets and two 0.2 mm contact offsets, the
pair detection margin is c=0.4 mm. CCD is off. From just outside c, constant
closing speed u produces first-step overlap up to max(0,uΔ−c) in a planar
normal model. Thus 2 and 5 mm correspond to 2.4 and 5.4 m/s in this first-contact
example. No supplied operating envelope bounds all allowed pairs at those
speeds. With acceleration the sweep bound also needs aΔ²/2 and a geometric
distance error. Resting penetration is a different quantity. An isolated row
uses inner h=0.1 ms, bias β=min(0.8,2/√10) and effective response
1/(J M⁻¹Jᵀ+CFM). Its bias speed is βp/h for positive penetration p before
clipping. Coupling, forcing and caps affect the residual. Twenty refreshes
alone supply no persistence guarantee. The three existing replay cutoffs
therefore remain open. Issue 22 supplies an impact study and issue 24 a
controller stability study. Neither measures the missing nominal envelope.
[PhysX 5.6.1 collision offsets](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/AdvancedCollisionDetection.html) · [TGS island](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp#L1897) · [extended scalar response](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L854) · [bias update](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/lowleveldynamics/src/DyTGSContactPrep.cpp#L2920)

Compare recorded |q̇| and the cap in native coordinates. Widening native
binary32 to binary64 exactly preserves both operands. At 100 rad/s one native
ULP is 2⁻¹⁷ rad/s. The previous 0.0001 rad/s cushion admits multiple distinct
below-cap readings. Zero cushion implements the observable cap crossing.
An explicit saturation flag takes precedence when available. A post-solve
endpoint can exceed a constraint target or coincide with it without disclosing
the internal impulse. Record the fallback detector as such. NaN and infinities
cannot describe finite physical configuration or motion. Missing evidence uses
unknown status. [Capture and readback](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/physical/evidence.py) · [validity predicates](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/validity.py) · [IEEE formats](https://docs.nvidia.com/cuda/floating-point/index.html#formats)

### Candidate sampling design

Use equal-length schedules within each split. For schedule j compute Xj =
official successes / all scheduled steps, including zero credit from invalid
episodes. Pair controllers and physics conditions on the same realized schedule.
The two splits have different task distributions. Predeclare a pointwise 95%
interval with a design half-width of five percentage points per split, a
reporting precision proposal subject to reviewer approval. For independent
schedule outcomes of range R the interval is the sample mean ±
R√[log(2/0.05)/(2n)], intersected with the feasible range. Hoeffding's
two tails give n ≥ ceil(R² log(40)/(2 × 0.05²)). R=1 requires 738 independent
schedules per split for one rate. A paired difference Dj=Xj,A−Xj,B has R=2
and requires 2,952 independent pairs per split for the same precision. At
738 pairs its difference half-width is about ten points. The 2,952-pair
design also meets the single-rate requirement. These are sufficient worst-case
counts. Subgroup rates and simultaneous intervals would need separate sizing.
[Hoeffding (1963), Theorem 2, p. 16](https://www.cs.rpi.edu/academics/courses/spring06/random/hoefding.pdf) · [Imai, King and Nall (2009), §§3–4](https://imai.fas.harvard.edu/research/files/cluster.pdf)

Generate a fresh, independently drawn escrowed seed per schedule and split.
Store commitments and the implementation version before selection. Reuse the
same schedule for each paired condition. Development seeds, deterministic
repetitions, steps from the same schedule, and the fixed coverage census add
zero independent draws to this inference. Uncertainty concerns the specified
generator population. For a fixed exhaustive suite report exact finite-suite
counts. Physics perturbations require sourced input uncertainty and have their
own track. [Generator](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/generator.py) · [JCGM 101:2008, §§5–6](https://www.bipm.org/documents/20126/2071204/JCGM_101_2008_E.pdf/325dcaad-c15a-407c-1105-8b7f322d651c)

## 13. Sources, inspected snapshots, and ownership

Local authoritative documents (read in full, November 20, 2026):

- Owner log: `/mnt/wsl/shared/ConCon/dexstation_linkerhand/docs/station/autopilot-issues.md`, issues 1–9, especially issue 9.
- Planning report: `/mnt/wsl/shared/ConCon/dexstation_linkerhand/docs/station/autopilot-plan/2026-11-20-plan-report.md`.
- Superseding follow-up: same directory, `2026-11-20-plan-followup-1.md`.
- Framework draft: same directory, `2026-11-20-benchmark-draft.md`.

Reference code read at public `bed423c8450ad4181c538c5e281e4bef0108293d`:
`src/dexstation/task_plugins/xbox_gamepad_v3_4/signals.py`,
`autopilot_tasks.py`, `autopilot_eval.py`, `evaluate.py`, and
`assets/xbox_one_s_controls.json`; [mechanics](../dev/mechanics.md) and
[realtime design](../design/realtime-mode.md). Failure-category scorer read at
`e8fd78fbb974eeb96e0aa73b8aa124edc6d52b78` in
`/mnt/wsl/shared/ConCon/dexstation_failcat/src/dexstation/task_plugins/xbox_gamepad_v3_4/autopilot_eval.py`.
Reference source is not modified or executed here.

Verified primary web sources (opened and relevant passages checked; not
experimentally reproduced):

- [Microsoft XInput guide](https://learn.microsoft.com/en-us/windows/win32/xinput/getting-started-with-xinput): application dead-zone processing, including radial example.
- [Microsoft XINPUT_GAMEPAD](https://learn.microsoft.com/en-us/windows/win32/api/xinput/ns-xinput-xinput_gamepad): integer ranges and optional strict trigger comparison.
- [Microsoft SDK XInput.h](https://raw.githubusercontent.com/microsoft/win32metadata/main/generation/WinSDK/RecompiledIdlHeaders/um/Xinput.h): exact constants 7849, 8689, 30. This URL tracks main; freeze an immutable copy/revision with the eventual profile release.
- [SDL3 SDL_GetGamepadAxis](https://wiki.libsdl.org/SDL3/SDL_GetGamepadAxis): stick sign/ranges and trigger integer range.
- [RTC arXiv 2506.07339v2 §4.2 and Appendix A.5](https://arxiv.org/html/2506.07339v2): π0.5 H=50, Δt=20 ms; prediction/execution distinction. The inspected paper version is explicit.

Reusable implementation will belong in the public gamepad plugin, using the
existing evaluation hook; station/hardware integration and internal reports
belong in private, generated run data outside both repositories. B0 changes
only `docs/benchmark/**` on `bench-spec`; its separately requested handoff report
is outside the repository. No code, task assets, mechanics, deployment or
hardware change is part of this deliverable.

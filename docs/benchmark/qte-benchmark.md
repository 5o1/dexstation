# QTE benchmark specification

## 中文摘要

本规范供负责人审阅，尚未冻结，也未实现。最终目标是机器人玩真实游戏；分层必须包含常见游戏中最严的输入要求，并标为“真实游戏 demo 目标”。时间窗是任务难度，不能为迁就控制器而放宽。按钮与扳机分别测试窗内恰好按下 n 次、或窗内首次按下后连续保持至少 t；后者允许窗外松开，晚松不算错。摇杆只测试连续保持，逐个 1 ms 记录采样检查方向和幅度。demo 摇杆误差为 22.5°/0.10；易、中档仅判方向，快档误差尚未指定。

仿真平台负责按运行关联的有效性声明；手柄资产负责通道、能力与开关语义；benchmark 负责出题、读取声明和计分，不自行判断穿透、自碰撞或硬件极限。v1 合同下使用方阈值为按钮/扳机 0.5 行程、十字键每方向暂定 0.38（待资产方确认）；v2 将直接读取资产的二值输出。缺失观测为未知，缺失或待定的平台声明为不可用。模型预测只作可行性标注，困难档保留，实际失败不豁免。比较采用逐 QTE 配对设计，95% 双侧区间，预先指定的 demo 比较目标半宽为 0.01；按实际聚类方差规划样本量并报告实际半宽。旧规范保留为历史记录，待定接口及负责人未审阅参数不在本文擅自定稿。

**Status:** documentation for owner review, November 23, 2026. This document
specifies the replacement QTE protocol; it does not claim that the current
scorer implements it or authorize benchmark freeze or formal runs. In this
document, **must** states a requirement. **Open** identifies a decision that
this specification does not make. Authority is the owner decisions in issues
28–38, especially 32–35 and 37–38; issue 38 takes precedence over the earlier
parameter recommendations. Private decision material is cited by issue number
only. External sources below carry the evidence qualifications from that research.

## 1. Purpose and ownership

The final application is robots playing real games. The strata must include
the strictest common real-game input requirements as the **real-game demo
target**, with easier conditions for diagnosis (issue 35). Robot limitations
annotate feasibility; they must not relax deadlines, counts, durations, bands,
or the task population. A failure on an infeasible condition remains a failure.
“Common” refers to recurring requirements in the inspected games and scenes;
the research supplies no market-wide prevalence estimate.

Tasks name controls and requested device signals, never a required robot hand,
finger, contact patch, or motion. Controller commands and readiness labels are
not evidence of a successful input. A failure status describes an observation,
not its mechanical cause.

| Layer | Responsibility | Benchmark treatment |
|---|---|---|
| Simulation platform | Declare physical and numerical validity for the particular run, including reasons, affected intervals, coverage, and clock/collision limitations. The pending interface is **PLATFORM-VALIDITY**. | Consume the attributable declaration; check its run identity, freshness, receipt, and coverage as declared. Preserve its verdict and limitations. A pending, missing, stale, mismatched, or insufficiently covering declaration is `unavailable` for the affected result. |
| Gamepad asset | Declare versioned channels, available capabilities, coordinate conventions, neutral thresholds, and switch semantics. | Read the loaded asset's declaration and `available_channels()`/availability metadata. Do not infer the device inventory from controller contact targets or a local task catalog. |
| Benchmark | Define tasks, revelation, splits, evidence receipt, task outcomes, and statistics. | Score recorded device signals under their declared semantics and report platform validity separately. |

The benchmark must not compute or decide physics, geometry, penetration,
self-collision, solver saturation, physical acceptability, or hardware-limit
violations. It must not validate a physical certificate's adequacy, reconstruct
engine internals, or launch substitute collision analysis. Those verdicts
belong to the platform (issue 34). Checking whether received score inputs are
well formed and complete remains benchmark work. A malformed signal is not a
benchmark-issued physical-invalidity verdict.

### 1.1 Asset v1 and v2 signal contracts

Under the v1 contract discussed in issue 37 (asset v0.4.3,
`sdl3-gamepad-core-v1`), button-like channels expose normalized continuous
travel and intentionally delegate the digital threshold to the consumer.
Record the following as **v1 contract consumer thresholds**, rather than
measured electrical switch points:

| v1 control | Down predicate | Release predicate / status |
|---|---|---|
| Buttons, including stick clicks, and triggers LT/RT | Travel ≥ 0.5 | Travel < 0.5 |
| Each D-pad direction | Travel ≥ 0.38, provisionally | Travel < 0.38; asset confirmation is open |

Triggers are button-class controls in this benchmark; their analog travel
supplies the v1 switch predicate, not a separate requested analog level task
(issue 33). There is no benchmark debounce, hysteresis, or grace interval.
The v1 travel proxy must not be reported as an independently observed real
electrical closure. D-pad results using 0.38 must identify the provisional
contract and cannot claim confirmed asset semantics.

The approved v2 direction is for the asset to output binary button/trigger
states. Once that version is available, the benchmark must consume those bits
and remove its consumer threshold constants. The asset owns threshold and
switch mechanics; the proposed mechanical hysteresis belongs upstream, not in
a scoring filter. The v2 schema and release are open. Do not infer switch
state from continuous travel when the selected v2 contract requires a missing
binary channel.

The asset's existing neutral processing remains part of its output semantics;
issue 37 records a 0.02 radial cleanup threshold in that asset version. The
benchmark must use the loaded asset's declared neutral threshold, rather than
adding XInput or game-specific dead zones. Capability depends on the device:
issue 37 identifies Share as absent from model 1708 and Guide as available.
Do not schedule Share as a supported 1708 input or relabel a controller's
failure to serve an available control as an asset limitation. A missing
capability declaration is unknown, never an all-available default.

## 2. Observer, clock, and evidence

The scoring observer is the **recorded per-physics-step device signal at
1 ms intervals (1 kHz)**, after the asset's declared signal mapping. Read
edges and stick bands from this same stream, including hold onset. A 60 Hz
game reader, application dead zone, or sector decoder is not this observer.
Any game-side trace is a separately labeled deployment observation.

Let recorded timestamps be \(s_k\), with binary state \(b_{c,k}\) for control
\(c\). With consecutive observed samples and a known preceding state, define

\[
R_c=\{s_k:b_{c,k-1}=0,\ b_{c,k}=1\},\qquad
F_c=\{s_k:b_{c,k-1}=1,\ b_{c,k}=0\}.
\]

Assign an edge the timestamp of the sample that first records the new state.
This establishes sampled transitions at 1 ms resolution, not submillisecond
electrical timing. Preserve initial state and continuity across file boundaries;
an initially high sample without observed prior state is not a proven rising
edge. Missing preceding state, missing ticks, nonfinite required signal values,
or missing required channels leave the affected observation `unknown`. Do not
bridge a gap by interpolation, carry-forward, fabricated neutral state, or zero.
Report actual timestamps, sample coverage, and the largest observed gap.

Use the declared executed physics clock and record its relationship to the
external task clock. Record nominal reveal, actual delivery, and observed edge
times separately. Never subtract measured controller latency, backdate edges,
or repair backend stepping in the benchmark. Arithmetic representation must
preserve the stated inclusive boundaries; rounding and a generic numerical
epsilon must not widen task windows or analog bands.

## 3. Trial definitions

For each QTE, \(t_c\) opens the closed response window

\[
W=[t_c,t_c+T_w],\qquad T_w>0,\qquad t_{reveal}=t_c-L,\quad L\ge0.
\]

The cue discloses control, trial type, \(T_w\), applicable \(n\) or \(t\),
stick target and band when applicable, and the scheduled opening. At \(L=0\),
reveal and opening coincide. With positive lead, preparation is permitted,
but onset still must occur in \(W\). An already-held control does not supply
a new in-window rising edge. Cue delivery delay consumes the available time;
it does not move \(W\). The window is task design, not a symmetric tolerance
around a target edge (issue 32).

### 3.1 Button/trigger press-n

For integer \(n\ge1\), define

\[
N_c(W)=\sum_{a\in R_c}\mathbf1[t_c\le a\le t_c+T_w],\qquad
S_{press}=\mathbf1[N_c(W)=n].
\]

Both endpoints count. More than \(n\) rising edges is `extra_edges`; fewer
is `insufficient_edges` only with complete observation of the window. Retain
all falling edges and inter-edge intervals as diagnostics. There is no required
uniform cadence, prescribed release deadline, or individual target timestamp
for each press. The falling transitions needed to make repeated rising edges
must actually be observed. An edge outside \(W\) cannot replace one inside.

### 3.2 Button/trigger hold-t

Let \(a=\min(R_c\cap W)\), the **first** in-window rising edge, and
\(f=\min\{u\in F_c:u>a\}\), its **next** falling edge. For \(t>0\),

\[
D=f-a,\qquad S_{hold}=\mathbf1[a\text{ exists and }D\ge t].
\]

The clock starts at \(a\), not at \(t_c\) or a matched game-stream edge.
The release may occur after \(t_c+T_w\). Late release is not an error and
has no maximum-duration penalty. If the next release occurs before \(a+t\),
the trial fails; a later re-press cannot restart this first hold. With complete
window evidence but no rising edge, report `not_initiated`.

If recording ends at \(e\) before the next falling edge, report a
**right-censored duration**, \(D\ge e-a\), only when every required sample
through \(e\) is observed and held. If \(e-a\ge t\), the minimum hold has
been demonstrated, while release time and exact duration remain censored.
If \(e-a<t\), the minimum-duration result is unknown. A gap does not establish
a continuous lower bound across that gap. Preserve the censoring status even
when the minimum-duration predicate is established. An aborted or incomplete
episode is not a complete official run.

### 3.3 Stick hold-t only

Let the asset-declared stick coordinates supply radius \(r_k\) and angle
\(\theta_k\), with declared normalization, axis signs, and neutral threshold
\(\delta_c\). Do not silently substitute a game dead zone or a rescaled
coordinate system. For target \((r^*,\theta^*)\), define the shortest wrapped
angular error

\[
e_{\theta,k}=\left|\operatorname{atan2}
\bigl(\sin(\theta_k-\theta^*),\cos(\theta_k-\theta^*)\bigr)\right|.
\]

For a direction-and-radius stratum, the acceptance band is

\[
B_k=\mathbf1[r_k>\delta_c]\,
\mathbf1[e_{\theta,k}\le\varepsilon_\theta]\,
\mathbf1[|r_k-r^*|\le\varepsilon_r].
\]

For **direction-only** strata omit the radial-error factor, while retaining
\(r_k>\delta_c\). Zero radius has no direction and fails every nonzero target.
Use inclusive band bounds. A task's acceptance band is not an additional
asset switch or a categorical sector assignment.

The onset \(a\) is the first observed entry \(B_{k-1}=0,B_k=1\) within
\(W\). Its preceding observation must be known. Let \(f_B\) be the first
subsequent recorded out-of-band sample. The trial requires

\[
a\in W,\qquad f_B-a\ge t,
\quad\text{equivalently }B_k=1\text{ at every sample }a\le s_k<a+t
\text{ with evidence covering the endpoint }a+t.
\]

A first exit exactly at \(a+t\) meets the minimum duration. Any earlier
out-of-band sample ends the first hold and fails it; reentry cannot repair it.
The hold may extend beyond the response window and may continue after \(t\).
Use the same censoring and missing-evidence distinctions as for button holds.
There is no sample-occupancy allowance or brief-excursion waiver. Report entry,
exit or censoring bound, maximum angular/radial errors, and coverage. Sticks
have no press-count trial. LT/RT retain the two button-class trials above.

### 3.4 Timed press with lead

A timed press is precisely press-n with \(L>0\); the published grid uses
\(n=1\). It is not a separate symmetric timing grade. Report onset latency
\(a-t_c\) and reveal-to-onset time \(a-(t_c-L)\), with actual delivery delay.
Early preparation must not be counted as an in-window edge.

### 3.5 Outcomes and error accounting

Keep the required-action predicate, error flags, observation status, censoring,
and platform declaration in separate report fields. Do not collapse all
unsuccessful or unavailable conditions into a zero-valued measurement.

| Status or flag | Meaning |
|---|---|
| `satisfied` / `failed` | Required count or minimum hold is established / contradicted by recorded evidence. |
| `wrong_control_edges` | Observed rising edges on unrequested declared controls; retain channel identities and timestamps separately from target extras. |
| `extra_edges` | Target rising edges above the press-n count, or additional target transitions recorded around a failed first hold; retain counts and the full ledger. A permitted late release alone is not an extra-edge error. |
| `insufficient_edges` / `not_initiated` | A completely observed window establishes a deficient count / no required onset. |
| `interrupted_hold` / `out_of_band` | The first button/trigger hold ends too early / the first stick hold leaves its band too early. |
| `unknown` | Missing observations or semantics prevent the relevant judgment. Retain any separately witnessed violation without claiming that missing edges were absent. |
| `right_censored` | Recording ended before release/exit; report the observed lower bound and whether the minimum was established. |
| `unavailable` platform validity | No applicable platform declaration supports a validity claim; this is not a physical task-failure diagnosis. |

Report wrong-control events independently even when the requested input succeeds.
The QTE-specific attribution span for wrong-control and out-of-window extras,
and its relationship to the earlier same-group versus episode-cleanliness
policy, remain open for owner review; this document does not silently adopt
the old W5 preguard or a new all-controls failure rule. Within-window wrong
edges must always be exposed. No formal combined clean-success comparison may
claim a settled policy for the open attribution cases.

## 4. Strata and preview

The following is the issue 38 grid. Times are seconds. Each tuple is a distinct
condition, not a license to mix counts with arbitrary shorter windows. Sources
are linked per row and qualified below. The fast stick-tolerance cell is
intentionally unspecified.

| Trial and tuple | Easy diagnosis | Intermediate | Fast | **Real-game demo target** | Source basis |
|---|---|---|---|---|---|
| Single button/trigger press, \((T_w,n)\), \(L=0\) | (2, 1) | (1, 1) | (0.33, 1) | **(0.20, 1) and (0.10, 1)** | [Arcade tables][arcade-lair], [Cliff Hanger][arcade-cliff], [Bayonetta][bayonetta], [Until Dawn][until-dawn]; [Dread configuration][dread-config] and [field experiment][dread-fields]. |
| Repeated same-button/trigger press, \((T_w,n)\), \(L=0\) | (2, 6), 3/s | (2, 10), 5/s | (2, 16), 8/s | **(2, 20), 10/s**; also **(10, 100)** sustained | [RE4 interval tests][re4]; sustained duration context in [game-challenge analysis][motor]. Separate specialist **(2, 29)** from [Paper Mario Buzzar][buzzar] and [edge-count code][break-free]. |
| Button/trigger hold, \((T_w,t)\), \(L=0\) | (2, 0.25) | (1, 1) | (0.33, 5) | **(0.10, 7.5)** and endurance **(2, 26)** | [Capcom 1 s charge][charge]; [CWL 2016][cwl16] and [2018][cwl18] 5/7.5 s; [The Quarry capture][quarry] for the weaker endurance evidence. |
| Stick hold, \((T_w,t)\), \(L=0\) | (2, 0.25) | (1, 1) | (0.33, 1.5) | **(0.10, 2)** | [Paper Mario Hammer Throw script][hammer-script] and [hold/release logic][hammer]. |
| Stick band, \((\varepsilon_\theta,\varepsilon_r)\) | (45°, direction-only) | (22.5°, direction-only) | — (open) | **(22.5°, 0.10)** | Four/eight-direction sector half-widths; [Wind Waker baton decoder][baton] with 0.90 radial gate; issue 38 rejects unsupported tightening. |
| Timed single press, \((L,T_w,n)\) | (0.5, 0.20, 1) | (0.5, 0.14, 1) | (0.5, 0.075, 1) | **(0.5, 0.050, 1)** | [Dead by Daylight skill-check table][skill-checks], nominal 180/143/77/50 ms zones. |

**Stick tolerances 11.25°/0.05 were rejected for lack of game evidence.**
They were obtained by halving margins, not by finding a corresponding game
requirement. Do not reinstate them from the earlier research report. The
direction-only rows impose no radial accuracy score. Their requested radii
remain recorded conditions for pairing and diagnostics; exceeding the asset's
neutral threshold suffices for their magnitude requirement. The fast onset/hold
row has no authorized default tolerance and cannot produce a fully specified
primary stick score until that open item is resolved.

Run face buttons, other available buttons (including declared D-pad directions
and stick clicks), LT, RT, left stick, and right stick as separate control
strata. Publish individual controls within the button categories; pooled
averages must not hide one failing trigger or stick. Use four cardinal stick
directions at easy and eight directions at the other levels, equally spaced
by 45°. Use \(r^*\in\{0.50,0.75,1.00\}\) and keep start pose, direction,
and radius in the condition record. The asset defines the coordinate domain;
do not enlarge it to accommodate a requested band.

The preview grid is

\[
L\in\{0,0.2,0.5,0.8,1.0\}\ \mathrm{s}.
\]

Zero is the primary reactive demo condition; 0.5 s is the primary timed
comparison. Additional leads are separately reported matched conditions with
the same window and task parameters. The 0.2/0.5/0.8 s scale comes from the
inspected Dread preparation fields, but explicit benchmark disclosure of the
control and opening can convey more information than a game's windup. The
1 s condition is a preparation comparison, not a universal game warning time.

### 4.1 Evidence strength and transfer limits

- Arcade reconstruction tables support approximately 1 s typical windows and
  a roughly 0.33 s demanding tail; Bayonetta and Until Dawn timings are
  approximate play accounts. Dread's repeated 0.20/0.10 configuration fields
  support acceptance widths; they do not establish first-actionable-cue timing
  in an unmodified retail build. The zero-lead 100 ms benchmark is a deliberate
  demanding transfer of that width, not a measured human reaction interval.
- The RE4 tests are firsthand regular-cadence sweeps: recurring 7.69/s and a
  10/s statue condition at 60 fps. Counts 6/10/16/20 in 2 s are benchmark
  strata derived from that evidence; the exact-count rule is the owner's.
  A 100-edge, 10 s row extrapolates 10/s to sustained operation. Buzzar's 29
  edges in 2 s is a separate turn-based RPG specialist challenge, not a common
  action-game requirement. Games can distinguish equal counts with different
  spacing, so publish first-edge delay, inter-edge intervals, and longest pause.
- Capcom and CWL publish 1/5/7.5 s workloads. The 0.25 s diagnostic is a
  benchmark fraction of the 1 s charge. Combining a 100 ms onset window with
  a 7.5 s hold is a benchmark composite; CWL does not require a surprise
  100 ms response. The Quarry footage shows a held-state HUD for about
  22–26 s, not an exact electrical duration or minimum passing threshold.
  Keep the 26 s row separately labeled, with evidence quality open. The
  game's safe-release requirement is outside the owner's late-release rule.
- Hammer Throw's code supports roughly 1.53 s sustained input and a roughly
  1.87 s total command span at the assumed 30 updates/s. The 1.5/2 s stick
  holds borrow that workload, not the game's release judgment. The baton
  code supports a 0.90 radial gate at full scale; extending ±0.10 to interior
  radii and combining it with eight-direction ±22.5° is a benchmark task
  design, not a claim that every game uses that band.
- Dead by Daylight values are from a community parameter table, with moderate
  evidence for nominal sweep geometry. The 0.20/0.14/0.075/0.050 s windows
  round those zone widths; a visible moving pointer motivates advance notice.
  Fixed 0.5 s disclosure is the controlled benchmark condition.

A benchmark pass establishes these input primitives. A named game may also
require visual recognition, chords, paths, spacing, or timed release. A demo
claim requires the actual game segment, build, difficulty, frame rate, assists,
cue channel, and continuous attempt result. No end-to-end demo is validated by
this document.

## 5. Feasibility annotations: conditional model predictions

These annotations carry the research behind issue 38. They do not score a
trial, authorize a different population, or establish an actual hardware
impossibility. Retain every difficult stratum and its observed failures.

The optimistic model assumes an already positioned arm; aligned thumb/index;
1.22 mm hover above a button/trigger; full face stroke 1.22 mm; full trigger
stroke 7.428 mm; stick arc 7.226 mm at full radius; no slip; sufficient force;
instant acceleration/reversal; 30 Hz separate down/up commands; and an apparent
50 ms trajectory lag treated as command-to-motion delay, plus packet wait
\(\phi\in[0,1/30)\) s. Projected fingertip levers are 92.87 mm/rad for
thumb and 98.34 mm/rad for index. The two speed assumptions, 1.000 and
1.301 rad/s, transfer repeatable **pinky free-motion** measurements to other
digits. They are not loaded thumb/index measurements or hardware speed limits.
Trigger mass and return torque remain provisional asset quantities (issue 37).

With lengths in mm and speed \(v=J\omega\), the report's model is

\[
B=\phi+0.050+(g+d_{on})/v,\qquad
P_{min}=\max(2/30,2d_{cycle}/v),\qquad
B+(n-1)P_{min}\le T_w.
\]

For a centered, already-contacting stick, use
\(B_s=\phi+0.050+7.226\max(0,r^*-\varepsilon_r)/v\) for a radial-band
condition. This formula does not supply a radial requirement for direction-only
rows. It predicts travel to the band, not settling or holding stability.

| Stratum | Model prediction and qualification |
|---|---|
| Easy/intermediate single press; 0.33 s and 0.20 s single press | Listed aligned onsets fit both speed scenarios, even across one packet phase. This does not establish actual success. |
| 0.10 s surprise single press and hold onset | Full-trigger onset is 138–171 / 118–151 ms: predicted failure in both scenarios. Face onset is 76–110 / 70–104 ms: phase-dependent. Hold duration cannot rescue a missed onset. |
| 0.10 s demo stick onset, center to full radius | At the adopted radial tolerance 0.10, the same formula gives best-phase entry about **120 / 104 ms**, plus up to 33.3 ms packet wait: predicted failure in both scenarios. These are arithmetic updates to the report's 0.05-band prediction, not new measurements. Half-radius best-phase entry is about **81 / 74 ms**, so some phases fit. |
| Face press-n, 2 s | Counts 6/10/16/20 fit the optimistic envelope; 29 is near the 15/s command ceiling and requires favorable execution. |
| Trigger press-n, 2 s | Counts 6/10 fit the optimistic model. Count 16 fails at 1.000 rad/s (earliest final edge 2.404 s), but can fit at 1.301 (1.859 s best phase). Counts 20 and 29 predict failure at both speeds; count 20's earliest final edge is 3.008 / 2.324 s. Preserve the issue 38 failure flag with this scenario qualification. |
| Sustained (10 s, 100) | Face cadence fits the optimistic command envelope; endurance is unknown. Full trigger predicts failure: earliest 100th edge 15.09 / 11.61 s. |
| Button/trigger holds at every tier, including 7.5/26 s | After onset, stability is **unknown**. The speed model supplies no holding-force, noise, or slip bound. |
| Stick holds at every tier | Continuous direction/radius stability is **unknown**; the 100 ms demo inherits the onset prediction. Easy/intermediate onset feasibility depends on starting geometry and the declared neutral threshold. No fully specified fast-band prediction is available. |
| Timed press grid, especially (0.5, 0.050, 1) | Advance scheduling can prepare the edge. A 33.3 ms command interval leaves little margin in a 50 ms window; end-to-end timed success remains unverified. |
| Other buttons | Reported aligned 1.000 rad/s bumper onset is 85–118 ms; stick-click onset is 67–101 ms with hover. D-pad and system-button loaded geometry/switch behavior remain unknown. Do not generalize face feasibility to them. |
| Any 0.10 s condition requiring an arm displacement ≥5° | At the stated warm reference cap 40°/s, 5° alone takes ≥125 ms: predicted failure for that specified reach. A 10° reach takes ≥250 ms and also excludes 0.20 s. Startup ramping is slower. No particular control pair is asserted to require these displacements. |

Smooth stop-to-stop trigger reversals give stricter model ceilings of
3.53 / 4.59 presses/s; even 5/s exceeds them. Conversely, removing the
assumed separate 50 ms dead time or using a smaller electrical reset stroke
can change onset/rate predictions. These sensitivities are why a model flag
must never automatically convert a measured pass to failure.

### 5.1 Proposed discriminating validation, not executed

| Hypothesis | Changed condition and control | Measurement and result that supports or refutes it |
|---|---|---|
| The modeled full-trigger stroke limits 10/s performance. | At the same pose and command rate, compare full stroke with the asset-declared minimum repeatable reset stroke. Keep task, load, and lead matched. | Record press/release travel, actual edges, and 2 s/10 s counts. Repeatable 10/s refutes the full-stroke failure prediction for that grip; a measured cycle bound above 0.1 s supports the rate limitation. |
| The transferred 50 ms is a separate cue-to-motion delay. | On identical motions compare preprogrammed commands with surprise cues at controlled packet phases. | Synchronize cue, command, first movement, and device edges. A residual delay near 50 ms supports the assumed term; its absence refutes treating the trajectory phase fit as separate dead time. |
| Arm repositioning rather than local pressing causes a short-window failure. | Pair prepositioned starts with specified displaced starts, keeping cue and finger action fixed; distinguish warm and startup conditions. | Measure declared joint displacement, transit time, and input onset. A displaced-only miss consistent with the transit floor supports this mechanism; matched misses before any motion point to a different cause. |
| Reaching a stick target implies it can be held. | From matched center/half/rim starts, compare entry alone with a continuous 2 s hold in the same direction and band. | Record every stick sample and first band exit. An early exit refutes the implication even if entry succeeds; no exit demonstrates only that observed trial. |
| The benchmark target covers a named game's input demand. | Use the same preselected segment/build/settings for a known-good direct-device trace and a robot attempt. | Compare cues, actual inputs, and game outcomes. Benchmark success with game failure identifies a transfer gap; success in both supports that segment only. |

These are plans, not experiments completed for this specification. Any needed
upstream measurements or model corrections belong to their owning platform or
asset. This documentation task executes no simulator, hardware, or retail game.

## 6. Task generation and splits

Separate disclosed development tasks from held-out evaluation. Freeze the
controller revision/configuration before the held-out comparison. Escrow
held-out seeds and realized schedules with the evaluator; commit the generator
version, population definition, split membership, counts, poses, order, and
schedule commitments before runs. Reveal seeds after final evaluation and retire
exposed seeds from future hidden evaluations. A new random seed alone does not
establish compositional generalization.

The population must be defined over the declared controls and strata, with
sampling probabilities and aggregate weights visible. Do not tune its windows,
start poses, gaps, counts, target mix, or ordering to a controller's success,
finger assignments, or measured travel time. Asset-supported but controller-
unserved requests remain observed failures. Missing capability or evidence is
an explicit unknown, not an invented absent control or a successful omission.

Pair each comparison on identical QTE instances, starting poses, \(L\), and
cue order. Randomization or counterbalancing must be prespecified and shared.
Keep the complete evaluator-owned timeline and all scheduled trials, including
failed and aborted attempts. Preserve recording through the needed hold endpoint
and, where possible, release; report censoring instead of imposing a late-release
deadline. Schedules must make trial ownership unambiguous; overlapping
same-control windows, exact population weights, episode length, reset/idle/gap
values, and additional clean-event attribution parameters remain open wherever
the owner has not reviewed them. Do not import the old generator's constants.

Controller access is limited to permitted cues and the declared observation
contract. Record actual disclosure and command/observation rates. A lockstep
motor study and a verified realtime game response study must be labeled
separately; pausing simulation during inference cannot establish wall-clock
reaction performance. No new observation-track or execution-mode default is
selected here.

## 7. Paired statistics and reporting

The design is **paired per QTE**, with matched instance, starting pose, lead,
and order (issue 38). For fully adjudicated paired binary outcomes
\(X_i,Y_i\in\{0,1\}\), define

\[
D_i=X_i-Y_i,\qquad \Delta=E[X-Y],\qquad
\widehat\Delta=N^{-1}\sum_{i=1}^{N}D_i.
\]

State the population and success endpoint for each contrast. Use a **95%
two-sided paired-proportion interval** for independent QTE pairs, or a **paired
scene/episode-cluster interval** when cues share a scene/run. Keep controllers
paired inside each cluster. Treating correlated cues or deterministic replays
of one schedule as independent pairs overstates information.

The target half-width is **\(h=0.01\)**, one absolute percentage point, for
each prespecified demo comparison. Plan \(N\) from observed between-cluster
variation using the declared weighting and interval method; report planned and
achieved independent cluster counts, trial counts, interval endpoints, and
achieved half-width \((U-L)/2\). If the target is not reached, report that
fact rather than asserting the planned precision. The exact interval algorithm,
pilot size, allocation, and stopping plan are open until reviewed and must be
prespecified before formal comparisons.

For an independent-pair planning illustration with discordance
\(q=P(X\ne Y)\),

\[
\operatorname{Var}(\widehat\Delta)=(q-\Delta^2)/N,\qquad
N\approx\left\lceil1.96^2(q-\Delta^2)/h^2\right\rceil.
\]

At \(q=0.05\), \(\Delta\approx0\), and \(h=0.01\), this gives about
**1,921 independent pairs**. It is an illustration, not a fixed run order or
guarantee for clustered data. The issue 38 motivation is that, under independent
equally reliable cues, ten essential QTEs have all-success probabilities
\(0.98^{10}\approx81.7\%\) versus \(0.99^{10}\approx90.4\%\).
Ten cues and independence are planning assumptions, not an approved demo
length or pass-percentage requirement. Measure complete-scene success directly
when failures cluster.

State whether coverage is **pointwise** per contrast or **simultaneous** across
a prespecified family. A collection of pointwise 95% intervals is not a 95%
simultaneous guarantee. A simultaneous claim requires a prespecified family and
multiple-comparison procedure; this document selects neither. Precision does
not itself guarantee power for every one-point effect.

Report each control/type/difficulty/direction/radius/lead condition with
scheduled counts, observed outcomes, wrong-control and extra-edge counts,
unknowns, censored durations, task parameters, and platform status. Attach
specification/scorer/generator/controller/asset/platform revisions, signal
semantics, declaration references, schedule commitments, cue transcript, and
recorded samples. Do not pool development and held-out results or different
observer/asset/clock contracts into one unlabeled rate.

Missing outcomes cannot be assigned \(X=0\) or \(Y=0\), and unavailable
platform validity cannot be presented as physical task failure. Preserve all
enrolled instances and report missingness by controller and reason. A
complete-pair analysis must disclose that its population is conditional on
observed pairs; it cannot silently claim the original enrolled-population
estimand. Population inference with missing/ineligible pairs requires a
prespecified handling or sensitivity plan, which remains open. Preserve
measured task predicates even when an episode lacks a platform-validity claim;
incomplete/aborted prefixes do not become complete official comparisons.

## 8. Superseded specification and implementation boundary

This document supersedes [the earlier gamepad benchmark](gamepad-benchmark.md)
as the proposed task and ownership specification. Keep that document, profiles,
and archived scores for historical reproduction. The existing
[benchmark package](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/)
was inspected as implementation evidence; this documentation change does not
modify it. In particular, the existing v2 physical hold still begins at a
matched game-stream head and ends at scheduled release. That is not the QTE
minimum-duration definition above.

| Earlier rule or dependency | Replacement in this specification |
|---|---|
| Rhythm-game tiers W1–W5, W3 onset/release acceptance, W5 association and preguard | Closed QTE response windows and exact counts or minimum holds; no symmetric edge forgiveness or latency subtraction. See existing [matching](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/matching.py) and [scorer](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/scorer.py). |
| Hold life/recharge and 0.250 s grace; scheduled occupancy and interruption thresholds | First-onset minimum duration, with every recorded sample required and explicit censoring. The existing [metrics](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/metrics.py) retains historical life/occupancy paths; none governs the QTE score. |
| 60 Hz game-stream observer, XInput trigger gate/dead zones, benchmark sector-event decoding | Recorded 1 ms device output under the asset contract, including onset. See existing [signal translation](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/signals.py). |
| Analog trigger target-level tasks and generic ±0.125 amount acceptance | Triggers use button-class press-n/hold-t; sticks use issue 38's direction-only or continuous-band strata. |
| Benchmark O3 penetration thresholds (5 mm instantaneous; 2 mm for 20 ms), cap/nonfinite physical verdict reconstruction, and pair-coverage certification | Platform-owned run-linked PLATFORM-VALIDITY declaration. See existing [validity](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/validity.py) and [physical evidence adapter](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/physical/evidence.py). |
| Mandatory benchmark-side same-arm self-intersection diagnostics and authored-overlap exemptions | Platform collision/geometry ownership; no required benchmark geometry recomputation. See existing [offline geometry](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/physical/offline.py). |
| Local device inventory or controller target catalog, including fixed center-control assumptions | Loaded asset's declared channels/capabilities; distinguish absent device controls from unserved available controls. See existing [inventory](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/inventory.py). |
| Old synthetic timing/level/population grids and preview scan | Issue 38 strata and lead grid, with remaining population choices explicitly open. See existing [generator](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/generator.py). |
| Schedule-level Hoeffding design and five-point precision proposal | Paired per-QTE estimand, paired/cluster intervals, h=0.01 for prespecified demo contrasts, and variance-based planning. |

Existing task/revelation/report schemas are historical interfaces, not a claim
of QTE support. A later implementation must identify its new semantics explicitly
and validate them before any freeze or formal score claim. No code, asset,
platform contract, or test implementation is delivered by this document.

## 9. Open items for the owner and upstream owners

1. **Asset:** confirm the provisional per-direction D-pad threshold 0.38 and
   its boundary semantics; do not substitute a measured electrical claim.
2. **Platform:** publish the PLATFORM-VALIDITY schema, run binding, status and
   interval semantics, declared coverage, freshness, and limitations. Until
   applicable declarations arrive, report platform validity `unavailable`.
3. **Asset:** approve and release the v2 schema/API, channel/capability mapping,
   binary outputs, and mechanical switch semantics; do not invent a downstream
   binary schema or hysteresis.
4. **Evidence:** review the 26 s endurance row's weak threshold evidence. Keep
   the adopted row separate; this document neither removes it nor promotes
   the footage duration to a verified minimum passing threshold.
5. **Unspecified stick fast band:** issue 38 gives no tolerance for that cell.
   Do not inherit 0.05, direction-only, or the demo band by default.
6. **Any parameter the owner has not seen:** retain it as open, including
   population/aggregate weights, episode/reset/gap choices, starting-pose
   distribution, ambiguous edge attribution, combined clean-success policy,
   interval algorithm and simultaneous family, pilot/allocation/stopping plan,
   missing-pair treatment, observation/execution defaults, and numeric wire
   representation. The fixed decisions above are not reopened by this list.

## 10. Public evidence references

These are the external sources carried forward from the research underlying
issue 38. Evidence strength and benchmark adaptations are stated in Section
4.1. Source inspection and arithmetic are distinct from retail-game replay,
loaded active-digit testing, and end-to-end demonstration; the latter have
not been executed for this specification.

[arcade-lair]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/lair/game.lua#L342
[arcade-cliff]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/cliff/game.lua#L652
[bayonetta]: https://stinger-magazine.com/article/quick-time-events/
[until-dawn]: https://www.neoseeker.com/until-dawn/faqs/1598329-a.html
[dread-config]: https://gamebanana.com/mods/337709
[dread-fields]: https://gbatemp.net/threads/metroid-dread-config-ini-research.601273/
[re4]: https://gamefaqs.gamespot.com/boards/318582-resident-evil-4-vr/80452842?page=2
[motor]: https://www.cas.mcmaster.ca/~carette/publications/MotorAbilities.pdf
[buzzar]: https://github.com/pmret/papermario/blob/222af07f2ce4250c1eb70f751fefe8a8476fae96/src/battle/area/iwa/actor/buzzar.c#L942
[break-free]: https://github.com/pmret/papermario/blob/222af07f2ce4250c1eb70f751fefe8a8476fae96/src/battle/action_cmd/break_free.c#L162
[charge]: https://static.capcom.com/manuals/dmc4/DMC4_PS3_DMNL_EN.pdf
[cwl16]: https://www.activision.com/content/dam/atvi/callofduty/esports-new/articles/CWLrules_6_8_16.pdf
[cwl18]: https://www.callofduty.com/content/dam/atvi/callofduty/esports-new/articles/2018_CWL_Handbook.pdf
[quarry]: https://www.youtube.com/watch?v=RbK2fiz6NTg&t=60s
[hammer-script]: https://github.com/pmret/papermario/blob/222af07f2ce4250c1eb70f751fefe8a8476fae96/src/battle/move/hammer/hammer_throw.c#L199
[hammer]: https://github.com/pmret/papermario/blob/222af07f2ce4250c1eb70f751fefe8a8476fae96/src/battle/action_cmd/hammer.c#L256
[baton]: https://github.com/zeldaret/tww/blob/d217e2b5e1c1514e6f3f640835f83f01dd67aa72/src/m_Do/m_Do_audio.cpp#L203
[skill-checks]: https://deadbydaylight.wiki.gg/wiki/Skill_Checks#Statistics

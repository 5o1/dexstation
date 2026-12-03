# QTE benchmark specification

## 中文摘要

本规范的当前版本是 `qte-spec-1.4`。实现位于 `benchmark/qte/`，默认配置为 `qte-v3`。最终目标是机器人玩真实游戏，所以分层包含常见游戏中最严的输入要求，标为“真实游戏 demo 目标”。时间窗是任务难度，不为迁就控制器而放宽。

按负责人 2026-12-02 的决定，QTE 目标仅包括 ABXY、LB/RB、LT/RT、十字键四个方向及两个摇杆的倾斜。View、Menu、Guide 的网格尚未调校，仿真交互也未测试，因此不作为目标。倾斜摇杆时仍容易误触按下，游戏中通常不会因此产生损失，所以误操作排外清单仅包括 L3/R3。

按钮与扳机各有两种 QTE：
- **窗内恰好按 n 次：** 数上升沿，下降沿只用来清除按下状态。
- **窗内首次按下后连续保持至少 t：** 只数从首次按下起连续为高的样本，之后何时松开无所谓。

为了让任何按帧读取输入的游戏都数出同样的次数，每次按下、以及它之前的松开，都必须持续至少一个游戏读取周期 T_s。demo 目标取 1/30 s，另报 1/60 s。

摇杆只测连续保持，逐 1 ms 样本检查方向与幅度：易、中档只判方向，快档与 demo 档误差为 22.5°/0.10。窗内 L3/R3 的上升沿只记录控件和时间；其余非目标按钮或扳机（包括 View、Menu、Guide）的上升沿会判该 QTE 失败。窗外的按键上升沿只作诊断。

分工：仿真平台按运行声明有效性，benchmark 只核对声明属于本次运行；手柄资产负责通道、能力与开关语义。
- 数字键读取资产 v2 的 0/1 输出。
- 扳机在 v2 中仍是模拟量，按 0.5 行程判定按下；依据是 Unity Input System 默认按下点和 SDL 轴转按键的中点。
- 缺失物理步或无效信号只使依赖该证据的试题作废，其他有完整证据的试题正常计分。
- 模型预测只作可行性标注，困难档保留。

一次实验（session）的结构：先是 10 s 的就位段，不出提示、不计分；然后 5 个计分回合首尾相接、共用一条时钟。每个回合的铺垫，即从回合开始到第一个窗口打开，从 2.0 s（demo）、6.273 s、8.543 s 中抽取，均取自真实游戏。

统计与评估：比较采用逐 QTE 配对设计，95% 双侧区间（按 session 整体重抽的配对 bootstrap），demo 比较的目标半宽为 0.01。留出种子在控制器冻结后当场抽取。旧规范保留为历史记录。

**Current version `qte-spec-1.4`.** Version 1.1 (December 2, 2026) set the 14
QTE targets and added a misoperation exclusion list for stick clicks.
The implementation is in `benchmark/qte/`, with `qte-v3` as the default
profile. Any later change needs a new version ID.
In this document, **must** states a requirement and **Open** marks a decision
not made here. Authority is the November 29, 2026 owner review, owner decisions
in issues 28–59, and the December 2, 2026 owner decisions below. A later decision
takes precedence over an earlier one.
Private decision material is cited by issue number only.

### Changelog for qte-spec-1.4

- REAL-AP adds the real-robot OS-input observer and real-mode validity reasons.
  Scores use `qte-score-v2`. The simulation observer and predicates retain
  their prior behavior.

### Changelog for qte-spec-1.3

- OVERDEF-AUDIT **C06** consumes episode v4 per-interval validity; no verdict change on lockstep runs.

### Changelog for qte-spec-1.2

- OVERDEF-AUDIT **C02, C08, C12, C15** make auxiliary evidence optional,
  accept equivalent clock encodings with native proof, accept archival build
  provenance, and consolidate stick reporting. These items make **no trial verdict changes**.
- OVERDEF-AUDIT **C04 and C11** implement the owner-directed scope rule from
  QTE-RELAX ruling 1. The December 2 platform audit quotes the owner's request to
  “assess which kinds of strictness actually matter” and avoid “AI over-defense”
  blocking progress on formal experiments. Under the ruling, evidence defects
  void only the trials that depend on them, and finite filler in a channel the
  asset declares unavailable is flagged and excluded. Complete, valid
  recordings retain the same trial verdicts.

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
| Simulation platform | Declare physical and numerical validity for the particular run, including reasons, affected intervals and limitations. Episode v4 provides clock validity. | Match the run identity and preserve the declaration. Apply declared clock breaks to the affected trials (§2). Coverage, freshness and adequacy are the platform's responsibility. Without a matching declaration, platform validity is `unavailable`. |
| Gamepad asset | Declare versioned channels, available capabilities, coordinate conventions, neutral thresholds, and switch semantics. | Read the loaded asset's declaration and `available_channels()`/availability metadata. Do not infer the device inventory from controller contact targets or a local task catalog. |
| Benchmark | Define tasks, revelation, splits, evidence receipt, task outcomes, and statistics. | Score recorded device signals under their declared semantics and report platform validity separately. |

The benchmark must not compute or decide physics, geometry, penetration,
self-collision, solver saturation, physical acceptability, or hardware-limit
violations. It must not validate a physical certificate's adequacy, reconstruct
engine internals, or launch substitute collision analysis. Those verdicts
belong to the platform (issue 34). Checking whether received score inputs are
well formed and complete remains benchmark work. A malformed signal is not a
benchmark-issued physical-invalidity verdict.

### 1.1 Asset signal contract

The benchmark consumes the asset's `sdl3-gamepad-core-v2` contract (issue 43).
- **Digital channels.** The 15 digital channels are A, B, X, Y, View, Menu, Guide, L3, R3, LB, RB and the four D-pad directions. They are binary outputs of the asset. Read them as exact 0/1. Any other value makes the input contract invalid for that run; never re-threshold it.
- **Switch threshold.** The asset owns it (`contact_thresholds`, `travel >= r_on`) and the switch mechanics. In the pinned v0.5.0 release, r_on is 0.55 for the buttons and stick clicks and 0.575 for the D-pad directions. The benchmark never hard-codes these values. It reads the 0/1 outputs, and it may report travel and r_on only as diagnostics.
- **No debounce.** The asset declares none, and the benchmark adds no debounce, hysteresis or grace interval.

**Triggers.** LT and RT remain analog in v2. Triggers are button-class controls in this benchmark (issue 33), so the benchmark applies a game-side press predicate: **down when travel ≥ 0.5, up when travel < 0.5**, with no hysteresis.
- Basis: Unity Input System's default button press point is 0.5. Its documentation states "The default value is 0.5" and "If a button has a value equal to or greater than the button press point, it is considered pressed" ([InputSettings][unity-press]). SDL binds an axis to a button at the midpoint of the axis range ([SDL_gamepad.c][sdl-axis]).
- Lower common gates, such as the XInput trigger threshold constant and Godot's 0.2 default action deadzone, are less strict and are not used.
- A single threshold without release hysteresis is the stricter reading: every re-crossing is an edge.

**Historical v1 runs.** The station now pins v0.5.0, which reports v2. Runs recorded under the v1 contract (`sdl3-gamepad-core-v1`, asset 0.4.3) remain reproducible: under v1, every button-class channel carries continuous travel, and the predicate travel ≥ 0.5 applies. That is a v1 consumer threshold, not an electrical switch point. Results under v1 and v2 must not be pooled.

**Neutral processing and capability.**
- Use the loaded asset's declared neutral threshold. Issue 37 records a 0.02 radial cleanup. Add no XInput or game dead zone.
- Read capability from `available_channels()`. Share is absent on model 1708; Guide is available.
- A missing capability declaration is unknown, never all-available.
- Finite nonzero filler in a declared-unavailable channel is excluded from
  predicates and reported under `nonzero_unavailable_channels`. Available
  channels retain their full validation.
- Do not relabel a controller's failure to serve an available control as an asset limitation.

View, Menu, Guide, L3, and R3 are outside the `qte-v3` QTE target set, and L3
and R3 are on its misoperation exclusion list.

## 2. Observer, clock, and evidence

The scoring observer is the **recorded per-physics-step device signal at
1 ms intervals (1 kHz)**: the asset's `gamepad_state()` read after every
physics step (issue 43). Read edges and stick bands from this stream,
including hold onset. A game-side trace is a separately labeled deployment
observation.

Let recorded timestamps be \(s_k\), with binary state \(b_{c,k}\) for control
\(c\) (§1.1). Define

\[
R_c=\{s_k:b_{c,k-1}=0,\ b_{c,k}=1\},\qquad
F_c=\{s_k:b_{c,k-1}=1,\ b_{c,k}=0\}.
\]

An edge takes the timestamp of the first sample that records the new state,
at 1 ms resolution. Recording starts at the first physics step of the episode,
so every later sample has a known predecessor. A control already high at the
first sample has no rising edge there.

**Trial coverage.** Score each trial whose decision interval has complete
evidence. The interval includes the closed response window, the (m_s)
preceding samples for button-class controls or one preceding sample for sticks
(bounded by tick zero), and any later samples that could decide the latest
allowed pulse or hold. Each required signal value must be finite and within
contract. Mark the affected trial void if a required sample or cue is missing
or invalid. Never infer a state or edge across a gap. Report the number of
`scored_trials` and the IDs and reasons in `void_trials` in the execution
record. A missing schedule or inventory, an unknown signal contract, or an
unusable clock declaration can make the entire session unscorable.

The essential QTE record consists of the device rows, the asset inventory,
native clock evidence, actual cue deliveries, and the schedule. Auxiliary
physical diagnostics and the historical game-stream archive may fail
independently. Report missing diagnostic items and their errors under
`diagnostics_coverage`. Preserve any matching platform declaration.

**Episode v4 clock validity.** On the same simulation clock as the schedule,
a `live_input_stale`, `live_input_missing`, `recording_frame_lost`, or
`session_failure` interval voids only trials whose decision interval it overlaps.
Use the interval's simulation-second bounds. Include shared endpoints so a
point failure can affect a required sample. Record each reason and the clipped
overlap in the trial's `void_trials[].platform_invalid_intervals`. Schema v3
`legacy_deadline_accounting` and `realtime_deadline_miss`, lockstep clock
validity (`unavailable`), and missing interval evidence leave verdicts unchanged.
Real-mode validity on the QTE clock also recognizes `part_halted`,
`part_error`, `measured_stale`, and `watchdog_stop`.

Record `time_scale` as a covariate for each scored trial and each platform-voided
trial. Keep the original per-interval means, minima, and p5 values for the
approximately one-simulation-second bins that cover decision samples. A bin
covers samples after its opening time through its closing time. Across those
whole bins, report the wall-weighted mean (sum of simulated durations divided
by sum of wall durations) and the lowest bin minimum. Use `unavailable` when
there are no matching bins. Time scale never voids a trial.

**Clocks.**
- Use the declared executed physics clock and record its relationship to the external task clock.
- A recording with native-step proof and a declared 1 ms cadence may use
  zero-based integer tick IDs, seconds that round to the same ticks, or both.
  A skip, repeat, or disagreement with the executed tick or requested native
  timer is an evidence defect at the affected tick.
- Record nominal reveal, actual delivery and observed edge times separately.
- Never subtract measured controller latency, backdate edges or repair backend stepping.
- Window and band bounds are inclusive and evaluated exactly. No numerical epsilon widens them.

### 2.1 Real-robot observer

- Declare `observer: os_input_stream`. Never pool results from this observer
  with the per-physics-step results in §2.
- Declare the device bus, VID/PID, name, uniq, driver, and `absinfo`. Normalize
  from the reported `absinfo` minimum and maximum. The xpad trigger range is
  0–1023 and the virtual device range is 0–255.
- Set the input clock to kernel `CLOCK_MONOTONIC` with `EVIOCSCLOCKID` and use
  the same clock for the schedule origin.
- A tick is valid only while the reader is synchronized and no
  `SYN_DROPPED` or disconnect gap covers it. Void trials whose decision
  intervals overlap gaps. Do not infer state across a gap.
- Derive capability from `EVIOCGBIT` mapped to contract channels. Leave
  unknown capabilities undeclared.
- Use the physical device's declared stick neutral threshold from its
  measured rest distribution, mirroring the asset declaration in §1.1.
  Measure the distribution on arrival, subject to hardware testing
  authorization. Apply no XInput dead zone.
- Read digital channels as exact 0/1. Keep the §1.1 trigger press point at
  0.5 of normalized travel.
- Apply the existing game-read sample count and hold rules. Preserve the
  device's report quantization.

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

A rising edge registers a press. The falling edge only clears the pressed
state, so that the next rising edge can register (issue 44). For integer
\(n\ge1\),

\[
N_c(W)=\sum_{a\in R_c}\mathbf1[t_c\le a\le t_c+T_w].
\]

**Game-read condition (issue 40).** Real games commonly read the controller
state once per frame. XInput's `XInputGetState` "Retrieves the current state
of the specified controller" ([XInputGetState][xinput-get]). Microsoft advises
that "From frame to frame in a game application, state should be retrieved"
([Getting Started][xinput-start]). A press or release shorter than the read
period \(T_s\) can therefore be missed or merged, depending on the read phase.

Let \(\Delta=1\) ms be the sample interval and \(m_s=\lceil T_s/\Delta\rceil\),
because a run of \(m_s\) samples lasts at least one game-read period and is
therefore observable at any read phase. For every counted rising edge
\(a\in R_c\cap W\) at sample index \(k_a\), require both:
- the control is high on samples \(k_a,\ldots,k_a+m_s-1\);
- the control is low on samples \(k_a-m_s,\ldots,k_a-1\).

An in-window rising edge that violates this is `short_pulse` or `short_gap`,
and the trial fails, because some read phase would count a different number.
When every edge meets the condition, every read phase counts the same presses.

The demo target uses \(T_s=1/30\) s, since 30 fps action games are common on
consoles. \(T_s=1/60\) s is reported as a diagnostic stratum.

\[
S_{press}=\mathbf1[N_c(W)=n]\cdot
\mathbf1[\text{every counted edge meets the game-read condition}]\cdot
\mathbf1[\text{no wrong-control edge in }W].
\]

Both endpoints count. Outcomes:
- more than \(n\) rising edges is `extra_edges`;
- fewer is `insufficient_edges`;
- none is `not_initiated`.

Falling edges and inter-edge intervals are kept as diagnostics. There is no
required cadence, release deadline or per-press target time. An edge outside
\(W\) cannot replace one inside.

### 3.2 Button/trigger hold-t

Let \(a=\min(R_c\cap W)\), the **first** in-window rising edge. The control
must have been low on the \(m_s\) samples preceding its sample index \(k_a\);
otherwise the trial fails with `short_gap`. The hold counts consecutive high
samples from \(a\):

\[
S_{hold}=\mathbf1[a\text{ exists and }b_{c,k}=1\text{ for every sample }
a\le s_k<a+t]\cdot
\mathbf1[\text{the }m_s\text{ samples preceding }k_a\text{ are low}]\cdot
\mathbf1[\text{no wrong-control edge in }W].
\]

Release after \(a+t\) does not matter. Late release is not an error, and no
falling edge is needed (issue 44).
- A release before \(a+t\) is `interrupted_hold`.
- A later re-press cannot restart the first hold.
- No in-window rising edge is `not_initiated`.

Recording always extends through \(t_c+T_w+t\) (§6), so the minimum duration
is always decidable. Report the observed release time when it falls inside the
recording.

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

The onset \(a\) is the first entry \(B_{k-1}=0,B_k=1\) within \(W\). The
trial requires \(B_k=1\) at every sample \(a\le s_k<a+t\), and no
wrong-control edge in \(W\).
- An out-of-band sample before \(a+t\) ends the first hold and fails it (`out_of_band`). Reentry cannot repair it.
- The hold may extend beyond the window and beyond \(t\).
- There is no occupancy allowance or brief-excursion waiver.

Report entry, first exit, and the maximum angular and radial errors over
\([a,a+t)\). Sticks have no press-count trial. LT/RT use the two button-class
trials above. Movement of a non-target stick is reported as a diagnostic
(maximum radius in \(W\)); it is not a wrong-control failure.

### 3.4 Timed press with lead

A timed press is precisely press-n with \(L>0\); the published grid uses
\(n=1\). It is not a separate symmetric timing grade. Report onset latency
\(a-t_c\) and reveal-to-onset time \(a-(t_c-L)\), with actual delivery delay.
Early preparation must not be counted as an in-window edge.

### 3.5 Outcomes and error accounting

Each trial reports its required-action predicate, its error flags and the
platform declaration in separate fields.

| Status or flag | Meaning |
|---|---|
| `satisfied` / `failed` | The trial predicate of §3.1–3.3 holds / does not hold. |
| `wrong_control_edges` | Rising edges inside \(W\) on declared button-class controls outside both the target and the misoperation exclusion list. Any such edge fails the trial (issue 44). Channel identities and timestamps are kept. |
| `excluded_control_edges` | Diagnostic only. Rising edges inside \(W\) on controls in the misoperation exclusion list, recorded with the control and timestamp. |
| `extra_edges` / `insufficient_edges` / `not_initiated` | Press-n count above / below \(n\) / no in-window onset. |
| `short_pulse` / `short_gap` | An in-window press, or the release before it, lasts fewer than \(m_s=\lceil T_s/\Delta\rceil\) samples (§3.1). |
| `interrupted_hold` / `out_of_band` | The first button/trigger hold ends before \(t\) / the first stick hold leaves its band before \(t\). |
| `unavailable` platform validity | No platform declaration matches this run. This is not a physical task-failure diagnosis. |

The `qte-v3` misoperation exclusion list contains L3 and R3 only. Tilting a
stick can still easily trigger a click by accident, and games usually do not
penalize accidental stick clicks (owner decision, December 2, 2026).
View, Menu, and Guide remain wrong-control failures. An accidental Menu press
can pause gameplay, and Guide can open the system overlay (reviewer decision).
Historical profiles use an empty exclusion list. Edges outside every window
remain diagnostic for all profiles.

Each trial also reports, as a diagnostic, whether it would have succeeded
without its wrong-control edges. Only one QTE window is open at a time (§6),
so every in-window edge belongs to a single trial. Void runs (§2) produce no
trial outcomes; they are listed and rerun.

## 4. Strata and preview

The following is the issue 38 grid. Times are seconds. Each tuple is a distinct
condition, not a license to mix counts with arbitrary shorter windows. Sources
are linked per row and qualified below.

| Trial and tuple | Easy diagnosis | Intermediate | Fast | **Real-game demo target** | Source basis |
|---|---|---|---|---|---|
| Single button/trigger press, \((T_w,n)\), \(L=0\) | (2, 1) | (1, 1) | (0.33, 1) | **(0.20, 1) and (0.10, 1)** | [Arcade tables][arcade-lair], [Cliff Hanger][arcade-cliff], [Bayonetta][bayonetta], [Until Dawn][until-dawn]; [Dread configuration][dread-config] and [field experiment][dread-fields]. |
| Repeated same-button/trigger press, \((T_w,n)\), \(L=0\) | (2, 6), 3/s | (2, 10), 5/s | (2, 16), 8/s | **(2, 20), 10/s**; also **(10, 100)** sustained | [RE4 interval tests][re4]; sustained duration context in [game-challenge analysis][motor]. Separate specialist **(2, 29)** from [Paper Mario Buzzar][buzzar] and [edge-count code][break-free]. |
| Button/trigger hold, \((T_w,t)\), \(L=0\) | (2, 0.25) | (1, 1) | (0.33, 5) | **(0.10, 7.5)** and endurance **(2, 26)** | [Capcom 1 s charge][charge]; [CWL 2016][cwl16] and [2018][cwl18] 5/7.5 s; [The Quarry capture][quarry] for the weaker endurance evidence. |
| Stick hold, \((T_w,t)\), \(L=0\) | (2, 0.25) | (1, 1) | (0.33, 1.5) | **(0.10, 2)** | [Paper Mario Hammer Throw script][hammer-script] and [hold/release logic][hammer]. |
| Stick band, \((\varepsilon_\theta,\varepsilon_r)\) | (45°, direction-only) | (22.5°, direction-only) | (22.5°, 0.10) | **(22.5°, 0.10)** | Four/eight-direction sector half-widths; [Wind Waker baton decoder][baton] with 0.90 radial gate; issue 38 rejects unsupported tightening. |
| Timed single press, \((L,T_w,n)\) | (0.5, 0.20, 1) | (0.5, 0.14, 1) | (0.5, 0.075, 1) | **(0.5, 0.050, 1)** | [Dead by Daylight skill-check table][skill-checks], nominal 180/143/77/50 ms zones. |

**Stick tolerances 11.25°/0.05 were rejected for lack of game evidence.**
They were obtained by halving margins, not by finding a corresponding game
requirement. Do not reinstate them from the earlier research report. The
direction-only rows impose no radial accuracy score. Their requested radii
remain recorded conditions for pairing and diagnostics; exceeding the asset's
neutral threshold suffices for their magnitude requirement. The fast band
equals the demo band: 0.10 is the only radial value with game evidence (the
baton's 0.90 gate), so fast and demo differ by window and hold duration, not
by tolerance (issue 39).

Schedule A, B, X, Y, LB, RB, LT, RT, the four D-pad directions, and left and
right stick tilt as separate control strata (owner decision, December 2, 2026).
View, Menu, and Guide are outside the target set because their meshes are
untuned and their interactions are untested in simulation. Stick clicks are
outside the target set and on the misoperation exclusion list (§3.5).
Publish individual controls within the button categories. Pooled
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
| Face press-n, 2 s | Counts 6/10/16/20 fit the optimistic envelope; 29 is near the 15/s command ceiling and requires favorable execution. The game-read condition at \(T_s=1/30\) s also caps cadence at 15/s (each cycle ≥ 66.7 ms); count 29 in 2 s leaves 2.3 ms per cycle. |
| Trigger press-n, 2 s | Counts 6/10 fit the optimistic model. Count 16 fails at 1.000 rad/s (earliest final edge 2.404 s), but can fit at 1.301 (1.859 s best phase). Counts 20 and 29 predict failure at both speeds; count 20's earliest final edge is 3.008 / 2.324 s. Preserve the issue 38 failure flag with this scenario qualification. |
| Sustained (10 s, 100) | Face cadence fits the optimistic command envelope; endurance is unknown. Full trigger predicts failure: earliest 100th edge 15.09 / 11.61 s. |
| Button/trigger holds at every tier, including 7.5/26 s | After onset, stability is **unknown**. The speed model supplies no holding-force, noise, or slip bound. |
| Stick holds at every tier | Continuous direction/radius stability is **unknown**; the 100 ms demo inherits the onset prediction. Easy/intermediate onset feasibility depends on starting geometry and the declared neutral threshold. The fast band (22.5°, 0.10) enters in about 120 / 104 ms best phase from center to full radius, plus up to 33.3 ms packet wait, which fits the 0.33 s window. |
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

Development tasks are disclosed. Held-out evaluation uses seeds drawn at
evaluation time, after the controller revision and configuration are frozen and
committed. The seeds are recorded with that commit. A new random seed alone
does not establish compositional generalization.

Official and held-out comparisons require a known build and controller
revision for each input. A source archive may supply the revisions directly
or use a provenance JSON record. A run with an unknown revision can be scored
and is labeled `identity: exploratory`.

**Population.**
- The `qte-v3` population uses the target controls in §4 and the published strata, with sampling probabilities and aggregate weights visible. Every listed target must be declared available by the loaded asset. Historical profiles use the asset's declared controls as their target set.
- Do not tune windows, start poses, gaps, counts, target mix or ordering to a controller's success, finger assignments or measured travel time.
- Asset-supported requests that the controller does not serve remain observed failures.

**Schedules.**
- Pair each comparison on identical QTE instances, starting poses, \(L\) and cue order. Keep the complete evaluator-owned timeline and every scheduled trial.
- In `qte-v1`, `qte-v2`, and `qte-v3`, within an episode open the next window at the first 1 ms physics tick strictly after the previous trial's requirement end, plus the episode's idle gap. The requirement ends at \(t_c+T_w\) for press-n and \(t_c+T_w+t\) for hold-t. Each edge time belongs to at most one closed window.
- Draw one idle gap uniformly per episode from **0 s** (demo, back-to-back arcade handoffs) and **1.134 s** (diagnostic, the minimum visible clearance-to-reveal interval measured in the RE4 Wii capture). Record it in each trial's `gap_before_s` after the first trial, whose gap is empty. [Dragon's Lair tables][arcade-lair], [Cliff Hanger move loop][arcade-cliff], [RE4 Wii laser room][qte-gap-re4-wii], [frame-counted video][qte-gap-re4-wii-mp4].
- The decision point is \(t_c+T_w+\max(t,T_s)\), with \(t=0\) for press-n. Record through the first physics tick at or after the last decision point plus the profile's recording tail. The game-read check of a trial's last press may overlap the next window.
- Schedule **13 trials per episode**, the threshold demonstrated in both arcade titles. All three measured titles have a scene with at least seven prompts. [Dragon's Lair Underground River][qte-gap-lair-river], [Cliff Hanger scene tables][qte-gap-cliff-scenes], [RE4 Wii capture][qte-gap-re4-wii].
- Sample the first cell of each episode uniformly. For every later trial in that episode, draw uniformly from cells with the previous trial's control with probability **0.42**, and from cells with a different control with probability **0.58**. Cliff Hanger has 78 same-control pairs out of 186 adjacent pairs. Give every cell equal aggregate weight. [Cliff Hanger scene tables][qte-gap-cliff-scenes].
- The default controller poll rate is 60 Hz. With `qte-v1`, each episode is a separate run from the composed scene home pose, its earliest cue reveal is at least **1.0 s** after the first sample, and its statistical planning pilot is **30 episodes** (§7).
- Historical `qte-v1-dev` schedules use decision-point spacing with the 0.1 s gap before the next cue's lead and independent uniform cell draws.

**Sessions (`qte-v2` and `qte-v3`).**

- One run starts in the composed scene home pose and uses a continuous physics clock for a positioning segment, **five scored episodes** (\(E=5\)), and the recording tail. The `positioning_s` profile value is **10.0 s** (setup, not a measurement standard; adjustable). The segment has no cues or scored trials. Its end is fixed by the evaluator clock. Button-class rising edges with timestamps in the segment are diagnostics only.
- Episode 1 starts at `positioning_s`. Each later episode starts at the first physics tick strictly after the previous episode's final requirement end. The scene and controller state carry across episode boundaries.
- Independently draw an episode's lead-in uniformly from the three strata below. Its first window opens exactly at `episode_start_s + lead_in_s`. Each cue reveals at \(t_c-L\). The generator checks that every reveal is at or after the corresponding episode start. The profile's minimum lead-in is 2.0 s and its maximum \(L\) is 1.0 s.
- Each trial records `session` (the session seed), `episode` (numbered from 1), `episode_start_s`, `lead_in_s`, and `gap_before_s`. Use the run ID to distinguish executions of the same seed. Five episodes give 65 trials per session and set the planning unit for runs within the station's ten-minute slot budget.

| Lead-in | QTE-LEAD evidence from a player already holding the controller |
|---|---|
| **2.0 s** (demo) | Cliff Hanger's nominal start screen precedes windows that open immediately on the first clip update. The pinned reconstruction waits more than 2,000 ms before requesting the seek. [Start screen][qte-lead-cliff-screen], [Castle Battle][qte-lead-cliff-castle], [Ending][qte-lead-cliff-ending]. |
| **6.273 s** | In one Resident Evil 4 Wii laser-room capture, 188 encoded frames elapse from the first post-load gameplay image to the visible DODGE glyph. The glyph gives the observable timing. [Laser-room footage][qte-gap-re4-wii], [frame-counted video][qte-gap-re4-wii-mp4]. |
| **8.543 s** | Dragon's Lair's game intro runs 8.543 s on the programmed playback clock before the Bower can open on its first update. Wall time also includes seeks. [Intro][qte-lead-lair-intro], [Bower][qte-lead-lair-bower]. |

**Controller access.**
- The controller sees only the permitted cues and the declared observation contract. Record the actual disclosure and command/observation rates.
- A lockstep motor study and a verified realtime game response study must be labeled separately. Pausing simulation during inference cannot establish wall-clock reaction performance.

## 7. Paired statistics and reporting

The design is **paired per QTE**, with matched instance, starting pose, lead
and order (issue 38). For paired binary outcomes \(X_i,Y_i\in\{0,1\}\), define

\[
D_i=X_i-Y_i,\qquad \Delta=E[X-Y],\qquad
\widehat\Delta=N^{-1}\sum_{i=1}^{N}D_i.
\]

State the population and success endpoint for each contrast.

**Completeness.** Every enrolled pair must be complete for the specified
paired interval. Keep unaffected outcomes and account for void trials
explicitly before computing the paired interval.

**Interval.**
- The interval is a **95% two-sided paired cluster bootstrap** with 10,000 resamples and the percentile interval. For `qte-v2` and `qte-v3`, resample whole paired sessions with replacement, preserving all episodes and both controllers' trial outcomes in each draw. For `qte-v1` and `qte-v1-dev`, resample whole paired episodes with replacement.
- Report the number of discordant pairs with every interval.
- Intervals are pointwise per contrast. No simultaneous-coverage claim is made across contrasts.

**Precision target.** The target half-width is **\(h=0.01\)** for each demo
comparison. Plan the number of clusters from the pilot's between-cluster
variation, then run that number. Report the planned and achieved session
counts for session-cluster comparisons, and episode and trial counts for all
comparisons, with the interval endpoints and the achieved half-width \((U-L)/2\).
If the target is not reached, report that.

For an independent-pair planning illustration with discordance
\(q=P(X\ne Y)\),

\[
\operatorname{Var}(\widehat\Delta)=(q-\Delta^2)/N,\qquad
N\approx\left\lceil1.96^2(q-\Delta^2)/h^2\right\rceil .
\]

At \(q=0.05\) and \(\Delta\approx0\), this gives about **1,921 independent
pairs**. The motivation (issue 38): with ten independent, equally reliable
cues, all-success probability is \(0.98^{10}\approx81.7\%\) versus
\(0.99^{10}\approx90.4\%\). When failures cluster, measure complete-scene
success directly.

**Reporting.**
- Group `qte-v2` and `qte-v3` outcomes by session and episode. Report positioning edges as setup diagnostics.
- Report each control/type/difficulty/direction/radius/lead condition with
  counts, outcomes, flags, task parameters, and platform status. Include
  \(T_s\) for buttons and triggers. For sticks, label the read period
  inapplicable and merge its 30 and 60 Hz cells within otherwise identical
  strata. The schedule retains both labels and their original sampling and weights.
- Attach the specification, scorer, generator, controller, asset and platform revisions, together with the signal contract, declaration references, cue transcript and recorded samples.
- Do not pool development and held-out results, or different observer, asset or clock contracts, into one unlabeled rate.
- Unavailable platform validity cannot be presented as physical task failure.

## 8. Superseded specification and implementation boundary

This document supersedes [the earlier gamepad benchmark](gamepad-benchmark.md)
as the proposed task and ownership specification. Keep that document, profiles,
and archived scores for historical reproduction. The existing
[benchmark package](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/)
retains the historical scorer and evidence requirements. In particular,
the existing v2 physical hold still begins at a
matched game-stream head and ends at scheduled release. That is not the QTE
minimum-duration definition above.

| Earlier rule or dependency | Replacement in this specification |
|---|---|
| Rhythm-game tiers W1–W5, W3 onset/release acceptance, W5 association and preguard | Closed QTE response windows and exact counts or minimum holds; no symmetric edge forgiveness or latency subtraction. See existing [matching](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/matching.py) and [scorer](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/scorer.py). |
| Hold life/recharge and 0.250 s grace; scheduled occupancy and interruption thresholds | First-onset minimum duration counted over consecutive high samples, every sample required; recording always covers the decision point. The existing [metrics](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/metrics.py) retains historical life/occupancy paths; none governs the QTE score. |
| 60 Hz game-stream observer, XInput trigger gate/dead zones, benchmark sector-event decoding | Recorded 1 ms device output under the asset contract, including onset, plus the game-read pulse/gap condition (§3.1) and the 0.5 trigger press point (§1.1). See existing [signal translation](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/signals.py). |
| Analog trigger target-level tasks and generic ±0.125 amount acceptance | Triggers use button-class press-n/hold-t; sticks use issue 38's direction-only or continuous-band strata. |
| Benchmark O3 penetration thresholds (5 mm instantaneous; 2 mm for 20 ms), cap/nonfinite physical verdict reconstruction, and pair-coverage certification | Platform-owned run-linked PLATFORM-VALIDITY declaration. See existing [validity](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/validity.py) and [physical evidence adapter](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/physical/evidence.py). |
| Mandatory benchmark-side same-arm self-intersection diagnostics and authored-overlap exemptions | Platform collision/geometry ownership; no required benchmark geometry recomputation. See existing [offline geometry](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/physical/offline.py). |
| Local device inventory or controller target catalog, including fixed center-control assumptions | Loaded asset's declared channels/capabilities; distinguish absent device controls from unserved available controls. See existing [inventory](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/inventory.py). |
| Old synthetic timing/level/population grids and preview scan | Issue 38 strata and lead grid, with remaining population choices explicitly open. See existing [generator](../../src/dexstation/task_plugins/xbox_gamepad_v3_4/benchmark/generator.py). |
| Schedule-level Hoeffding design and five-point precision proposal | Paired per-QTE estimand, paired/cluster intervals, h=0.01 for prespecified demo contrasts, and variance-based planning. |

Task, revelation, and report schemas for the earlier benchmark remain
historical interfaces. The QTE implementation lives under `benchmark/qte/`.

## 9. Items owned by others, and known limitations

No decision inside this specification is open. The following items belong to
other owners. Each one is reported as stated until its owner delivers it.

1. **Platform (dexhand_workstation): PLATFORM-VALIDITY.** The platform publishes
   the schema, run binding, verdict and limitations. Until a declaration
   matching the run exists, platform validity is `unavailable` (§1, §3.5).
2. **Asset (xbox-gamepad-physics): generic-presser result per button**
   (sphere/point-force press validation, issue 41). It is informational for
   the feasibility annotations in §5 and does not affect scoring.

Known limitation: the 26 s endurance row keeps its weak-evidence label (§4.1).

## 10. Public evidence references

These are the external sources carried forward from the research underlying
issue 38. Evidence strength and benchmark adaptations are stated in Section
4.1. Source inspection and arithmetic are distinct from retail-game replay,
loaded active-digit testing, and end-to-end demonstration; the latter have
not been executed for this specification.

[arcade-lair]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/lair/game.lua#L342
[arcade-cliff]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/cliff/game.lua#L652
[qte-gap-lair-river]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/lair/game.lua#L1623-L1793
[qte-gap-cliff-scenes]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/cliff/game.lua#L1129-L3313
[qte-gap-re4-wii]: https://www.youtube.com/watch?v=pTg-i_k5cOM&t=23375s
[qte-gap-re4-wii-mp4]: https://archive.org/download/Wii_Longplay_Resident_Evil_4_Wii_Editionv2/Wii_Longplay_Resident_Evil_4_Wii_Edition.ia.mp4
[qte-lead-cliff-screen]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/cliff/game.lua#L713-L754
[qte-lead-cliff-castle]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/cliff/game.lua#L2334-L2355
[qte-lead-cliff-ending]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/cliff/game.lua#L2853-L2874
[qte-lead-lair-intro]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/lair/game.lua#L563-L585
[qte-lead-lair-bower]: https://github.com/icculus/DirkSimple/blob/d5d75f97af34690010166a786ee41e15dd142c15/data/games/lair/game.lua#L713-L736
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
[unity-press]: https://docs.unity3d.com/Packages/com.unity.inputsystem@1.8/api/UnityEngine.InputSystem.InputSettings.html
[sdl-axis]: https://github.com/libsdl-org/SDL/blob/main/src/joystick/SDL_gamepad.c
[xinput-get]: https://learn.microsoft.com/en-us/windows/win32/api/xinput/nf-xinput-xinputgetstate
[xinput-start]: https://learn.microsoft.com/en-us/windows/win32/xinput/getting-started-with-xinput

# CTRL-FAST Phase 1

## Acceptance registered before implementation

Compare public `deb5ebb` with the Phase 1 branch on the station in the py312 environment. The three acceptance sessions are headless so the durable recording follows the physics/control clock. The lockstep autopilot runs for 30 s at 60 Hz with seed 0, the full bimanual workbench, and `game_combos_v1`. Lockstep replay uses that same baseline recording as the fixed input and runs for 30 s at 60 Hz. The realtime fixture uses the fixed replay input with a fake monotonic clock and scripted deadline misses. Each pair compares the ordered native drive targets and every episode file after masking explicitly listed incidental values. Numeric arrays compare dtype, shape, and bytes. The exact simulation tick, input order, contact flags, validity, and saved command/reference values remain in scope.

The real-clock masks are `workbench/meta.json` fields `created_wall_time_ns`, `input_clock_origin_ns`, and `initial_state.input_clock_origin_ns`, the workbench step fields `wall_time_ns` and `applied_monotonic_ns`, command fields `received_monotonic_ns` and `received_wall_time_ns`, metadata `realtime_metrics.rtf` and `realtime_metrics.input_delay_s`, and `integrity.json` field `checked_wall_time_ns`. Input header timestamps generated from the wall clock, if present, are masked only for a source that generates fresh timestamps. For fake realtime, preserve fields driven by the fake clock. The identity masks are `episode_id` in the manifest and integrity receipt and `platform_validity.run_id` in the manifest. The code revision mask is `identity.code.git_commit`. Use the same absolute source path for both checkouts inside the station sandbox, so recorded asset paths also compare exactly.

Compare performance separately under the exclusive station lock with the 8780 session inactive. Run the CLOCK-MODES profiler in addition to the uninstrumented wall-time and RTF passes. Renderer-enabled runs use GPU 0 and the letters resource root.

## Admission audit and ruling

`JointMotion.advance_to` calls admission per 1 ms update after draining due inputs, then uses the returned held set to freeze reference and filter advancement. The default autopilot/replay gate reads prior channel goals, applied backend reference, and simulation time. It passes the reference and clock to takeover, writes mutable decision state, and journals transitions. The default fake takeover ignores its arguments, but the controller accepts an injected takeover. See `src/dexstation/control/joint_motion.py:182–204` and `src/dexstation/runtime/controller.py:629–671,771,1167–1180` at the baseline.

The live gate checks input age against a 100 ms freshness threshold before and after workspace evaluation. Its release and held decisions can change with the same goal values. Measured joints feed decision display fields. See `src/dexstation/runtime/controller.py:302–331,363–374,516–611`. The baseline fixture in `tests/test_live_pose_control.py:348–377` checks expiry with a fake clock, including expiry during the geometry check.

Ruling 1 dropped admission caching. The gate remains at the same place, with the same arguments, invocation count, and time and state read order.

## Implementation and exactness

The implementation is public commit `923ce285812b2b5aaa8a9346e5d2f37b2285e259`.

1. `JointMotion` reuses the intersection of workbench command limits and loaded articulation limits. Replacing the articulation limits invalidates the cached bounds. The same bounds are fed to each clip. For a configured hand slew rate, the same ordered mimic-leader caps and scalar ratios produce the per-hand step vectors once. Building the negative step from the positive step preserves the sign and rounding of the prior multiplication for finite speeds.
2. The RC filter computes the previous scalar coefficient and its complement once for each enabled kind. Separate binary64 NumPy multiply, multiply, and add operations preserve scalar operation order. Bypassed filters still clip the reference into a fresh result. `test_motion_filter_is_bit_exact` compares bytes against `StationMath.lowpass` over 150 steps, both arms and hands, the default 100 Hz arm and bypassed hand, and hand overrides from a subnormal cutoff through the 1 kHz bypass.
3. The SAPIEN motion path reads the active filtered arrays in the former command order. It still builds the original timestamped goal commands for each admission invocation. Existing callers of `advance_to` receive the same command objects by default. SAPIEN applies hand mimic at the same point before the drive write, with the existing scalar coupling and clamping.
4. SAPIEN binds each joint's setter once and checks finiteness on each channel array before any write of that channel. The float values, joint ordering, write cadence, and applied-reference lists follow the prior command path. The verification harness captures the submitted binary64 targets and actual native drive readbacks before each physics step.
5. The a6 Python scene and PhysX system expose `get_contacts()` with zero arguments. The contact scan checks robot membership once per contact pair and keeps the original point order, finite separation checks, and `separation <= 0` predicate. The control tick still ORs substep results and short-circuits after a qualifying contact. The focused regression includes a transient robot contact, positive-separation candidates, unrelated penetrating bodies, signed zero and a nonfinite separation.

The production gate and its workspace evaluation were unchanged. The changes keep the arm mapping, gains, collision policy, and recording schemas.

## Byte-identity results

Each run used the native SAPIEN backend. The station verifier compared the trace binary directly and compared all nine episode files, including both layers' steps, events and metadata, the input journal, the episode index and the integrity receipt. JSON fields compared by exact serialization after masking. Step arrays also compared by shape, dtype and raw bytes. Both recordings in each pair passed integrity, with zero decode errors.

| Fixed session | Control rows per episode | Native substeps per run | Drive trace | Arrays and episode metadata |
| --- | ---: | ---: | --- | --- |
| 30 s lockstep `ik_autopilot`, seed 0 | 1,800 | 30,000 | Byte-identical | Byte-identical after masks |
| 30 s lockstep replay of main's autopilot episode | 1,800 | 30,000 | Byte-identical | Byte-identical after masks |
| 5 s realtime replay with a fake clock | 300 | 5,000 | Byte-identical | Byte-identical after masks |

The full-length trace hash is `679128cbe8c92e7189d2d87c57fa854e99c258cb46abbb32889c4737914482c1` for both lockstep pairs. The fake-clock trace hash is `6664c819ca9864fb2553f4c5f1c42863c7c95439b4c1fb9a920dd234db9246a7`. The realtime fixture produced 18 deliberately induced deadline misses in both revisions. The complete invalid intervals and fake-clock metrics matched.

The final verifier masked `header.stamp` and `received_wall_time_ns` only in the autopilot command journal, where this run generates them. It compared replay's original stamps and frozen source code revision. It masked only the `sum`, `min`, `max` and `mean` fields of the real-clock runtime metrics listed above and compared their counts. The first comparator pass found the auto-generated operator note timestamp in two locations. The verifier applied the wall-time exception explicitly to `episode.json:operator_notes[].wall_time_ns` and to `workbench/events.jsonl:payload.wall_time_ns` for `kind=note`. The note text, ordering and all other event payload fields stayed in scope. The fake-clock pair retained its generated timing values and source code revision. Its only real-clock exclusion was `integrity.json:checked_wall_time_ns`, and its run-identity exceptions were the same as above.

## Exclusive station measurements

Python 3.12.16, NumPy 2.2.6, SAPIEN `3.1.0.dev0+concon.physx5.11.a6` and xbox-gamepad-physics 0.6.0 were used. Both revisions used the full bimanual workbench, the 60 Hz control grid, the SAPIEN 1 ms physics grid, recording, and the live operator view with the letters resource root and `CUDA_VISIBLE_DEVICES=0`. The timings are a single paired observation with warmed workspace caches. Each run saved 1,800 rows, passed integrity checks, and reported zero decode errors.

| 30 simulated seconds | Main `deb5ebb` | Phase 1 `923ce28` |
| --- | ---: | ---: |
| Autopilot wall time including recording and shutdown | 66.762 s | 64.876 s |
| Autopilot wall time including setup | 72.844 s | 70.937 s |
| Autopilot RTF including recording and shutdown | 0.449× | 0.462× |
| Replay wall time including recording and shutdown | 27.228 s | 25.166 s |
| Replay RTF including recording and shutdown | 1.102× | 1.192× |
| Replay row-to-row RTF | 1.137× | 1.234× |

The 30 s autopilot wall time fell by 1.887 s, or 2.8%. The no-IK replay RTF rose by 8.2% including shutdown. This stateful replay uses frozen episode geometry and has no workspace-limit evaluation, as specified by the existing replay path. Its throughput does not establish live-input RTF with the live gate.

The separate CLOCK-MODES cProfile pair used the same render and recording settings. Each span is mean milliseconds per native 1 ms substep across 30,000 steps. Timers are disjoint in the first table. The nested function timings that follow are inclusive.

| CLOCK-MODES span | Main | Phase 1 |
| --- | ---: | ---: |
| Control, source and target dispatch | 2.417 | 2.276 |
| Native scene step | 0.508 | 0.501 |
| Observation and recording | 0.153 | 0.152 |
| Snapshot and render IPC | 0.124 | 0.124 |
| Other, including contact scanning | 0.087 | 0.081 |
| Entire loop | 3.288 | 3.134 |

| cProfile attribution per 1 ms step | Main | Phase 1 |
| --- | ---: | ---: |
| `JointMotion.advance_to` | 1.509 | 1.396 |
| Admission call within `advance_to` | 1.175 | **1.166** |
| Workspace check within admission | 1.006 | 0.998 |
| Autopilot source poll | 0.766 | 0.766 |
| Python frame self-time estimate excluding the SAPIEN scene-step wrapper | 2.126 | 2.029 |

The gate ran 30,000 times in each profile and accounts for **51.2% of the branch's control span**, or **77.2% of control time outside the autopilot poll**. Its inclusive cost contains any extension work invoked by the gate, including NumPy geometry. The Python frame estimate follows the CLOCK-MODES attribution and can include extension work charged to a Python frame. The admission wrapper's own self time is 0.0021 ms per step. Goal and output command construction called `JointMotion.commands` 60,000 times on main and 30,000 times on the branch. The scalar filter went from 419,076 calls to zero.

Remaining Python per substep includes the input hooks when configured, pending event delivery, goal command construction and admission, arm slew and hand mimic, clipping and vector filter dispatch, joint setter dispatch, passive-force calls per robot, and the contact-pair scan until the tick detects a qualifying contact. The branch still calls the native scene at every substep.

The CLOCK-MODES span timers cover target dispatch and contact scanning even when cProfile does not report their individual Python frames. The supplementary direct timers disambiguate those spans.

A separate exclusive, headless 5 s seed-0 pair used direct wall timers without cProfile. It is an early-session sample with 5,000 native substeps in each run. These measurements include substep dispatch and any extension work inside the timed call.

| Direct span per native step | Main | Phase 1 | Calls in each run |
| --- | ---: | ---: | ---: |
| Admission | 0.8226 ms | 0.8191 ms | 5,000 |
| Drive target preparation and dispatch | 0.0538 ms | 0.0441 ms | 5,000 |
| Robot contact scan | 0.00425 ms | 0.00329 ms | 4,784 |

The 8780 listener retained PID 390907 through the acceptance, measurement and direct-timing passes. Every service check reported session `stopped` and recording `idle`. The listener and its session required no restart. All sessions were simulated and all experiment and validation execution was on the station.

## Station validation

Public executable code for acceptance and measurement was `923ce28`. The subsequent commits only correct the realtime test double. Initial public validation caught two parametrizations missing the new substep writer. After the first fixture adjustment it caught the same double missing the command entry point that controller setup resolves. The final fixture supplies both entry points.

| Suite | Result |
| --- | --- |
| Public pytest | 1,595 passed, 65 skipped |
| Node | 95 passed, 1 skipped |
| Public tree | 0 findings |
| Private-shell crawl | 4 passed |
| Private pytest | 620 passed, 5 skipped |
| Native SAPIEN | 4 passed, 14 deselected |
| Native fake-SDK writer and observer | 11/11 writer selectors passed and observer built |

Public pytest ran on `e34868b` after the targeted fake-backend rerun passed both parametrizations. The other suites ran on public `df13d5f` and private `5936c3f` in scratch. These public revisions have identical executable files. All listed suites exited 0. Private source needed no changes.

The task evidence directory contains the runners, acceptance hashes, timing summaries, direct-span receipt and service log. The original episode files, traces and cProfile captures are in the station scratch results under `dexhand/build/xgp060/ctrl-fast-p1/results`.

# Input state journal

The collection server writes UTF-8 JSON Lines to `SESSION/input_states.jsonl`. This is an unversioned session event log, like `events.jsonl`, separate from episode layers. It records each observed state change even when no browser is connected. Each queued runtime status is observed before the server replaces it; the existing stream monitor drains statuses at approximately 50 ms intervals. Input-chain polling also observes changes, including shutdown failures. This is a history of published statuses, not a claim of lossless native control-cycle tracing. Existing control/episode journals are unchanged.

Every line has:

| Field | Meaning |
| --- | --- |
| `event` | `change` or the final `stopped` marker |
| `wall_time_ns` | Server Unix wall clock in nanoseconds |
| `monotonic_ns` | Server monotonic clock in nanoseconds, comparable within this host boot |
| `states` | Complete state snapshot on `change` |
| `reason`, `max_bytes` | On `stopped`: `size_limit` and the byte bound |

`states` includes `session_state`, `source`, `signal_source`, and:

| Field | Contents |
| --- | --- |
| `input_chain` | Overall state/error, ownership, retarget selection, component dictionaries (Manus, retarget, LinkerTA), including error text and first-data timestamps when supplied |
| `raw_gloves.left/right` | Raw glove state, freshness, and the complete original health `sample` |
| `channels.left_hand/right_hand/left_arm/right_arm` | Independent freshness and complete input-health `sample` (age, Hz, message/decode-error counts, availability and source diagnostics when supplied) |
| `arm_input.left/right` | Measured master availability, reason and LinkerTA details formerly used by the arm-input banner |
| `takeover.left/right` | Full published decision: state, reason, master input, mapper/candidate details, limit/workspace/model details, measured references/gaps, `hand_release`, `hand_reasons`, and any other supplied decision fields |
| `arm_clamps` | Published clamp flags |
| `real_robot` | Published per-part feedback-source states and errors |

Freshness is `missing` for a null/absent age, `stale` for age above 0.25 seconds or an input-health warning, otherwise `fresh`. Raw-glove state is recorded independently. Transition comparison excludes the original health `sample` dictionaries, and recursively excludes age, Hz, message-count and decode-error-count fields. Those values are included in every emitted snapshot but their ordinary churn does not itself produce log lines. All decision reasons and other details participate in comparison, so a detail change can produce a line without a state-name change.

The per-session bound is **16,777,216 bytes (16 MiB)**, including the final marker. The writer reserves 512 bytes for that marker. When the next record would exceed the remaining space, it writes one `stopped` line and stops this journal for that session; it does not rotate or silently drop old lines. A subsequent session gets a new journal. After the marker, use existing control/episode logs for further diagnosis. Rapidly changing numeric decision details can reach the cap before session end.

The server never creates a session directory for this log. Early transitions are buffered with the same byte bound until the session creates its directory. If startup never creates the directory, those buffered entries cannot be published as a session artifact. The writer runs in the server, outside the native input/apply loop. No station processes, hardware access, or new sync endpoint are introduced.

## Reviewer validation

On the station, run the generator in the existing simulation environment with an authorized render device and resource configuration:

```bash
PYTHONPATH=src python scripts/render_concept_art.py --output src/dexstation/server/web/concept/bench.svg
```

The script header specifies camera vectors, raster size, segmentation channel and contour tolerance. It composes the shipped bimanual bench with the `empty` task and seed 0, uses the constructor's initial pose, and never steps physics. Hand masks use the G20 URDF link names (right-side prefix included); remaining composed robot links supply AR5 masks. Pixel-edge contour tracing preserves holes with even-odd fill. Output has no clock values or random camera fitting. Identical assets and renderer/device rasterization produce identical SVG bytes; cross-device rasterization equality is not asserted. No generator execution or visual validation is performed on WSL.

For the visual check, compare the four silhouettes to the initial bench pose, vary one hand/arm input at a time, and confirm only the corresponding color/light changes. Disconnect retarget while keeping LinkerTA active, then reverse the control; confirm only that producer's lights turn red. Click every part in simulation and confirm no API request, color change, pressed-state change, or pointer cursor. Inspect CAM 3 during waiting, following, hold, recording and glove guidance. The task-plugin banner's placement remains an owner decision. Confirm the log records the same transitions and error text; verify no new lines from age changes alone and that the cap ends with a marker.

# Simulation arm takeover

The shipped workspace guard checks arm links against the table, table frame,
column, and floor. It also checks the configured elbow and wrist facing angles
at the target pose. The profile excludes hands and fingers from the workspace
collision samples and disables robot-pair checks. Input freshness, mechanical
joint bounds and mapper reachability still govern release.

Live sources with `teleop_calibration` (`ros2` and `udp`) construct
`MasterPoseMapper` with the explicit `LIVE_MAPPING_PARAMS` configuration in
`inputs/master_mapping.py`: `MappingParams(sweep_enabled=False)`. Live mapping
metadata records that same configuration. `MappingParams().sweep_enabled`
remains `True` for other callers. Solver objectives, numerical parameters,
joint margins, and the default sweep algorithm are unchanged.

Disabled sweep means no certificate or path calculation, including full,
exact, warm, and unreachable/held-output cases. The mapper reports uncomputed
sweep measurements as `None`, with method `disabled` when an output exists.
It does not simulate a passing measurement or substitute an unlimited numeric
threshold. The remaining joint-speed/time terms rank candidates analytically;
they do not evaluate an executed path or constrain target travel.

Each arm independently follows this table:

| State | Source | What the backend receives |
|---|---|---|
| waiting | No fresh valid master input, or no commanded reference | Exact hold of the last accepted target; before the first acceptance, no new arm command |
| following | Mapping accepts the frame and configured target limits pass | The full mapped output, without a partial step |
| hold | Mapping reports `unreachable`, rejection has an active joint `limit`, or configured target `workspace_limit` / `arm_model_limit` checks reject | Exact hold of the last accepted target; before the first acceptance, no new arm command |

The first healthy frame follows immediately, even for a far startup target.
Recovery follows on the next accepted frame. An unreachable result with active
joint limits is displayed as `limit`; the original mapper reason remains in
status. Hands follow subject to input and mechanical joint limits. Workspace
checks inspect issued arm goals. Missing configured limits prevent release.

## Commanded reference

The mapper receives the last arm target accepted at native apply as `q_now`.
Before the first acceptance, the reference is the target the backend holds
(`applied_reference` when present, otherwise the workbench initial pose).
Measured joints never supply `q_now` and never change state or commands, even
if missing. They remain informational status and recording data.

The controller solves on the collection grid. Pending outputs are committed
after native input validity and configured target limits pass. Admission
commits the full mapped goal. The motion model then generates the actuator
references. Hands retain their motion model. Replay and `ik_autopilot` use
`ControlGate` and `FakeTakeover`.

The latest input must be valid and within the existing 100 ms receipt-age
limit, including after a solve and after native limit checks. Source
availability and publisher checks still apply. A solve cannot renew receipt
time. Limits reject rather than clip.

## Profile and identity

`takeover.json` remains the threshold-free `dexhand-takeover-v3` file with only
`schema` and `parts: ["left_arm", "right_arm"]`. V1/v2 profiles require explicit
replacement and are never converted silently. The sweep option belongs to the
live mapping configuration, so disabling it changes no bench data or digest
relative to WP10b-1. The original takeover-only digest derivation and unchanged
R0 fixtures remain valid. Snapshot structure/version and parameters are
unchanged from WP10b-1. Legacy offline consumers retain `MATCHING` and the fake;
live arms emit only waiting, following, and hold.

## Status, recordings, and pane

Per-arm status and recorded decisions retain `state`, `release`,
`deviation_deg` (empty for live mapping), `reason`, `master_input`
(`available`, `reason`, `age_s`), `mapper`, optional `accepted_target_rad`,
`hand_release`, `hand_reasons`, `reference_rad`, `measured_rad`,
`measured_gaps_m`, `measured_orientation_rad`, and `limit_details`.

Relative to WP10b-1, removed per-arm keys are `gaps_m`, `orientation_rad`,
`command_gaps_m`, `thresholds` (including its `sweep_limit_m` child), and
`accepted_sweep_m`. Removed mapper children are `candidate_sweep_m` and
`sweep_limit_m`. Added mapper child: `sweep_enabled`, false in live decisions.
Live session metadata adds
`arm_mapping.pose_mapping.parameters.sweep_enabled`, also false. There are no
other added or removed recorded keys for this ruling. The standalone mapper's
existing `sweep_m` and `candidate_sweep_m` result fields and sweep cost terms
are `None` when disabled, not recorded as live sweep telemetry.

Retained mapper diagnostics include reachability, original hold reason,
candidate/best-hand residuals, active joint limits and margin, solve reference,
candidate/output joints, and solver certificate. `limit_details` retains
active joint boundaries/margins and optional existing workspace/model rejection
details. Solver residuals describe reachability error, not master-to-reference
alignment. The takeover `update` API now accepts only a mapping result; the
unused pose-decision type is removed. The legacy fake signature is unchanged.

Earlier WP10b removals remain: `dwell_progress`, `capture_step`, all alignment
thresholds, and snapshot arm key `aligned_since`. No episode row column or
format changes. Workbench event channels and payload structure remain `side`,
`decision`, `report`, `sim_time_s`, and `native_reference`. Input journals remain
pre-gate intents. Pose recordings replay through the existing slave-target row
path and restored simulation clock.

The pane shows large state/reason text, target limit/collision details, master
input status and age, and residuals for unreachable/limit holds. Existing
transition audio remains. Measured-versus-commanded information stays small and
neutral. There is no sweep pass/fail bar, intended-pose gap/orientation guidance,
alignment highlighting, travel marker, or advisory prose.

## Accepted goals and actuator references

Live mapping produces the exact WP12 target and rejects unacceptable targets
without clipping. Replay and autopilot normalize incoming commands before goal
admission. A command issue runs the workspace check on the effective arm goals
before the motion model advances the actuator references. Each arm's workspace
result is independent under the shipped profile.

```mermaid
flowchart LR
    I[Issue live WP12, replay, or autopilot command] --> A[Check effective goals and attribute release]
    V[Input validity or release transition] --> H
    A -->|Release| G[Latest accepted goal]
    G --> S[Step previous submitted command toward goal]
    S --> F[Existing client RC filter]
    F --> W[Native drive reference]
    A -->|Hold| H[Freeze command and filter]
    H --> W
```

The existing arm profile remains 40 degrees/s, a 5% initial speed, a 1 s ramp,
20 ms ramp updates, and a 0.5 degree input deadband. The existing shared ramp
clock, bounds, gains, and filter coefficients are unchanged. A hold retains the
last accepted goal and freezes both the submitted command and filter state.
Release resumes from that command; there is no hidden advancing reference to
replay. Measured joints remain diagnostic inputs and never re-anchor this step.
An in-bounds joint flag is `True`; only a `False` flag rejects that side.

`LiveControlGate.filter_targets` is a goal-admission boundary when a motion model
is present. It must never wrap the native writer after `JointMotion.advance_to`.
The controller installs `gate.admit_targets` as the admission callback. A
scheduled command becomes eligible when it is popped from the input queue.
Between issues, native control samples live freshness flags and steps from the
accepted goals and hold set. Expiry holds the affected channel without a workspace
check. A profile that declares hand surfaces or robot-pair checks still checks
mixed goals when expiry or recovery changes the coupled configuration. Explicit
legacy sessions without a motion model apply gate output directly.

Existing motion status and recording fields now distinguish `accepted_goal`,
`submitted_command` (before the client filter), and `filtered_drive_reference`.
The existing `reference` status field remains the filtered reference; recorded
`motion_reference.reference` remains the backend's actual applied reference.
Snapshots include accepted goals and restore older snapshots using their
requested goals until the next admission update. No new per-frame log is enabled.

Synthetic controller/native-writer tests exercise the DRIVE event magnitudes at
4.727 s and 124.398 s (autopilot), and 1.806 s (August replay), with shortened
holds. They check every emitted step against the ramp, exact accepted targets,
mid-motion holds, 1 ms and 0.5 ms physics calls, and one-side angular, spatial,
and joint-bound rejection. Station dynamics, contact transients, and task scores
still require the reviewer's unchanged-gain autopilot and replay probes.

# Simulation arm takeover

Live sources with `teleop_calibration` (`ros2` and `udp`) use
`MasterPoseMapper` with the bench `MappingParams`. Every solve receives the
backend's current arm joints as `q_now`; applied drive references are not
feedback. The receiver preserves unclipped calibrated intent and raw master
angles. It does no IK, startup limiting, or arm release.

Each arm independently follows this protocol:

| State | Entry/recovery | New arm targets |
|---|---|---|
| waiting | No valid fresh master input or no current arm joints | None |
| matching | Compare intended pose with current FK; all gaps must remain within tolerance for the dwell | None |
| capture | Matching dwell completes | Individually certified steps toward the mapped candidate |
| following | Remaining candidate keypoint distances are within the sweep limit and the full candidate passes WP12 | Certified mapped targets |
| hold | Limit/unreachable rejection, sweep rejection during following, capture rejection, or following deviation budget | None; the next healthy cycle starts matching again |

Waiting, matching, and hold retain the last accepted native reference. Before
first release they send no arm target. Simulation reset still uses the
workbench initial state. Hands do not wait for arm alignment; limits may hold an
affected hand. Live joint-radian UDP hand commands outside their limits are
rejected before normalization. Motion-model and backend bounds are checked
before live targets can reach their existing normalization code. Missing limits
prevent live release.

The matching measurements are elbow, wrist-center, and palm distances in meters,
and palm orientation distance in radians. Both poses use the mapper's arm-base
FK. Joint-angle equality is irrelevant: equivalent joint configurations can
match. The following deviation budget uses the intended keypoint gaps against
current FK. Capture completion uses candidate keypoint gaps.

## Provisional bench parameters

`takeover.json` uses `dexhand-takeover-v2` and explicitly marks these values
`provisional: true`:

| Key | Value |
|---|---|
| `match_position_m` | 0.05 |
| `match_orientation_rad` | 0.3490658503988659 (20 degrees) |
| `match_dwell_s` | 0.5 |
| `deviation_budget_m` | 0.10 |

These thresholds need operator data before being finalized. A v1 file produces
an error naming all four new keys; degree thresholds are never converted
silently. Snapshot parameters must match when restoring the pure state machine.
No other format or snapshot version changes.

WP12's `sweep_limit_m = 0.02` bounds deviation of the executed path from its
endpoint chords. Capture also bounds each keypoint's endpoint travel to 2 cm.
A nominal 20 ms step at the mapper's existing 40 degrees/second speed is shrunk
until both bounds and joint ranges pass. Failure holds the arm. A far but
pose-reachable first candidate whose full sweep fails remains matching, with
visible gaps; it cannot silently become an arm command.

The controller solves on the collection grid and retains the existing native
motion model. At every native apply it rechecks input age/availability, current
joint availability, the certificate, and part-aware `check`/`decide_release`
limits. A rejected native reference holds at the preceding reference and freezes that
part's internal motion-model request/filter state, so recovery cannot inherit
a reference that was never applied. The
100 ms latest-input timeout and ROS source validity/publisher checks still apply.
A solve cannot renew its input receipt time.

## Status and recordings

The existing `takeover.left/right` API objects retain `state`, `release`,
`deviation_deg` (empty for pose takeover), and `reason`. Additions are `gaps_m`,
`orientation_rad`, `dwell_progress`, `master_input` (`available`, `reason`,
`age_s`), `thresholds`, `command_gaps_m`, `mapper`, `accepted_sweep_m`, optional
`accepted_target_rad`, `capture_step`, `hand_release`, and `hand_reasons`.
`capture_step` records `from_rad`, `target_rad`, `sweep_m`, and
`keypoint_travel_m`. Null capture data means no accepted capture step this cycle.

Workbench `takeover`/`limit` events retain their channel and existing payload
keys. Their decision gains the same fields; the payload adds `sim_time_s` and
`native_reference`. Collection-grid decisions record changing gaps and capture
steps. Native waiting/hold transitions are recorded immediately. The session
control journal mirrors these events. Writes are queued until outside the native
input/apply boundary. Hand rejection is identified separately.
No episode files, row columns, or existing payload keys are removed.

Live `arm_mapping` metadata retains its legacy fields for readers and adds
`pose_mapping`, naming the active algorithm, parameters, feedback source, and
intent semantics. Its legacy startup/limit/version fields are compatibility
metadata and do not control live arms. Input journal commands remain pre-gate
conversions; their existing `clamp_flags` field is null for live pose intents; live positions describe unclipped calibrated intent. Robot command
rows contain released mapped targets (or the held reference), and existing
`motion_reference` telemetry describes native references. State snapshots add a
per-arm reason and contain v2 takeover parameters in the existing fields.

Replay and `ik_autopilot` keep `FakeTakeover` and their target paths. New pose
recordings replay through the existing slave-target row path, so pre-gate master
intents cannot be mistaken for executable arm commands. This is collection-grid
target replay, not a claim of bitwise native-physics reproduction. The row time grid is offset by the restored simulation clock. Older replay
journals retain their existing scheduling. `ArmMapper` remains for legacy
recording metadata/offline raw-master diagnostics and the isolated synthetic
ROS transport regression (`inputs/ros2_probe.py`); the simulation controller's
live path never constructs it. The standalone `scripts/limits_replay.py` harness
still supplies joint vectors and cannot run the v2 pose protocol without a
pose-aware adapter; its old v1 configuration is explicitly refused.

The `arm_takeover` pane displays the five states in gray/yellow/blue/green/red,
large hold reasons, distance/tolerance bars in centimeters, orientation in
degrees, the worst normalized gap, dwell progress, input status/age, and a small
provisional legend. Existing audio cues announce state/reason changes.

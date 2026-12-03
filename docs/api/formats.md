# Existing format and interface identifiers

[contracts/versions.py](../../src/dexstation/contracts/versions.py) inventories
existing identifiers emitted by profiles, recordings, snapshots and interfaces.
`VERSIONS` maps descriptive keys to these constants; it is an inventory, not an
additional serialized format. Historical `dexhand` and gamepad names are retained.
Package metadata currently reports `0.1.0` in
[pyproject.toml](../../pyproject.toml). No versioning or deprecation policy is
established here; package/interface compatibility policy remains an owner question.

A schema link below describes its current coverage. “No dedicated JSON schema”
means the identifier exists in code/assets but has no separate schema file in
`contracts/schemas`; it does not imply an unimplemented format.

| Constant | Current value | Schema / current use |
| --- | --- | --- |
| `EPISODE_FORMAT` | `dexhand-episode-v4` | Episode index, aligned camera MP4s and realtime [time-scale metadata](../design/realtime-mode.md). [Episode schema](../../src/dexstation/contracts/schemas/episode.schema.json) |
| `FIRST_VIDEO_EPISODE_FORMAT` | `dexhand-episode-v3` | Historical episode index with aligned camera MP4s and legacy deadline accounting. |
| `PNG_EPISODE_FORMAT` | `dexhand-episode-v2` | Historical simulation episodes with optional PNG camera journals. |
| `LEGACY_EPISODE_FORMAT` | `dexhand-episode-v1` | Readable episode index from before the hand motor convention was required. |
| `REAL_RECORDING_FORMAT` | `dexstation-real-v2` | Real measurements, commands, errors, and camera PNGs; see RW-R below. |
| `LEGACY_REAL_RECORDING_FORMAT` | `dexstation-real-v1` | Readable RW-R recording from before the hand motor convention was required. |
| `HAND_MOTOR_PHYSICAL` | `physical` | Physical G20 motor counts used by command rows and episode v2 and v3 journals. |
| `HAND_MOTOR_HANDCORE_LEFT5` | `handcore_left5` | Legacy producer convention for left thumb-roll slot 5. |
| `WORKBENCH_FORMAT` | `dexhand-workbench-rec-v1` | [episode.schema.json](../../src/dexstation/contracts/schemas/episode.schema.json): Workbench layer format, referenced by the episode layer descriptor. |
| `TASK_RECORDING_FORMAT` | `dexhand-task-rec-v1` | Default task layer format for custom recordings that omit a format. See [task-declared recording](../usage/task-recording.md). |
| `TASK_SCHEMA` | `dexhand-task-v1` | [task.schema.json](../../src/dexstation/contracts/schemas/task.schema.json): Task profile. |
| `WORKBENCH_SCHEMA` | `dexhand-workbench-v1` | [workbench.schema.json](../../src/dexstation/contracts/schemas/workbench.schema.json): Workbench profile. |
| `SCENE_FORMAT` | `dexhand-scene-v1` | No dedicated JSON schema. Composed scene serialization. |
| `SCENE_BUNDLE_FORMAT` | `dexhand-scene-bundle-v1` | No dedicated JSON schema. Scene export bundle manifest. |
| `AUTOPILOT_TASKS_SCHEMA` | `dexhand-autopilot-tasks-v1` | No dedicated JSON schema. Autopilot task-set declarations. |
| `AUTOPILOT_CONTROLS_SCHEMA` | `dexhand-autopilot-controls-v1` | No dedicated JSON schema. Autopilot control declarations. |
| `AUTOPILOT_FINGER_PADS_SCHEMA` | `dexhand-autopilot-finger-pads-v1` | No dedicated JSON schema. Autopilot finger-pad data. |
| `AUTOPILOT_PLAY_POSES_SCHEMA` | `dexhand-autopilot-play-poses-v2` | No dedicated JSON schema. Autopilot play-pose data. |
| `FREE_POSTURES_SCHEMA` | `xgp-free-postures-v1` | No dedicated JSON schema. Free-assignment posture library. `switch_s` gives the cost to readiness and is null for an uncertified transition. Path `duration_s` gives the arm streaming time. Optional `switch_model` records the readiness rule and timing evidence. |
| `FREE_PRIMITIVES_SCHEMA` | `xgp-free-primitives-v1` | No dedicated JSON schema. Model-derived press ramps and closure timing by reach entry. |
| `FREE_PRIMITIVES_TIMING_SCHEMA` | `xgp-free-primitives-v2` | No dedicated JSON schema. Model-derived ramps, isolated edge delays, and press-train timing by reach entry and read period. |
| `MASTER_RANGE_SCHEMA` | `dexhand-master-range-reference-v1` | No dedicated JSON schema. Master range reference data. |
| `REAL_ROBOT_CALIBRATION_SCHEMA` | `dexhand-real-robot-calibration-v2` | [calibration.schema.json](../../src/dexstation/contracts/schemas/calibration.schema.json): Real-robot calibration variant. |
| `TELEOP_CALIBRATION_SCHEMA` | `dexhand-teleop-calibration-v2` | [calibration.schema.json](../../src/dexstation/contracts/schemas/calibration.schema.json): Teleoperation calibration variant. |
| `TAKEOVER_SCHEMA` | `dexhand-takeover-v3` | [takeover.schema.json](../../src/dexstation/contracts/schemas/takeover.schema.json): Takeover configuration. |
| `WORKSPACE_LIMITS_SCHEMA` | `dexhand-workspace-limits-v1` | [limits.schema.json](../../src/dexstation/contracts/schemas/limits.schema.json): Workspace limits configuration. |
| `ROLLOUT_SCHEMA` | `dexstation-rollout-v1` | [rollout.schema.json](../../src/dexstation/contracts/schemas/rollout.schema.json) defines the timed arm targets. |
| `ROLLOUT_CERTIFICATE_SCHEMA` | `dexstation-rollout-certificate-v1` | [rollout-certificate.schema.json](../../src/dexstation/contracts/schemas/rollout-certificate.schema.json) defines the platform-issued preflight certificate. |
| `GAMEPAD_RECORDING_FORMAT` | `xbox-gamepad-rec-v1` | [episode.schema.json](../../src/dexstation/contracts/schemas/episode.schema.json): Task-owned gamepad layer; episode schema accepts the layer descriptor, not every row. |
| `CUBE_RECORDING_FORMAT` | `tabletop-cube-grasp-rec-v1` | [episode.schema.json](../../src/dexstation/contracts/schemas/episode.schema.json): Task-owned cube layer; episode schema accepts the layer descriptor, not every row. |
| `GLOVE_RECORDING_FORMAT` | `manus-cdr-jsonl-v1` | No dedicated JSON schema. Glove capture JSONL metadata. |
| `SDL3_LAYOUT_ID` | `sdl3-gamepad-core-v1` | No dedicated JSON schema. SDL3 signal layout. |
| `XINPUT_LAYOUT_ID` | `xinput-normalized-v1` | No dedicated JSON schema. Normalized XInput signal layout. |
| `SOLID_METRIC` | `solid-v1` | No dedicated JSON schema. Solid geometry metric identifier. |
| `ARM_MAPPING_VERSION` | `rokae-target-map-snapshot-20261014-v1` | No dedicated JSON schema. Existing arm-mapping snapshot identity. |
| `STATION_BASELINE_VERSION` | `station-factory-baseline-v2` | No dedicated JSON schema. Existing reference baseline identity. |
| `STATION_APPEARANCE_V1` | `station-v1` | No dedicated JSON schema. Appearance payload identity. |
| `STATION_APPEARANCE_V2` | `station-v2` | No dedicated JSON schema. Appearance payload identity. |
| `GAMEPAD_CHANNEL_KIND` | `gamepad_sdl3_core_v1` | No dedicated JSON schema. Gamepad observation-channel kind. |
| `LEROBOT_CODEBASE_VERSION` | `v3.0` | No dedicated JSON schema. LeRobot export metadata codebase version. |
| `WORKBENCH_MANIFEST_VERSION` | `1` | [workbench.schema.json](../../src/dexstation/contracts/schemas/workbench.schema.json): Embedded workbench asset manifest integer. |
| `MOTION_PROFILE_VERSION` | `2` | No dedicated JSON schema. Motion profile integer. |
| `MOTION_SNAPSHOT_VERSION` | `2` | No dedicated JSON schema. State snapshot integer. |
| `CONTROLLER_SNAPSHOT_VERSION` | `2` | No dedicated JSON schema. State snapshot integer. |
| `SAPIEN_SNAPSHOT_VERSION` | `2` | No dedicated JSON schema. State snapshot integer. |
| `MUJOCO_SNAPSHOT_VERSION` | `2` | No dedicated JSON schema. State snapshot integer. |
| `TAKEOVER_SNAPSHOT_VERSION` | `1` | No dedicated JSON schema. State snapshot integer. |
| `API_VERSION` | `1` | No dedicated JSON schema. Task plugin API integer, checked during plugin registration/resolution. |
| `API_PREFIX` | `/api/v1` | [http.schema.json](../../src/dexstation/contracts/schemas/http.schema.json): Existing HTTP route prefix; schema covers example exchanges, not every route. |
| `BENCHMARK_TASK_SCHEMA` | `gamepad-task-draft-b0` | Benchmark draft pending freeze (B4). [Task-file schema](../benchmark/schemas/task.schema.json). |
| `BENCHMARK_REVELATION_SCHEMA` | `gamepad-revelation-draft-b0` | Benchmark draft pending freeze (B4). [Revelation-message schema](../benchmark/schemas/revelation.schema.json). |
| `BENCHMARK_SCORE_REPORT_SCHEMA` | `gamepad-score-report-draft-b0` | Benchmark draft pending freeze (B4). [Score-report schema](../benchmark/schemas/score-report.schema.json). |
| `BENCHMARK_SIGNAL_INTERPRETATION_PROFILE` | `xinput-reference-8way-draft-v1` | Benchmark draft pending freeze (B4). [XInput signal-interpretation profile](../benchmark/gamepad-benchmark.md). |
| `BENCHMARK_OWNER_SCORING_PROFILE` | `owner-same-group-draft-v1` | Benchmark draft pending freeze (B4). Default scoring profile with the owner’s same-group false-press policy. |
| `BENCHMARK_ALL_FALSE_SCORING_PROFILE` | `all-false-draft-v1` | Benchmark draft pending freeze (B4). Alternative scoring profile with all press/post-release false activations failing steps. |
| `BENCHMARK_SAME_GROUP_POLICY` | `same-group-only-v1` | Benchmark draft pending freeze (B4). Same-group-only step-failure policy; other-group events remain counted. |
| `BENCHMARK_ALL_FALSE_POLICY` | `all-press-post-false-v1` | Benchmark draft pending freeze (B4). Alternative all press/post-release false-activation step-failure policy. |
| `BENCHMARK_SCORER_VERSION` | `benchmark-scorer-draft-v1` | Benchmark draft pending freeze (B4). Scorer implementation/build identity recorded in score reports. |
| `BENCHMARK_GENERATOR_VERSION` | `gamepad-grammar-draft-v1` | Benchmark draft pending freeze (B4). PCG64 task grammar version recorded in generated task files. |
| `BENCHMARK_LEGACY_CLOCK_VERSION` | `legacy-clock-v1` | Benchmark draft pending freeze (B4). Legacy task-clock conversion convention. |
| `BENCHMARK_O1_PROFILE` | `o1-draft-v1` | Benchmark draft pending freeze (B4). O1 profile record for event and hold tolerances. |
| `BENCHMARK_O2_PROFILE` | `o2-draft-v1` | Benchmark draft pending freeze (B4). O2 profile record for signal interpretation. |
| `BENCHMARK_O3_PROFILE` | `o3-draft-v1` | Benchmark draft pending freeze (B4). O3 profile record for numerical-validity criteria. |
| `BENCHMARK_O4_PROFILE` | `o4-draft-v1` | Benchmark draft pending freeze (B4). O4 profile record for inventory capabilities. |
| `BENCHMARK_O5_PROFILE` | `o5-draft-v1` | Benchmark draft pending freeze (B4). O5 profile record for generation grids and suite counts. |
| `BENCHMARK_O6_PROFILE` | `o6-draft-v1` | Benchmark draft pending freeze (B4). O6 profile record for false-event ownership and success policy. |
| `BENCHMARK_O7_PROFILE` | `o7-draft-v1` | Benchmark draft pending freeze (B4). O7 profile record for revelation timing. |
| `BENCHMARK_O8_PROFILE` | `o8-draft-v1` | Benchmark draft pending freeze (B4). O8 profile record for observation tracks. |
| `BENCHMARK_O9_PROFILE` | `o9-draft-v1` | Benchmark draft pending freeze (B4). O9 profile record for report statistics and comparison policy. |
| `BENCHMARK_O10_PROFILE` | `o10-draft-v1` | Benchmark draft pending freeze (B4). O10 profile record for demonstration/data-quality policy. |
| `BENCHMARK_O11_PROFILE` | `o11-draft-v1` | Benchmark draft pending freeze (B4). O11 profile record for schema and semantic validation. |
| `BENCHMARK_OFFLINE_REPORT_PROFILE` | `offline-report-draft-v1` | Benchmark draft pending freeze (B4). Explicit offline report defaults and unavailable-metadata sentinels. |
| `BENCHMARK_INVENTORY_VERSION` | `sdl3-core-inventory-draft-v1` | Benchmark draft pending freeze (B4). Canonical control inventory version recorded in generated task files. |
| `BENCHMARK_SYNTHETIC_SIGNAL_PROFILE` | `synthetic-signal-defaults-v1` | Benchmark draft pending freeze (B4). Synthetic-trace adapter defaults; real adapters must declare masks. |
| `BENCHMARK_TIERS_PRE_RULING2_PROFILE` | `owner-same-group-tiers-pre-ruling2-v1` | Benchmark draft pending freeze (B4). Archived semantics of the StepMania-tier profile before TIERS ruling 2 (scheduled-onset hold occupancy). |
| `BENCHMARK_TIERS_PROFILE` | `owner-same-group-tiers-v1` | Benchmark draft pending freeze (B4). StepMania-tier profile after ruling 2 (version 2: hold from judged head, life model); superseded by the freeze candidates. |
| `BENCHMARK_FROZEN_CANDIDATE_V1_PROFILE` | `owner-same-group-frozen-candidate-v1` | Benchmark draft pending freeze (B4). Freeze candidate v1 (FREEZE-B parameter bases). |
| `BENCHMARK_FROZEN_CANDIDATE_V2_PROFILE` | `owner-same-group-frozen-candidate-v2` | Benchmark draft pending freeze (B4). Freeze candidate v2: holds judged on every physics sample (HOLD-C). |
| `BENCHMARK_FREEZE_CANDIDATE_V1` | `gamepad-benchmark-freeze-candidate-v1` | Benchmark draft pending freeze (B4). Specification identity carried by candidate v1. |
| `BENCHMARK_FREEZE_CANDIDATE_V2` | `gamepad-benchmark-freeze-candidate-v2` | Benchmark draft pending freeze (B4). Specification identity carried by candidate v2. |
| `BENCHMARK_O1_TIERS_V1_PROFILE` | `o1-tiers-v1` | Benchmark draft pending freeze (B4). O1 record of the pre-ruling-2 tier semantics. |
| `BENCHMARK_O1_TIERS_V2_PROFILE` | `o1-tiers-v2` | Benchmark draft pending freeze (B4). O1 record of the post-ruling-2 tier semantics. |
| `BENCHMARK_O1_FREEZE_CANDIDATE_V1_PROFILE` | `o1-freeze-candidate-v1` | Benchmark draft pending freeze (B4). O1 record in freeze candidate v1. |
| `BENCHMARK_O1_FREEZE_CANDIDATE_V2_PROFILE` | `o1-freeze-candidate-v2` | Benchmark draft pending freeze (B4). O1 record in freeze candidate v2 (physical-sample holds). |
| `BENCHMARK_O3_FREEZE_CANDIDATE_PROFILE` | `o3-freeze-candidate-v1` | Benchmark draft pending freeze (B4). O3 record in the freeze candidates. |
| `BENCHMARK_O5_FREEZE_CANDIDATE_PROFILE` | `o5-freeze-candidate-v1` | Benchmark draft pending freeze (B4). O5 record in the freeze candidates. |
| `BENCHMARK_O9_FREEZE_CANDIDATE_PROFILE` | `o9-freeze-candidate-v1` | Benchmark draft pending freeze (B4). O9 record in the freeze candidates. |
| `BENCHMARK_HOLD_LIFE_POLICY` | `stepmania-life-v1` | Benchmark draft pending freeze (B4). Withdrawn hold policy (StepMania TW_Hold life), kept for archived scores. |
| `BENCHMARK_HOLD_PHYSICAL_POLICY` | `physical-every-sample-v1` | Benchmark draft pending freeze (B4). Hold judged on every recorded physics sample, no release tolerance. |
| `BENCHMARK_SCHEDULE_CI_METHOD` | `two-sided-hoeffding-independent-schedule-means-v1` | Benchmark draft pending freeze (B4). Confidence-interval method over independent schedule means. |
| `BENCHMARK_RUNNER_VERSION` | `benchmark-runner-draft-v1` | Benchmark draft pending freeze (B4). Evaluator-owned finite lockstep execution manifest. |
| `BENCHMARK_PHYSICAL_FORMAT` | `benchmark-physical-draft-v1` | Benchmark draft pending freeze (B4). Per-substep physical arrays and coordinate/shape ledger. |
| `BENCHMARK_SELF_DISTANCE_FORMAT` | `benchmark-self-distance-draft-v1` | Benchmark draft pending freeze (B4). Offline filtered-pair diagnostic and exemption ledger. |
| `SDL3_LAYOUT_V2_ID` | `sdl3-gamepad-core-v2` | SDL3 layout with exact binary digital channels. |
| `QTE_DEV_PROFILE` | `qte-v1-dev` | Development-only QTE population and task grid. |
| `QTE_PROFILE` | `qte-v1` | Single-episode QTE population and task grid, owner-reviewed 2026-11-30. |
| `QTE_SESSION_PROFILE` | `qte-v2` | First QTE session profile. Schedule records include `positioning_s` and the session, episode, start, lead-in, and gap on each trial. Score reports group trial IDs and counts by episode under `session`, with positioning edge diagnostics. |
| `QTE_DEFAULT_PROFILE` | `qte-v3` | Default QTE session profile for `qte-spec-1.1`. Adds `qte_controls` and `misoperation_exclusions` to the profile. The scorer records excluded in-window rising edges with `control` and `time_s` under each trial's `diagnostics.excluded_control_edges`. |
| `QTE_DECISION_POINT_SPACING` | `decision_point` | Historical spacing rule declared by the development profile's `decision_gap_s`. |
| `QTE_REQUIREMENT_END_SPACING` | `requirement_end` | Spacing rule declared by `qte-v1`. The schedule's `gap_before_s` records the episode gap. Trial conditions record the same gap after trial one, which records the initial reveal interval. |
| `QTE_GENERATOR_VERSION` | `qte-generator-v1` | PCG64 generator and serialized QTE schedule. |
| `QTE_LEGACY_VERSION` | `qte-legacy-actuation-v1` | Legacy cue translation and rejection record in `legacy-actuation.json`. |
| `QTE_SCORE_VERSION` | `qte-score-v2` | 1 kHz QTE score report for native physics or OS input evidence. |
| `QTE_RUNNER_VERSION` | `qte-runner-v1` | Lockstep execution and cue delivery record. |
| `QTE_STATS_VERSION` | `qte-stats-v1` | Paired cluster percentile bootstrap report. Session-cluster reports add `cluster`, `planned_sessions`, and `achieved_sessions`. |

The [site schema](../../src/dexstation/contracts/schemas/site.schema.json) validates
configuration without declaring a separate serialized version identifier.
Task-owned `recording.format` values are permitted by the task schema; external
tasks need not add their own identifiers to the platform inventory. The minimal
example uses `minimal-task-rec-v1`.

The [HTTP reference](http.md) inventories implemented routes. Which routes carry
a public compatibility commitment remains an owner question. Neither this
inventory nor that reference changes HTTP headers, routes, payloads, or behavior.
See [Python exports](python.md) for the extension import surface and
[Add a task](../dev/add-a-task.md) for static validation boundaries.

A simulation episode recorded with the operator view active at 60 Hz has one MP4
per camera whose workbench or task declaration sets `record: true`. The
`camera_videos` manifest array contains each stream's effective renderer,
resolution, encoding parameters, frame count and row mapping. Frame index and
the workbench `step` are both zero-based and identical. Video PTS is in units of
1/60,000 s, starting at zero and advancing by 1,000 for each control row. Each
video uses HEVC NVENC with RGB 4:4:4, P4, CQP 14, a 60-frame GOP and no B-frames.
The episode integrity check reads the video timeline. LeRobot export includes
the same MP4 streams by camera name. Explicitly headless collection can still
write control-only episodes. The v1/v2 reader still validates historical PNG
references. Legacy sparse PNGs are unavailable as aligned LeRobot video features.
The journal recovery command handles episodes without video. Video episodes
require the original aligned MP4s and control rows.

## Hand motor commands and episode version 2

G20 motor counts use the physical endpoints in `dexstation.examples.ar5_g20.mapping`.
Left and right thumb-roll slot 5 decrease as the angle increases. The
`handcore_left5` convention differs only in left slot 5, which converts as
`255 - count` after packet rounding and clipping.

ROS motor producers declare `physical` or `handcore_left5` in
`JointState.header.frame_id`. The private station launcher declares the
unmodified legacy publishers through the `_handcore_left5` topic suffix.
UDP motor producers supply the required `hand_motor_convention` packet field.
Ingress rejects undeclared motor packets. Radians and arm packets keep their
existing layouts.

New episode manifests declare `hand_motor_convention: "physical"`. Accepted
legacy input is recorded in physical counts in the command journal's `raw`
field. `wire_raw` carries the original ROS fields or UDP datagram. Rejected
packets retain the received payload and their error. A session can accept both
declared producer conventions because ingress converts each packet separately.

For v1 episodes with no field, stateful replay treats teleop-sourced raw hand
motor packets as `handcore_left5`. It converts them during load and preserves
the original journal on disk. Target rows, converted motor vectors in stored
motion state, native physics recovery snapshots, and the August slave-action
NPZ use physical counts or joint radians. They are restored directly. Episodes
of either version can be replayed in sequence.

## Real robot episodes (RW-R)

`REAL_RECORDING_FORMAT = dexstation-real-v2` is a separate real-observation format.
It does not relax the finite measurements required by simulation recordings.
`episode.json` and `workbench/meta.json` identify the format, input source, backend,
rollout stage, row count, session identity, start/end times, and receiver boundaries.
`inputs.jsonl` retains received commands; `events.jsonl` retains control events.

`workbench/steps.jsonl` contains one JSON object per collection sample:

| Field | Meaning |
| --- | --- |
| `step`, `sim_time_s`, `wall_time_ns` | Sequential sample, elapsed session seconds, Unix nanoseconds. The elapsed clock does not imply simulated measurements. |
| **`command`** | Last accepted command per part, or `null` before any command. Arms: seven radians. Hands: twenty G20 motor values (0–255), before protocol integer truncation. |
| **`measured`** | Measured seven-radian arm vector or twenty-slot hand state per part. Missing sides, stale arm state, and all shadow measurements are `null`; individual unknown hand slots are `null`. |
| **`command_minus_measured`** | Elementwise command minus measurement in the same units, or `null` wherever either side is unknown. |
| **`input_sequences`** | Source delivery sequence identifiers. |
| **`cameras`** | Camera name → relative PNG path plus the camera service's same-frame metadata, including source image stamp and calibration. Several cameras are supported. |

Images are stored in `images/<camera>/<step>.png`. The station camera service
supplies original PNGs and paired metadata; no rendering supplies these images.
Shadow recording without a started camera has an empty camera map. Camera errors
interrupt a recording instead of substituting an image. The real mode starts the
configured default camera (camera_3); the replay-only S0 command starts no camera.
Readback checks row order, nullable errors, camera-file existence, and independent
input counts. The saved `integrity.json` records this check. Physics replay,
physics recovery, and LeRobot export do not consume this real-observation format.
The private station documentation specifies the separate bounded S0 command log.


### Camera ownership

Real recordings retain the workbench camera map and image paths. A task that
declares cameras gets a `task/<task-id>/` layer with its camera metadata and
clock-aligned frame references. Its image files live under that layer's
`images/` directory. A recording row also carries the twin's current
per-part seed sources when applicable.

Simulation recordings with a renderer sample rendered frames separately from
the physics clock. Task images appear in the task step's camera map. Workbench
images are indexed by step in `workbench/cameras.jsonl`. Frame metadata records
the render step and monotonic capture and applied timestamps. A row without
a new frame has no camera entry for that capture. Headless sessions record
the usual state and commands.

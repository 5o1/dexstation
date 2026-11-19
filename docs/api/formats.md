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
| `EPISODE_FORMAT` | `dexhand-episode-v1` | [episode.schema.json](../../src/dexstation/contracts/schemas/episode.schema.json): Episode index; layer entries also carry recording format IDs. |
| `REAL_RECORDING_FORMAT` | `dexstation-real-v1` | Real measurements, commands, errors, and camera PNGs; see RW-R below. |
| `WORKBENCH_FORMAT` | `dexhand-workbench-rec-v1` | [episode.schema.json](../../src/dexstation/contracts/schemas/episode.schema.json): Workbench layer format, referenced by the episode layer descriptor. |
| `TASK_SCHEMA` | `dexhand-task-v1` | [task.schema.json](../../src/dexstation/contracts/schemas/task.schema.json): Task profile. |
| `WORKBENCH_SCHEMA` | `dexhand-workbench-v1` | [workbench.schema.json](../../src/dexstation/contracts/schemas/workbench.schema.json): Workbench profile. |
| `SCENE_FORMAT` | `dexhand-scene-v1` | No dedicated JSON schema. Composed scene serialization. |
| `SCENE_BUNDLE_FORMAT` | `dexhand-scene-bundle-v1` | No dedicated JSON schema. Scene export bundle manifest. |
| `AUTOPILOT_TASKS_SCHEMA` | `dexhand-autopilot-tasks-v1` | No dedicated JSON schema. Autopilot task-set declarations. |
| `AUTOPILOT_CONTROLS_SCHEMA` | `dexhand-autopilot-controls-v1` | No dedicated JSON schema. Autopilot control declarations. |
| `AUTOPILOT_FINGER_PADS_SCHEMA` | `dexhand-autopilot-finger-pads-v1` | No dedicated JSON schema. Autopilot finger-pad data. |
| `AUTOPILOT_PLAY_POSES_SCHEMA` | `dexhand-autopilot-play-poses-v2` | No dedicated JSON schema. Autopilot play-pose data. |
| `MASTER_RANGE_SCHEMA` | `dexhand-master-range-reference-v1` | No dedicated JSON schema. Master range reference data. |
| `REAL_ROBOT_CALIBRATION_SCHEMA` | `dexhand-real-robot-calibration-v2` | [calibration.schema.json](../../src/dexstation/contracts/schemas/calibration.schema.json): Real-robot calibration variant. |
| `TELEOP_CALIBRATION_SCHEMA` | `dexhand-teleop-calibration-v2` | [calibration.schema.json](../../src/dexstation/contracts/schemas/calibration.schema.json): Teleoperation calibration variant. |
| `TAKEOVER_SCHEMA` | `dexhand-takeover-v3` | [takeover.schema.json](../../src/dexstation/contracts/schemas/takeover.schema.json): Takeover configuration. |
| `WORKSPACE_LIMITS_SCHEMA` | `dexhand-workspace-limits-v1` | [limits.schema.json](../../src/dexstation/contracts/schemas/limits.schema.json): Workspace limits configuration. |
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

## Real robot episodes (RW-R)

`REAL_RECORDING_FORMAT = dexstation-real-v1` is a separate real-observation format.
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

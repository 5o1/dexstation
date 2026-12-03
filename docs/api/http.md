# Collection API

Run requests on the collection station's loopback address. The installed CLI is `dexstation-ctl`; source checkouts can also use `PYTHONPATH=src python scripts/collection_ctl.py`. Read status first, act only on explicit instructions, and verify the actual result afterward.

Remote writes are enabled by default; the web page has no switch for them. Start the service with `--disable-remote-control` to accept writes only from the local web page (`--enable-remote-control` is still accepted and has no effect). GET status/config/list/SSE requests are readable. Writes use JSON and `X-Dexstation-Client`; the existing `X-Gamepad-VLA-Client` fallback is also accepted. Retain the existing web-cookie and Origin protocol.

```bash
dexstation-ctl status --json
dexstation-ctl record-start
dexstation-ctl record-stop --wait --json
dexstation-ctl session-stop
```

Stop recording with idempotent `record-stop --wait`. Wait for integrity results for the returned episode_id; do not reuse a previous episode's passed result. If a spoken "stop" is ambiguous, prefer stopping recording, which does not mean emergency stop or power-off. Voiding and exporting require an explicit episode ID. Preserve raw data and do not use force to bypass input health without authorization.

## Effective session settings

Status, SSE snapshots, and config's `state` include `session_options`. It is
`null` with no accepted session. During `starting`, `running`, and `stopping`,
it is the JSON-safe effective configuration accepted by the session manager,
independent of which client started the session and of later site-default changes.
Worker status packets do not replace this snapshot. Completed or failed sessions
report `null`.

Fields are `backend`, `source`, `task`, `workbench`, `scene_variant`, `seed`,
`rate_hz`, `replay`, `loop_replay`, `autopilot_tasks`, `motion_profile`, `retarget`,
`duration`, `arm_startup`, `ros_topic_prefix`, `diagnostics`, `task_options`, and `episode`.
Paths are strings; unused replay/task-set/episode values are null. The HTTP
`duration_s` alias is normalized to `duration` in seconds (null means unlimited).
Episode replay overrides are resolved before publication; `episode` retains the
requested identifier. Seed reports the composed scene's actual seed. Retarget
changes accepted through the existing API update the effective retarget field.
No worker addresses, output paths, or internal process handles are included.

The shell displays these values read-only while a session is active, including
plugin-registered session controls. Conditional controls use the accepted source.
When the session ends, each browser restores its own draft/saved choices; remote
session values never become that browser's saved preferences. `status.autopilot`
remains a separate, unchanged plugin progress field.

## Registered Routes

Source: `make_app` in [`collection_server.py`](../../src/dexstation/server/app.py), including its direct `app.router.add_*` calls, both final registration loops, and static resources. Request fields below come from the handlers and, for session start, `SessionManager.start`. Path and query fields are labeled; other fields are JSON body keys. "None" means no route-specific fields are consumed. All POST requests still require a JSON object, including `{}` when there are no fields.

Every `add_get` also registers HEAD through aiohttp's default behavior. Static resources register GET and HEAD too. No OPTIONS route is explicitly registered. WebSocket paths use GET for the handshake; HEAD is registered but does not establish a WebSocket.

| Method | Path | Purpose | Request fields actually read |
|---|---|---|---|
| GET, HEAD | `/` | Collection web page; establishes the browser session cookie | None |
| GET, HEAD | `/video` | Proxy the active simulation's main WebSocket video stream | None; binary stream from the worker |
| GET, HEAD | `/aux-video` | Auxiliary allocation control or one allocated video stream | Query: `stream` (optional); control WebSocket text subscription |
| GET, HEAD | `/auxiliary-panel.mjs` | Auxiliary-view panel module | None |
| GET, HEAD | `/teleop-table.mjs` | Teleoperation status-table module | None |
| GET, HEAD | `/camera-panel.mjs` | Camera-panel module | None |
| GET, HEAD | `/task-cells.mjs` | Task-cell mounting module | None |
| GET, HEAD | `/api/v1/tasks/{task_id}/cells` | Task cell/action configuration, resolving module/CSS URLs | Path: `task_id` |
| GET, HEAD | `/tasks/{task_id}/web/{file:.+}` | Serve an existing file only from the task's web directory | Path: `task_id`, `file` |
| POST | `/api/v1/task/action` | Dispatch an action between physics steps; forbidden actions return 409 during recording | `action` (string), `params` (object, default `{}`) |
| POST | `/api/v1/can/bring-up` | Bring up the configured LinkerTA CAN role through the installed helper | `role` (must be `linkerta`), `password` (optional) |
| POST | `/api/v1/glove-recording` | Start the guided raw-glove recording in a ready ROS2 session | `hand` (`left` or `right`), `label` (default `subject01`) |
| POST | `/api/v1/glove-recording/cancel` | Cancel raw-glove recording and retain incomplete data | None |
| POST | `/api/v1/snapshot` | Schedule a native scene snapshot | `delay_s` (default 30, configurable; 0..3600), `label` (default empty, at most 120 characters) |
| POST | `/api/v1/snapshot/cancel` | Cancel a pending countdown idempotently; capture already underway returns a conflict | None |
| GET, HEAD | `/api/v1/snapshots` | List native scene snapshots | None |
| GET, HEAD | `/api/v1/snapshots/{name:.+}` | Snapshot metadata/file list, or raw PNG/JSON download when the name ends in `.png`/`.json` | Path: `name`, including nested `<snapshot>/<file>` |
| GET, HEAD | `/api/v1/camera/status` | Camera state, devices, and quality information | Query: optional `camera_name` |
| GET, HEAD | `/api/v1/cameras` | Camera declarations (`declared`), connected RealSense devices (`cameras`), and missing bound devices (`disconnected`) | None |
| POST | `/api/v1/cameras/main` | Select the real main view and remove that port from auxiliary views | `usb_port` (connected kernel port or null) |
| POST | `/api/v1/cameras/aux` | Add a connected, non-main camera or remove a bound auxiliary port | `usb_port` (kernel port), `add` (boolean) |
| GET, HEAD | `/api/v1/camera/preview.jpg` | Fresh JPEG preview; stale/not started returns 503 | Query: optional `camera_name` |
| GET, HEAD | `/api/v1/camera/still.jpg` | Last JPEG retained when a real view stopped; returns 404 until a still exists | Query: `camera_name` |
| GET, HEAD | `/api/v1/camera/photos` | List calibration photos | Query: optional `camera_name` |
| GET, HEAD | `/api/v1/camera/photos/{name}` | Download an original photo file | Path: `name`; query: optional `camera_name` |
| GET, HEAD | `/api/v1/camera/record/state` | Return upstream recording state/quality report unchanged | None |
| POST | `/api/v1/camera/{action:start\|stop\|snapshot\|record/start\|record/stop}` | Camera-set preview start/stop, PNG + same-frame intrinsics snapshot, or ego-tool recording start/stop with preview restoration as needed | Path: `action`; only `snapshot` reads body `label` (default empty) and query `camera_name`; other actions read no body/query fields |
| GET, HEAD | `/overlay/{filename}` | Static collection overlay, styles, fonts, and related assets | Path: `filename` |
| GET, HEAD | `/web/{filename}` | Static operator-web assets | Path: `filename` |
| GET, HEAD | `/api/v1/config` | Declared backend modes, workbench modes and ancestry, compatible workbench IDs per task, camera declarations, sources, site defaults, and snapshot settings | None |
| GET, HEAD | `/api/v1/status` | Session, recording, input health, disk, safety, streaming, snapshots, input_chain, and startup service_code | None |
| GET, HEAD | `/api/v1/events` | SSE status snapshots; read full status after reconnecting | None |
| GET, HEAD | `/api/v1/episodes` | List recordings under the current output root, optionally filtered by task | Query: optional `task` |
| GET, HEAD | `/api/v1/episodes/{id}` | Episode meta, integrity, and voided status | Path: `id` |
| GET | `/api/v1/episodes/{id}/video/{camera}` | Download a saved episode camera MP4 by its declared name | Episode ID and camera name |
| POST | `/api/v1/retarget/switch` | Switch only the session-owned ROS retarget process | `method` (one of `config.retarget_methods`) |
| POST | `/api/v1/signal-source/switch` | Switch driving signal in a running ROS2 session | `source` (`teleop` or `real_robot`) |
| POST | `/api/v1/session/start` | Start a profile-based simulation or replay session | `backend`, `source`, `workbench`, `task`, `seed`, `scene_variant`, `replay`, `episode`, `duration_s`/`duration`, `rate_hz`, `loop_replay`, `ros_topic_prefix`, `arm_startup`, `motion_profile`, `retarget`, `autopilot_tasks`, `diagnostics`; see below |
| POST | `/api/v1/session/stop` | Stop this service's simulation and registered inputs; safe to repeat | None |
| POST | `/api/v1/real/halt` | Latch hand position output off and request that the real arm writer freezes its current reference | Optional `clicked_wall_ms` |
| POST | `/api/v1/real/estop` | Latch the stop and signal the real arm writer to request power-off and read back each arm's power state | Optional `clicked_wall_ms` |
| POST | `/api/v1/recording/start` | Begin an episode after input-health checks. Real recording also starts and checks all bound cameras. | `note` (optional), `force` (boolean, default false; explicit authorization required) |
| POST | `/api/v1/recording/stop` | Return episode_id immediately; save and check asynchronously | None |
| POST | `/api/v1/notes` | Append a note | `text` (string) |
| POST | `/api/v1/episodes/{id}/void` | Mark an episode void while preserving original data; reject active recordings | Path: `id`; body: `reason` (default empty) |
| POST | `/api/v1/episodes/{id}/export` | Export an explicitly identified episode to LeRobot | Path: `id` |
| POST | `/api/v1/remote-control` | Toggle remote writes; accepted only from the local web page session (the page itself no longer shows a switch) | `enabled` (boolean) |
| POST | `/api/v1/view` | Select the fixed main camera; auxiliary views remain independent | `view` (must be `camera_3`) |
| POST | `/api/v1/glove-overlay` | Set display layers | `layers`: object with boolean `enabled`, `A` (glove skeleton), `C` (tracked G20 links); legacy `B` is ignored |

The station declares `camera.bindings` in real-robot mode. Binding writes are accepted in either mode and update live previews only in real-robot mode. They return `recording_active` (409) during a real recording. Both writes return the same inventory as GET.

The camera action resource accepts `/api/v1/camera/start`, `/api/v1/camera/stop`, `/api/v1/camera/snapshot`, `/api/v1/camera/record/start` and `/api/v1/camera/record/stop` as POST paths. Camera status, preview, photos, individual photo and snapshot accept `?camera_name=<name>`. Omit the name to select the first started camera.

In real-robot mode, preview, snapshot and saved photo routes use the station's bound cameras, including names assigned through USB bindings. Snapshot requires a live preview and returns `camera_busy` (409) for an off bound camera. Use `camera.set` to start a real camera device and the session recording controls to record an episode. The calibration start, stop and RGB-D recording writes return `capability_unavailable` (409) while the station's real camera bindings are active. All writes use the platform's standard write permissions.

### Auxiliary WebSocket allocation

Connect `/aux-video` without `stream` and send `{views: [name, ...], sizes:
{name: [width, height]}}` (sizes are optional). The shared worker announces
`{type: "allocation", revision, streams: [{id, path, views, atlas, tiles}]}` as text when
allocation changes and after each page subscribes. `revision` increases on each
reallocation and is shared by every page. `tiles` maps view names to
`{x, y, width, height}`. IDs are opaque and valid only for that allocation.
Open each announced `path`, such as `/aux-video?stream=aux-1`, for binary video
using the same packet format as `/video`. A new socket waits for a key frame.
An expired stream path is rejected; the control socket supplies its replacement.
An empty subscription releases that page's demand. All pages share one union
and one set of encoders. The main socket protocol is unchanged.

## Session Start Fields

Read `/api/v1/config` for effective defaults, which merge site configuration and server launch values. These defaults are not request fields. Its `estop_hint` is the expanded, resolved stop-script path from `site.estop_script()`, including private `station.estop_script` configuration, followed by ` (does not cut motor power)`; it is not a fixed tilde-path string.

| Field | Meaning and accepted values |
|---|---|
| `backend` | Online backend: `sapien` only. MuJoCo is an offline export/build path, not an online collection choice |
| `source` | `ros2`, `udp`, `replay`, or `ik_autopilot` |
| `workbench` | Workbench ID or profile path; code fallback `ar5_08_g20_bench_bimanual` |
| `task` | Task ID; code fallback `empty`, overridable by site/server defaults |
| `seed` | Optional nonnegative integer, or null; controls task randomization |
| `scene_variant` | Default `full`; `free-space` is a CLI/API debug variant with recording disabled |
| `replay` | Replay input path; required for `source=replay` unless `episode` supplies it. Use a layered episode directory for stateful replay |
| `episode` | Existing episode ID. The manager derives replay path, source, backend, scene variant, task, rate, and duration from the recording and disables looping |
| `duration_s`, `duration` | Positive duration in seconds, or null for unlimited; the handler renames `duration_s` to `duration`, replacing `duration` if both are supplied |
| `rate_hz` | Positive integer observation/recording rate |
| `loop_replay` | Replay-loop option, converted to a boolean by the manager; stateful replay still follows its restoration rules |
| `ros_topic_prefix` | ROS subscription prefix; default empty |
| `arm_startup` | `spec`, `first_command`, or `none`; falls back to site `collection.arm_startup`, then `spec` |
| `motion_profile` | `auto`, `station`, `legacy`, or a supported profile; default from site `collection.motion_profile`, then `auto` |
| `retarget` | Method from `config.retarget_methods`; default `manus_dex` |
| `autopilot_tasks` | For `ik_autopilot`, a path in the selected task's `task_sets.ik_autopilot.files` catalog field. When omitted, the start uses an explicit server override or the task's declared default, then falls back to its first sorted file. The top-level `config.autopilot_tasks` lists all task sets. |
| `diagnostics` | Boolean, default false; enables bounded diagnostics for this session only |
| `task_options` | Object keyed by names in the selected task's `config.tasks[].session_options`. Omitted applicable options use their declared defaults. |

The server returns HTTP 400 if `task_options` is outside its declared shape or
contains an unknown name, an invalid value, or an option that does not apply to
the selected source and console mode. The effective `session_options.task_options`
is an empty object when no options apply. Simulation episode manifests record
the accepted values in `session.task_options`. Real recording manifests store
them in `task_options`.

`output_root`, `resource_root`, UDP bind host/port, video host/port, `view`, and `realtime` are not body-controlled session options. The manager selects them through server/site configuration or internally. `--spec` and legacy scene files are retired.

## Status, Permissions, and Results

`service_code.git_commit` is the web service's startup Git commit; it does not change with a disk checkout. After deployment it must match local/deployed HEAD. `input_chain.timings` includes observed first_frame_s, first_manus_data_s, first_retarget_data_s, and first_linkerta_data_s. Missing fields mean not yet observed; do not infer first glove data from frequency.

`glove_health.left/right` contains message state and age_s, with null for unknown values. input_health reports frequency, age, counts, and decode_errors for four command inputs. Waiting UI state does not block rendering; recording still rejects unhealthy inputs through the existing gate.

POST middleware requires `Content-Type: application/json`, a nonempty `X-Gamepad-VLA-Client`, and either the local browser session cookie or enabled remote control (the default). If present, Origin must match the request scheme and host. Only the local browser session can call `/api/v1/remote-control`. Read the returned message and state for ownership conflicts (409), disabled remote writes (403), unhealthy inputs (409), and service/input startup failures (503). Invalid parameters can return 400. Sending a request does not establish success.

Diagnostics default to off. Explicit capture is bounded per file by 900 seconds, 120000 records/unit, or 32 MiB; ordinary status/statistics update in memory. Stop ends only registered owned processes and does not stop manual input chains. Software Stop is neither an emergency stop nor power-off.

Live simulation status displays per-arm `waiting`, `following`, or `hold`
from mapping and input validity, with configured target collision/angle
rejection details, master input age, and small neutral measured-versus-commanded
information under `takeover.left/right`. The live mapping configuration disables
sweep certification; no path/travel check or alignment guidance is displayed.
Removed alignment fields and exact units are listed in
[Simulation arm takeover](../design/takeover.md).

### Real part requests and startup

`POST /api/v1/action {"action":"part.set","params":{"part":"left_arm","on":true}}`
acknowledges admission to the session control queue. `accepted: true` means the
request was queued, not that device startup has completed. Read the shared
`parts` status: `matching` while starting/awaiting fresh input, `following` after
accepted input is delivered, and `error` with the reason if startup fails.
The private mode correlates each part's request and outcome independently, so
rapid clicks do not depend on the manager's single latest control acknowledgement.

### Real camera previews

`POST /api/v1/action {"action":"camera.set","params":{"usb_port":"2-1","on":true}}`
starts the preview for one bound USB port. Read `real_cameras` in status for its
`on`, `state` (`off`, `starting`, `live` or `error`), and `still_url` when a
still is available. Preview works while the robot session is stopped. Leaving
real mode stops all of its previews, and unbinding stops that camera's preview.
Real episode recording waits for all bound cameras to supply frames. With no
bindings, it records empty camera maps.

## Mechanical parameters

`GET /api/v1/config` includes `mechanics.arms.left/right.command_limits`,
`mechanics.arms.left/right.drive`, and `mechanics.hands.left/right`.
Command limits include degrees, radians, the controller soft limits, margin,
and source. Hand entries include mass in kg and source. Drive entries expose
per-joint stiffness and derived damping with units and provenance:
`original workstation jointImpedance stiffness` and
`derived: fixed-home diagonal critical damping estimate, not a manufacturer value`.
Without local model assets, damping values are null with an `unavailable` reason.
The snapshot uses the server's composed workbench/task initial pose and does not
require a running session. See [the downstream interface](../dev/mechanics.md).


Camera declarations carry `owner` (`workbench` or `task`) and `owner_id`.
The `declared` inventory includes virtual views and physical declarations
without connected devices. The binding lists address physical devices by USB
port. Camera panes use the composed declarations of the selected task and
workbench.


When at least one source declares a workbench requirement, `/config` includes
`source_requirements`, keyed by source name. Each entry contains the allowed
`workbench` IDs. `sources` lists sources available for the current mode and
workbench. `sources_by_mode` supplies mode candidates for the browser to filter
using the selected workbench and its ancestors. Session start returns HTTP 400
with `source_workbench_incompatible` when the selected lineage does not meet
the source's declaration.

### Certified arm rollouts

In either mode, submit `POST /api/v1/rollouts/preflight` with `rollout`, `start_pose_rad` (seven controller-frame radians per arm), and optional `task` and `seed`. Use the rollout and certificate schemas in `src/dexstation/contracts/schemas`. Poll `GET /api/v1/rollouts/preflight/{id}` for the certificate or refusal. A successful job includes per-arm segment arrival ticks and informational path-facing diagnostics. Targets pass the same spatial, facing, and joint predicate as live replay. The start pose and predicted path references must pass spatial and joint limits. Facing excursions between goals are reported without refusing otherwise valid paths.

`POST /api/v1/rollouts/preview` in simulation and `POST /api/v1/rollouts/execute` in real robot mode each accept `{"certificate_id": "..."}`. The real session requires the active station stage, a matching fresh measured start, and both `camera_3` and `cam_2_1` video archives. Both arms use the existing sparse writer path. Hand parts remain disabled. Stop with the existing `POST /api/v1/session/stop`. A start receipt reports an accepted session start. Check `/api/v1/status` for preparation, refusal, or execution state.

`GET /api/v1/real/arm-joints` reads cached joints with host monotonic timestamps. The idle-only `POST /api/v1/real/arm-joints/acquire` accepts an empty object and requests a fresh read-only SDK acquisition through the private observe provider. Acquisition is a hardware operation.

Certificates are usable during the issuing server's lifetime. The default rollout settings are 200 ms of settle margin, a 0.01° inclusive ambiguity band around the writer deadband, and 0.03° start tolerance. A first goal that changes admission when compared with the measured seed also refuses at start.

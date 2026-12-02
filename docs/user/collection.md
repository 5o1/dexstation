# Simulation collection

The collection pipeline connects an input source, mapping, a physics backend, and layered recording. SAPIEN is the online simulation backend; MuJoCo supports offline export. The maintained renderer uses a separate twin, shared-memory snapshots, and NVENC video. Physics and recording contracts are unchanged.

## Configuration and startup

Copy `configs/site.example.json` to a local file and set `DEXSTATION_SITE_CONFIG` to its path. Set `DEXSTATION_WORKSPACE` to your external resource directory and `DEXSTATION_DATA` to your recording directory. Local configuration is never committed. `simulation.python` and `simulation.resources` select an existing simulation environment and prepared gamepad resources. Only use a rendering GPU you are authorized to use.

Simulated Xbox One S cameras render the ABXY cap relief by default. The site
setting `operator.cap_letters` controls live, recording, twin, snapshot and
review cameras. The relief requires SAPIEN a6 and xbox_gamepad_physics v0.6.0.
With that environment active, prepare the relief in the renderer's resource root
with `xbox-gamepad-physics build-resources --target robotwin_cap_letters --offline`.
Set `operator.cap_letters` to `false` for a legacy renderer. Episodes carry
`session.simulated_camera_render.cap_letters`, and each simulated camera image carries
its effective `cap_letters` value. Older metadata can lack these fields.

The simulated main operator stream defaults to ray tracing with one sample per
pixel, Open Image Denoise (OIDN), and a path depth of eight. Configure it with
`operator.main_view_renderer` in the site file. Set its `renderer` to `raster`
to select rasterization. The RT options are `samples_per_pixel`, `denoiser`
(`oidn` or `none`), and `path_depth`. Auxiliary streams, recording cameras,
scene snapshots, and saved twin stills use rasterization. Status and episode
metadata report `main_view_renderer` separately from recording-camera settings.

```bash
dexstation-server --host 127.0.0.1 --port 8780
```

Open the local URL, select the workbench `ar5_08_g20_bench_bimanual`, task `empty`, and an input. Start simulation, then record explicitly. The other included tasks are `tabletop_cube_grasp` and `xbox_gamepad_v3_4`. The gamepad task requires its separately downloaded release resources; see [fixture v3.4 assets and replay notes](../dev/gamepad-fixture.md). Inputs include UDP, replay, ROS2, and task-owned sources. See [anatomical input](anatomical-retarget.md) for LinkerTA and Manus.

The header tabs come from the installed mode registry. Selecting a tab stops the current mode and waits for its resources to be released before activating the next mode. A failed stop leaves the current tab selected and reports the error. Session Start and Stop apply to the selected mode; choosing Simulation alone does not start a session. The private Real robot extension currently supplies a backend stub, with no hardware connection. In that mode, clicking an arm or hand requests `part.set` immediately; enabled parts show matching until a real backend supplies following state.

Every grid pane has an Enlarge icon button in its title overlay. Click it to
fill the workspace, then use Restore or Escape to return to the grid. Enlarging
another pane restores the first. Enter or Space activates the focused button.
Camera panes also keep their click-to-enlarge behavior. Clicks inside module
panes, including the Arms and hands parts and Simulation twin controls, keep
their own actions; use the title button to enlarge those panes. Pane content
stays mounted, preserving its state during enlargement and restoration.

In Real robot mode, the **Simulation twin** cell shows the pre-rendered initial
camera_3 still. Click the cell to start the simulation twin; its running state is
“Live.” The close button returns it to the still. A pending start shows
“Starting,” and failures show the returned error. Enabling parts remains a
separate request to the real backend; this package supplies a hardware-free stub.

Close the twin with the close button in its pane. On close, the station saves
each camera's latest rendered frame in the runtime folder configured by
`real_robot.twin_stills_dir`. The default is `twin-stills/` under the watchdog
run directory. A matching still appears after the save. The pane shows **No
still** if the current workbench, task and camera have no matching preview.

The compact session row keeps Workbench, Task, Input, Retarget, Motion, and Backend beside the Start, Stop, and Sound icons. Replay file appears when Input is replay. While a session is starting, running, or stopping, session settings show its accepted configuration and are read-only, including Retarget and plugin controls. This also applies to sessions started by another client or already running when the page opens. The Task set selector follows the running session’s Input. When the session ends, the browser restores the operator’s own choices. Signal shows the current feedback source read-only. The session length is not a page setting: sessions run until stopped, and scripted clients can still pass `duration_s` to `POST /api/v1/session/start`.

The recording row shows recording status, Record and Stop icons, Note and Add note, four input lights, and three glove-overlay toggles. The red Record dot and square Stop sit beside the episode summary; while recording, the group turns red with a large elapsed timer. The session state appears as a colored chip next to Start and Stop. Header icons show their control names on hover or keyboard focus, above the panes. Native title tooltips and explanatory hover text are absent. R records, S stops recording, and N focuses Note. Snapshot, Saved snapshots, Glove recording, Camera, and Events / episodes open from icons; their parameter controls keep text labels. Positioning views such as Table top use icon toggles with visible pressed states. Stream, disk, and integrity status share one compact strip, with matching video status shown once. Each episode's `session.stopped_by` records why its recording ended: the client that stopped it (for example `web` or `cli`), `session_end` when the session stopped while recording, or `duration_limit` when a session started with `duration_s` reached that length; the Events / episodes list marks the last case as "ended by session time limit". The episode `status` stays `complete` in all three cases, because it describes whether the files were written completely, not why recording stopped.

The former Arm takeover cell is now the "Arms and hands" concept panel. Its stored pane key remains `arm_takeover`, so existing pane weights still apply. The artwork is a top-down silhouette of the AR5 and G20 links at the bench's initial pose, generated from the simulation assets with [the concept-art generator](../../scripts/render_concept_art.py) (all other bodies hidden). Core arm-input speech remains; nothing is drawn over CAM 3. There are no labels or hover explanations on the parts. In simulation, clicking a part has no effect. Core arm-input and takeover banners are removed from CAM 3. The CAM 3 pane label, approved red recording border, and rate/age footer stay as before. The task-plugin banner API is retained; its placement is an open owner question.

| Concept part | State | Color |
| --- | --- | --- |
| All parts | No starting/running session, or input is neither ROS2 nor UDP | Gray |
| Arm, per side | Takeover `following` | Green |
| Arm, per side | Takeover `hold` | Yellow |
| Arm, per side | Takeover `waiting` and master input unavailable/missing/stale | Red |
| Arm, per side | Other or absent decision | Gray |
| Hand, per side | Fresh hand command, released | Green |
| Hand, per side | Fresh hand command and explicit `hand_release: false` | Yellow |
| Hand, per side | Live session but missing/stale hand command | Red |

The hand hold indication comes from the existing runtime gate's `hand_release` and `hand_reasons` fields; it does not introduce a matching phase for hands. See [the runtime gate](../../src/dexstation/runtime/controller.py). Freshness uses the existing 250 ms input-health window and honors its `warning` flag.

HAND L, HAND R, ARM L, and ARM R each show their own command channel: green for fresh data, yellow for missing/stale data, red when its producer has failed/exited. Retarget produces hand commands; LinkerTA produces arm commands. A failed supervisor without component attribution makes all four red. A failed component does not turn the other component's lights red. These lights have no tooltips. In the private Real robot feedback-source mirror, the existing per-part ready/failure/busy states remain; ready still requires a fresh channel. Selecting that signal source does not enable concept-panel sync buttons. Replay and task-owned inputs retain their existing lack of input lights.

Glove recording Start stays disabled until the selected hand's raw glove is ready in a running ROS2 session. Changing the selected hand rechecks that hand immediately. Glove-recording prompts display in English by default. Set `collection.glove_prompt_language` to `zh` for Chinese display text. Spoken prompts use an en-US voice. The header Sound button mutes all speech and tones.

Intermediate component states, raw-glove freshness, channel freshness, and full arm decisions are available to engineers in the session's bounded `input_states.jsonl`, including errors and both clocks. See [journal format and bounds](../dev/input-state-journal.md).

Python entries prefer these environment names. Deprecated aliases remain accepted, with the first nonempty value winning from left to right and one deprecation warning per process:

| Preferred | Deprecated aliases |
| --- | --- |
| `DEXSTATION_HOME` | `DEXHAND_HOME` |
| `DEXSTATION_WORKSPACE` | `DEXHAND_WORKSPACE`, `GAMEPAD_VLA_WORKSPACE` |
| `DEXSTATION_DATA` | `DEXHAND_DATA`, `GAMEPAD_VLA_DATA` |
| `DEXSTATION_SITE_CONFIG` | `DEXHAND_SITE_CONFIG`, `GAMEPAD_VLA_SITE_CONFIG` |
| `DEXSTATION_SIM_PYTHON` | `DEXHAND_SIM_PYTHON`, `GAMEPAD_VLA_SIM_PYTHON` |
| `DEXSTATION_RENDER_DEVICE` | `DEXHAND_RENDER_DEVICE`, `GAMEPAD_VLA_RENDER_DEVICE` |
| `DEXSTATION_REMOTE_CODE` | `DEXHAND_REMOTE_CODE`, `GAMEPAD_VLA_REMOTE_CODE` |
| `DEXSTATION_COMPUTE_PROFILE` | `DEXHAND_COMPUTE_PROFILE`, `GAMEPAD_VLA_COMPUTE_PROFILE` |
| `DEXSTATION_CONDA` | `DEXHAND_CONDA`, `GAMEPAD_VLA_CONDA` |

Site/default fallback follows environment selection. Resolved site, workspace, and render settings propagate to children under supported spellings. Origin checks and the client header gate writes; remote clients may write unless the service runs with `--disable-remote-control`. Session stop cleans up registered processes only. Real-robot mode and device services require a separate private extension and are not included in this release.

## Measuring operator stream frame rates

Auxiliary views target 60 fps, the same as the main camera. Auxiliary
capture submits the selected cameras together and publishes scene changes once
per atlas. The environmental entity mask and native camera resolutions stay the
same. Raster auxiliary cameras apply the environmental entity mask in the GPU
compositor, avoiding segmentation readback. Other render modes use a cached RGB
tile for the same mask on the CPU. Native snapshots retain their default shaders.

Use `scripts/measure_stream_fps.py` for an opt-in investigation. On the rendering
station, launch `python scripts/measure_stream_fps.py serve --` followed by the
normal collection-server arguments, then start a simulation session through the
API. This wraps the existing mmap/NVENC pipeline with encoder-input, pipe-drain,
encoded-frame and completed WebSocket-send probes. It writes `fps-main.jsonl`
and `fps-aux.jsonl` inside that session's `view` directory. Normal server launches
do not install these probes or write these per-frame journals.

While the session runs, use the station's simulation environment for the stage
counter and an environment with `aiohttp` for the client packet counter:

```bash
# Station: VIEW_DIR is this measurement session's view directory.
python scripts/measure_stream_fps.py stages --run "$VIEW_DIR" --seconds 30
# Client: forward a local port to the isolated collection service first.
python scripts/measure_stream_fps.py client --url http://127.0.0.1:18880 --seconds 30
```

Both counters allow a 20-second warmup by default; `--start-at UNIX_SECONDS`
selects a shared window when host clocks are synchronized. Elapsed intervals use
monotonic clocks. Account for clock offsets when comparing different hosts and
keep the server alive until both counters finish. The client selects
`face,back,left,right,table` by default; `--views` selects other declared cameras.
It counts packets and bytes without decoding video. Received fps therefore does
not establish browser decode or presentation fps. The stage counter reads mmap
generation increments (two per produced frame) and the opt-in journals.

On a shared station, hold its exclusive measurement lock across the whole server
run and client measurement, including server shutdown. Stop the measurement
session, terminate the temporary server, and close the tunnel when finished.

## Recording and recovery

Layered episodes contain `episode.json`, `workbench/`, and task-owned layers. Use `python scripts/check_collection.py integrity EPISODE --output RESULT.json` to check integrity. Stop recording normally before stopping a session. `dexstation-recover EPISODE` copies the original to `EPISODE.before-recover` and trims an interrupted recording to its valid common prefix; it does not certify completeness.

LeRobot export uses the existing numeric v3 interface. The 54-dimensional action requires known master-arm targets and raw motor messages for both hands. Unknown values are never fabricated. Per-frame diagnostics are off by default. Snapshots preserve the completed physics state rather than capturing a browser composite. See the [API](../api/http.md) and [plugin guide](../dev/plugins.md).


## Real robot mode (S0 shadow)

A station extension can register **Real robot** beside **Simulation**. Choose the
input in the same header, then start the session or click a part to enable it.
Clicking a part is the request to start following; disabling it stops that path.
Switching back to Simulation waits for the real session to stop.

The default rollout stage is **shadow**: arm commands go to a shadow writer;
hand commands are encoded and logged without opening a CAN socket. Unknown
measurements stay `null`. The session's `would_send.jsonl` holds up to 16 MiB,
including a final truncation marker. No initial, parking, or default command is
sent. S1 and later require separate owner authorization and station configuration.

Click the Simulation twin cell to send the same accepted input to SAPIEN as well.
The main view remains the real camera_3; the twin displays SAPIEN camera_3. Record
uses camera PNGs, measured joints/hand state, and command minus measured. See the
[real recording format](../api/formats.md#real-robot-episodes-rw-r). The station
extension documents writer paths and the replay-only S0 command. Native drivers,
camera operation, rendering, and physical behavior require station verification.

Auxiliary camera views stay connected for a ten-minute grace period after the page becomes hidden, including when another window fully covers Chrome. Returning within that period keeps the same streams without reconnecting. If the page stays hidden for ten minutes, auxiliary streams stop and reconnect when it becomes visible again. The server also holds each auxiliary view for ten minutes after its last control subscriber disconnects, matching the client hidden-page grace period (`AUX_DISCONNECT_HOLD_S = 600`, `AUX_HIDDEN_GRACE_MS = 600000`). A page that resubscribes during this hold receives the current allocation with the same unchanged stream IDs and encoders. Without a reconnect, the server releases the view when the hold expires. Explicit pane toggles while connected release demand immediately, and stopping the session releases everything, including disconnected holds. Shared subscriptions retain each unchanged channel and its stream ID; only changed view groups or tile sizes require new encoders.

Each workbench and task camera declares its live display `fps` (an integer
from 1 to 60) and its recording flag. The shipped workbench declares 60 fps
for `camera_3` and 30 fps for `cam_2_1`. The gamepad task declares 30 fps
for each of its five auxiliary views. A positioning pane updates only when
its declared rate and the main view's remaining GPU budget permit another
exposure. The worker warms each declared auxiliary camera and updates its
cost estimate as it renders. The pane menu shows the declared rate and
stream status reports the achieved rate per subscribed camera.

The site setting `operator.aux_min_fps` defaults to `0`. With a positive
setting, an overdue subscribed auxiliary camera can render after a completed
main frame and delay the next main frame. The effective minimum is capped by
each camera's declared rate. Scheduled recording ticks retain priority.

### Simulation episode video

Use a 60 Hz simulation session with the operator view to capture episode video.
The workbench and task camera declarations each require a boolean `record`.
The shipped workbench enables `camera_3`, and the current task and auxiliary
cameras declare `false`. The episode records the main view's configured
renderer at the camera's native resolution. The station needs FFmpeg with HEVC
NVENC RGB 4:4:4 support. The Python 3.12 station prefix provides the tested
FFmpeg 8.1.1 build.

Saved camera MP4s are available from the episode list and are included in
LeRobot export. Both clocks wait for capacity when the two recording slots
are occupied and keep every frame in control-row order. For realtime episodes,
the tick journal records the queue wait for each recorded tick. Episode metrics
include p50, p95 and maximum queue wait, apply-to-frame-ready latency and
apply-to-encoder-enqueue latency. The control clock retains its deadline accounting.

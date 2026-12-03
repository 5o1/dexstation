# Claude MCP adapter

The optional stdio server translates MCP calls to the existing
`/api/v1` HTTP API. The platform owns all validation, session control and safety.
The adapter imports only the pure API-prefix contract from the platform.
Removing it does not affect the HTTP server.

Use an isolated environment, with Python 3.10 or later:

```sh
python -m venv .venv
.venv/bin/python -m pip install '.[mcp]'
.venv/bin/python -m dexstation.mcp --url http://127.0.0.1:8780
```

The URL defaults to `http://127.0.0.1:8780`. Run the platform separately.
The adapter never starts it. Stdout is reserved for MCP protocol messages.
The official [MCP Python SDK](https://github.com/modelcontextprotocol/python-sdk/tree/v1.30.0)
is pinned to `mcp==1.30.0`.

## Claude Code configuration

Add this entry to your Claude Code MCP configuration, replacing the interpreter
path with the absolute path to this environment's Python. This is a configuration
example only; installing the package does not edit Claude configuration.

```json
{
  "mcpServers": {
    "dexstation": {
      "type": "stdio",
      "command": "/absolute/path/to/checkout/.venv/bin/python",
      "args": ["-m", "dexstation.mcp", "--url", "http://127.0.0.1:8780"]
    }
  }
}
```

## Tools

Every description includes its declared modes and effect. `list_capabilities`
publishes the same declarations. Both modes means `simulation` and `real_robot`.

| Tool | Purpose | Modes | Effect |
|---|---|---|---|
| `list_capabilities` | List tool declarations | Both | `read` |
| `status(fields?)` | Compact status, or raw top-level field subsets | Both | `read` |
| `config(section?)` | Full configuration or a top-level section such as `mechanics` | Both | `read` |
| `start_sim_session(source, task?, seed?, duration_s?, replay?, autopilot_tasks?)` | POST `/session/start` | `simulation` | `sim_write` |
| `stop_session()` | POST `/session/stop` | `simulation` | `sim_write` |
| `list_cameras()` | Read the camera inventory and USB bindings | Both | `read` |
| `camera_start(usb_port)` | Start a camera device at a bound USB port | `real_robot` | `hardware` |
| `camera_snapshot(camera_name, label?)` | Save and return an original PNG with matching camera metadata | `real_robot` | `hardware` |
| `camera_frame(source?, photo?, camera_name?)` | Return preview JPEG or an existing original photo as an MCP image | Both | `read` |
| `sim_snapshot(cameras?)` | Start a render job, await its files, return PNG images and metadata | `simulation` | `sim_write` |
| `list_snapshots()` | List published snapshots | Both | `read` |
| `list_camera_photos(camera_name?)` | List existing camera photos | Both | `read` |
| `recent_events(n=20)` | Last `n` entries of `recent_control_events` | Both | `read` |

`status` summarizes `mode`, `session_state`, `session_id`, `sim_time_s`, `error`,
`service_code` (including public and extension commits), `recording_status`,
`input_health` and `mode_status`. For example, `fields=["scene_snapshot"]`
returns that raw field; missing fields are omitted, and `fields=[]` returns `{}`.
Configuration sections retain their original JSON shape.
Session arguments are sent unchanged; omitted optional values use platform defaults.
`replay` and `autopilot_tasks` are paths understood by the platform, not local files
read by the adapter.

`list_cameras` returns the station inventory from `GET /cameras`. Use a bound
row's `usb_port` with `camera_start`, which sends the `camera.set` action with
`on: true`. The action can return `starting` while the camera initializes.
Wait for the named camera to go live before calling `camera_snapshot`. The
snapshot returns the platform's same-frame calibration metadata as JSON
followed by the saved PNG. An off camera returns the platform's error.

`camera_frame` defaults to `source="preview"`, reading `/camera/preview.jpg`.
`source="real"` downloads an already saved original PNG through
`/camera/photos/{name}.png`. Use `photo` for a name from `list_camera_photos`
(without `.png`), or omit it to use the first photo in the platform's list.
An optional `camera_name` is forwarded as a query parameter. Image replies contain
JSON metadata followed by MCP image content. No camera or recording device is
started, stopped or triggered. In real-robot mode, read tools access the same
HTTP resources as the station page, including any platform error if the camera
is not running. An empty photo list produces `adapter_no_camera_photos`.

`sim_snapshot` sends `{"delay_s": 0}` to `/snapshot`, then polls `/snapshots`
and matches the returned job id to `meta.id`. The platform always renders all
cameras; optional `cameras=["camera_3", "aux_table"]` filters returned PNG file
stems only. The first content block contains full snapshot metadata and the
ordered `image_files`; subsequent blocks contain those images in that order.
The adapter waits up to 210 seconds, polling every 0.25 seconds, and uses
`/status.scene_snapshot` to report failed or cancelled rendering. A timeout
does not cancel or resubmit the platform job. Use `list_snapshots` to inspect
later publication. The MCP client should allow at least 240 seconds per call.

Every tool checks the current `/status.mode` against its declaration before
dispatch. A mismatch returns `mode`, allowed `modes`, `tool` and
`performed: false`, with no further request. This is a protocol availability
check; the platform remains responsible for enforcing writes, including mode
changes concurrent with a call.

Write requests use `X-Dexstation-Client: mcp`. HTTP error JSON is returned with
MCP `isError: true`, preserving the platform's `error_code`, `message` and other
fields. There are no automatic HTTP retries or redirects. Transport failures
use `adapter_transport_error`; a failed connection after submission may leave
the write's outcome unknown, so inspect status before deliberately trying again.

## Extension rule

New tools declare `modes`, `effect` (`read`, `sim_write` or `hardware`) and a
one-line purpose in the registry. The registry drives discovery and mode checks;
do not add tool-specific mode checks elsewhere. Future rollout preflight,
preview and execute tools must use platform HTTP routes and keep all business
logic there. Reads of already served HTTP resources apply to both modes.
New hardware contact, such as arm SDK connections, CAN queries or starting and
stopping devices, requires owner authorization and an `effect: hardware`
declaration.

## Tests without a station

```sh
.venv/bin/python -m pip install '.[mcp,dev]' aiohttp
PYTHONPATH=src .venv/bin/python -m pytest -q -p no:cacheprovider tests/test_mcp.py
.venv/bin/python scripts/check_public_tree.py --root .
```

The tests use an ephemeral local aiohttp server and the SDK's stdio and in-memory
clients. They never connect to port 8780 or import a platform backend.

Certified rollout tools use the same platform routes and authorization:

| Tool | Modes | Effect |
|---|---|---|
| `rollout_preflight(rollout, start_pose_rad, task?, seed?)` | Both | `sim_write` |
| `rollout_preview(certificate_id)` | Simulation | `sim_write` |
| `rollout_execute(certificate_id, recording?)` | Real robot | `hardware` |
| `measured_arm_joints()` | Real robot | `read` |
| `stop_real_session()` | Real robot | `hardware` |

Preflight submits once and polls the job for a certificate. A pending result after the poll limit includes the job ID. The measured-joint tool uses the cached read route. Use the platform's idle acquisition route for a fresh observe session.

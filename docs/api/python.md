# Python API

The supported Python import surface is exactly `dexstation.api.__all__` in
[api.py](../../src/dexstation/api.py). Import extension types from that module.
Other package modules are implementation details; references to them in the
[plugin guide](../dev/plugins.md) explain current implementation, not additional
public imports. This inventory establishes no new compatibility policy.

| Export | Purpose |
| --- | --- |
| `BackendEntry` | Backend metadata: name, factory, optional self-check, module/version requirements and worker support. |
| `ChannelType` | Observation channel metadata and optional backend readers. |
| `InputHealth` | Input readiness, staleness, and input-message health tracking. |
| `ObjectType` | Object geometry schema and backend/export handlers. |
| `Services` | Explicit composition bundle for managed input, cameras, CAN checks, overlays, glove capture and UI fragments. Construction does not authorize hardware startup. |
| `SourceCapabilities` | Source clock, motion profile, task declarations, replay and calibration capabilities. |
| `SourceContext` | Factory context containing options, scene/spec, mapper, profile and optional replay/input geometry data. |
| `SourceEntry` | Source name, factory, capability record, optional validation and API order. |
| `TaskPlugin` | Task identity, package/hooks, data/web directories, sources, optional activation, API version and module mappings. |
| `register_backend` | Register one `BackendEntry`; duplicate names fail. |
| `register_channel_type` | Register one `ChannelType`; duplicate names fail. |
| `register_object_type` | Register one `ObjectType`; duplicate names fail. |
| `register_source` | Register one `SourceEntry`; duplicate names fail. |
| `register_task` | Register one `TaskPlugin` with matching profile identity and valid sources. |
| `task_plugin` | Look up a task by ID; `required=True` fails when it is absent. Discovery failures remain actionable errors. |
| `task_plugins` | Discover task entry points and return a copy of the task-ID registry. Discovery executes installed entry points. |

For constructor fields, callback signatures and registration timing, see the
[plugin contracts](../dev/plugins.md). Use [Add a task](../dev/add-a-task.md) for
an independently packaged example importing only `TaskPlugin` from this surface.
No exports were added for that example.

Registration and runtime discovery may execute extension code. For inspection
without executing Python, use `dexstation task validate`, documented in the
[task guide](../dev/add-a-task.md). The REST client is `dexstation-ctl`, described
in the [HTTP reference](http.md); it is a command rather than a public Python API.

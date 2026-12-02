# Architecture

`dexstation.api` exposes the extension types and `Services` composition contract. The public runtime can run without a device extension. Configuration combines code defaults, a local JSON file validated against the packaged site schema, and supported environment overrides. Registries discover the five `dexstation.*` entry-point groups and isolate plugin discovery failures.

## Collection flow

Input sources produce observations and command targets. Mapping and control apply the existing calibration, workspace limits, takeover policy, and motion profiles. The composer loads a workbench plus a task into `RuntimeScene`; profiles carry immutable identities and resource digests. The AR5/G20 workbench is the supplied output example, while tasks own their objects, evaluation, recording channels, and optional web panes.

The AR5/G20 workspace check runs at command issue. Its declared collision scope is arm links against the table, frame, column, and floor, with elbow and wrist facing-angle limits. The workbench profile declares `hand: "none"` on both sides and `robot_pairs: false`. Input expiry holds the affected channel using its timestamps and the current release state. See [takeover and goal admission](../design/takeover.md).

`runtime.controller` coordinates the source, backend, task runtime, and episode writer. `contracts.backend` includes the hardware-free fake backend used in tests. SAPIEN is the online physics backend; MuJoCo is an offline model export. Backend and object registries keep task-specific optional dependencies out of generic empty/cube startup.

The rendering twin consumes physics snapshots through the existing shared-memory pipeline. Operator streaming uses NVENC and browser WebCodecs. Task-defined auxiliary panes render independently. Snapshots preserve a completed simulation state, camera intrinsics, and extrinsics; display-only glove overlays do not modify control targets or episode physics.

## Server and service composition

`server.app` owns the aiohttp application, `/api/v1`, SSE, and `SessionManager`. The CLI calls the same server entry point. Configuration returns installed capabilities; the web UI uses those capabilities to expose controls. Writes require the local remote-control switch and existing request authorization checks. Session stop releases only processes registered by that session.

`config.service_defaults` supplies generic services, including the public input catalog. A configured `module:callable` bootstrap can supply extension implementations through `contracts.services.Services`. Camera presentation, health, command factories, and device services are injected rather than imported from a private implementation. Real-robot execution is not part of the public distribution.

## Data and resources

Recordings retain the layered episode, workbench, task, raw glove, and signal format identifiers. Integrity checks validate the recorded common prefix; recovery first retains the original episode. Export never invents missing master targets or raw motor inputs.

Packaged examples include reference configuration and file-level provenance. Vendor payloads remain external and are acquired by the user from pinned manifests. Paths resolve through the configured workspace or packaged resources. Calibration values are reference values; release assembly does not claim physical calibration or measured rendering acceptance.


## Real backend extension boundary

`BackendEntry.profile_backend` lets an extension reuse an existing geometry
profile while retaining its own backend identity. The private `real` entry uses
`sapien` geometry; it owns no public device implementation. The controller forwards
`backend-action`, merges backend status, binds the existing release/freshness gate,
and allows backend-owned session/view factories. Default factories remain the
existing simulation implementations. `recording.real` is in the recording layer;
its only project dependencies are contracts and the existing recording modules.
The import-layer inventory explicitly lists it. No public module imports a
private station package.

`Services.register_backends` is an optional picklable, idempotent registration
callback. Each controller invokes it before validating session options, including
controllers created by `run_managed` under multiprocessing spawn. Extensions use
the existing backend registry inside this callback; parent-process registration
alone is insufficient for source-tree deployments without installed entry points.

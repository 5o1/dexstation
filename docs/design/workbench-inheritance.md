# Workbench inheritance

The workbench declares the station geometry, cameras, extra devices and
calibration. A workbench declaration provides `id`, `title`, `version`,
`extends` (a parent ID or null), and `modes`. A child may inherit `modes`
by omitting it. `profile` is an inline profile or a JSON file relative to the
declaration. The loader resolves the parent chain before validating the
resulting workbench and composing the scene. The resolved data uses the
existing workbench schema and is what an episode freezes.

Objects merge by key, so a calibration can override just `calibration.teleop`.
Cameras, fixtures, robots and devices merge by name. A same-named entry replaces
the entire inherited entry. In a keyed collection, use
`{"entries": [...], "remove": ["name"]}` to add, replace or remove entries.
For a file-backed profile, a declaration may also use top-level `remove` with
dotted collection paths such as `geometry.fixtures`. Child entries retain their declared order, followed by the remaining inherited
entries. The robot section also accepts this syntax while retaining the existing
robot settings and named roles. File overrides resolve relative to their
declaring profile. Parent references retain their original resource locations.

A task's `workbenches` lists compatible workbench IDs. A selected workbench
matches when its own ID or one of its ancestors is listed. An empty list applies
to all workbenches. The console filters tasks as the workbench changes, and
session start validates the same pair. Workbench and backend choices follow
their declared modes. Real robot mode also requires the selected workbench to
be the physical station or one of its descendants. `real_robot.workbench`
selects the physical station and defaults to `ar5_08_g20_bench_bimanual`.

The public `ar5_08_l25_bench_bimanual` base uses the extracted Linker vendor
geometry. The public `ar5_08_g20_bench_bimanual` example extends it using the
existing station configuration and its documented deviations in
`src/dexstation/examples/ar5_g20/data/sources/overrides.json`. Site-local camera
presets, device presets and alternate calibrations can extend the example.
Set `workbenches.extra_root` to a local directory containing
`<id>.workbench.json` or `<id>/workbench.json` declarations. This keeps
site-specific files outside the distributed repository.

A workbench and a task can both declare physical and calibrated virtual cameras
in `cameras`. A task can also declare object-relative virtual views in
`auxiliary_cameras`. Camera names are unique in the composed scene. Inherited declarations keep
their original owner ID. The simulation main view uses `camera_3` when
available, then the first calibrated declaration, then the table view.
The console and APIs expose each camera's declaring owner and ID. Physical
declarations use the same station USB port binding. A task camera keeps its
calibration in the task configuration and its frames in the task episode layer.

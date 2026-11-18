# Gamepad fixture v3.4

The task is `xbox_gamepad_v3_4`, matching the station's aluminum-base fixture.
There is no alias for the previous task ID. The gamepad pose, robot state,
cameras, limits, and collision participant policy are retained. The task has
60 visual parts and 13 invisible static triangle proxies; the base proxy now
uses `base_aluminum`. New hardware remains visual-only under the existing policy.
Physical clearance and rendered appearance require station review.

## Regenerate fixture entries

Use the project's existing Python environment with NumPy; no CAD, mesh loading,
simulation, or rendering is involved. From the public repository root:

```sh
PYTHONPATH=src python scripts/tasks/xbox_gamepad_v3_4/derive_fixture_entries.py \
  --reference /path/to/gamepad_fixture/build/alu10/simulation_reference \
  --asset-prefix workspace://assets/derived/gamepad_fixture_out_v3_4/ \
  --version v3.4.0 \
  --output src/dexstation/task_plugins/xbox_gamepad_v3_4/data/fixtures.json \
  --base-scene src/dexstation/examples/ar5_g20/data/sources/base_scene.json
PYTHONPATH=src python scripts/rehash_workbench.py src/dexstation/examples/ar5_g20/data
DEXSTATION_UPDATE_GOLDEN=1 PYTHONPATH=src python -m pytest -q -p no:cacheprovider tests/test_golden_scenes.py tests/test_golden_episode.py
```

`fixture_placement.json` retains the original full-precision placement matrix
and semantic proxy selection. `parts.json` determines order and full-precision
part origins; `fixture.urdf` cross-checks fixed joints and mesh paths. The
generator checks the STL filename inventory without opening meshes. It emits
the task format and the legacy base-scene format from the same entries.

Before generating v3.4, the integration ran this generator against
`build/acrylic16/simulation_reference`, using version `v3.3.0` and asset prefix
`workspace://assets/derived/gamepad_fixture_out_v3_3/`. Both outputs were
byte-identical to the original files: task SHA256
`61e7b036e7534a075d3b31823d4f14a330528f0da545fed614af31e44cb56761`;
entire base-scene SHA256
`c5d24d987bce98e2450d5f309c95fd3061b02af01c7a17238dd65c7ed98e6c89`.

`fixture_reference.json` records hashes and sizes of the supplied v3.4 URDF,
parts, colors, license, and 60 STL files. The design change is commit
`f2ab6edd9fa1d2ba7f732376a471113406854a22`; the local `v3.4.0` tag points to
`512f5027c03dde88f619cbc5195d73ad8fe0fe85`, whose later edits concern delivery
wording, not simulation sources. Ignored build bytes are inventoried directly;
this is not a rebuild or an independent geometry validation.

Unchanged parts retain their material values. Aluminum uses the v3.4 palette's
linearized `#bfc5cb`, metallic `0.8`, roughness `0.32`, and opacity `1.0`.
Changed/new printed and steel parts use that palette with the existing material
conventions. The `v3_collision_invisible` rule remains unchanged.

## Previously recorded episodes

Frozen layered episodes retain their old task ID, scene, object definitions,
asset paths, and identity; renaming the installed task does not upgrade them.
The replay reconstruction code reads frozen metadata instead of current task
profiles. Old task-specific web URLs and offline evaluation module paths no
longer resolve in this release. Native replay still requires the old external
assets, compatible physics packages, and station validation.

Available choices, without compatibility shims:

- Replay with the recorded scene and retained v3.3 assets. Expect the old task's
  web modules and evaluation imports to be unavailable in the current release.
- Use a separate environment pinned to the pre-rename release and its assets
  when the original task UI or evaluation is required.
- Create a new v3.4 episode by replaying recorded inputs against the new task.
  This is a new experiment with changed fixture geometry, not an exact replay
  or an in-place migration of the original recording.

## Reviewer checks on the station

Copy the inventoried reference files to
`assets/derived/gamepad_fixture_out_v3_4/` as regular files, preserving LICENSE,
and write provenance including source revision and per-file SHA256. Verify
all 64 recorded hashes and sizes before launching the task. Do not replace
v3.3 assets needed by existing recordings.

Using the normal station entry point, select `xbox_gamepad_v3_4`, inspect the
overview and fixture close-up, and inspect face/back/left/right views. Confirm
an opaque aluminum base, a flat underside, the deeper lower flange, inserts,
and three washers under each M5 bolt. Confirm the gamepad framing and robot
poses against the previous reference. Invisible proxies must remain invisible.

Run the existing station collision/clearance workflow at the unchanged hand
poses and along the intended motions, specifically checking both hands against
the aluminum base and extended `column_lower`. Inspect the new hardware as
well: under the retained policy it is visual-only, so automatic contact checks
do not establish hardware clearance. Record minimum separations, contacts,
solver settings, views, and deployed commits. Any newly observed intersection
requires an owner decision about placement, proxy coverage, or trajectory.

# Add a task

A task declares a profile and may provide Python hooks and web cells. Start with
[the minimal package](../../examples/plugins/minimal_task/pyproject.toml), which
is independent of the main distribution. It has no hardware or physics imports.
The built-in gamepad task remains part of the main package.

## Copy and inspect the example

From a source checkout:

```sh
PYTHONPATH=src python -m dexstation.cli.task task validate examples/plugins/minimal_task/src/minimal_task
```

Expected output: `Task valid (static checks only).` The exit code is zero.
The [profile](../../examples/plugins/minimal_task/src/minimal_task/task.json)
uses the existing [task schema](../../src/dexstation/contracts/schemas/task.schema.json).
Its ID is `minimal_task`, its robot/environment declarations are empty, and
`recording.format` is a task-owned identifier, `minimal-task-rec-v1`.
New recording formats need their own readers; this example only demonstrates
plugin integration and does not claim a generic recorded-data reader.

The [Python package](../../examples/plugins/minimal_task/src/minimal_task/__init__.py)
imports `TaskPlugin` from `dexstation.api`, declares `API_VERSION = 1`, and
exports `entry`. Its one hook, `cell_state(task_status)`, returns JSON keyed by
cell ID. Construction only creates metadata. It does not start a backend.
The [web cell](../../examples/plugins/minimal_task/src/minimal_task/web/hello.mjs)
exports `mount(root, api)` and calls `api.subscribe`. Module cells receive the
entire task status, so this example reads `task.cell_state.hello.message`.
Subscriptions are cleared by the host when the cell is removed.

## Package and register

The example's `pyproject.toml` declares:

```toml
[project.entry-points."dexstation.tasks"]
minimal_task = "minimal_task:entry"
```

In your own environment with `dexstation` installed, install the example:

```sh
python -m pip install ./examples/plugins/minimal_task
dexstation task validate minimal_task
```

The main wheel does not include this example as a task. The independent package
includes its `task.json` and `web/*.mjs`. At runtime, the task registry discovers
the entry point and checks its `TaskPlugin`; entry-point names should equal
profile IDs. Restart a server after installing plugins. See
[plugin contracts](plugins.md) for sources, actions, activation, and failure isolation.

## Validate before runtime

Installed command:

```sh
dexstation task validate minimal_task --json
dexstation task validate empty
dexstation task validate tabletop_cube_grasp
dexstation task validate xbox_gamepad_v3_4
```

JSON output is `{"valid": true, "errors": []}`. Failures return exit code 1,
with one line per error such as
`$.cells[0].module: declared file does not exist inside the task directory`.
JSON failures contain `errors` objects with `path` and `message`. Invalid CLI
arguments use argparse's standard exit code 2.

Pass the package directory containing `task.json` or `data/task.json`. Data
references are relative to the profile; web paths such as `web/hello.mjs` and
Python paths are relative to the package directory. Built-in `data/` directories
are also recognized. Installed task IDs resolve through distribution metadata,
without calling `EntryPoint.load` or importing the task. Metadata discovery
supports packages with `package/task.json` or `package/data/task.json` whose
entry value is `package:entry`; other layouts can be validated by directory.

Checks cover the unchanged task schema, fixture JSON, declared local assets
(`file`, `path`, `urdf`, `mesh`, `filename`, `texture`, `asset`, and `assets`/`files`
lists), appearance, task-set glob matches, cell/pane modules and CSS, Python
syntax compatible with 3.10, and top-level declared source/evaluation/action/observation
hook names. Python module strings must name files inside the task package.
The root `__init__.py`, if present, is also parsed. A literal `API_VERSION`,
when declared there, must match the current plugin API. Dynamic hook generation,
module alias objects, transitive Python imports, and JavaScript dependencies
are outside these static checks; a successful validation does not prove runtime
callability or backend availability. The validator never imports plugin Python,
loads registries, starts a backend, or checks devices.

External assets use declared `workspace://assets/...` references. Without a
workspace option, validation checks their literal URI paths: they must stay
under `assets/`, with no empty segments, `.` or `..`, backslashes, percent escapes,
query/fragment suffixes, or whitespace. It does not require or open those assets.
To check that every referenced asset file also exists, pass a workspace root:

```sh
dexstation task validate xbox_gamepad_v3_4 --workspace ./workspace --json
```

A reference such as `workspace://assets/mesh/fixture.stl` then requires
`./workspace/assets/mesh/fixture.stl`. Missing files and symlinks escaping the
workspace asset directory produce errors at the declaring JSON path. This
option reads neither site configuration nor plugin code and never downloads
assets. All three built-in tasks validate without a workspace, including the
gamepad task's externally acquired fixture meshes.

Bundled appearance aliases may refer outside the task directory only through
the literal `_RESOURCE_PATHS` table declared by the
[resource resolver](../../src/dexstation/config/paths.py). The validator reads
that table with AST parsing rather than importing the resolver. An alias must
match a declared prefix, stay within that prefix's package resource directory,
and name an existing file. Unknown aliases, missing bundled files, and path
escapes fail. Ordinary task-owned appearance files must remain inside the task.

Built-in recording IDs and declared schema identifiers are compared with the
[format inventory](../api/formats.md). External task recording IDs remain owned
by their tasks, as the existing schema specifies. Validation adds no new
compatibility or versioning policy.

The integration test loads this example through an entry-point shim and runs a
short in-process controller session with an existing fake backend fixture. It
checks the returned cell state, without installing into a shared environment:

```sh
PYTHONPATH=src python -m pytest -q tests/test_minimal_plugin.py tests/test_task_validate.py
node --test tests/test_minimal_task_cell.mjs
```

For collection startup and its optional dependencies, see
[collection usage](../user/collection.md). The test session is an integration
check with inert substitutes; it does not validate physical behavior.

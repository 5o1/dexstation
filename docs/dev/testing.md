# Testing without hardware

Use a private environment with the `dev` and `web` extras. From a source checkout:

```sh
PYTHONPATH=src python -m pytest -q -p no:cacheprovider tests
node --test tests/*.mjs
python scripts/check_public_tree.py --root .
```

The Python suite uses fake devices and constructed messages. Optional native
physics, model resources, and external data tests skip when their prerequisites
are absent. A passing fake session is not evidence of physical behavior. These
commands require no station access or running ROS environment. Never start
hardware to satisfy a unit test.

Both SAPIEN backends accept only finite, positive `step(dt)` durations. Each
duration is converted with `Fraction(dt).limit_denominator(10**9)` and added to
an exact requested-time accumulator; integer ticks advance to the floor of that
time divided by the exact physics period (1/1000 s for collection, 1/240 s for
rendering), without an epsilon. Integer period multiples run exactly that many
substeps, fractional periods carry between calls, and a tiny duration can run
zero substeps. Float simulation times come from integer ticks. Physics snapshots
keep numeric `ticks` and `requested_time` fields; restore rationalizes the latter
with the same denominator bound, preserving carry when the accumulated rational
has a recoverable denominator within that bound (including the mixed 1/1000,
1/60, and 1/240 s rates). Fake-scene clock tests cover long runs and snapshot
continuation without starting SAPIEN.

The [minimal task integration](../../tests/test_minimal_plugin.py) uses a temporary
import path and an entry-point shim. It does not install into the environment.
[Static validation tests](../../tests/test_task_validate.py) include raising
Python modules and path escapes. [Client isolation tests](../../tests/test_collection_ctl_isolation.py)
run the script from both the checkout and an explicitly enumerated bare copy,
using system Python without site packages and an inert loopback HTTP stub.
They exercise every control parser and help, check the import closure, and reject
a heavier package import. Only `session-start` and its help discover plugins.

[Documentation checks](../../tests/test_docs_links.py) walk Markdown files across
the checkout and check inline links, images, and reference definitions after
removing fenced code examples. They verify local destination existence, not
network URLs, heading fragments, HTML links, or runtime-generated links. They
also compare the Python export and format-constant inventories with their docs.

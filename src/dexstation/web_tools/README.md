# Web tools

Reusable browser modules that task cells and other page code import. Each tool
is one directory, `web_tools/<tool>/`, served read-only at `/tools/<tool>/<file>`.
The shell never imports or lists tools; a consumer imports what it needs:

```js
import {render} from '/tools/<tool>/index.mjs';
```

Rules (checked by `tests/test_web_tools.py`):

- **Data in, drawing out.** A tool receives a DOM node and plain data from its
  caller and draws. It does not fetch, read session or task state, or call
  `/api/` or `/tasks/` routes; the caller maps its own data into the tool's input.
- **No task names.** A tool does not name any task id or task-set kind.
- **Imports stay inside tools.** Relative imports within the tool, or
  `/tools/<other>/...`.
- **Entry and API.** `index.mjs` is the entry. Its header comment documents the
  exported functions and the input data shape.
- **Versioning.** Tools and their consumers deploy from the same commits, so a
  breaking change updates every consumer in the same commit
  (`git grep "/tools/<tool>/"` finds them). There is no manifest or version
  negotiation.
- **Tests.** Node tests go in `tests/test_tool_<tool>.mjs` and run with the
  other front-end tests.

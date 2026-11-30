# Console modes and the shared UI contract

Status: design, 2026-11-19. Applies to Simulation mode, Real robot mode and any later mode.

## 1. Principle

One console shell; modes plug into it.

| Part | Owns |
|---|---|
| Shell | Layout, look, text, controls and pane lifecycle |
| Mode | Its devices and data |
| Pane | Depends only on the pane API and on declared capabilities; never on a mode name, a backend name or device details |

A pane written once (for example the concept-art parts panel) therefore works in every mode that supplies its capabilities.

## 2. Shared by all modes (owned by the shell)

- **Header.**
  - Mode tabs (`Simulation | Real robot`); modes are registered, not hard-coded.
  - Session Start/Stop, Record, workbench, task and backend pickers, Sound, pane selection, input lights (HAND L/R, ARM L/R).
  - Switching mode stops everything the current mode is doing, waits until it has stopped, then starts the next mode.
- **Layout.** The main view plus a grid of cells (panes), ordered by weight.
  - Every cell gets the same frame: a short title overlaid by the shell, and internal overflow.
  - A cell fills its rectangle; it never uses a fixed pixel height.
- **Look.**
  - Theme variables only: colors `--text --muted --line --bg --ok --wait --err`, fonts `--font-ui --font-number`.
  - One icon set (inline SVG); icon buttons carry control-name-only `data-tooltip` tips above the panes, with no `title` attributes.
  - Buttons use the shared button style.
- **Text.**
  - Show states, values and errors only. No explanatory text, no reason text on hover, no caveats. Control-name tooltips are allowed.
  - Cell titles are short nouns. Numbers use `--font-number` with units.
- **Operator attention.**
  - Prompts are large and on the same screen, with audio.
  - Nothing is drawn over the main camera view (its label, the red recording border and the footer stay).
- **State vocabulary.** One set of part states, defined once in `concept/input-states.mjs` and used by the lights and the parts panel:

  | State | Color |
  |---|---|
  | off | grey |
  | matching | yellow |
  | following | green |
  | error / disconnected | red |

## 3. Pane contract

The existing contract stays ([`docs/dev/plugins.md`](../dev/plugins.md), "Grid panes"):
- `id`, `title`, `weight`;
- exactly one of `camera` or `module`;
- `mount(root, api)` / `unmount()`;
- `visible_when`;
- per-cell error isolation.

Added for modes:
- **`modes`.** The list of mode IDs in which the pane exists. Default: all modes. Core panes declare it explicitly.
- **`api.status`.** Carries `mode` and `capabilities`. Panes branch on capabilities (for example `parts.sync`), never on the mode name.
- **`api.action(name, params)`.** Routed to the active mode's handler. A pane never calls a device or a mode-specific endpoint directly.
- **`visible_when`.** May test `mode` and capability keys, in addition to the existing source rules.

The shell overlays one Enlarge/Restore icon button on every grid pane, including
core information panes and the main camera. Only one pane can be enlarged;
Escape restores it. Enter or Space activates the focused button. Camera panes
also keep their whole-area zoom click. Module and concept-part clicks remain
owned by their content. Zoom changes the pane rectangle without remounting it.
Buttons use the shared inline SVG style, `aria-label`, `aria-pressed`, and
control-name-only `data-tooltip="Enlarge"` / `"Restore"`; no `title` attributes.

Grid modules may read the optional **`api.layout.enlarged`** boolean and call
**`api.layout.subscribe(callback)`**. The callback receives the current boolean
immediately and again when it changes, including restore on hiding. It returns
an unsubscribe function; subscriptions are also removed on module failure or
teardown. Layout notifications are separate from `api.subscribe` status payloads.
Modules can ignore this API and fill their available rectangle as before.

## 4. Mode contract

A mode registers:

| Item | Content |
|---|---|
| `id`, `label` | Header tab |
| `capabilities` | E.g. `parts.sync` (parts can be enabled/disabled), `sim_twin` (a simulation twin can run alongside), cameras offered |
| Status provider | Fills the shared status fields below; mode-specific extras go under `mode_status` |
| Action handlers | E.g. `part.set {part, on}`, `twin.set {on}`, session start/stop |
| Cameras | Camera panes it supplies: simulation renders or real camera streams. Both use the same camera pane type. |
| Lifecycle | `start()`, `stop()`. `stop()` returns only after every process and device of the mode is released. |

Shared status fields every mode fills:
- session state and accepted `session_options` (null when no session);
- recording state;
- input health per channel;
- `parts`: for each of `left_arm`, `right_arm`, `left_hand`, `right_hand`, a state from §2 and a reason code;
- per-arm following state.

## 5. Cells per mode

| Cell | Simulation | Real robot |
|---|---|---|
| Main view | Simulation camera_3 | Real camera_3. The camera interface supports several cameras; only the connected camera_3 is started for now. |
| Parts (concept art: left arm, right arm, left hand, right hand) | Shows part states; clicking does nothing (`parts.sync` false) | Shows part states; clicking a part toggles whether that part's teleop is synced to the real robot (`parts.sync` true) |
| Simulation twin (camera_3) | — (the main view is the simulation) | Shows a pre-rendered still of the initial scene by default. Clicking activates the simulation; while it is active, teleop is sent to the real robot **and** the simulation at the same time, so the sim–real gap is visible side by side. |
| Status | Both modes | Both modes |
| Table top, auxiliary simulation cameras | Yes | No (real mode shows only real cameras and the twin) |
| Task panes | As declared by the task (`modes`) | As declared by the task (`modes`) |

## 6. Implementation status (RW-M and RW-B)

- `server/modes.py` wraps the existing Simulation session manager and provides
  explicit registration, shared status and serialized action/switch dispatch.
  A failed stop leaves the old mode active without starting the next one.
- Header tabs use the registry. Private services register a Real robot mode;
  the disabled button and HTML mode injection are removed.
- Record, arm-input speech and feedback lamps use capabilities. Parts use
  `parts.sync`, shared `parts` state and `part.set {part, on}`.
- Core and task panes support `modes`; `visible_when` supports mode and capability
  keys. `api.status()` exposes the shared mode fields and `api.action` dispatches
  through the active mode. Table top and shipped auxiliary cameras are scoped to
  Simulation. Native `title` attributes and explanatory hover text are removed;
  header control-name tooltips remain above the panes.
- Reviewer rulings RW-M fix 2 and 2b add `session_options` as the accepted
  session configuration. One pure shell projection binds both header and
  plugin-registered session controls, read-only while active; browser choices
  return afterward. Plugin registration declares option keys, while cell
  rendering and plugin progress remain independent of the binding.
- The private real mode starts the existing SessionManager with backend `real`
  and the selected input. A part click starts that same session when needed.
  `backend.apply()` receives the shared chain's checked outputs; a composite
  destination also sends that batch to SAPIEN when the twin is enabled. It does
  not start another input session. At activation, enabled parts supply their
  latest writer measurements and idle parts use the one-shot watchdog observer.
  The twin installs the complete pose atomically with zero velocity, then
  follows fresh teleop. Status and recording rows include each part's seed
  source. The deferred renderer supplies camera_3 to the twin cell, and the real
  camera service supplies the main view.
- Shadow is the default. Its arm process uses `--mode shadow`, and hands use
  encoding only, with no hand-writer construction or CAN sockets. All shadow
  measurements are null. Active code requires explicit station configuration
  and separate rollout authorization. Part actions, status, custom recording,
  and deferred view ownership use small backend hooks in the controller.
- Real episodes use `dexstation-real-v2`, documented in
  [formats](../api/formats.md#real-robot-episodes-rw-r). Mode stop waits for the
  session to release its writer and twin children, then stops its camera service.
- The real-mode twin keeps the latest rendered frame for each virtual camera.
  Closing the twin hands those frames to a detached saver. The console serves
  stills whose workbench, task and camera identity match the current scene.
- The header Sound button controls every console cue. The announcer chooses an
  en-US voice with a tone fallback. Speech queues by error, warning and info,
  with interruption only by a higher level. Tones play independently. The
  input warning follows each side's available-to-unavailable transition, and
  the stop control speaks only completed L2 failures.

## 7. Tests

- Each core pane renders under a fake status for every registered mode.
- Pane modules do not import mode, backend or device code.
- The existing text-rule tests (cell titles, no titles or explanatory hover text) cover every mode's cells.

## 8. Input source compatibility

The platform source registry declares `SourceEntry.modes`. Its default is
`('simulation',)`, including for task and external plugins that omit a declaration.
Real robot mode admits only explicit `real_robot` declarations:

| Source | Real-mode use |
|---|---|
| `ros2` | The shared LinkerTA / MANUS teleop chain |
| `udp` | Teleop input delivered through the shared UDP adapter |
| `replay` | Recorded input for S0 shadow verification |

These follow the private real-robot design's shared teleop chain (§1) and S0
verification (§6), with the replay procedure in its `docs/station/rwb-s0.md`.
Compatibility does not authorize hardware execution: S1 and later require the
owner's separate approval. Sources that need simulation observations, including
the undeclared legacy `ik_autopilot`, are not offered in Real robot mode.

`GET /api/v1/config` returns the active mode's `sources` and the registered
`sources_by_mode` catalogs. The shell uses the same catalogs when switching modes;
an unavailable saved choice in Real robot mode falls back to the first available
input. No explanatory UI text is added.

Session option resolution rejects incompatible inputs before task-set validation,
input startup, camera startup, or controller creation. The API returns HTTP 400
with `error_code: source_mode_incompatible` and a message naming the source and
mode through the existing error display. The same registry guard runs in controller
option validation for direct real-backend callers. Simulation retains its existing
sources and behavior.


## Workbench presets and camera ownership

The Workbench and Backend selectors use the modes declared in
`GET /api/v1/config`. The Task selector follows the selected workbench's
ancestry. Real robot mode lists the configured physical station and its
applicable presets. See [workbench inheritance](workbench-inheritance.md).

Both the workbench and task can declare physical or virtual cameras. The
composed inventory identifies each declaring owner. A task camera uses its task
configuration for calibration and writes frames into the task episode layer.
The camera drawer lists physical bindings and virtual declarations, and the
simulation pane selector lists the available virtual views.

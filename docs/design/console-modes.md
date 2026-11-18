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
  - Session Start/Stop, Record, task and workbench pickers, Sound, pane selection, input lights (HAND L/R, ARM L/R).
  - Switching mode stops everything the current mode is doing, waits until it has stopped, then starts the next mode.
- **Layout.** The main view plus a grid of cells (panes), ordered by weight.
  - Every cell gets the same frame: a short title overlaid by the shell, and internal overflow.
  - A cell fills its rectangle; it never uses a fixed pixel height.
- **Look.**
  - Theme variables only: colors `--text --muted --line --bg --ok --wait --err`, fonts `--font-ui --font-number`.
  - One icon set (inline SVG); icon buttons carry no `title` tooltips.
  - Buttons use the shared button style.
- **Text.**
  - Show states, values and errors only. No explanatory text, no hover text, no caveats.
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
- session state;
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

## 6. Current code that does not follow this yet

- `index.html` checks `state.signal_source === 'real_robot'` by name, to disable Record and the arm-input voice cue. This becomes a capability.
- The mode tabs are an HTML placeholder (`<!-- service-modes -->`), and the private `web/modes.html` injects a disabled button. This becomes mode registration.
- The parts panel's `canSync` / `dispatch` hooks become the `parts.sync` capability and the `part.set` action.
- `CORE_PANES` entries gain `modes`.

## 7. Tests

- Each core pane renders under a fake status for every registered mode.
- Pane modules do not import mode, backend or device code.
- The existing text-rule tests (cell titles, no hover text) cover every mode's cells.

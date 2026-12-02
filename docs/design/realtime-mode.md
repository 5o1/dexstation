# Session clocks

The session option `clock` selects one of two simulation clocks. Session status and
recorded episodes carry the selected value. Evaluations group results by clock.
Hardware sessions use `realtime`. Replay and IK autopilot default to
`lockstep`. ROS 2 teleoperation and UDP default to `realtime`.

## Lockstep

Each control tick polls its source and advances fixed-step physics. The loop
runs at compute speed. The operator view renders the latest published state.
Playback controls set viewing speed.

During the compatibility release an explicit legacy `realtime: true` or
`realtime: false` selects `lockstep` and produces a deprecation note. An
explicit `clock` takes precedence. Hardware sessions always use `realtime`.

## Realtime

The monotonic clock admits the first control tick after one control period.
Each tick advances one control period on the native physics grid, carrying
fractional native steps forward. The next tick starts at least one period
after the current tick began. If the work takes longer, the next tick starts
from the current wall time and gets a fresh budget. A slow stretch advances
less simulated time per wall second. The loop keeps each control tick and
waits for recording capacity when the queue fills. A 30-second session at
60 Hz still advances 1,800 control ticks.

Completed observations drive realtime IK autopilot on its own worker. Live
input selects the newest valid command at each native input boundary and
uses its monotonic receipt timestamp and a 100 ms age limit. Superseded
samples remain in the command journal and contribute to the coalesced/drop
counter. The separate `stale_input_drops` count includes only a newest
decoded sample rejected for receipt age at a native boundary. ROS 2 expects
the four recording-health channels. UDP expects each command channel once
it has received a decodable command. Replay and computed inputs follow their
source clocks. Existing source validation and safety gates still govern
actuator targets.

Rendered realtime sessions warm the initial state before starting the
clock. Arming a recording also warms its cameras with the current state
and available live overlays before collecting the first row.

## Timing and validity

Episode format `dexhand-episode-v4` has a top-level `time_scale` field for
episodes with realtime simulation samples. Each workbench `clock_tick`
event records `wall_duration_s`, `sim_duration_s`, compute time and applied
command receipt ages. Wall duration includes pacing and recording
backpressure during the tick. Startup, recording arm/save controls and
finalization are outside the samples. The wall-weighted `mean` is total
simulated duration divided by total measured wall duration. `min` and
`p5` summarize individual tick ratios. Native-step quantization can make
an individual ratio slightly greater than one. The `intervals` list covers
successive blocks of approximately one simulated second and includes the
last partial block. Tick indices are one-based within the session. The
status API exposes `time_scale.mean` and `time_scale.latest_interval`.
The completed realtime session result and episode manifest expose the full series.
Lockstep has no clock-tick samples or time scale.
LeRobot export carries the source manifest in `meta/collection.json`.

`platform_validity` reports `valid`, `invalid`, or `unavailable` (no samples
or breaks). It gives tick and simulation-time bounds for each affected
interval. Input intervals also name the channel. Timing and recording
integrity are reported independently. A camera frame-count mismatch fails
the recording and records the affected range, using one-based episode row
indices in lockstep.

| Reason | Treatment |
| --- | --- |
| Historical `realtime_deadline_miss` | Converted to time-scale metrics for new runs. Readers expose old counts and ranges under `legacy_deadline_accounting` and clear deadline-only invalid statuses. |
| `live_input_stale` | A required live channel exceeded the receipt-age limit at a native sample boundary. |
| `live_input_missing` | A required live channel had no eligible sample at a native boundary. |
| `recording_frame_lost` | The recording finalization assertion found a frame-count or camera-set mismatch. |
| `session_failure` | An interface, worker, or runtime exception interrupted the session. |

Slow ticks remain usable. A failed camera timeline or a corrupt or
incomplete journal still fails recording integrity. A normal session stop,
a superseded live packet, and an ordinary safety hold do not add a
platform-validity break.

## Verification

Use a fake monotonic clock to check slow and recovering ticks, full pacing
and an interrupted input stream. On the station, compare the realtime
time-scale mean with measured loop RTF, check that every recorded frame
maps to a row, and compare lockstep arrays and decoded frames with main.

# Session clocks

The session option `clock` selects one of two simulation clocks. Session status and
recorded episodes carry the selected value. Evaluations group results by clock.
Hardware sessions use `realtime`. The option declaration limits the selector to
simulation, and source declarations supply its default. Replay and IK autopilot
default to `lockstep`. ROS 2 teleoperation and UDP default to `realtime`.

## Lockstep

Each control tick polls its source and advances the same fixed-step physics as
before. The loop runs at compute speed. The operator view renders the latest
published state. Playback controls set viewing speed.

During the compatibility release an explicit legacy `realtime: true` or
`realtime: false` selects `lockstep` and produces a deprecation note. An
explicit `clock` takes precedence. Hardware sessions always use `realtime`.

## Realtime

The monotonic clock sets the control deadlines from a single start instant.
Each elapsed control period accounts for its full duration on the native
physics grid. The remainder carries into the next period. When work overruns,
the runtime continues to process the owed periods in order. A finite session
covers the requested number of periods, including any work that finishes late.

A received command becomes eligible at the next input boundary. The current
reference holds until a new command is available. The IK autopilot computes
from completed observations on a worker while physics continues. Input validation and
teleoperation safety gates continue to govern which targets are accepted.

The runtime records command age, compute time and simulation lag at each
control tick. Command age uses the recorded monotonic receipt time for each
effective channel. Lag is elapsed wall time minus elapsed simulated time at
tick completion. The episode stores summaries and the per-tick event journal.

A tick finishing more than one control period after its deadline produces a
`realtime_deadline_miss` in the platform validity declaration. Consecutive
misses form intervals with simulation bounds and tick counts. This
declaration describes clock validity independently of recording integrity.

## Verification

Use a fake monotonic clock to test the deadline boundary, accumulated lag,
and handling of late input. On the station, run an identical production scene
in both clock modes. Check the recorded clock and tick counts, and verify the
realtime validity declaration against the recorded deadline measurements.

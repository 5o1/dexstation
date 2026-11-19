# Realtime as an explicit session switch

Status: plan, 2026-11-19. Not implemented; no experiments run for it yet.

## 1. Problem

"Realtime" has no defined meaning in the code, and that led to a wrong statement about it.

What the code does today (`runtime/controller.py`, `_run_steps`):

- Physics and the input source run in **lockstep**: each control tick polls the source, waits for its command, then steps physics.
- `SessionOptions.realtime` (default `False`; the server always passes `True`) only **throttles**: the loop sleeps so that simulation time does not run ahead of wall time.
- When a tick takes longer than its budget, nothing is late in simulation time. Physics simply waits, and simulation time falls behind wall time. The only trace is the session's `rtf` metric.
  - Example: the IK autopilot on the 8780 service ran at RTF 0.42–0.66 (IK p95 27 ms against a 16.7 ms tick at 60 Hz), while replay runs at about 1.0.
- So today's `realtime=True` means "not faster than wall time". It does not mean "computation time affects the result", and the session does not report that difference.

Consequence: no experiment can currently measure the error caused by computation time. Every result is a lockstep result, whatever the flag says.

## 2. Two clocks, one switch

- **Simulation time:** advanced only by physics steps; all scoring, latency and recording use it.
- **Wall time:** the host's monotonic clock.

The switch defines how the two are related. It is a session option, recorded in the episode metadata, and every evaluation script states which value it uses.

### `realtime: off` — lockstep (deterministic)

- Physics advances only after the source's command for that tick is ready, however long that takes.
- No sleeping; runs as fast as the host allows.
- Results do not depend on host speed or load: the same inputs and seed give the same episode.
- Use for: data generation, offline method comparison (for example the AG1 switch evaluation), anything whose question is "what does the method do", not "what does it do in time".

### `realtime: on` — wall-clock bound

- Simulation time is tied to wall time: physics steps on schedule, whether or not the source has finished.
- A command that is ready late is applied at the first tick after it is ready; until then the previous command holds.
- Computation time therefore enters the result as latency, as it would on a real robot.
- Use for: measuring the error caused by computation time, live teleoperation, rehearsal before the real robot.
- Reported per session (simulation-time series plus summary):
  - command age: ticks between the observation a command was computed from and the tick it was applied;
  - deadline misses per source;
  - physics overrun: ticks where physics itself could not keep up with wall time. This is a separate failure from a slow source; it means the run is invalid as a realtime measurement and is marked so.

## 3. What changes (design only)

- **Option:** replace the boolean throttle with the switch above, exposed on the CLI, in the session start API and in the console. Recorded in `episode.meta`.
- **Runtime:** in `on`, the source runs off the physics thread and publishes its latest command into a mailbox. The physics loop steps on the wall-clock schedule and reads the mailbox. In `off`, the loop keeps today's lockstep order without the sleep.
- **Sources:** keep declaring their clock (`SourceCapabilities.clock`). A wall-clock source (ROS teleop) only makes sense with `on`; a session that combines it with `off` is refused at start, with the reason.
- **Metrics:** command age, deadline misses and physics overrun added to `realtime_metrics`; `rtf` stays.
- **Not changed here:** actuator models (G20 finger speed limit, command lag) are a separate item. In `on`, they add to the computation latency.

## 4. Validation plan (later)

1. `off`: run the same autopilot task set twice and on two hosts; the episodes must be identical.
2. `on`: run the same task set; check that the reported command age matches the measured source computation time.
3. Run the same task set in both modes and compare success, onset latency and false presses. The difference is the error caused by computation time.

## 5. Open questions for the owner

- Defaults: live teleop on the console is `on`. Should autopilot sessions on the console default to `on` or `off`?
- Should today's behavior ("lockstep, but not faster than wall time", useful for watching a lockstep run at a natural speed) be kept as a third value, or dropped?

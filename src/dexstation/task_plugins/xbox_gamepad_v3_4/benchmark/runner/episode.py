"""Clock and cue ownership; no readiness-dependent clock transitions."""
from dataclasses import asdict, dataclass, replace
import math
import time

from ..revelation import Condition, Revelation
from dexstation.contracts.versions import BENCHMARK_RUNNER_VERSION


@dataclass(frozen=True)
class Schedule:
    events: tuple
    end_s: float
    pre_roll_s: float
    physics_dt: float = .001
    control_hz: float = 60.

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in
                   (self.end_s, self.physics_dt, self.control_hz)):
            raise ValueError('finite positive clock parameters required')
        if not math.isfinite(self.pre_roll_s) or self.pre_roll_s < 0:
            raise ValueError('invalid pre-roll')
        if not math.isclose(self.pre_roll_s / self.physics_dt,
                            round(self.pre_roll_s / self.physics_dt), abs_tol=1e-9):
            raise ValueError('pre-roll must end on a physics tick')
        if any(not 0 <= e.start_s < e.end_s < self.end_s for e in self.events):
            raise ValueError('schedule must fit inside declared endpoint')


@dataclass(frozen=True)
class Episode:
    schedule: Schedule
    condition: Condition


def run_episode(episode, plant, controller, evidence):
    """Plant: step(dt), observe(), apply(commands); controller: deliver/poll.

    Pre-roll holds reset references and never polls the controller. Tick counts
    belong here. Observation times and controller labels never set the clock.
    Evidence records initial state and every completed/failed physics step.
    """
    s = episode.schedule
    horizon = (episode.condition.lead_s if episode.condition.kind == 'no_preview'
               else episode.condition.window_s)
    if s.pre_roll_s < horizon:
        raise ValueError('pre-roll must cover the declared information horizon')
    if s.events and min(e.start_s for e in s.events) < max(horizon,1.):
        raise ValueError('first onset must be at or after max(information horizon, 1 s)')
    reveal = Revelation(s.events, episode.condition)
    first = round(s.pre_roll_s / s.physics_dt)
    final = first + math.ceil(s.end_s / s.physics_dt - 1e-9)
    delivered, deliveries, compute, latency = set(), [], [], []
    opaque_groups = {}
    started = time.perf_counter()
    failure, tick, poll = None, 0, 0
    clock_anomalies=[]
    clock_detector_available=hasattr(plant,'_ticks') and hasattr(plant,'_requested_time')
    evidence.begin(s, final + 1)
    try:
        evidence.capture(0, -s.pre_roll_s)
        while tick <= final:
            if tick >= first:
                relative_tick = tick - first
                due = math.ceil(poll / s.control_hz / s.physics_dt - 1e-9)
                if relative_tick >= due:
                    now = relative_tick * s.physics_dt
                    cue_time = poll / s.control_hz
                    visible = reveal.visible(cue_time if episode.condition.kind == 'preview' else now)
                    fresh = tuple(e for e in visible if e.id not in delivered)
                    cues = []
                    for event in fresh:
                        lead = (episode.condition.lead_s if episode.condition.kind == 'no_preview'
                                else episode.condition.window_s)
                        availability = event.start_s-lead if episode.condition.kind == 'no_preview' else cue_time
                        cue_id = f'q{len(delivered):08d}'
                        group_id = opaque_groups.setdefault(event.group,f'g{len(opaque_groups):08d}')
                        cues.append(replace(event,id=cue_id,group=group_id))
                        deliveries.append(dict(id=event.id,cue_id=cue_id,cue_group=group_id,
                                               nominal_reveal_s=availability,
                                               window_boundary_s=event.start_s-lead,
                                               nominal_cue_tick_s=cue_time,cue_tick_index=poll,
                                               delivery_physics_tick=tick,
                                               delivered_s=now, nominal_lead_s=lead,
                                               delivered_lead_s=event.start_s-now,
                                               strict_boundary=episode.condition.kind == 'preview'))
                        delivered.add(event.id)
                    controller.deliver(tuple(cues), origin_s=s.pre_roll_s)
                    observed_at = time.perf_counter()
                    observation = plant.observe()
                    controller.observe(observation)
                    before = time.perf_counter()
                    commands = controller.poll(tick * s.physics_dt)
                    compute.append(time.perf_counter()-before)
                    plant.apply(commands)
                    latency.append(time.perf_counter()-observed_at)
                    poll += 1
            if tick == final:
                break
            try:
                before_tick=getattr(plant,'_ticks',None)
                try:
                    # Ruling 2: preserve the existing plant call exactly.
                    # Counting is read-only; never compensate or re-request.
                    plant.step(s.physics_dt)
                finally:
                    if clock_detector_available:
                        after_tick=plant._ticks
                        executed=after_tick-before_tick
                        if executed!=1:
                            clock_anomalies.append(dict(call_index=tick+1,
                                episode_time_s=(tick+1)*s.physics_dt-s.pre_roll_s,
                                requested_dt_s=s.physics_dt,
                                requested_cumulative_time_s=plant._requested_time,
                                before_tick=before_tick,executed_tick_count=after_tick,
                                expected_substeps=1,executed_substeps=executed))
            except Exception:
                # Preserve the state that triggered a backend error, including
                # NaNs. Never call validate() or synthesize neutral evidence.
                evidence.capture(tick+1, (tick+1)*s.physics_dt-s.pre_roll_s)
                tick += 1
                raise
            tick += 1
            evidence.capture(tick, tick*s.physics_dt-s.pre_roll_s)
    except Exception as exc:
        failure = dict(type=type(exc).__name__, message=str(exc), tick=tick)
    result = dict(version=BENCHMARK_RUNNER_VERSION, origin_s=s.pre_roll_s, end_s=s.end_s, planned_samples=final+1,
                  last_tick=tick, aborted=failure is not None, error=failure,
                  condition=asdict(episode.condition), deliveries=deliveries,pre_roll_cues=[],
                  clock_integrity=dict(status=('anomalies_detected' if clock_anomalies else 'no_anomalies_observed')
                    if clock_detector_available else 'detector_unavailable',
                    source='read-only backend _ticks and _requested_time; Ruling 2',
                    anomalies=clock_anomalies),
                  controller_compute_s=compute, observation_to_command_s=latency,
                  wall_elapsed_s=time.perf_counter()-started,
                  simulated_s=tick*s.physics_dt)
    result['realtime_factor'] = result['simulated_s']/result['wall_elapsed_s']
    evidence.finish(result)
    return result

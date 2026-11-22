"""Cue-only legacy timeline. No catalog or Revelation object crosses this API."""
from ...autopilot_tasks import Step, direction_vector
from ...autopilot_plan import ASSIGNMENT, CONTROL_SIDE


class ExternalTimeline:
    def __init__(self, *, origin_s, end_s):
        self._origin = float(origin_s)
        self.end_s = float(end_s)
        self.loop, self.done, self.index, self.cycle, self.gap = False, False, 0, 0, 0.
        self.doc = dict(name='runner-visible-cues', path='runner deliveries only', sha256='',
                        tasks=[dict(id='visible', duration=end_s, steps=[])])
        self._steps, self._seen = [], set()

    @property
    def origin(self):
        return self._origin

    def start(self, t):
        raise RuntimeError('the evaluator owns the origin')

    def deliver(self, events, *, origin_s):
        if origin_s != self.origin:
            raise ValueError('origin mismatch')
        for e in events:
            if e.id in self._seen:
                continue
            side = CONTROL_SIDE.get(e.control)
            if side is None:
                # Unsupported controller capabilities remain in the external
                # scoring denominator, without pretending to actuate them.
                self._seen.add(e.id)
                continue
            action = 'tilt' if e.control in ('ls', 'rs') else ('hold' if e.action == 'pull' else 'press' if e.action == 'click' else e.action)
            direction = direction_vector(e.direction) if action == 'tilt' else None
            step = Step(0, len(self._steps), e.control, side, ASSIGNMENT[side][e.control],
                        action, e.start_s+self.origin, e.end_s+self.origin,
                        direction, e.amount if e.amount is not None else 1.)
            self._steps.append(step)
            self._seen.add(e.id)
            self.doc['tasks'][0]['steps'].append(dict(control=e.control, hand=side,
                finger=step.finger, action=action, t=e.start_s, duration=e.end_s-e.start_s,
                amount=step.amount, **({'direction': e.direction} if direction else {})))

    def steps(self):
        return sorted(self._steps, key=lambda s: (s.start, s.index))

    def current(self):
        return dict(index=0, id='visible', cycle=0, start=self.origin, end=self.origin+self.end_s)

    def advance(self, t):
        self.done = t >= self.origin+self.end_s
        return []  # Legacy score labels cannot determine evaluator inclusion.


class LegacyController:
    def __init__(self, source, timeline, flatten=lambda o: o):
        self.source, self.timeline, self.flatten = source, timeline, flatten

    def deliver(self, events, *, origin_s):
        self.timeline.deliver(events, origin_s=origin_s)

    def observe(self, observation):
        self.source.observe(self.flatten(observation))

    def poll(self, now):
        return self.source.poll(now)

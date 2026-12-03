"""Reduce QTE events and publish the pane state."""

from contextvars import ContextVar
from weakref import ref

from .benchmark.qte.trials import PHYSICS_HZ


_projection = ContextVar('qte_projection', default=None)


class QtePaneState:
    def __init__(self, *, replay=False):
        self.replay = replay
        self.session = None
        self.cues = {}
        self.open = set()
        self.verdicts = {}
        self.episode = 0
        self.complete = False
        self.real = None

    def apply(self, kind, payload):
        if kind == 'qte_session':
            self.session = payload
        elif kind == 'qte_episode':
            self.episode = payload['episode']
        elif kind == 'qte_reveal':
            self.cues[payload['trial_id']] = payload
        elif kind == 'qte_window_open':
            self.open.add(payload['trial_id'])
        elif kind == 'qte_window_close':
            self.open.discard(payload['trial_id'])
        elif kind == 'qte_verdict':
            self.verdicts[payload['trial_id']] = payload
        elif kind == 'qte_complete':
            self.complete = True

    def at(self, now):
        if self.session is None:
            return None if self.real is None else dict(active=True, replay=False, real=self.real)
        now = min(now, self.session['duration_s'])
        ordered = sorted(self.cues.values(), key=lambda cue: cue['t_c'])
        current = next((cue for cue in ordered if cue['trial_id'] in self.open), None)
        if current is None:
            current = next((cue for cue in ordered if cue['t_c'] > now), None)
        if current is None and ordered:
            current = ordered[-1]
        levels = {}
        for verdict in self.verdicts.values():
            level = levels.setdefault(verdict['level'], {'passed': 0, 'judged': 0})
            level['judged'] += 1
            level['passed'] += verdict['status'] == 'satisfied'
        # Verdict events may include the scorer's diagnostics. Older journals
        # carry a reason alone and have no edge times to draw.
        false_presses = [
            edge
            for verdict in self.verdicts.values()
            for edge in verdict.get('diagnostics', {}).get('wrong_control_edges', ())
        ]
        state = dict(self.session, active=True, replay=self.replay, now_s=now,
                    episode=self.episode, complete=self.complete, current=current,
                    window_open=current is not None and current['trial_id'] in self.open,
                    upcoming=[cue for cue in ordered if cue['t_c'] > now],
                    reveals=list(self.cues.values()), verdicts=list(self.verdicts.values()),
                    levels=levels, false_presses=false_presses)
        if self.real is not None:
            state['real'] = self.real
        return state


def publish_projection(owner, state, *, clock_offset_s=0.0, clock=None):
    _projection.set((ref(owner), state, clock_offset_s, clock))


def clear_projection():
    _projection.set(None)


def apply_replay_event(backend, event, sim_time_s):
    kind, payload = event['kind'], event['payload']
    if kind == 'qte_session':
        state = QtePaneState(replay=True)
        if event['audio_available'] is not None:
            payload = dict(payload, audio=event['audio_available'])
        state.apply(kind, payload)
        origin = event['recording_start_sim_time_s']
        recorded_time_s = max(origin, payload.get('sim_time_s', origin))
        # Cues keep their recorded times. Translate only the display clock.
        publish_projection(backend, state, clock_offset_s=recorded_time_s - sim_time_s)
    elif current := _projection.get():
        owner, state, _, _ = current
        if owner() is backend and state.replay:
            state.apply(kind, payload)


def project():
    if current := _projection.get():
        owner, state, clock_offset_s, clock = current
        if backend := owner():
            now = backend._ticks / PHYSICS_HZ + clock_offset_s if clock is None else clock()
            return state.at(now)

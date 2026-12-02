"""Project QTE task events against the live or replay simulation clock."""

from contextvars import ContextVar
import json
from pathlib import Path
from weakref import ref

from dexstation.contracts.recording import FILES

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
            return None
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
        return dict(self.session, active=True, replay=self.replay, now_s=now,
                    episode=self.episode, complete=self.complete, current=current,
                    window_open=current is not None and current['trial_id'] in self.open,
                    upcoming=[cue for cue in ordered if cue['t_c'] > now],
                    reveals=list(self.cues.values()), verdicts=list(self.verdicts.values()),
                    levels=levels)


class QteReplay:
    def __init__(self, events):
        self.events = tuple((event['kind'], event['payload']) for event in events
                            if event['kind'].startswith('qte_'))
        self.state = QtePaneState(replay=True)
        self.index = 0
        self.last_tick = -1

    def advance(self, tick):
        if tick < self.last_tick:
            self.state = QtePaneState(replay=True)
            self.index = 0
        self.last_tick = tick
        while self.index < len(self.events):
            kind, payload = self.events[self.index]
            if payload['sim_time_s'] > tick / PHYSICS_HZ:
                break
            self.state.apply(kind, payload)
            self.index += 1
        return self.state


def publish_projection(backend, state):
    _projection.set((ref(backend), state, backend._ticks))


def observe_replay(backend, recording):
    """Advance a QTE recording from its task events at the backend clock."""
    replay = getattr(backend, '_xbox_qte_replay', None)
    if replay is None:
        event_path = Path(recording) / 'task' / backend.runtime_scene.task['id'] / FILES['events']
        replay = False
        if event_path.is_file():
            with event_path.open(encoding='utf-8') as events:
                recorded = QteReplay(json.loads(line) for line in events)
            if recorded.events:
                replay = recorded
        backend._xbox_qte_replay = replay
    if replay:
        publish_projection(backend, replay.advance(backend._ticks))
    else:
        _projection.set(None)


def project():
    if current := _projection.get():
        backend, state, tick = current
        if backend() is not None:
            return state.at(tick / PHYSICS_HZ)

"""Run the frozen QTE schedule on the station's native lockstep clock."""

from dataclasses import asdict, replace
from fractions import Fraction
import json
import math
from pathlib import Path

import numpy as np

from dexstation.backends.clock import advance_requested_time
from dexstation.backends.gamepad_signals import asset_declarations
from dexstation.backends.registry import get_backend
from dexstation.contracts.versions import QTE_DEFAULT_PROFILE
from dexstation.runtime.health import InputHealth

from .benchmark.qte import QTE_SPEC_VERSION, identity_label
from .benchmark.inventory import CHANNELS
from .benchmark.qte.cues import QteRevelation
from .benchmark.qte.generator import PROFILE_DIRECTORY, generate, load_profile
from .benchmark.qte.runner import add_session_summary
from .benchmark.qte.score import score_trials
from .benchmark.qte.trials import PHYSICS_HZ, seconds
from .gamepad_types import add_tick_listener, remove_tick_listener
from .qte_state import QtePaneState, publish_projection


def _controller_choice(task_options):
    if not isinstance(task_options, dict):
        raise ValueError('task_options must be an object')
    choice = task_options.get('controller', 'legacy')
    if choice not in ('legacy', 'free'):
        raise ValueError("QTE controller must be 'legacy' or 'free'")
    return choice


def _real_controller_choice(task_options):
    choice = task_options.get('real_controller', 'free')
    if choice != 'free':
        raise ValueError("The real-robot QTE controller must be 'free'")
    return choice


def qte_identity(scene):
    revision = (scene.identity.get('code') or {}).get('git_commit')
    return dict(revision=revision, controller_revision=revision)


def _load_free_library():
    from .free_autopilot import library
    from .free_autopilot.primitives import load_primitives

    if not library.DEFAULT_LIBRARY.is_file():
        raise ValueError('free controller needs a committed posture library')
    if not library.DEFAULT_PRIMITIVES.is_file():
        raise ValueError('free controller needs committed primitives for the posture library')
    postures = library.load_library(library.DEFAULT_LIBRARY)
    primitives = load_primitives(library.DEFAULT_PRIMITIVES, postures)
    if not primitives.timed:
        raise ValueError('free controller needs v2 primitives with model timing')
    return replace(postures, primitives=primitives)


def validate_options(options):
    modes = get_backend(options.backend).modes
    if 'simulation' in modes:
        if options.backend != 'sapien' or options.scene_variant != 'full':
            raise ValueError('QTE requires full SAPIEN simulation')
        if options.clock not in (None, 'lockstep') or options.realtime is True:
            raise ValueError('QTE requires the lockstep clock')
        if options.motion_profile not in ('auto', 'station'):
            raise ValueError('QTE requires the station motion profile')
    elif 'real_robot' not in modes:
        raise ValueError('QTE requires a simulation or real-robot backend')
    if options.autopilot_tasks is None:
        options.autopilot_tasks = PROFILE_DIRECTORY / f'{QTE_DEFAULT_PROFILE}.json'
    options.autopilot_tasks = Path(options.autopilot_tasks).resolve()
    if options.autopilot_tasks not in PROFILE_DIRECTORY.glob('qte-v*.json'):
        raise ValueError('Choose a QTE profile listed by the task')
    if options.seed is None:
        options.seed = 1
    if type(options.seed) is not int or options.seed < 0:
        raise ValueError('QTE session seed must be a nonnegative integer')
    if options.duration is not None:
        raise ValueError('The QTE profile sets the session duration')
    if 'simulation' not in modes:
        if not isinstance(options.task_options, dict):
            raise ValueError('task_options must be an object')
        _real_controller_choice(options.task_options)
        profile = load_profile(CHANNELS, options.autopilot_tasks)
        options.rate_hz = profile.record['population']['control_hz']['value']
        _load_free_library()
    elif _controller_choice(options.task_options) == 'free':
        _load_free_library()


def make_source(context):
    task_options = getattr(context, 'task_options', getattr(context.options, 'task_options', {}))
    modes = get_backend(context.options.backend).modes
    if 'simulation' in modes:
        source = QteSource(context.options, context.scene, controller_choice=_controller_choice(task_options),
                           task_options=task_options)
        add_tick_listener(source.observe_tick)
        return source
    if 'real_robot' in modes:
        from .real_qte import RealQteDriver, threaded_verdict_executor
        _real_controller_choice(task_options)
        return RealQteDriver(context.options, context.scene, task_options=task_options,
                             executor=threaded_verdict_executor())
    raise ValueError('QTE requires a simulation or real-robot backend')


def _save(path, record):
    path.write_text(json.dumps(record, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def verdict_payload(trial, report):
    status, reason, wrong = 'void', 'Evidence error', []
    if outcomes := report.get('trials'):
        outcome = outcomes[0]
        status, flags = outcome['status'], outcome['flags']
        # The scorer's own wrong-control rising edges, for the timeline's false-press notches.
        wrong = list(outcome.get('diagnostics', {}).get('wrong_control_edges', ()))
        if status == 'satisfied':
            reason = ''
        elif 'wrong_control_edges' in flags:
            reason = 'Wrong control'
        elif any(flag in flags for flag in ('short_pulse', 'short_gap', 'interrupted_hold', 'out_of_band')):
            reason = 'Too short'
        elif 'extra_edges' in flags:
            reason = 'Extra presses'
        elif 'not_initiated' in flags and any(
            edge['control'] == trial.control and trial.reveal_time_exact <= seconds(edge['time_s']) < seconds(trial.t_c)
            for edge in report['outside_window_button_edges']
        ):
            reason = 'Early'
        else:
            reason = 'Missed'
    return dict(trial_id=trial.id, control=trial.control,
              level=trial.stratum[0], episode=getattr(trial, 'episode', 1),
              status=status, reason=reason, diagnostics=dict(wrong_control_edges=wrong))


class QteSource:
    decode_errors = 0

    def __init__(self, options, scene, *, controller_choice='legacy', task_options=None):
        self.options = options
        self.scene = scene
        self.controller_choice = controller_choice
        self.task_options = dict(options.task_options if task_options is None else task_options)
        self.state = QtePaneState()
        self.health = InputHealth()
        self.latest_events = {}
        self.received_packets = 0
        self.backend = None
        self.count = 0
        self.deliveries = []
        self.poll_index = 0
        self.requested = Fraction(0)
        self.finished = False

    def poll(self, now):
        # The native callback below owns QTE poll times within collection steps.
        return ()

    def drain_events(self):
        # Native input batches already reach the motion model and journal.
        return []

    def boundary(self):
        return [], self.received_packets

    def observe_tick(self, backend):
        if backend.runtime_scene is not self.scene:
            return
        if self.backend is None:
            gate = getattr(backend, 'control_gate', None)
            if gate is None:
                return
            self.attach(backend, gate.session)
        publish_projection(backend, self.state)

    def attach(self, backend, session):
        from dexstation.runtime.controller import flatten_observation

        signal = asset_declarations(backend.gamepad)
        self.channels = signal['available_channels']
        self.contract = signal['layout_id']
        self.neutral = {stick: signal['stick_neutral'][f'{side}_x']
                        for stick, side in (('ls', 'left'), ('rs', 'right'))}
        self.available = np.array([name in self.channels for name in signal['channels']])
        self.profile = load_profile(self.channels, self.options.autopilot_tasks,
            frozen_controller_revision=self.task_options.get('qte_frozen_controller_revision') or None)
        self.schedule = generate(self.options.seed, self.profile,
            self.task_options.get('qte_split', 'development'), provenance=qte_identity(self.scene))
        if self.schedule.start_pose != 'composed_scene_home' or backend._ticks != 0:
            raise ValueError('QTE requires the composed scene home pose at tick zero')
        self.final_tick = round(self.schedule.end_s * PHYSICS_HZ)
        self.options.duration = math.ceil(self.final_tick * self.options.rate_hz / PHYSICS_HZ) / self.options.rate_hz
        if self.controller_choice == 'free':
            from .benchmark.qte.free import make_free_controller

            self.controller = make_free_controller(backend.runtime_scene, backend,
                end_s=self.schedule.end_s, flatten=flatten_observation, library_path=_load_free_library(),
                decisions_path=session.output / 'controller-decisions.jsonl', control_hz=self.schedule.control_hz,
                trigger_press_point=self.profile.record['trigger_press_point']['value'])
        else:
            from .benchmark.qte.legacy import make_legacy_controller

            self.controller = make_legacy_controller(backend.runtime_scene, backend,
                end_s=self.schedule.end_s, flatten=flatten_observation)
        self.revelation = QteRevelation(self.schedule.trials)
        self.reveal_order = sorted(self.schedule.trials, key=lambda trial: trial.reveal_time_exact)
        self.transitions = self._transitions()
        self.signals = np.lib.format.open_memmap(session.output / 'signals.npy', mode='w+',
            dtype='float64', shape=(self.final_tick + 1, len(self.available) + 1))
        self.clock = np.lib.format.open_memmap(session.output / 'physics_clock.npy', mode='w+',
            dtype='float64', shape=(self.final_tick + 1, 3))
        _save(session.output / 'schedule.json', self.schedule.to_record())
        self.backend, self.session = backend, session
        self.native_step = backend.step
        backend.step = self.step

    def _transitions(self):
        transitions = {}
        episodes = {}
        for trial in self.schedule.trials:
            if hasattr(trial, 'episode'):
                episodes[trial.episode] = trial.episode_start_s
            for kind, when in (('qte_window_open', seconds(trial.t_c)),
                               ('qte_window_close', trial.close_time_exact),
                               ('qte_verdict', trial.decision_time_exact)):
                tick = math.ceil(when * PHYSICS_HZ)
                transitions.setdefault(tick, []).append((kind, trial))
        self.episode_starts = {round(start * PHYSICS_HZ): episode
                               for episode, start in episodes.items()} or {0: 1}
        self.episode_count = len(self.episode_starts)
        return transitions

    def emit(self, event_kind, tick, **payload):
        event = dict(payload, sim_time_s=tick / PHYSICS_HZ)
        self.state.apply(event_kind, event)
        if self.session.writer is not None:
            self.session.writer.event('task', event_kind, event)

    def capture(self, tick):
        state = self.backend.gamepad.gamepad_state()
        if not np.array_equal(state.available_mask, self.available):
            raise ValueError('Physical signal availability changed during QTE')
        self.signals[tick] = [tick * self.schedule.physics_dt, *state.values]
        self.clock[tick] = [tick, self.backend._ticks, self.backend._requested_time]
        self.count = tick + 1

    def step(self, dt):
        if self.count == 0:
            self.capture(0)
            self.emit('qte_session', 0, run_id=self.session.output.name,
                      profile=self.schedule.profile_id, seed=self.schedule.seed,
                      duration_s=self.schedule.end_s, positioning_s=self.schedule.positioning_s or 0,
                      episode_count=self.episode_count, trial_count=len(self.schedule.trials), audio=False)
            self.advance(0)
        self.requested = advance_requested_time(self.requested, dt)
        target = self.requested * PHYSICS_HZ // 1
        # Each physical step gets its own native requested timestamp, as in the CLI.
        while self.backend._ticks < target:
            tick = self.backend._ticks + 1
            self.native_step(self.schedule.physics_dt)
            if self.backend._ticks != tick:
                raise ValueError('Native physics clock disagrees with the QTE clock')
            # Complete the collection frame after the last QTE sample so the
            # saved episode retains its regular recording and video cadence.
            if tick <= self.final_tick:
                self.capture(tick)
                self.advance(tick)
            if tick == self.final_tick:
                self.save_score()
                self.emit('qte_complete', tick)

    def advance(self, tick):
        if tick >= math.ceil(Fraction(self.poll_index * PHYSICS_HZ, self.schedule.control_hz)):
            self.run_controller(tick)
        if tick in self.episode_starts:
            self.emit('qte_episode', tick, episode=self.episode_starts[tick])
        for kind, trial in self.transitions.get(tick, ()):
            if kind == 'qte_verdict':
                self.verdict(trial, tick)
            else:
                self.emit(kind, tick, trial_id=trial.id)

    def run_controller(self, tick):
        now = Fraction(tick, PHYSICS_HZ)
        seen = len(self.deliveries)
        fresh = self.revelation.visible(now)[seen:]
        self.controller.deliver(fresh, origin_s=0.0)
        for trial, cue in zip(self.reveal_order[seen:], fresh):
            cue_record = asdict(cue)
            self.deliveries.append(dict(id=trial.id, cue_id=cue.id, cue=cue_record,
                nominal_reveal_s=float(trial.reveal_time_exact), delivery_physics_tick=tick,
                delivered_s=float(now), nominal_lead_s=trial.lead_L,
                delivered_lead_s=float(seconds(trial.t_c) - now), cue_poll_index=self.poll_index))
            self.emit('qte_reveal', tick, trial_id=trial.id, level=trial.stratum[0],
                      episode=getattr(trial, 'episode', 1), **cue_record)
        self.controller.observe(self.backend.observe())
        commands = self.controller.poll(float(now))
        self.backend.apply(commands)
        events = [dict(event, source='qte') for event in self.controller.source.drain_events()]
        self.session.record_inputs(events)
        for event in events:
            key = event['channel']
            self.latest_events[key] = event
            self.backend.motion.input_sequences[key] = event['sequence']
            self.health.receive(key)
        self.received_packets += len(events)
        self.poll_index += 1

    def score(self, trials, end_s):
        raw = self.signals[:self.count]
        return score_trials(raw[:, 0], raw[:, 1:], self.contract, trials, self.neutral,
            inventory=self.channels, recording_end=end_s, run_id=self.session.output.name,
            deliveries=self.deliveries, misoperation_exclusions=self.profile.misoperation_exclusions,
            native_clock=self.clock[:self.count], physics_dt=self.schedule.physics_dt)

    def verdict(self, trial, tick):
        report = self.score((trial,), tick / PHYSICS_HZ)
        self.emit('qte_verdict', tick, **verdict_payload(trial, report))

    def save_score(self):
        if self.controller_choice == 'free':
            self.controller.finish((self.count - 1) / PHYSICS_HZ)
        self.signals.flush()
        self.clock.flush()
        report = self.score(self.schedule.trials, self.schedule.end_s)
        identity = qte_identity(self.backend.runtime_scene)
        report.update(identity, identity=identity_label(identity), specification_version=QTE_SPEC_VERSION)
        if self.controller_choice == 'free':
            report['controller'] = self.controller_choice
        if not report['void']:
            report.update(split=self.schedule.split, profile_id=self.schedule.profile_id)
            for outcome in report['trials'] + report['condition_counts']:
                outcome['condition']['start_pose'] = self.schedule.start_pose
        add_session_summary(report, self.schedule)
        _save(self.session.output / 'score.json', report)
        self.finished = True

    def close(self):
        remove_tick_listener(self.observe_tick)
        if self.backend is not None:
            self.backend.step = self.native_step
            if self.count and not self.finished:
                self.save_score()
            elif self.controller_choice == 'free' and not self.finished:
                self.controller.finish(0.)

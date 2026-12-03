"""Drive a QTE session from measured robot state and monotonic input evidence."""

from bisect import bisect_right
from collections import deque
from concurrent.futures import Future, ThreadPoolExecutor
from copy import deepcopy
from dataclasses import asdict
from fractions import Fraction
import math
from pathlib import Path
import time
from weakref import ref

import numpy as np

from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND, SDL3_LAYOUT_V2_ID
from dexstation.control.commands import ArmCommand
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.runtime.health import InputHealth

from .autopilot_ik import FINGER_JOINTS
from .autopilot_source import SETTLE_MOTION_DEG
from .benchmark.inventory import CHANNELS
from .benchmark.qte import QTE_SPEC_VERSION, identity_label
from .benchmark.qte.cues import QteRevelation
from .benchmark.qte.decode import declared_controls
from .benchmark.qte.free import make_free_controller
from .benchmark.qte.generator import generate, load_profile
from .benchmark.qte.os_stream import GamepadLedger, TICK_NS
from .benchmark.qte.runner import add_session_summary
from .benchmark.qte.score import score_trials
from .benchmark.qte.trials import PHYSICS_HZ, seconds
from .free_autopilot.constants import ARC_SNAP_EPSILON
from .free_autopilot.library import SIDES
from .free_autopilot.source import hand_command
from .qte_source import _load_free_library, _save, qte_identity, verdict_payload
from .qte_state import QtePaneState, publish_projection
from .real_gamepad import device_declaration

ANNOUNCE_LEAD_S = 3.0
NS_PER_S = 1_000_000_000


def _measured(observation, kind):
    joints = getattr(observation, kind + '_q', None)
    return dict(zip(SIDES, (None, None) if joints is None else joints, strict=True))


class SynchronousVerdictExecutor:
    """Run jobs inline with the same result interface as the threaded executor."""

    def submit(self, work, *args):
        future = Future()
        try:
            future.set_result(work(*args))
        except Exception as error:
            future.set_exception(error)
        return future

    def shutdown(self, wait=True):
        pass


def threaded_verdict_executor():
    return ThreadPoolExecutor(max_workers=1, thread_name_prefix='qte-verdict')


def _score_grid(trials, tick, signals, valid, neutral, options):
    return score_trials(None, signals, SDL3_LAYOUT_V2_ID, trials, neutral,
        recording_end=tick / PHYSICS_HZ, os_stream=dict(valid=valid, observer='os_input_stream'),
        **options)


def _verdict(trial, tick, origin_ns, evidence, neutral, options, enqueued_ns):
    started_ns = time.perf_counter_ns()
    signals, valid = evidence.grid(origin_ns, tick)
    report = _score_grid((trial,), tick, signals, valid, neutral, options)
    payload = dict(verdict_payload(trial, report), decision_s=trial.decision_point)
    finished_ns = time.perf_counter_ns()
    return payload, dict(trial_id=trial.id, decision_s=trial.decision_point,
                         latency_ns=finished_ns - enqueued_ns, compute_ns=finished_ns - started_ns)


class RealQteDriver:
    decode_errors = 0
    controller_choice = 'free'

    def __init__(self, options, scene, *, task_options=None, clock_ns=time.monotonic_ns,
                 lookup_device=device_declaration, library=None, plan_path=None, executor=None):
        self.options, self.scene = options, scene
        self.output = Path(options.output)
        self.clock_ns = clock_ns
        self.lookup_device = lookup_device
        self.task_options = dict(options.task_options if task_options is None else task_options)
        self.library = _load_free_library() if library is None else library
        self.sides = tuple(side for side in SIDES
                           if side in self.library.sides and self.library.sides[side].postures)
        self.parts = tuple(f'{side}_{part}' for side in self.sides for part in ('arm', 'hand'))
        self.pad_channel, = (channel['name'] for channel in scene.task['observations']
                             if channel['kind'] == GAMEPAD_CHANNEL_KIND)
        self.profile = load_profile(CHANNELS, options.autopilot_tasks,
            frozen_controller_revision=self.task_options.get('qte_frozen_controller_revision') or None)
        self.plan_path = plan_path
        self.schedule = self.controller = None
        self.session = self.observation = self.pad = None
        self.ledger = GamepadLedger()
        self.state = QtePaneState()
        self.health = InputHealth()
        self.latest_events, self.received_packets = {}, 0
        self.deliveries, self.poll_index = [], 0
        self.phase, self.reasons = 'waiting', []
        self.t0_ns = self.ended_ns = self.device = self.start = None
        self.device_declaration = self.aborted_reason = self.abort_interval = None
        self.complete = False
        self.executor = SynchronousVerdictExecutor() if executor is None else executor
        self.verdict_timing = []
        self._pending_verdicts = deque()
        self._verdict_failed = False
        self._final_score = None
        self._final_inputs = None
        self._plan = self._planner = None
        self._set_phase('waiting', self._waiting_reasons())
        owner = ref(self)
        publish_projection(self, self.state, clock=lambda: owner()._now_s())

    def attach_session(self, session):
        self.session = session

    def _set_phase(self, phase, reasons=()):
        self.phase, self.reasons = phase, list(reasons)
        self.state.real = dict(state=phase, reasons=self.reasons)

    def _now_s(self):
        if self.t0_ns is None:
            return 0.0
        stamp = self.clock_ns() if self.ended_ns is None else self.ended_ns
        return (stamp - self.t0_ns) / NS_PER_S

    def observe(self, observation):
        if self.ended_ns is not None:
            return
        self.observation = observation
        self.pad = getattr(observation, self.pad_channel, None)
        if self.pad is not None:
            self.ledger.ingest(self.pad)
            if self.device is None:
                self.device = dict(self.pad['device'])
                self.device_declaration = self.lookup_device(
                    self.device.get('vendor'), self.device.get('product'),
                )
                if 'driver' not in self.device:
                    self.device.update(driver=None, driver_reason='not supplied by the input reader')

    def _control(self):
        return getattr(self.observation, 'control', None) or {}

    def _waiting_reasons(self):
        reasons = []
        arms, hands = (_measured(self.observation, part) for part in ('arm', 'hand'))
        control = self._control()
        if any(arms[side] is None for side in self.sides):
            reasons.append('arm_unmeasured')
        reasons.extend(f'hand_unmeasured:{side}' for side in self.sides if hands[side] is None)
        reasons.extend(f'part_not_enabled:{part}' for part in self.parts
                       if control.get(part, {}).get('state') not in ('matching', 'following'))
        if self.pad is None:
            reasons.append('gamepad_unbound')
        else:
            if not self.pad['valid'] or self.pad['synced_through_ns'] is None:
                reasons.append('gamepad_not_synced')
            available = [name for name, present in zip(CHANNELS, self.pad['available_mask'], strict=True) if present]
            required = self.profile.record.get('qte_controls', {}).get('value', ())
            missing = sorted(set(required) - set(declared_controls(available)))
            if missing:
                reasons.append(f'gamepad_controls_missing:[{", ".join(missing)}]')
        return reasons

    def _terminal_cause(self):
        control = self._control()
        for part in self.parts:
            status = control.get(part, {})
            state = status.get('state')
            reason = status.get('reason')
            detail = f'{part}: {reason or state}'
            if state == 'error':
                return 'part_error', detail
            if state in ('disconnected', 'halted') or (self.phase == 'running' and state == 'off'):
                return 'part_halted', detail
            if state == 'waiting' and reason == 'measured_stale':
                return 'measured_stale', detail
        if self.phase == 'running':
            arms = _measured(self.observation, 'arm')
            if any(arms[side] is None and control.get(f'{side}_arm', {}).get('state') in ('matching', 'following')
                   for side in self.sides):
                return 'session_failure', 'evidence_contract_violation'
        if self.pad is None or any(gap['reason'] == 'device_lost' for gap in self.pad['gaps']):
            return 'gamepad_lost', 'Gamepad reader lost the device'
        return None

    def _prepare_schedule(self):
        channels = tuple(self.pad['device']['available_channels'])
        self.profile = load_profile(channels, self.options.autopilot_tasks,
            frozen_controller_revision=self.task_options.get('qte_frozen_controller_revision') or None)
        self.identity = qte_identity(self.scene)
        self.schedule = generate(self.options.seed, self.profile,
            self.task_options.get('qte_split', 'development'), provenance=self.identity)
        if self.schedule.start_pose != 'composed_scene_home':
            raise ValueError('Real QTE requires the composed scene home pose')
        self.final_tick = round(self.schedule.end_s * PHYSICS_HZ)
        self.revelation = QteRevelation(self.schedule.trials)
        self.reveal_order = sorted(self.schedule.trials, key=lambda trial: trial.reveal_time_exact)
        self.decisions = sorted(self.schedule.trials, key=lambda trial: trial.decision_time_exact)
        self.verdict_count = 0
        episodes = {trial.episode: trial.episode_start_s for trial in self.schedule.trials
                    if hasattr(trial, 'episode')} or {1: 0.0}
        self.episode_count = len(episodes)
        transitions = [(seconds(start), 'qte_episode', dict(episode=episode))
                       for episode, start in episodes.items()]
        for trial in self.schedule.trials:
            for when, kind in ((seconds(trial.t_c), 'qte_window_open'), (trial.close_time_exact, 'qte_window_close')):
                transitions.append((when, kind, dict(trial_id=trial.id)))
        self.transitions = iter(sorted(transitions, key=lambda event: event[0]))
        self.next_transition = next(self.transitions, None)
        self.output.mkdir(parents=True, exist_ok=True)
        _save(self.output / 'schedule.json', self.schedule.to_record())
        self.controller = make_free_controller(self.scene, None, end_s=self.schedule.end_s,
            flatten=lambda observation: observation, library_path=self.library,
            decisions_path=self.output / 'controller-decisions.jsonl', control_hz=self.schedule.control_hz,
            trigger_press_point=self.profile.record['trigger_press_point']['value'])

    def _plan_start(self):
        arms, hands = (_measured(self.observation, part) for part in ('arm', 'hand'))
        if self.plan_path is not None:
            self._plan = self.plan_path(self.scene, self.sides, arms, hands)
        else:
            if self._planner is None:
                from .start_path import StartPathPlanner
                self._planner = StartPathPlanner(self.scene, self.sides)
            self._plan = self._planner.plan(arms, hands)
        self._hands_at_start = {side: np.asarray(hands[side], float).copy() for side in self.sides}
        self.start = self._plan.to_record()
        if block := self._plan.block:
            self._set_phase('waiting', [f'start_path_blocked:{block.side}:{block.link}:{block.obstacle}'])
            return False
        return True

    def _emit(self, event_kind, stamp, **payload):
        qte_s = 0.0 if self.t0_ns is None else (stamp - self.t0_ns) / NS_PER_S
        event = dict(payload, sim_time_s=qte_s, monotonic_ns=stamp)
        self.state.apply(event_kind, event)
        if self.session is not None and self.session.writer is not None:
            self.session.writer.event('task', event_kind, event)

    def _session_clock_offset(self):
        origin_ns = getattr(self.session, 'meta', {}).get('monotonic_origin_ns')
        if origin_ns is not None and self.t0_ns is not None:
            return Fraction(self.t0_ns - origin_ns, NS_PER_S)
        return None

    def _session_clock_record(self):
        offset = self._session_clock_offset()
        if offset is not None:
            return dict(t0_session_s=float(offset))
        reason = 'QTE origin unavailable' if self.t0_ns is None else 'Session monotonic origin unavailable'
        return dict(t0_session_s=None, t0_session_reason=reason)

    def _start_running(self, stamp, arms):
        self.start['settle_residual_deg'] = {
            side: np.degrees(np.asarray(arms[side]) - getattr(self.scene.spec, side + '_arm').home_q).tolist()
            for side in self.sides
        }
        self.start['settle_residual_reason'] = None
        self.t0_ns = stamp
        self._set_phase('running')
        self._emit('qte_session', stamp, run_id=self.output.name, profile=self.schedule.profile_id,
                   seed=self.schedule.seed, duration_s=self.schedule.end_s,
                   positioning_s=self.schedule.positioning_s or 0, episode_count=self.episode_count,
                   trial_count=len(self.schedule.trials), audio=False, **self._session_clock_record())

    def _move_to_start(self, stamp):
        elapsed = (stamp - self._move_ns) / NS_PER_S
        length = self._plan.length_deg
        duration = length / self.library.arm_speed_deg_s
        if not self._end_target_sent:
            progress = elapsed * self.library.arm_speed_deg_s
            index = bisect_right(self._plan.arcs_deg, progress + ARC_SNAP_EPSILON) - 1
            targets = self._plan.targets[index] if index >= 0 else {}
            commands = [ArmCommand(side, tuple(q), elapsed) for side, q in targets.items()]
            alpha = min(1., elapsed / duration) if duration else 1.
            for side in self.sides:
                home = np.asarray(getattr(self.scene.spec, side + '_hand').home_q)
                measured = self._hands_at_start[side]
                q = dict(zip(G20_JOINT_NAMES, measured + alpha * (home - measured), strict=True))
                commands.append(hand_command(side, elapsed, {
                    finger: [q[name] for name in names] for finger, names in FINGER_JOINTS.items()
                }))
            self._end_target_sent = elapsed >= duration
            return commands

        arms = _measured(self.observation, 'arm')
        measured = np.asarray([arms[side] for side in self.sides], dtype=float)
        if self._settle_reference is None:
            self._settle_reference = measured.copy()
        if np.degrees(np.max(np.abs(measured - self._settle_reference))) > SETTLE_MOTION_DEG:
            self._settle_reference, self._settle_ns = measured.copy(), None
            return ()
        if self._settle_ns is None:
            self._settle_reference, self._settle_ns = measured.copy(), stamp
        if stamp - self._settle_ns >= self.library.settle_s * NS_PER_S:
            self._start_running(stamp, arms)
            return self._run_poll(stamp)
        return ()

    def _run_poll(self, stamp):
        self._drain_verdicts(stamp)
        if self._verdict_failed:
            self._finish(stamp)
            return ()
        elapsed = stamp - self.t0_ns
        now = Fraction(elapsed, NS_PER_S)
        seen = len(self.deliveries)
        fresh = self.revelation.visible(now)[seen:]
        self.controller.deliver(fresh, origin_s=0.0)
        for trial, cue in zip(self.reveal_order[seen:], fresh):
            cue_record = asdict(cue)
            self.deliveries.append(dict(id=trial.id, cue_id=cue.id, cue=cue_record,
                nominal_reveal_s=float(trial.reveal_time_exact), delivery_physics_tick=elapsed // TICK_NS,
                delivered_s=float(now), nominal_lead_s=trial.lead_L,
                delivered_lead_s=float(seconds(trial.t_c) - now), cue_poll_index=self.poll_index))
            self._emit('qte_reveal', stamp, trial_id=trial.id, level=trial.stratum[0],
                       episode=getattr(trial, 'episode', 1), **cue_record)
        while self.next_transition is not None and self.next_transition[0] <= now:
            _, kind, payload = self.next_transition
            self._emit(kind, stamp, **payload)
            self.next_transition = next(self.transitions, None)
        while self.verdict_count < len(self.decisions):
            trial = self.decisions[self.verdict_count]
            tick = math.ceil(trial.decision_time_exact * PHYSICS_HZ)
            cover = self.ledger.synced_through_ns
            if now < trial.decision_time_exact or cover is None or cover < self.t0_ns + tick * TICK_NS:
                break
            evidence = self.ledger.freeze(self.t0_ns, tick)
            neutral, options = self._score_inputs()
            future = self.executor.submit(
                _verdict, trial, tick, self.t0_ns, evidence, neutral, options, time.perf_counter_ns(),
            )
            self._pending_verdicts.append((trial.id, future))
            self.verdict_count += 1
        self._drain_verdicts(stamp)
        if self._verdict_failed or (elapsed >= self.final_tick * TICK_NS and self.verdict_count == len(self.decisions)):
            self._finish(stamp)
            return ()
        self.controller.observe(self.observation)
        commands = self.controller.poll(float(now))
        self.poll_index += 1
        return commands

    def poll(self, _now):
        if self.complete:
            return ()
        if self.phase == 'waiting' and self._plan is not None and self._plan.block is not None:
            return ()
        stamp = self.clock_ns()
        if self.ended_ns is not None:
            self._finish(stamp)
            return ()
        if self.phase != 'waiting':
            if cause := self._terminal_cause():
                self._abort(stamp, *cause)
                return ()
        if self.phase == 'running':
            return self._run_poll(stamp)

        reasons = self._waiting_reasons()
        if reasons:
            self._set_phase('waiting', reasons)
            return ()
        if self.phase == 'waiting':
            if self._plan_start():
                if self.schedule is None:
                    self._prepare_schedule()
                self._announce_ns = self.clock_ns()
                self._set_phase('announce')
            return ()
        if self.phase == 'announce':
            if stamp - self._announce_ns < ANNOUNCE_LEAD_S * NS_PER_S:
                return ()
            self._move_ns = stamp = self.clock_ns()
            self._end_target_sent = False
            self._settle_reference = self._settle_ns = None
            self._set_phase('to_start')
        return self._move_to_start(stamp)

    def drain_events(self):
        if self.controller is None:
            return []
        events = [dict(event, source='qte') for event in self.controller.source.drain_events()]
        for event in events:
            self.latest_events[event['channel']] = event
            self.health.receive(event['channel'])
        self.received_packets += len(events)
        return events

    def boundary(self):
        events = self.drain_events()
        return events, self.received_packets

    def status_fields(self):
        synced = self.ledger.synced_through_ns
        age = None if synced is None else (self.clock_ns() - synced) / TICK_NS
        return {'qte_real': dict(state=self.phase, reasons=self.reasons, t0_monotonic_ns=self.t0_ns,
                                 now_s=self._now_s(), ledger_synced_age_ms=age, device=self.device,
                                 start=self.start, aborted_reason=self.aborted_reason)}

    def _abort(self, stamp, reason, detail):
        self._mark_abort(stamp, reason, detail)
        self._finish(stamp)

    def _mark_abort(self, stamp, reason, detail):
        aborted_s = 0.0 if self.t0_ns is None else (stamp - self.t0_ns) / NS_PER_S
        self.aborted_reason = reason
        self.abort_interval = dict(start_sim_time_s=aborted_s, end_sim_time_s=None, reason=reason, detail=detail)
        self._set_phase('aborted', [reason])

    def _drain_verdicts(self, stamp, *, wait=False):
        while self._pending_verdicts:
            trial_id, future = self._pending_verdicts[0]
            if not wait and not future.done():
                return
            self._pending_verdicts.popleft()
            try:
                payload, timing = future.result()
            except Exception as error:
                if not self._verdict_failed:
                    detail = f'Verdict worker failed for {trial_id}: {type(error).__name__}: {error}'
                    self._mark_abort(stamp, 'session_failure', detail)
                self._verdict_failed = True
            else:
                self.verdict_timing.append(timing)
                if not self._verdict_failed:
                    self._emit('qte_verdict', stamp, **payload)

    def _platform_validity(self):
        stats = getattr(self.session, 'session_clock_stats', None)
        validity = stats.validity() if stats is not None else None
        offset = self._session_clock_offset()
        if validity is None or offset is None:
            return None
        intervals = []
        for interval in validity['invalid_intervals']:
            if interval.get('channel') not in (None, *self.parts):
                continue
            end = seconds(interval['end_sim_time_s']) - offset
            if end >= 0:
                start = max(0, seconds(interval['start_sim_time_s']) - offset)
                intervals.append(dict(interval, start_sim_time_s=float(start), end_sim_time_s=float(end)))
        status = 'invalid' if intervals else 'valid' if validity['status'] != 'unavailable' else 'unavailable'
        return dict(validity, run_id=self.output.name, status=status, invalid_intervals=intervals)

    def _score_inputs(self):
        neutral = None if self.device_declaration is None else self.device_declaration.get('stick_neutral')
        return deepcopy(neutral), dict(inventory=self.profile.available_channels, run_id=self.output.name,
            platform_declaration=self._platform_validity(), deliveries=deepcopy(self.deliveries),
            misoperation_exclusions=self.profile.misoperation_exclusions)

    def _finish(self, stamp, *, wait=False):
        if self.ended_ns is None:
            self.ended_ns = stamp
            self._final_inputs = self._score_inputs()
        self._drain_verdicts(stamp, wait=wait)
        if self._pending_verdicts:
            return
        if self._final_score is None:
            # Observe stops ingesting at ended_ns, so this job owns a frozen ledger.
            neutral, options = self._final_inputs
            if self.abort_interval is not None:
                validity = options['platform_declaration'] or {}
                intervals = [*validity.get('invalid_intervals', ()), self.abort_interval]
                options['platform_declaration'] = dict(
                    validity, run_id=self.output.name, status='invalid', invalid_intervals=intervals,
                )
            self._final_score = self.executor.submit(self._write_score, neutral, options)
        if not wait and not self._final_score.done():
            return
        try:
            self._final_score.result()
        except Exception as error:
            detail = f'Final score worker failed: {type(error).__name__}: {error}'
            self._mark_abort(stamp, 'session_failure', detail)
            raise RuntimeError(detail) from error
        if self.phase != 'aborted':
            self._set_phase('complete')
        self.complete = True
        self._emit('qte_complete', stamp)

    def _write_score(self, neutral, options):
        if self.controller is not None:
            self.controller.finish(self._now_s())
        if self.t0_ns is None:
            signals = np.full((self.final_tick + 1, len(CHANNELS)), np.nan)
            valid = np.zeros(self.final_tick + 1, dtype=bool)
        else:
            signals, valid = self.ledger.grid(self.t0_ns, self.final_tick)
        report = _score_grid(self.schedule.trials, self.final_tick, signals, valid, neutral, options)
        report.update(self.identity, identity=identity_label(self.identity), specification_version=QTE_SPEC_VERSION,
                      controller='free', device=self.device, device_declaration=self.device_declaration,
                      start=self.start, aborted_reason=self.aborted_reason)
        if self.device_declaration is None:
            report['device_declaration_reason'] = 'No declaration for the device VID/PID'
        if not report['void']:
            report.update(split=self.schedule.split, profile_id=self.schedule.profile_id)
            for outcome in report['trials'] + report['condition_counts']:
                outcome['condition']['start_pose'] = self.schedule.start_pose
        add_session_summary(report, self.schedule)
        self.ledger.save(self.output)
        ticks = np.arange(self.final_tick + 1, dtype=np.float64)
        np.save(self.output / 'signals.npy', np.column_stack((ticks * self.schedule.physics_dt, signals)))
        clock = dict(t0_monotonic_ns=self.t0_ns, clock_id='CLOCK_MONOTONIC',
                     first_state_ns=self.ledger.first_state_ns, synced_through_ns=self.ledger.synced_through_ns,
                     **self._session_clock_record())
        if self.t0_ns is None:
            clock['t0_reason'] = 'Session ended before the start pose settled'
        _save(self.output / 'os_clock.json', clock)
        _save(self.output / 'score.json', report)

    def close(self):
        try:
            if not self.complete and self.schedule is not None:
                stamp = self.clock_ns()
                if self.ended_ns is None:
                    self._mark_abort(stamp, 'session_failure', 'Session ended before QTE completed')
                self._finish(stamp, wait=True)
        finally:
            self.executor.shutdown(wait=True)

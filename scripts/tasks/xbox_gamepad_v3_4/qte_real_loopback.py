#!/usr/bin/env python3
"""Run the real QTE driver against a headless lockstep SAPIEN plant."""

import argparse
from bisect import bisect_left
from dataclasses import asdict
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np

from xbox_gamepad_physics.vdev import (
    ABS_RANGES, BUTTON_CODES, DEVICE_IDENTITY, NEUTRAL_REPORT, VirtualGamepadOutput,
)

from dexstation.backends.gamepad_signals import asset_declarations
from dexstation.contracts.takeover import FakeTakeover
from dexstation.control.joint_motion import load_profile
from dexstation.runtime.controller import (
    CollectionOptions, ControlGate, compose_options, load_control_limits, require_control_limits,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.decode import declared_controls, decode_values
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.os_stream import TICK_NS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import _stick_band, _trial_interval, score_trials
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import BUTTONS, STICKS
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import SIDES
from dexstation.task_plugins.xbox_gamepad_v3_4.qte_source import _load_free_library, validate_options
from dexstation.task_plugins.xbox_gamepad_v3_4.real_gamepad import EV_SYN, SYN_REPORT, GamepadReader, ScriptedDevice
from dexstation.task_plugins.xbox_gamepad_v3_4.real_qte import (
    NS_PER_S, RealQteDriver, threaded_verdict_executor,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.start_path import StartPathPlanner


T_BASE = NS_PER_S
OFFSET_DEG = np.array([15., 0., 0., -15., 0., 10., 0.])
TIMING_SECONDS = 60
POLL_LIMIT_NS = 16_700_000


def save(path, record):
    path.write_text(json.dumps(record, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def grid_tick(index, hz):
    return (1000 * index + hz - 1) // hz


def timing_summary(samples_ns):
    samples_ms = np.asarray(samples_ns) / TICK_NS
    p50, p99 = np.percentile(samples_ms, [50, 99])
    return dict(samples=len(samples_ms), p50_ms=float(p50), p99_ms=float(p99), max_ms=float(samples_ms.max()))


class CaptureSink:
    """Filter emitted reports to the changes a game sees through evdev."""

    def __init__(self, device, clock_ns):
        self.device, self.clock_ns = device, clock_ns
        self.previous = NEUTRAL_REPORT.events()

    def emit(self, report):
        stamp = self.clock_ns()
        current = report.events()
        changed = [(stamp, *event) for event, previous in zip(current, self.previous, strict=True)
                   if event != previous]
        self.previous = current
        if changed:
            self.device.push([*changed, (stamp, EV_SYN, SYN_REPORT, 0)])

    def close(self):
        pass


class LoopbackPad:
    """Use the asset's default scheduler and the task's reader in memory."""

    def __init__(self, clock_ns, ledger_path=None):
        identity = dict(asdict(DEVICE_IDENTITY), uniq='', driver='in_memory_vdev_loopback')
        device = ScriptedDevice(identity, {code for _, code in BUTTON_CODES}, ABS_RANGES)
        self.reader = GamepadReader(device, clock_ns, ledger_path=ledger_path)
        self.output = VirtualGamepadOutput(CaptureSink(device, clock_ns), clock_ns=clock_ns)

    def sample(self, state):
        self.output.submit(state)
        self.reader.read_pending()

    def snapshot(self):
        return self.reader.snapshot()

    def close(self):
        # Capture stops with the plant tick. The sink owns no kernel device.
        self.reader.close()


class Measurements:
    def __init__(self):
        self.arm_tick = self.hand_q = self.arm_q = None
        self.next_hand = 0
        self.arm_history = []
        self.control = {f'{side}_{part}': dict(state='following', reason=None)
                        for side in SIDES for part in ('arm', 'hand')}

    def sample(self, backend):
        tick = backend._ticks
        arm_due = tick % 20 == 0
        hand_due = tick == grid_tick(self.next_hand, 30)
        if arm_due or hand_due:
            robot = backend.observe().robot
            if arm_due:
                self.arm_q, self.arm_tick = robot.arm_q, tick
                self.arm_history.append([tick, *np.asarray(self.arm_q).reshape(-1)])
            if hand_due:
                self.hand_q = robot.hand_q
                self.next_hand += 1

    def observe(self, tick, snapshot):
        arm_q = self.arm_q if self.arm_tick is not None and tick - self.arm_tick <= 250 else None
        return SimpleNamespace(arm_q=arm_q, hand_q=self.hand_q, control=self.control, gamepad=snapshot)


class Journal:
    def __init__(self, task_events, gate_events):
        self.task_events, self.gate_events = task_events, gate_events
        self.limits = []

    def event(self, layer, kind, payload):
        entry = dict(layer=layer, kind=kind, payload=payload)
        stream = self.task_events if layer == 'task' else self.gate_events
        stream.write(json.dumps(entry, allow_nan=False) + '\n')
        if layer == 'workbench' and kind == 'limit':
            self.limits.append(payload)


def install_offset(backend, planner, output):
    checks = []
    accepted = False
    for offsets in (OFFSET_DEG, -OFFSET_DEG):
        home = np.asarray(backend.runtime_scene.spec.right_arm.home_q)
        backend.initialize_rollout(dict(right_arm=home + np.radians(offsets)))
        robot = backend.observe().robot
        arms, hands = (dict(zip(SIDES, state, strict=True)) for state in (robot.arm_q, robot.hand_q))
        plan = planner.plan(arms, hands)
        checks.append(dict(offset_deg=offsets.tolist(), measured_right_arm_rad=arms['right'].tolist(),
                           **plan.to_record()))
        if plan.block is None:
            accepted = True
            break
    save(output / 'offset-checks.json', checks)
    return accepted


def trial_status(report):
    rows = {row['condition']['id']: row['status'] for row in report.get('trials', ())}
    return rows | {row['id']: 'void' for row in report.get('void_trials', ())}


def predicted_observer_differences(trials, native, observed, contract, channels, neutral, exclusions):
    """Find changed decision evidence using samples before comparing verdicts."""
    b_native, xy_native = decode_values(native, contract)
    b_os, xy_os = decode_values(observed, contract)
    active = set(declared_controls(channels))
    radii_native = {name: np.hypot(*xy_native[name].T) for name in STICKS}
    radii_os = {name: np.hypot(*xy_os[name].T) for name in STICKS}
    result = {}
    for trial in trials:
        first, last = _trial_interval(trial)
        samples = slice(first, last + 1)
        changes = {}
        for i, name in enumerate(BUTTONS):
            if name in active and (name == trial.control or name not in exclusions):
                ticks = np.flatnonzero(b_native[samples, i] != b_os[samples, i])
                if len(ticks):
                    changes[name] = (ticks + first).tolist()
        name = trial.control
        if name in STICKS:
            band = [_stick_band(trial, xy[name][samples], radii[name][samples], neutral[name])[0]
                    for xy, radii in ((xy_native, radii_native), (xy_os, radii_os))]
            ticks = np.flatnonzero(band[0] != band[1])
            if len(ticks):
                changes[name] = (ticks + first).tolist()
        if changes:
            result[trial.id] = changes
    return result


def evaluate(driver, native, proof, observed_polls, journal, profile, baseline):
    output = driver.output
    traces = np.load(output / 'signals.npy')
    native = native[:len(traces)]
    after_start = driver.schedule.trials
    score = json.loads((output / 'score.json').read_text())
    declarations = driver.device_declaration
    neutral = declarations['stick_neutral']
    inventory = driver.profile.available_channels
    native_score = score_trials(native[:, 0], native[:, 1:], driver.device['contract'],
        after_start, neutral, inventory=inventory, recording_end=driver.schedule.end_s, run_id=output.name,
        native_clock=proof[:len(native)], physics_dt=driver.schedule.physics_dt, deliveries=driver.deliveries,
        misoperation_exclusions=driver.profile.misoperation_exclusions)
    save(output / 'native-score.json', native_score)
    sensitive = predicted_observer_differences(after_start, native[:, 1:], traces[:, 1:],
        driver.device['contract'], inventory, neutral, driver.profile.misoperation_exclusions)
    save(output / 'observer-difference-set.json', sensitive)
    native_status, os_status = trial_status(native_score), trial_status(score)
    status_changes = {trial.id: dict(native=native_status.get(trial.id), os=os_status.get(trial.id))
                      for trial in after_start if native_status.get(trial.id) != os_status.get(trial.id)}

    delivery_checks = []
    trial_by_id = {trial.id: trial for trial in after_start}
    for record in driver.deliveries:
        reveal_ns = trial_by_id[record['id']].reveal_time_exact * NS_PER_S
        expected = observed_polls[bisect_left(observed_polls, reveal_ns)]
        actual = round(record['delivered_s'] * NS_PER_S)
        delay = (actual - float(reveal_ns)) / NS_PER_S
        delivery_checks.append(dict(id=record['id'], first_poll_ns=expected, delivered_ns=actual,
                                    delay_s=delay, ok=expected == actual and 0 <= delay <= 1 / 60 + 1e-9))
    save(output / 'delivery-checks.json', delivery_checks)
    baseline_score = json.loads((baseline / 'score.json').read_text())
    baseline_status = trial_status(baseline_score)
    baseline_signals = np.load(baseline / 'signals.npy')
    common = min(len(baseline_signals), len(native))
    differences = np.flatnonzero(np.any(native[:common, 1:] != baseline_signals[:common, 1:], axis=1))
    diverged = next((trial for trial in after_start if os_status.get(trial.id) != baseline_status.get(trial.id)), None)

    residual = driver.start['settle_residual_deg']
    max_residual = max(abs(value) for side in residual.values() for value in side)
    settle_elapsed_s = (driver.t0_ns - driver._settle_ns) / NS_PER_S
    gates = {
        'P3a': len(delivery_checks) == len(after_start) and all(row['ok'] for row in delivery_checks),
        'P3b': not journal.limits,
        'P3c': all(trial_id in sensitive for trial_id in status_changes),
        'P3d': (output / 'schedule.json').read_bytes() == (baseline / 'schedule.json').read_bytes(),
    }
    reached_home = max_residual <= profile['arm']['deadband_deg']
    if (output / 'offset-checks.json').exists():
        gates['P3e'] = (driver.start['check'] == 'clear' and reached_home
                        and settle_elapsed_s >= driver.library.settle_s
                        and all(gates[name] for name in ('P3a', 'P3b', 'P3c')))
    return dict(gates=gates, gate_limits=len(journal.limits), observer_status_changes=status_changes,
                outside_difference_set=sorted(set(status_changes) - sensitive.keys()),
                max_delivery_delay_s=max((row['delay_s'] for row in delivery_checks), default=None),
                settle_elapsed_s=settle_elapsed_s, max_settle_residual_deg=max_residual,
                os_satisfied=sum(status == 'satisfied' for status in os_status.values()),
                native_satisfied=sum(status == 'satisfied' for status in native_status.values()),
                simulation_satisfied=sum(status == 'satisfied' for status in baseline_status.values()),
                first_native_signal_divergence_s=None if not len(differences) else int(differences[0]) / 1000,
                first_verdict_divergence=None if diverged is None else
                dict(id=diverged.id, decision_s=diverged.decision_point))


def run(args):
    from dexstation.backends.sapien_physics import CollectionSapienBackend

    output = args.output
    output.mkdir(parents=True, exist_ok=False)
    options = CollectionOptions(backend='sapien', source='qte', output=output, duration=None,
                                workbench='ar5_08_g20_bench_bimanual', task='xbox_gamepad_v3_4',
                                seed=1, clock='lockstep', task_options={'controller': 'free'})
    validate_options(options)
    scene = compose_options(options)
    profile = load_profile('station')
    limits, status = load_control_limits(scene)
    require_control_limits(status)
    library = _load_free_library()
    planner = StartPathPlanner(scene, tuple(library.sides))
    backend = CollectionSapienBackend(scene, render=False, work_dir=output / 'physics',
                                      motion_profile=profile, environment_collisions=True, gamepad_collisions=True)
    try:
        backend.reset()
        if args.start == 'offset' and not install_offset(backend, planner, output):
            result = dict(gates={'P3e': False}, failure='Both specified start lines were blocked')
            save(output / 'loopback.json', result)
            return result
        with (output / 'task-events.jsonl').open('w', encoding='utf-8') as task_events, \
             (output / 'gate-events.jsonl').open('w', encoding='utf-8') as gate_events, \
             (output / 'gate-control.jsonl').open('w', encoding='utf-8') as control_log:
            journal = Journal(task_events, gate_events)
            session = SimpleNamespace(output=output, writer=journal, control_log=control_log,
                                      meta={'monotonic_origin_ns': T_BASE})
            gate = ControlGate(scene, backend, session, limits, FakeTakeover())
            backend.control_gate = gate
            backend.motion.admission = gate.admit_targets
            return exercise(args, options, scene, backend, session, library, planner, profile)
    finally:
        backend.close()


def exercise(args, options, scene, backend, session, library, planner, profile):
    output = args.output
    clock = lambda: T_BASE + backend._ticks * TICK_NS
    asset = asset_declarations(backend.gamepad)
    neutral = {'ls': asset['stick_neutral']['left_x'], 'rs': asset['stick_neutral']['right_x']}
    pad = LoopbackPad(clock, output / 'raw-evdev.jsonl')
    executor = threaded_verdict_executor() if args.threaded_timing else None
    driver = RealQteDriver(options, scene, library=library, clock_ns=clock,
                           lookup_device=lambda *_: dict(stick_neutral=neutral, source='SAPIEN gamepad asset'),
                           plan_path=lambda _, sides, arms, hands: planner.plan(arms, hands),
                           executor=executor)
    driver.attach_session(session)
    measured = Measurements()
    placements, observations, polls, timing, native_rows, native_clock = [], [], [], [], [], []
    phase, poll_index, native_origin = None, 0, None
    maybe_failure = None
    timing_finished = False
    try:
        while True:
            tick = backend._ticks
            state = backend.gamepad.gamepad_state()
            pad.sample(state)
            measured.sample(backend)
            if tick == grid_tick(poll_index, 60):
                observation = measured.observe(tick, pad.snapshot())
                before = time.perf_counter_ns()
                driver.observe(observation)
                commands = driver.poll(0.)
                compute_ns = time.perf_counter_ns() - before
                backend.apply(commands)
                if phase != driver.phase:
                    phase = driver.phase
                    observations.append(dict(tick=tick, monotonic_ns=clock(), state=phase, reasons=driver.reasons))
                if phase == 'waiting':
                    maybe_failure = dict(gates={'P3e' if args.start == 'offset' else 'startup': False},
                                         failure='QTE start is blocked', status=driver.status_fields()['qte_real'])
                    break
                if driver.t0_ns is not None:
                    qte_ns = clock() - driver.t0_ns
                    polls.append(qte_ns)
                    if args.threaded_timing or (args.timing and qte_ns <= TIMING_SECONDS * NS_PER_S):
                        timing.append((qte_ns, compute_ns))
                if commands and phase == 'to_start':
                    placements.append(dict(tick=tick, commands=[asdict(command) for command in commands]))
                driver.drain_events()
                poll_index += 1
            if driver.t0_ns is not None:
                if native_origin is None:
                    native_origin = backend._requested_time
                elapsed_tick = (clock() - driver.t0_ns) // TICK_NS
                native_rows.append([elapsed_tick * .001, *state.values])
                native_clock.append([elapsed_tick, tick - (driver.t0_ns - T_BASE) // TICK_NS,
                                     float(backend._requested_time - native_origin)])
            timing_finished = bool(args.timing and native_rows and native_rows[-1][0] >= TIMING_SECONDS)
            if driver.complete or timing_finished:
                break
            backend.step(.001)
    finally:
        driver.close()
        pad.close()

    np.save(output / 'native-signals.npy', np.asarray(native_rows))
    np.save(output / 'native-clock.npy', np.asarray(native_clock))
    np.save(output / 'arm-samples.npy', np.asarray(measured.arm_history))
    np.save(output / 'polls-ns.npy', np.asarray(polls, dtype=np.int64))
    save(output / 'state-transitions.json', observations)
    save(output / 'start-commands.json', placements)
    save(output / 'deliveries.json', driver.deliveries)
    if maybe_failure:
        result = maybe_failure
    elif driver.aborted_reason and not timing_finished:
        result = dict(gates={'source_complete': False}, failure=driver.aborted_reason)
    elif args.timing:
        samples = np.asarray(timing, dtype=np.int64)
        np.save(output / 'timing-ns.npy', samples)
        result = timing_summary(samples[:, 1])
    else:
        result = evaluate(driver, np.asarray(native_rows), np.asarray(native_clock), polls,
                          session.writer, profile, args.sim_regression)
        if args.threaded_timing:
            samples = np.asarray(timing, dtype=np.int64)
            latencies = [verdict['latency_ns'] for verdict in driver.verdict_timing]
            np.save(output / 'timing-ns.npy', samples)
            save(output / 'verdict-timing.json', driver.verdict_timing)
            slow = samples[samples[:, 1] >= POLL_LIMIT_NS]
            result['gates']['G8b'] = not len(slow) and len(latencies) == len(driver.schedule.trials)
            result.update(poll_timing=timing_summary(samples[:, 1]), verdict_latency=timing_summary(latencies),
                          polls_at_or_over_period=slow.tolist())
    save(output / 'loopback.json', result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--start', choices=('home', 'offset'), default='home')
    parser.add_argument('--sim-regression', type=Path, help='Simulation regression session directory')
    timing = parser.add_mutually_exclusive_group()
    timing.add_argument('--timing', action='store_true', help='Time the first 60 QTE seconds of the home run')
    timing.add_argument('--threaded-timing', action='store_true', help='Time every poll of the threaded QTE session')
    args = parser.parse_args()
    if args.timing and args.start != 'home':
        parser.error('--timing requires --start home')
    if not args.timing and args.sim_regression is None:
        parser.error('full loopback requires --sim-regression')
    result = run(args)
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if all(result.get('gates', {}).values()) else 1


if __name__ == '__main__':
    sys.exit(main())

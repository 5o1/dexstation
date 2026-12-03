import json

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.os_stream import GamepadLedger, TICK_NS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import score_trials
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial


def snapshot(events, cover, gaps=(), *, values=None, valid=True):
    return dict(events=events, synced_through_ns=cover, gaps=gaps, valid=valid,
                values=[0.] * len(CHANNELS) if values is None else values)


@pytest.mark.parametrize('initial_seq', [0, 1])
def test_grid_uses_sequence_order_at_inclusive_tick_boundaries(tmp_path, initial_seq):
    ms = TICK_NS
    ledger = GamepadLedger()
    events = [(1, ms, 0, .25), (2, 2 * ms, 0, .5), (3, 2 * ms, 0, .75),
              (4, int(2.5 * ms), 0, 1.), (5, 5 * ms, 0, .1), (6, 4 * ms, 0, .2)]
    events = [(seq + initial_seq - 1, stamp, index, value) for seq, stamp, index, value in events]
    gaps = [dict(from_ns=3 * ms, to_ns=4 * ms, reason='syn_dropped'),
            dict(from_ns=6 * ms, to_ns=None, reason='device_lost')]
    ledger.ingest(snapshot(events[:3], 2 * ms, [dict(gaps[0], to_ns=None)]))
    tail = snapshot(events[1:], 7 * ms, gaps)
    ledger.ingest(tail)
    ledger.ingest(tail)

    values, valid = ledger.grid(0, 8)
    assert values[:, 0].tolist() == [0., .25, .75, 1., .2, .2, .2, .2, .2]
    assert valid.tolist() == [False, True, True, False, False, True, False, False, False]
    assert values.dtype == np.float64 and valid.dtype == np.bool_
    ledger.save(tmp_path)
    evidence = np.load(tmp_path / 'gamepad_events.npy')
    assert evidence.tolist() == events
    assert evidence.dtype.names == ('seq', 'mono_ns', 'channel', 'value')
    assert json.loads((tmp_path / 'gamepad_gaps.json').read_text()) == gaps


def test_missing_tail_requires_a_new_full_snapshot(tmp_path):
    ms = TICK_NS
    ledger = GamepadLedger()
    ledger.ingest(snapshot([(1, 0, 0, .25)], 2 * ms))
    ledger.ingest(snapshot([(4, 4 * ms, 1, 1.)], 4 * ms, valid=False))
    assert ledger.grid(0, 5)[1].tolist() == [True, True, False, False, False, False]
    recovered = [.75, 1.] + [0.] * 30
    ledger.ingest(snapshot([(4, 4 * ms, 1, 1.)], 5 * ms, values=recovered))
    ledger.ingest(snapshot([(4, 4 * ms, 1, 1.)], 7 * ms, values=recovered))
    signals, valid = ledger.grid(0, 8)
    assert valid.tolist() == [True, True, False, False, False, False, True, True, False]
    np.testing.assert_array_equal(signals[6, :2], [.75, 1.])
    ledger.save(tmp_path)
    assert json.loads((tmp_path / 'gamepad_gaps.json').read_text()) == [
        dict(from_ns=2 * ms, to_ns=5 * ms, reason='ledger_seq_gap', resume_values=recovered)
    ]


def test_frozen_grid_isolated_from_later_edges_growth_and_gap_closure():
    ledger = GamepadLedger()
    ms = TICK_NS
    gap = dict(from_ns=2 * ms, to_ns=None, reason='syn_dropped')
    ledger.ingest(snapshot([(1, 0, 0, .25), (2, ms, 0, .5), (3, 4 * ms, 0, .75)], 4 * ms, [gap]))
    old = ledger.freeze(0, 3)

    # Delayed tail delivery and a gap closure would change the old grid if it
    # shared writable data or coverage with the control thread.
    events = [(4, 2 * ms, 0, 1.)] + [(i, i * ms, 0, .1) for i in range(5, 100)]
    ledger.ingest(snapshot(events, 100 * ms, [dict(gap, to_ns=2 * ms)]))
    signals, valid = old.grid(0, 3)
    assert signals[:, 0].tolist() == [.25, .5, .5, .5]
    assert valid.tolist() == [True, True, False, False]
    assert ledger.grid(0, 3)[0][:, 0].tolist() == [.25, .5, 1., 1.]
    assert ledger.grid(0, 3)[1].tolist() == [True, True, False, True]
    assert not old.channels[0][0].flags.writeable
    assert not old.channels[0][1].flags.writeable


def traces():
    ticks = np.arange(801)
    times = ticks / 1000
    signals = np.zeros((len(ticks), 32))
    signals[100:134, 6] = 1
    signals[350:384, 6] = 1
    trials = [
        QteTrial('first', 'a', 'press_n', .1, .1, n=1),
        QteTrial('second', 'a', 'press_n', .35, .1, n=1),
        QteTrial('stick', 'ls', 'hold_t', .6, .1, t=.05, target_r=.75,
                 target_theta_rad=0, eps_theta_rad=.1),
    ]
    native = np.column_stack((ticks, ticks, times))
    return times, signals, trials, native


def test_os_and_native_match_at_identical_inputs():
    times, signals, trials, native = traces()
    valid = np.ones(len(times), dtype=bool)
    args = times, signals, SDL3_LAYOUT_V2_ID, trials[:1], .02
    original = score_trials(*args, inventory=CHANNELS, native_clock=native, physics_dt=.001)
    observed = score_trials(*args, inventory=CHANNELS,
                            os_stream=dict(valid=valid, observer='os_input_stream'))
    assert observed.pop('observer') == 'os_input_stream'
    assert observed == original
    assert observed['trials'][0]['status'] == 'satisfied'
    with pytest.raises(ValueError, match='conflicts'):
        score_trials(*args, inventory=CHANNELS, native_clock=native,
                     os_stream=dict(valid=valid, observer='os_input_stream'))


def test_void_only_trials_with_missing_os_evidence_or_undeclared_neutral():
    times, signals, trials, _ = traces()
    valid = np.ones(len(times), dtype=bool)
    valid[101] = False
    result = score_trials(times, signals, SDL3_LAYOUT_V2_ID, trials, None, inventory=CHANNELS,
                          os_stream=dict(valid=valid, observer='os_input_stream'))
    assert [r['condition']['id'] for r in result['trials']] == ['second']
    assert result['trials'][0]['status'] == 'satisfied'
    assert result['void_trials'] == [
        dict(id='first', reasons=['os_stream_gap']),
        dict(id='stick', reasons=['stick_neutral_undeclared']),
    ]


@pytest.mark.parametrize('reason', ['part_halted', 'part_error', 'measured_stale', 'watchdog_stop', 'gamepad_lost'])
def test_open_platform_break_voids_future_trials(reason):
    times, signals, trials, _ = traces()
    declaration = dict(run_id='run', invalid_intervals=[
        dict(start_sim_time_s=.31, end_sim_time_s=None, reason=reason),
    ])
    result = score_trials(times, signals, SDL3_LAYOUT_V2_ID, trials, .02, inventory=CHANNELS,
                          run_id='run', platform_declaration=declaration,
                          os_stream=dict(valid=np.ones(len(times), bool), observer='os_input_stream'))
    assert [r['condition']['id'] for r in result['trials']] == ['first']
    assert [r['reasons'] for r in result['void_trials']] == [[reason], [reason]]

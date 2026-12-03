import errno
import json
import random
import subprocess
import sys
from dataclasses import asdict

import pytest
from xbox_gamepad_physics.state import GamepadState
from xbox_gamepad_physics.vdev import report

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.real_gamepad import (
    EV_ABS, EV_KEY, EV_SYN, SYN_DROPPED, SYN_REPORT, Decoder, GamepadReader,
    ScriptedDevice, device_declaration,
)

MS = 1_000_000
IDENTITY = dict(asdict(report.DEVICE_IDENTITY), uniq='')
KEYS = {code for _, code in report.BUTTON_CODES}


def frame(stamp, *events):
    return [(stamp, *event) for event in events] + [(stamp, EV_SYN, SYN_REPORT, 0)]


def test_pack_state_round_trip():
    rand = random.Random(1708)
    decoder = Decoder(IDENTITY, KEYS, report.ABS_RANGES)
    decoder.state(0, set(), dict.fromkeys(report.ABS_CODES, 0))
    previous = {}
    for tick in range(1, 2001):
        values = [rand.uniform(-1, 1) for _ in range(4)]
        values += [rand.random() for _ in range(2)]
        values += [float(rand.randrange(2)) for _ in range(15)] + [0.] * 11
        mask = decoder.available_mask
        state = GamepadState(values, mask, mask, 0)
        packed = report.pack_state(state).events()
        changes = [(ty, co, v) for ty, co, v in packed if previous.get((ty, co)) != v]
        previous = {(ty, co): v for ty, co, v in packed}
        for raw in frame(tick * MS, *changes):
            assert not decoder.consume(raw)
        expected = list(values)
        for i, x in enumerate(values[:4]):
            scale = 32767 if x >= 0 else 32768
            expected[i] = round(scale * x) / scale
        expected[4:6] = [round(255 * x) / 255 for x in values[4:6]]
        for first, second in ((17, 18), (19, 20)):
            if expected[first] == expected[second] == 1:
                expected[first] = expected[second] = 0.
        assert decoder.values == expected


@pytest.mark.parametrize('maximum', [255, 1023])
def test_capabilities_and_xpad_button_order(maximum):
    decoder = Decoder(IDENTITY, {report.BTN_SOUTH, *range(0x2C0, 0x2C4)},
                      {report.ABS_Z: report.AbsRange(0, maximum)})
    decoder.state(0, set(), {report.ABS_Z: 0})
    assert decoder.device['available_channels'] == [
        'left_trigger', 'south', 'dpad_up', 'dpad_down', 'dpad_left', 'dpad_right',
    ]
    for code, name in enumerate(('dpad_left', 'dpad_right', 'dpad_up', 'dpad_down'), 0x2C0):
        for raw in frame(code * MS, (EV_KEY, code, 1), (EV_ABS, report.ABS_Z, 180)):
            decoder.consume(raw)
        assert decoder.values[CHANNELS.index(name)] == 1.
        assert decoder.values[4] == 180 / maximum
        for raw in frame(code * MS, (EV_KEY, code, 0)):
            decoder.consume(raw)
        assert decoder.values[CHANNELS.index(name)] == 0.


def test_syn_dropped_resync_ledger_and_device_lost(tmp_path):
    now = [0]
    path = tmp_path / 'raw.jsonl'
    device = ScriptedDevice(IDENTITY, KEYS, report.ABS_RANGES)
    reader = GamepadReader(device, lambda: now[0], ledger_path=path)
    try:
        now[0] = MS
        reader.read_pending()
        initial = reader.snapshot()
        assert initial == reader.snapshot()
        assert set(initial) == {'values', 'available_mask', 'valid', 'synced_through_ns',
                                'events', 'gaps', 'device'}
        assert initial['synced_through_ns'] == 0
        device.keys = {report.BTN_EAST}
        dropped = [(2 * MS, EV_SYN, SYN_DROPPED, 0)]
        device.push(dropped)
        now[0] = 3 * MS
        reader.read_pending()
        assert not reader.snapshot()['valid']
        ignored = frame(4 * MS, (EV_KEY, report.BTN_SOUTH, 1))
        device.push(ignored)
        now[0] = 5 * MS
        reader.read_pending()
        recovered = reader.snapshot()
        assert recovered['gaps'] == [dict(from_ns=2 * MS, to_ns=5 * MS, reason='syn_dropped')]
        assert recovered['events'][len(initial['events']):] == [[33, 5 * MS, 7, 1.]]
        assert recovered['valid']
        assert recovered['values'][6:8] == [0., 1.]
        recovered['events'][-1][-1] = 3
        assert reader.snapshot()['events'][-1][-1] == 1.
        assert [json.loads(line) for line in path.read_text().splitlines()] == [
            list(event) for event in dropped + ignored
        ]

        device.push(errno.ENODEV)
        now[0] = 6 * MS
        reader.read_pending()
        lost = reader.snapshot()
        assert not lost['valid']
        assert lost['gaps'][-1] == dict(from_ns=6 * MS, to_ns=None, reason='device_lost')
        device.push(frame(7 * MS, (EV_KEY, report.BTN_EAST, 0)))
        reader.read_pending()
        assert reader.snapshot() == lost
    finally:
        reader.close()
    assert device.closed


def test_out_of_range_recovery_and_ring_tail():
    decoder = Decoder(IDENTITY, KEYS, report.ABS_RANGES)
    decoder.state(0, set(), dict.fromkeys(report.ABS_CODES, 0))
    for raw in frame(MS, (EV_ABS, report.ABS_X, 40000), (EV_ABS, report.ABS_X, 1)):
        decoder.consume(raw)
    assert not decoder.snapshot()['valid']
    assert decoder.snapshot()['values'][0] == 0
    for raw in frame(2 * MS, (EV_ABS, report.ABS_X, 32767)):
        decoder.consume(raw)
    assert decoder.snapshot()['valid']
    assert decoder.snapshot()['gaps'] == [dict(from_ns=MS, to_ns=2 * MS, reason='out_of_range')]

    seen = {}
    for tick in range(3, 2501):
        for raw in frame(tick * MS, (EV_KEY, report.BTN_SOUTH, tick % 2)):
            decoder.consume(raw)
        if tick % 50 == 0:
            seen.update((event[0], event) for event in decoder.snapshot()['events'])
    tail = decoder.snapshot()['events']
    assert tail[0][1] == 500 * MS
    assert [e[0] for e in tail] == list(range(tail[0][0], tail[-1][0] + 1))
    assert len(seen) == 33 + 2498


def test_clock_ioctl_failure_stays_unsynced():
    device = ScriptedDevice(IDENTITY, KEYS, report.ABS_RANGES, clock_error=OSError(errno.EINVAL, 'clock'))
    reader = GamepadReader(device, lambda: MS).start()
    try:
        snapshot = reader.snapshot()
        assert snapshot['synced_through_ns'] is None
        assert snapshot['gaps'] == [dict(from_ns=MS, to_ns=None, reason='not_synced')]
        assert not snapshot['valid']
    finally:
        reader.close()
    assert device.closed


def test_device_declaration():
    assert device_declaration(0x045E, 0x02EA)['stick_neutral'] is None
    assert device_declaration(0x045E, 0x028E) is None


def test_task_channel_registration_is_lazy():
    subprocess.run([sys.executable, '-B', '-c', """
import sys
from dexstation.backends.channel_types import channel_type
from dexstation.contracts.versions import GAMEPAD_CHANNEL_KIND
from dexstation.task_plugins.xbox_gamepad_v3_4 import gamepad_types
assert channel_type(GAMEPAD_CHANNEL_KIND).real_reader is gamepad_types.real_reader
assert not any(name == 'xbox_gamepad_physics' or name.startswith('xbox_gamepad_physics.')
               for name in sys.modules)
"""], check=True)

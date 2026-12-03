"""Read SYN-framed Linux gamepad input without an evdev dependency."""

import copy
import errno
import fcntl
import json
import os
import select
import struct
import threading
from collections import deque
from dataclasses import asdict
from pathlib import Path
from typing import Protocol

from xbox_gamepad_physics.vdev import report

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID

from .benchmark.inventory import CHANNELS

EV_SYN, SYN_REPORT, SYN_DROPPED = 0, 0, 3
EV_KEY, EV_ABS = report.EV_KEY, report.EV_ABS
# evdev_events gets the input timestamp and queues it to clients in the same
# call. Leave 1 ms for that dispatch to finish before treating EAGAIN as coverage.
# https://github.com/torvalds/linux/blob/v6.8/drivers/input/evdev.c
SYNC_GUARD_NS = 1_000_000
TAIL_NS = 2_000_000_000
INPUT_EVENT = struct.Struct('llHHi')
ABSINFO = struct.Struct('iiiiii')
INPUT_ID = struct.Struct('HHHH')
KEY_BYTES, ABS_BYTES = 96, 8
CLOCK_MONOTONIC = 1

_AXES = {
    report.ABS_X: 'left_x', report.ABS_Y: 'left_y', report.ABS_Z: 'left_trigger',
    report.ABS_RX: 'right_x', report.ABS_RY: 'right_y', report.ABS_RZ: 'right_trigger',
}
_HATS = {
    report.ABS_HAT0X: ('dpad_left', 'dpad_right'),
    report.ABS_HAT0Y: ('dpad_up', 'dpad_down'),
}
# xpad_btn_pad and xpad360_process_packet use left, right, up, down.
# https://github.com/torvalds/linux/blob/v6.8/drivers/input/joystick/xpad.c#L388-L393
_HAPPY = dict(zip(('dpad_left', 'dpad_right', 'dpad_up', 'dpad_down'), range(0x2C0, 0x2C4)))
RawEvent = tuple[int, int, int, int]


def _ioc(direction, number, size):
    # Linux input requests and generic _IOC field layout.
    # https://github.com/torvalds/linux/blob/v6.8/include/uapi/linux/input.h
    # https://github.com/torvalds/linux/blob/v6.8/include/uapi/asm-generic/ioctl.h
    return (direction << 30) | (size << 16) | (ord('E') << 8) | number


def _set_bits(data):
    return {8 * i + bit for i, byte in enumerate(data) for bit in range(8) if byte & (1 << bit)}


class DeviceSource(Protocol):
    """The device operations needed to establish and maintain input evidence."""

    def set_clock(self): ...
    def describe(self) -> tuple[dict, set[int], dict[int, report.AbsRange]]: ...
    def state(self) -> tuple[set[int], dict[int, int]]: ...
    def read(self) -> list[RawEvent]: ...
    def wait(self, timeout_s: float): ...
    def close(self): ...


class EvdevDevice:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)

    def _read_ioctl(self, number, size):
        data = bytearray(size)
        fcntl.ioctl(self.fd, _ioc(2, number, size), data)
        return data

    def set_clock(self):
        fcntl.ioctl(self.fd, _ioc(1, 0xA0, 4), struct.pack('i', CLOCK_MONOTONIC))

    def _text(self, number):
        data = self._read_ioctl(number, 256)
        return data.split(b'\0', 1)[0].decode(errors='replace')

    def _abs(self, code):
        return ABSINFO.unpack(self._read_ioctl(0x40 + code, ABSINFO.size))

    def describe(self):
        fields = ('bustype', 'vendor', 'product', 'version')
        identity = dict(zip(fields, INPUT_ID.unpack(self._read_ioctl(0x02, INPUT_ID.size))))
        identity['name'] = self._text(0x06)
        try:
            identity['uniq'] = self._text(0x08)
        except OSError as exc:
            if exc.errno != errno.ENOENT:
                raise
            identity['uniq'] = ''
        keys = _set_bits(self._read_ioctl(0x20 + EV_KEY, KEY_BYTES))
        self.axes = _set_bits(self._read_ioctl(0x20 + EV_ABS, ABS_BYTES))
        return identity, keys, {code: report.AbsRange(*self._abs(code)[1:]) for code in sorted(self.axes)}

    def state(self):
        keys = _set_bits(self._read_ioctl(0x18, KEY_BYTES))
        return keys, {code: self._abs(code)[0] for code in sorted(self.axes)}

    def read(self):
        data = os.read(self.fd, INPUT_EVENT.size * 256)
        if not data:
            raise OSError(errno.ENODEV, os.strerror(errno.ENODEV))
        return [
            (seconds * 1_000_000_000 + micros * 1000, kind, code, value)
            for seconds, micros, kind, code, value in INPUT_EVENT.iter_unpack(data)
        ]

    def wait(self, timeout_s):
        select.select([self.fd], [], [], timeout_s)

    def close(self):
        os.close(self.fd)


class ScriptedDevice:
    """In-memory device with explicit ioctl state and queued read results."""

    def __init__(self, identity, key_codes, absinfo, *, keys=(), axes=None, reads=(), clock_error=None):
        self.identity = dict(identity)
        self.key_codes = set(key_codes)
        self.absinfo = dict(absinfo)
        self.keys = set(keys)
        self.axes = {code: max(info.minimum, 0) for code, info in absinfo.items()} if axes is None else dict(axes)
        self.reads = deque(reads)
        self.clock_error = clock_error
        self.closed = False
        self._ready = threading.Event()

    def push(self, result):
        self.reads.append(result)
        self._ready.set()

    def set_clock(self):
        if self.clock_error is not None:
            raise self.clock_error

    def describe(self):
        return self.identity, self.key_codes, self.absinfo

    def state(self):
        return set(self.keys), dict(self.axes)

    def read(self):
        self._ready.clear()
        result = self.reads.popleft() if self.reads else errno.EAGAIN
        if isinstance(result, int):
            raise OSError(result, os.strerror(result))
        return result

    def wait(self, timeout_s):
        if not self.reads:
            self._ready.wait(timeout_s)

    def close(self):
        self.closed = True


class Decoder:
    """Commit channel changes at report boundaries and retain a timed tail."""

    def __init__(self, identity, key_codes, absinfo):
        self.absinfo = absinfo
        # Prefer hats where xpad exposes both encodings for one axis.
        hat_names = {name for code, names in _HATS.items() if code in absinfo for name in names}
        buttons = [*report.BUTTON_CODES, *((n, c) for n, c in _HAPPY.items() if n not in hat_names)]
        self.buttons = {code: CHANNELS.index(name) for name, code in buttons if code in key_codes}
        self.axes = {code: CHANNELS.index(name) for code, name in _AXES.items() if code in absinfo}
        self.hats = {
            code: tuple(CHANNELS.index(name) for name in names)
            for code, names in _HATS.items() if code in absinfo
        }
        indices = set(self.buttons.values()) | set(self.axes.values())
        indices.update(i for pair in self.hats.values() for i in pair)
        self.available_mask = tuple(i in indices for i in range(len(CHANNELS)))
        self.device = dict(identity, absinfo={code: asdict(info) for code, info in absinfo.items()},
                           contract=SDL3_LAYOUT_V2_ID,
                           available_channels=[CHANNELS[i] for i in sorted(indices)])
        self.values = [0.0] * len(CHANNELS)
        self.events = deque()
        self.gaps = []
        self.synced_through_ns = None
        self._seq = 0
        self._state_ns = None
        self._checkpoint_ns = None
        self._pending = []
        self._drop = None
        self._range_gap = None
        self.unknown_events = 0

    def gap(self, stamp, reason):
        gap = dict(from_ns=stamp, to_ns=None, reason=reason)
        self.gaps.append(gap)
        return gap

    def _in_range(self, code, value):
        info = self.absinfo[code]
        return info.minimum <= value <= info.maximum

    def _commit(self, stamp, bad_range):
        if bad_range:
            if self._range_gap is None:
                self._range_gap = self.gap(stamp, 'out_of_range')
            return
        if self._range_gap is not None:
            self._range_gap['to_ns'] = stamp
            self._range_gap = None

        values = [0.0] * len(CHANNELS)
        for code, index in self.buttons.items():
            values[index] = float(code in self._keys)
        for code, index in self.axes.items():
            value = self._abs[code]
            info = self.absinfo[code]
            if info.minimum < 0:
                values[index] = value / (info.maximum if value > 0 else -info.minimum)
            elif info.maximum > info.minimum:
                values[index] = (value - info.minimum) / (info.maximum - info.minimum)
        for code, (negative, positive) in self.hats.items():
            values[negative] = float(self._abs[code] < 0)
            values[positive] = float(self._abs[code] > 0)

        for index, value in enumerate(values):
            if self._state_ns is None or value != self.values[index]:
                self._seq += 1
                self.events.append((self._seq, stamp, index, value))
        self.values = values
        self._state_ns = stamp
        while len(self.events) > 1 and self.events[0][1] < stamp - TAIL_NS:
            self.events.popleft()

    def state(self, stamp, keys, axes):
        """Install a full state from the initial or resynchronization ioctls."""
        self._checkpoint_ns = stamp
        self._keys, self._abs = set(keys), dict(axes)
        self._commit(stamp, any(not self._in_range(code, v) for code, v in axes.items()))
        if self._drop is not None:
            self._drop['to_ns'] = stamp
            self._drop = None

    def consume(self, raw: RawEvent) -> bool:
        """Return true when the caller must obtain a fresh ioctl state."""
        stamp, kind, code, value = raw
        if kind == EV_SYN and code == SYN_DROPPED:
            # https://github.com/torvalds/linux/blob/v6.8/Documentation/input/event-codes.rst#syn_dropped
            self._pending.clear()
            if self._drop is None:
                self._drop = self.gap(stamp, 'syn_dropped')
            return False
        if kind == EV_SYN and code == SYN_REPORT:
            if self._drop is not None:
                return True
            # Queued reports can predate the state already captured by ioctl.
            if self._checkpoint_ns is not None and stamp < self._checkpoint_ns:
                self._pending.clear()
                return False
            bad_range = False
            for event_type, event_code, event_value in self._pending:
                if event_type == EV_KEY and event_value in (0, 1):
                    (self._keys.add if event_value else self._keys.discard)(event_code)
                elif event_type == EV_ABS:
                    self._abs[event_code] = event_value
                    bad_range |= not self._in_range(event_code, event_value)
            self._pending.clear()
            bad_range |= any(not self._in_range(c, v) for c, v in self._abs.items())
            self._commit(stamp, bad_range)
        elif self._drop is None:
            if (kind == EV_KEY and code in self.buttons) or (kind == EV_ABS and code in self.absinfo):
                self._pending.append((kind, code, value))
            elif kind in (EV_KEY, EV_ABS):
                self.unknown_events += 1
        return False

    def snapshot(self):
        return dict(values=list(self.values), available_mask=list(self.available_mask),
                    valid=self._state_ns is not None and not any(g['to_ns'] is None for g in self.gaps),
                    synced_through_ns=self.synced_through_ns,
                    events=[list(event) for event in self.events], gaps=copy.deepcopy(self.gaps),
                    device=copy.deepcopy(self.device))


class GamepadReader:
    def __init__(self, device: DeviceSource, clock_ns, *, ledger_path=None):
        self._device = device
        self._clock_ns = clock_ns
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._ledger = None
        self._lost = False
        try:
            try:
                device.set_clock()
                clock_ok = True
            except OSError:
                clock_ok = False
            self._decoder = Decoder(*device.describe())
            keys, axes = device.state()
            now = clock_ns()
            if clock_ok:
                self._decoder.state(now, keys, axes)
            else:
                self._decoder.gap(now, 'not_synced')
            self._clock_ok = clock_ok
            if ledger_path is not None:
                self._ledger = open(ledger_path, 'a', encoding='utf-8')
        except BaseException:
            device.close()
            raise

    def read_pending(self):
        """Read until EAGAIN or loss. Used by both the worker and lockstep tests."""
        while not self._stop.is_set() and not self._lost:
            start = self._clock_ns()
            try:
                batch = self._device.read()
            except BlockingIOError:
                with self._lock:
                    if self._clock_ok:
                        self._decoder.synced_through_ns = start - SYNC_GUARD_NS
                return
            except OSError:
                self._lose(start)
                return
            try:
                if self._ledger is not None:
                    self._ledger.writelines(json.dumps(raw) + '\n' for raw in batch)
                    self._ledger.flush()
                with self._lock:
                    if self._clock_ok:
                        for raw in batch:
                            if self._decoder.consume(raw):
                                keys, axes = self._device.state()
                                self._decoder.state(self._clock_ns(), keys, axes)
            except OSError:
                self._lose(start)

    def _lose(self, stamp):
        with self._lock:
            self._decoder.gap(stamp, 'device_lost')
        self._lost = True

    def _run(self):
        while not self._stop.is_set() and not self._lost:
            self.read_pending()
            if self._lost or self._stop.is_set():
                break
            try:
                self._device.wait(0.01)
            except OSError:
                self._lose(self._clock_ns())

    def start(self):
        self._thread = threading.Thread(target=self._run, name='qte-gamepad', daemon=True)
        self._thread.start()
        return self

    def snapshot(self):
        with self._lock:
            return self._decoder.snapshot()

    def close(self):
        if self._stop.is_set():
            return
        self._stop.set()
        if self._thread is not None:
            self._thread.join()
        try:
            if self._ledger is not None:
                self._ledger.close()
        finally:
            self._device.close()


def real_reader(binding, clock_ns):
    return GamepadReader(EvdevDevice(binding['device']), clock_ns,
                         ledger_path=binding.get('ledger_path')).start()


def device_declaration(vendor, product, directory=None):
    if vendor is None or product is None:
        return None
    root = Path(directory) if directory is not None else Path(__file__).parent / 'data' / 'devices'
    path = root / f'{vendor:04x}-{product:04x}.json'
    return json.loads(path.read_text(encoding='utf-8')) if path.is_file() else None

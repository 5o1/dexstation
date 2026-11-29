"""Out-of-band stop state shared by the HTTP process and its real worker."""
import fcntl
import json
import logging
import os
from pathlib import Path
import signal
import tempfile
import time


def process_start_ticks(pid):
    # /proc stat comm can contain whitespace and closing parentheses.
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    if fields[0] in ('Z', 'X'):
        raise ProcessLookupError(pid)
    return int(fields[19])


def signal_writer(pid, start_ticks, level):
    if pid <= 1:
        return dict(writer='pid_unknown', signal_sent_ns=None)
    result = dict(writer_pid=pid, signal_sent_ns=None)
    fd = None
    try:
        if hasattr(os, 'pidfd_open') and hasattr(signal, 'pidfd_send_signal'):
            fd = os.pidfd_open(pid)
        if process_start_ticks(pid) != start_ticks:
            return dict(result, writer='pid_dead')
        signum = {None: 0, 'halt': signal.SIGUSR1, 'estop': signal.SIGUSR2}[level]
        if fd is None:
            os.kill(pid, signum)
        else:
            signal.pidfd_send_signal(fd, signum)
        if level is None:
            return dict(result, writer='alive')
        return dict(result, writer='signal_sent', signal_sent_ns=time.monotonic_ns())
    except (ProcessLookupError, FileNotFoundError):
        return dict(result, writer='pid_dead')
    except OSError as exc:
        return dict(result, writer='signal_error', error_code=exc.errno)
    finally:
        if fd is not None:
            os.close(fd)


class RealStop:
    def __init__(self, ctx, output):
        # Single-word, one-way latches. A dead HTTP process cannot leave a
        # multiprocessing lock held while the worker is trying to halt.
        self.halt = ctx.RawValue('b', 0)
        self.estop = ctx.RawValue('b', 0)
        self.writer_pid = ctx.RawValue('i', 0)
        self.writer_start_ticks = ctx.RawValue('Q', 0)
        self.server_pid = os.getpid()
        self.journal = output.with_name(output.name + '-real-stop.json')
        self.requests = {}  # HTTP process only

    def halted(self):
        return bool(self.halt.value or self.estop.value)

    def latch(self, level):
        (self.estop if level == 'estop' else self.halt).value = 1

    def publish_writer(self, pid, pid_file):
        self.writer_start_ticks.value = process_start_ticks(pid)
        self.writer_pid.value = pid
        pid_file.write_text(f'{pid} {self.writer_start_ticks.value}\n')

    def send(self, level):
        pid = self.writer_pid.value
        return signal_writer(pid, self.writer_start_ticks.value, level)

    def request(self, level, click_ms, received_ns):
        self.latch(level)
        prior = self.requests.get(level)
        if prior and prior['writer'] == 'signal_sent':
            current = self.send(None)
            if current['writer'] == 'alive':
                return dict(prior, repeated=True), False
            return dict(prior, **current, repeated=True), False
        result = dict(hands='halted', clicked_wall_ms=click_ms,
                      server_received_ns=received_ns, **self.send(level))
        self.requests[level] = result
        return result, prior is None or prior['writer'] != result['writer']

    def snapshot(self):
        try:
            return json.loads(self.journal.read_text())
        except FileNotFoundError:
            return {}

    def record(self, level, fields, *, side=None):
        """Keep one record per level, filled in as dispatch and SDK results arrive."""
        try:
            self.journal.parent.mkdir(parents=True, exist_ok=True)
            with self.journal.with_suffix('.lock').open('a') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                records = self.snapshot()
                row = records.setdefault(level, {})
                if side is None:
                    # The worker may complete deferred delivery before the
                    # server's receipt record reaches this file.
                    if row.get('writer') == 'signal_sent' and fields.get('writer') not in (None, 'signal_sent'):
                        fields = {k: v for k, v in fields.items() if k not in ('writer', 'signal_sent_ns')}
                    row.update(fields)
                else:
                    row.setdefault('arms', {}).setdefault(side, {}).update(fields)
                # Use the same callback evidence when L2 is the first request,
                # or when L1 has already frozen the callback.
                if 'estop' in records:
                    records['estop']['halt_observed_ns'] = {
                        arm: data['halt_observed_ns']
                        for arm, data in records.get('halt', {}).get('arms', {}).items()
                        if 'halt_observed_ns' in data}
                with tempfile.NamedTemporaryFile('w', dir=self.journal.parent, delete=False) as stream:
                    try:
                        json.dump(records, stream, allow_nan=False)
                        stream.close()
                        os.replace(stream.name, self.journal)
                    finally:
                        Path(stream.name).unlink(missing_ok=True)
        except (OSError, ValueError):
            logging.exception('Could not write real stop journal %s', self.journal)

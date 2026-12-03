"""Stop the processes a test run started, however the test ends.

Every child of a pytest run inherits ``PYTEST_PROCESS_SESSION`` (set once per
run) and pytest's own ``PYTEST_CURRENT_TEST``. Orphans keep both, even after a
double fork. After each test body this module stops the run's processes that
the body started; at the end of the run it stops everything left that carries
the run's marker or still works under the run's temporary directory (children
started with a cleaned environment). Processes of other users, other pytest
runs, and this process's own ancestors are never touched.
"""
import os
import signal
import time
import uuid
from pathlib import Path

SESSION_KEY = 'PYTEST_PROCESS_SESSION'
PROC = Path('/proc')


def start_session():
    """Mark this run; children inherit the marker through the environment."""
    return os.environ.setdefault(SESSION_KEY, uuid.uuid4().hex)


def pids():
    return {int(entry.name) for entry in PROC.iterdir() if entry.name.isdigit()}


def _environ(pid):
    try:
        items = (PROC / str(pid) / 'environ').read_bytes().split(b'\0')
    except OSError:
        return None
    return dict(item.partition(b'=')[::2] for item in items if item)


def _cwd(pid):
    try:
        return os.readlink(PROC / str(pid) / 'cwd').removesuffix(' (deleted)')
    except OSError:
        return None


def _stat(pid):
    """Return (state, parent pid), or None once the process is gone."""
    try:
        fields = (PROC / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()
    except (OSError, IndexError):
        return None
    return fields[0], int(fields[1])


def _ancestors():
    pid, seen = os.getpid(), set()
    while pid > 1 and pid not in seen:
        seen.add(pid)
        stat = _stat(pid)
        if stat is None:
            break
        pid = stat[1]
    return seen


def leftovers(session, *, test=None, roots=(), candidates=None):
    """Live processes of this run, of one test body if ``test`` is a node id."""
    skip, found = _ancestors(), []
    for pid in sorted(pids() if candidates is None else candidates):
        stat = _stat(pid)
        if pid in skip or stat is None or stat[0] == 'Z':
            continue
        env = _environ(pid)
        if env is None:
            continue
        ours = env.get(SESSION_KEY.encode()) == session.encode()
        if ours and test is not None:
            # Only the test body: fixture setup may start processes later tests share.
            ours = env.get(b'PYTEST_CURRENT_TEST', b'').decode(errors='replace') == f'{test} (call)'
        if not ours and roots:
            cwd = _cwd(pid)
            ours = cwd is not None and any(cwd == str(root) or cwd.startswith(str(root) + os.sep)
                                           for root in roots)
        if ours:
            found.append(pid)
    return found


def stop(found, grace_s=3.0):
    """SIGTERM, then SIGKILL whatever is still running after ``grace_s``."""
    for pid in found:
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            pass
    deadline = time.monotonic() + grace_s
    alive = list(found)
    while alive and time.monotonic() < deadline:
        time.sleep(.05)
        alive = [pid for pid in alive if (_stat(pid) or ('Z',))[0] != 'Z']
    for pid in alive:
        try:
            os.kill(pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    return found

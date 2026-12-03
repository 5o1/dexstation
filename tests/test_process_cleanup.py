"""Processes a test starts are gone after it, however it starts them."""
import os
import subprocess
import sys

import process_cleanup

STARTED = {}


def _gone(pid):
    stat = process_cleanup._stat(pid)
    return stat is None or stat[0] == 'Z'


def test_body_starts_a_detached_child_and_an_orphaned_grandchild():
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'],
                             start_new_session=True, stdout=subprocess.DEVNULL)
    # The shell exits at once; its background sleeper is re-parented away from pytest.
    grandchild = int(subprocess.check_output(['sh', '-c', 'sleep 60 >/dev/null 2>&1 & echo $!'], text=True))
    STARTED.update(child=child.pid, grandchild=grandchild)
    assert not _gone(child.pid) and not _gone(grandchild)


def test_previous_body_processes_were_stopped_after_it():
    assert STARTED and all(_gone(pid) for pid in STARTED.values())


def test_a_child_with_a_cleaned_environment_is_found_by_its_working_directory(tmp_path):
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'], cwd=tmp_path,
                             env={'PATH': os.environ.get('PATH', '')}, stdout=subprocess.DEVNULL)
    try:
        assert child.pid not in process_cleanup.leftovers('-', candidates={child.pid})
        assert process_cleanup.leftovers('-', roots=(tmp_path,), candidates={child.pid}) == [child.pid]
    finally:
        process_cleanup.stop([child.pid])
        child.wait(timeout=5)


def test_this_process_and_its_ancestors_are_never_selected():
    session = os.environ[process_cleanup.SESSION_KEY]
    assert not set(process_cleanup.leftovers(session, roots=('/',))) & process_cleanup._ancestors()

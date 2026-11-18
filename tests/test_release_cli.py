"""Installed command targets also work from a source checkout."""
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('module', ['dexstation.cli.task', 'dexstation.cli.ctl'])
def test_console_target_help(module):
    result = subprocess.run([sys.executable, '-m', module, '--help'], capture_output=True,
        text=True, env=dict(os.environ, PYTHONPATH=str(ROOT / 'src')), timeout=5)
    assert result.returncode == 0, result.stderr
    assert 'usage:' in result.stdout


def test_thin_wrapper_help():
    result = subprocess.run([sys.executable, str(ROOT / 'scripts/collection_ctl.py'), '--help'],
        capture_output=True, text=True, timeout=5)
    assert result.returncode == 0, result.stderr
    assert 'session-stop' in result.stdout


@pytest.mark.parametrize('args', [
    ['session-start', '--help'],
    ['session-start', '--backend', 'fake', '--source', 'example'],
])
def test_only_selected_session_start_discovers_registry_choices(monkeypatch, args, capsys):
    from types import SimpleNamespace
    from dexstation.cli import ctl
    calls = []
    monkeypatch.setitem(sys.modules, 'dexstation.inputs.registry', SimpleNamespace(
        source_names=lambda: calls.append('source') or ('example',)))
    monkeypatch.setitem(sys.modules, 'dexstation.backends.registry', SimpleNamespace(
        backend_names=lambda **kw: calls.append('backend') or ('fake',)))
    parser = ctl.parser()
    assert calls == []
    if '--help' in args:
        with pytest.raises(SystemExit) as exc:
            parser.parse_args(args)
        assert exc.value.code == 0
        assert '--source {example}' in capsys.readouterr().out
    else:
        assert parser.parse_args(args).source == 'example'
    assert calls == ['backend', 'source']

"""Shared fixtures isolate tests from workstation environment settings."""
import os

import pytest


@pytest.fixture
def permissive_workspace_limits(monkeypatch):
    """Opt in only for controller/session tests that do not exercise geometry.

    Replace the heavy constructor, preserving production load_limits validation.
    Limits-specific tests must use their own real logic or violation reports.
    Fresh-process tests use the same builder explicitly in their child process.
    """
    from dexstation.control import workspace_limits
    from helpers import permissive_limits_builder
    monkeypatch.setattr(workspace_limits, 'WorkspaceLimits', permissive_limits_builder)


@pytest.fixture(autouse=True)
def isolated_workstation_environment(monkeypatch):
    """Each test supplies its own workstation settings when it needs them."""
    for name in tuple(os.environ):
        if name == 'DEXSTATION_UPDATE_GOLDEN':
            continue
        if name.startswith(('DEXSTATION_', 'DEXHAND_', 'GAMEPAD_VLA_')) or name == 'CUDA_VISIBLE_DEVICES':
            monkeypatch.delenv(name)


@pytest.fixture
def isolated_station_paths(tmp_path, monkeypatch):
    monkeypatch.setenv('DEXSTATION_HOME', str(tmp_path/'dexhand'))
    monkeypatch.setenv('DEXSTATION_WORKSPACE', str(tmp_path/'workspace'))



@pytest.fixture(autouse=True)
def valid_bench_for_runtime_loads(monkeypatch, request):
    """Runtime API tests validate a rehashed copy; one dedicated test checks Git."""
    if request.module.__name__ == 'test_rehash_workbench':
        return
    from pathlib import Path
    from dexstation.profiles import compose as profiles
    from helpers import ROOT, bench_directory
    original = profiles.load_workbench
    committed = ROOT / 'src/dexstation/examples/ar5_g20/data'

    def load(path):
        candidate = Path(path).absolute()
        if candidate in (committed, committed / 'workbench.json'):
            path = bench_directory()
        return original(path)

    monkeypatch.setattr(profiles, 'load_workbench', load)

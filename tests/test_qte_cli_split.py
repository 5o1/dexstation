"""The offline plan and station CLI pass their declared split to the QTE generator."""

import json
from pathlib import Path
import runpy
import sys

import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import plan


ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "scripts/tasks/xbox_gamepad_v3_4/qte_run.py"
STUB = ROOT / "tests/fixtures/free_postures_stub.json"
REVISION = "synthetic-frozen-controller"


def test_offline_plan_honors_held_out_freeze(tmp_path, monkeypatch):
    output = tmp_path / "plan.json"
    channels = tmp_path / "provenance.json"
    channels.write_text(json.dumps({"asset_channels": CHANNELS}))
    argv = ["plan", "--session-seed", "242", "--library", str(STUB), "--out", str(output),
            "--channels-from", str(channels), "--split", "held_out",
            "--frozen-controller-revision", REVISION]
    monkeypatch.setattr(sys, "argv", argv)
    monkeypatch.setattr(plan, "git_revision", lambda: "wrong-controller")

    with pytest.raises(SystemExit) as rejected:
        plan.main()
    assert rejected.value.code == 2
    assert not output.exists()

    monkeypatch.setattr(plan, "git_revision", lambda: REVISION)
    plan.main()
    header = json.loads(output.read_text())["header"]
    assert header["split"] == "held_out"
    assert header["frozen_controller_revision"] == REVISION
    assert header["git_revision"] == REVISION


def test_station_cli_split_and_guard_without_backend(tmp_path, monkeypatch):
    cli = runpy.run_path(str(RUN))
    main = cli["main"]

    def run_schedule(args):
        identity = {"revision": REVISION, "controller_revision": REVISION}
        return cli["schedule_for_run"](args, CHANNELS, identity)[1]

    monkeypatch.setitem(main.__globals__, "run", run_schedule)
    argv = ["qte_run", "--output", str(tmp_path), "--workbench", str(tmp_path),
            "--resources", str(tmp_path), "--session-seed", "242"]
    monkeypatch.setattr(sys, "argv", [*argv, "--split", "held_out"])
    with pytest.raises(ValueError, match="frozen controller revision"):
        main()
    monkeypatch.setattr(sys, "argv", [*sys.argv, "--frozen-controller-revision", REVISION])
    assert main().split == "held_out"
    monkeypatch.setattr(sys, "argv", argv)
    assert main().split == "development"

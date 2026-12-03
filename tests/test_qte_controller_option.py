"""Task validation and the QTE page's selected controller lifecycle."""

from fractions import Fraction
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.cli.task import validate
from dexstation.contracts.session_options import resolve_task_options, validate_task_options
from dexstation.contracts.versions import FREE_PRIMITIVES_SCHEMA, FREE_PRIMITIVES_TIMING_SCHEMA, SDL3_LAYOUT_ID
from dexstation.inputs.registry import SourceContext
from dexstation.profiles.compose import load_task
from dexstation.runtime import controller as collection
from dexstation.task_plugins.xbox_gamepad_v3_4 import qte_source
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte import legacy
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import QteSchedule
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import library, source as free_source
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import PlayPose
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.primitives import (
    MODEL, SCAFFOLD, entry_key, reach_entries,
)

from test_qte_page import options


TASK = "xbox_gamepad_v3_4"
STUB = Path(__file__).parent / "fixtures/free_postures_stub.json"


def test_task_declares_simulation_qte_controller_option():
    task = load_task(TASK)
    declarations = task["session_options"]
    assert declarations["controller"] == {
        "type": "enum", "values": ["legacy", "free"], "default": "legacy",
        "label": "Controller", "sources": ["qte"], "modes": ["simulation"],
    }
    validate_task_options(declarations, sources={row["id"] for row in task["sources"]})
    assert validate(TASK) == {"valid": True, "errors": []}

    def resolve(values):
        return resolve_task_options(declarations, values, source="qte", mode="simulation")

    defaults = {"qte_split": "development", "qte_frozen_controller_revision": ""}
    assert resolve({}) == dict(defaults, controller="legacy")
    assert resolve({"controller": "free"}) == dict(defaults, controller="free")
    with pytest.raises(ValueError, match="task_options.controller: invalid choice"):
        resolve({"controller": "unknown"})


def test_qte_source_defaults_to_legacy_and_rejects_unknown_choice():
    chosen = options()
    qte_source.validate_options(chosen)
    source = qte_source.make_source(SourceContext(chosen, None, None, None, None))
    try:
        assert source.controller_choice == "legacy"
    finally:
        source.close()
    with pytest.raises(ValueError, match="QTE controller must be 'legacy' or 'free'"):
        collection.CollectionController(options(task_options={"controller": "unknown"}))


@pytest.mark.parametrize(("library_exists", "message"), [
    (False, "free controller needs a committed posture library"),
    (True, "free controller needs committed primitives for the posture library"),
])
def test_free_assets_required_at_session_validation(tmp_path, monkeypatch, library_exists, message):
    monkeypatch.setattr(library, "DEFAULT_LIBRARY", STUB if library_exists else tmp_path / "unavailable.json")
    monkeypatch.setattr(library, "DEFAULT_PRIMITIVES", tmp_path / "unavailable_primitives.json")
    with pytest.raises(ValueError) as error:
        collection.CollectionController(options(task_options={"controller": "free"}))
    assert str(error.value) == message


@pytest.fixture
def free_assets(tmp_path, monkeypatch):
    postures = library.load_library(STUB)
    entries = {}
    for side, posture, entry in reach_entries(postures):
        key = entry_key(side, posture.id, entry)
        if entry.control in library.STICK_CONTROLS:
            entries[key] = {"model": SCAFFOLD}
        else:
            entries[key] = dict(model=MODEL, status="feasible", ramp_s=.001, closure_delay_s=.040,
                                opening_delay_s=.015, press_trains={})
    table = dict(schema=FREE_PRIMITIVES_TIMING_SCHEMA, library_sha256=postures.sha256,
                 control_hz=60, entries=entries)
    path = tmp_path / "free_primitives.json"
    path.write_text(json.dumps(table))
    monkeypatch.setattr(library, "DEFAULT_LIBRARY", STUB)
    monkeypatch.setattr(library, "DEFAULT_PRIMITIVES", path)
    return postures, path, table


@pytest.mark.parametrize("defect", ["hash", "v1"])
def test_free_rejects_stale_or_scaffold_timing_at_session_validation(free_assets, defect):
    _, path, table = free_assets
    if defect == "hash":
        table["library_sha256"] = "different"
        match = "different posture library"
    else:
        table["schema"] = FREE_PRIMITIVES_SCHEMA
        for row in table["entries"].values():
            if row["model"] == MODEL:
                row["fall_delay_s"] = row["opening_delay_s"]
        match = "free controller needs v2 primitives with model timing"
    path.write_text(json.dumps(table))
    with pytest.raises(ValueError, match=match):
        collection.CollectionController(options(task_options={"controller": "free"}))


@pytest.mark.parametrize("step_to_end", [True, False])
def test_free_page_builds_controller_and_finalizes_decision_log(free_assets, tmp_path, monkeypatch, step_to_end):
    postures, table, _ = free_assets
    scene = SimpleNamespace(spec=None, identity={"code": {"git_commit": "test"}})
    chosen = options(task_options={"controller": "free"}, rate_hz=60)
    qte_source.validate_options(chosen)
    context = SourceContext(chosen, None, None, scene, None)
    chosen.task_options["controller"] = "legacy"  # The source uses the context snapshot.

    monkeypatch.setattr(free_source, "scene_geometry", lambda *_: None)
    monkeypatch.setattr(free_source, "ArmModel", lambda _, side: SimpleNamespace(
        side=side, home=np.asarray(postures.sides[side].paths["home", postures.sides[side].neutral].waypoints[0]),
        hand_pose=lambda _: None))
    monkeypatch.setattr(free_source, "HandModel", lambda *_: None)
    monkeypatch.setattr(free_source, "prepare_play_pose",
                        lambda _, geometry, posture: PlayPose(np.asarray(posture.arm_q), ()))
    monkeypatch.setattr(free_source, "prepare_finger", lambda *_: None)
    monkeypatch.setattr(legacy, "make_legacy_controller", lambda *_, **__: pytest.fail("legacy fallback"))
    monkeypatch.setattr(collection, "flatten_observation", lambda observation: observation)

    trial = QteTrial("test", "a", "press_n", .1, .05, n=1, lead_L=.05, stratum=("easy",))
    schedule = QteSchedule((trial,), .184, 60, "composed_scene_home", 1,
                           "test", "development", tuple(CHANNELS), 1, None)
    monkeypatch.setattr(qte_source, "generate", lambda *_, **__: schedule)
    monkeypatch.setattr(qte_source, "asset_declarations", lambda _: {
        "layout_id": SDL3_LAYOUT_ID, "channels": CHANNELS, "available_channels": CHANNELS,
        "stick_neutral": {"left_x": .1, "right_x": .1},
    })

    pad = SimpleNamespace(available_mask=np.ones(len(CHANNELS), dtype=bool), values=np.zeros(len(CHANNELS)))
    backend = SimpleNamespace(gamepad=SimpleNamespace(gamepad_state=lambda: pad), runtime_scene=scene,
                              _ticks=0, _requested_time=Fraction(0), motion=SimpleNamespace(input_sequences={}),
                              apply=lambda _: None)
    session = SimpleNamespace(output=tmp_path, writer=None, record_inputs=lambda _: None)

    def native_step(dt):
        assert dt == .001
        backend._ticks += 1
        backend._requested_time += Fraction(1, 1000)

    backend.step = native_step
    page = qte_source.make_source(context)
    decisions = tmp_path / "controller-decisions.jsonl"
    try:
        page.attach(backend, session)
        assert page.controller_choice == "free"
        free = page.controller.source
        assert free.library.sha256 == postures.sha256
        assert free.library.primitives.path == table
        assert free.controller.control_hz == 60
        assert decisions.is_file() and free.log.file is not None
        backend.observe = lambda: SimpleNamespace(arm_q=[free.arms[side].target for side in library.SIDES],
                                                 gamepad_signal=pad.values)
        if step_to_end:
            backend.step(schedule.end_s)
            assert page.finished and free.log.file is None
            assert json.loads((tmp_path / "score.json").read_text())["controller"] == "free"
            rows = [json.loads(line) for line in decisions.read_text().splitlines()]
            assert len(rows) == 2 and rows[0]["cue_id"] == rows[1]["cue_id"] == "q00000000"
            assert "final_predicted_satisfied" in rows[-1]
    finally:
        page.close()
    assert backend.step is native_step and free.log.file is None

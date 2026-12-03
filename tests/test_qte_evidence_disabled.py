"""QTE storage opt-outs preserve the evidence needed for scoring and diagnostics."""

import json
from dataclasses import replace
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.evidence import PhysicalEvidence
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.runner import NullController, run_qte_session

from test_qte_relax import CHANNELS, Plant, fail, rescore, schedule


class Shape:
    def get_collision_groups(self):
        return [1, 2, 3, 4]


def plant_with_pose_witness():
    plant = Plant()
    original_pose = plant.body.get_pose

    def pose():
        result = original_pose()
        if plant._ticks == 120:
            result.p[0] = np.nan
        return result

    plant.body.get_pose = pose
    wall_shape, pad_shape = Shape(), Shape()
    wall = SimpleNamespace(name="wall", entity=object(), get_collision_shapes=lambda: [wall_shape],
                           get_pose=original_pose)
    plant.body.get_collision_shapes = lambda: [pad_shape]
    plant._fixed_actors = [wall]
    contact = SimpleNamespace(shapes=[wall_shape, pad_shape], bodies=[wall, plant.body], points=[
        SimpleNamespace(separation=-.001, impulse=np.ones(3), position=np.zeros(3), normal=np.ones(3)),
    ])
    plant.scene.get_contacts = lambda: [contact] if plant._ticks == 120 else []
    return plant


def test_body_pose_storage_opt_out_keeps_numerical_and_contact_evidence(tmp_path):
    baseline = tmp_path / "enabled"
    output = tmp_path / "disabled"
    clean, plant = plant_with_pose_witness(), plant_with_pose_witness()
    enabled = run_qte_session(schedule(), clean, NullController(), PhysicalEvidence(clean, baseline, qte=True))
    evidence = PhysicalEvidence(plant, output, qte=True, disabled={"body_pose"})
    execution = run_qte_session(schedule(), plant, NullController(), evidence)
    assert "body_pose" not in evidence.arrays
    assert not (output / "body_pose.npy").exists()
    assert execution["diagnostics_coverage"] == {"disabled": ["body_pose"], "missing": {}}
    assert execution["evidence_complete"] and enabled["evidence_complete"]
    for name in ("numerical.npy", "contacts.npy", "force.npy", "contact_min_separation.npy",
                 "physical-layout.json", "contact-pairs.json"):
        assert (output / name).read_bytes() == (baseline / name).read_bytes()
    assert np.load(output / "numerical.npy")[120, 1] == 1
    assert list(np.load(output / "contacts.npy")[:, 0]) == [120]
    assert rescore(output, execution) == rescore(baseline, enabled)


def test_disabled_pose_read_failure_still_marks_numerical_missing(tmp_path):
    plant = Plant()
    plant.body.get_pose = fail
    evidence = PhysicalEvidence(plant, tmp_path, qte=True, disabled={"body_pose"})
    execution = run_qte_session(schedule(), plant, NullController(), evidence)
    coverage = execution["diagnostics_coverage"]
    assert coverage["disabled"] == ["body_pose"]
    assert set(coverage["missing"]) == {"numerical"}
    assert coverage["missing"]["numerical"]["message"] == "injected evidence failure"
    assert execution["evidence_complete"]


def test_disabled_storage_preserves_shared_diagnostic_inputs(tmp_path):
    plant = plant_with_pose_witness()
    evidence = PhysicalEvidence(plant, tmp_path, qte=True, disabled={"joint_state", "contacts", "force"})
    execution = run_qte_session(schedule(), plant, NullController(), evidence)
    assert execution["diagnostics_coverage"] == {"disabled": ["contacts", "force", "joint_state"], "missing": {}}
    assert execution["evidence_complete"]
    for name in ("qpos", "qvel", "reference", "engine_caps", "contacts", "force"):
        assert not (tmp_path / (name + ".npy")).exists()
    assert np.load(tmp_path / "numerical.npy")[120, 1] == 1
    assert np.load(tmp_path / "contact_min_separation.npy")[120] == -.001


def test_strict_writer_rejects_disabled_diagnostics(tmp_path):
    with pytest.raises(ValueError, match="disabled diagnostics require qte=True"):
        PhysicalEvidence(Plant(), tmp_path / "strict", disabled={"body_pose"})
    assert not (tmp_path / "strict").exists()


@pytest.mark.parametrize("missing_game_stream", [False, True])
def test_qte_cli_defaults_to_disabled_body_pose_and_opt_in_preserves_score(tmp_path, monkeypatch, missing_game_stream):
    from dexstation.backends import sapien_physics
    from dexstation.control import workspace_limits
    from dexstation.profiles import compose
    from dexstation.runtime import controller

    cli_path = Path(__file__).resolve().parents[1] / "scripts/tasks/xbox_gamepad_v3_4/qte_run.py"
    main = runpy.run_path(str(cli_path))["main"]
    namespace = main.__globals__
    qte_schedule = replace(schedule(), start_pose="composed_scene_home")
    scene = SimpleNamespace(limits_path=None, task={"keep_out": None})
    monkeypatch.setattr(compose, "load_workbench", lambda _: None)
    monkeypatch.setattr(compose, "load_task", lambda _: None)
    monkeypatch.setattr(compose, "compose", lambda *args, **kwargs: scene)
    monkeypatch.setattr(workspace_limits, "load_limits",
                        lambda *_: SimpleNamespace(with_task_keep_out=lambda _: None))
    monkeypatch.setattr(controller, "ControlGate", lambda *_: SimpleNamespace(admit_targets=None))

    def backend(*args, **kwargs):
        plant = Plant()
        plant.motion = SimpleNamespace()
        plant.gamepad.asset_id = "test"
        plant.gamepad.profile = "test"
        plant.close = lambda: None
        return plant

    monkeypatch.setattr(sapien_physics, "CollectionSapienBackend", backend)
    monkeypatch.setitem(namespace, "generate", lambda *_, **__: qte_schedule)
    monkeypatch.setitem(namespace, "asset_declarations", lambda _: {
        "layout_id": SDL3_LAYOUT_V2_ID, "available_channels": CHANNELS, "channels": CHANNELS,
        "stick_neutral": {"left_x": .02, "right_x": .02}, "contact_thresholds": {},
    })
    monkeypatch.setitem(namespace, "importlib", SimpleNamespace(metadata=SimpleNamespace(version=lambda _: "test")))
    if missing_game_stream:
        monkeypatch.setattr(PhysicalEvidence, "_save_game_stream", lambda _: fail())

    default, recorded = tmp_path / "default", tmp_path / "recorded"
    for output, flag, disabled in ((default, [], ["body_pose"]), (recorded, ["--record-body-pose"], [])):
        monkeypatch.setattr(sys, "argv", [str(cli_path), "--output", str(output),
                            "--workbench", str(tmp_path), "--resources", str(tmp_path),
                            "--seed", "1", "--run-id", "test", *flag])
        assert main() == 0
        provenance = json.loads((output / "provenance.json").read_text())
        assert provenance["disabled_diagnostics"] == disabled
        execution = json.loads((output / "execution.json").read_text())
        coverage = execution["diagnostics_coverage"]
        assert coverage["disabled"] == disabled
        assert set(coverage["missing"]) == ({"game_stream"} if missing_game_stream else set())
        score = json.loads((output / "score.json").read_text())
        if missing_game_stream:
            assert score["diagnostics_coverage"] == {"missing": coverage["missing"]}
        else:
            assert "diagnostics_coverage" not in score
        assert execution["evidence_complete"]
        assert (output / "body_pose.npy").is_file() == bool(flag)
    assert (default / "score.json").read_bytes() == (recorded / "score.json").read_bytes()

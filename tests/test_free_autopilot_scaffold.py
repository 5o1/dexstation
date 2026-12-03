"""A reach entry with a missed scaffold IK stays excluded end to end."""

from dataclasses import replace
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_ik
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import motion, primitives, source
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import parse_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.plan import plan_record
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.primitives import MODEL, SCAFFOLD, entry_key, load_primitives

from test_free_autopilot import cue, entry, library_doc, posture


@pytest.mark.parametrize(("control", "phase"), [("rs", "hover"), ("rs", "land"), ("b", "hover")])
def test_unbuildable_scaffold_is_reported_and_excluded(tmp_path, monkeypatch, control, phase):
    stick = control == "rs"
    state = "tilt:135:0.5" if stick else "press"
    bad = entry(control, "thumb", state=state)
    bad["contact"] = "tip"
    bad["contact_point"][0] = .010134
    doc = library_doc([posture("L0")], [posture("R1", bad, entry("a", "index"))])
    library = parse_library(doc, digest="test")
    bad_reach, good_reach = library.sides["right"].postures["R1"].reach

    # A fixed synthetic tip supplies a zero Jacobian. The real IK and
    # two-seed scaffold builder therefore cannot close the 10.134 mm gap.
    chain = SimpleNamespace(lower=-np.pi, upper=np.pi, point=lambda q, base, local: (local, base, ()))
    hand = lambda spec, side: SimpleNamespace(side=side, fingers={"thumb": chain, "index": chain})
    arm = lambda spec, side: SimpleNamespace(side=side, home=np.zeros(7), hand_pose=lambda q: np.eye(4))
    for module in (autopilot_ik, source):
        monkeypatch.setattr(module, "HandModel", hand)
        monkeypatch.setattr(module, "ArmModel", arm)
    for module in (motion, source):
        monkeypatch.setattr(module, "prepare_play_pose", lambda *_: motion.PlayPose(np.zeros(7), ()))
        monkeypatch.setattr(module, "scene_geometry", lambda *_: SimpleNamespace(target=target))

    def target(name, *, depth):
        point = [0., 0., 0.]
        if name == control and (depth < 0.) == (phase == "land"):
            point[0] = .010134
        return np.asarray(point), np.array([1., 0., 0.])

    def predictor(side, play_q, reach, hover, away):
        assert reach == good_reach
        return object()

    scene = SimpleNamespace(spec=None, predictor=predictor, motion=None, parameter_sources={},
                            bounce_threshold=2.)
    monkeypatch.setattr(primitives, "solve_primitive", lambda *_, **__: dict(
        model=MODEL, status="feasible", ramp_s=.001, closure_delay_s=.040, fall_delay_s=.015))
    monkeypatch.setattr(primitives, "solve_press_train", lambda *_, **__: {"status": "unverified"})
    path = tmp_path / "primitives.json"
    profile = load_profile(CHANNELS)
    profile.record["read_periods"]["value"] = ["1/24", .025]
    table = primitives.write_primitives(path, scene, library, read_periods=profile.read_periods, control_hz=73)
    assert table.control_hz == 73
    assert table.timed
    key = entry_key("right", "R1", bad_reach)
    rows = json.loads(path.read_text())["entries"]
    assert set(rows[entry_key("right", "R1", good_reach)]["press_trains"]) == {"42", "25"}
    rejected = rows[key]
    assert rejected.get("status") == "no_executable_scaffold"
    assert rejected["model"] == (SCAFFOLD if stick else MODEL)
    reason = rejected["reason"]
    assert f"{phase} IK missed (away_fingers 10.134 mm, finger_q 10.134 mm)" in reason

    attached = replace(library, primitives=table)
    controller = source.FreeAutopilotSource(None, attached, scene=None, control_hz=73)
    assert set(controller.finger_poses["right"]) == {("R1", good_reach)}
    controller.poll(0.)
    if stick:
        bad_cue = cue("bad", control, start=.4, hold=.25, angle=3 * math.pi / 4, radius=.5)
        trial = QteTrial("bad", control, "hold_t", .4, 1., t=.25, lead_L=.3, target_r=.5,
                         target_theta_rad=3 * math.pi / 4, eps_theta_rad=.1, eps_r=.1)
    else:
        bad_cue = cue("bad", control, start=.4)
        trial = QteTrial("bad", control, "press_n", .4, 1., n=1, lead_L=.3)
    controller.deliver([bad_cue, cue("button", start=.4)], origin_s=0.)
    commands = controller.poll(.1)
    assert [type(item) for item in commands] == [ArmCommand, HandCommand] * 2
    bad_job, good_job = (controller.controller.jobs[name] for name in ("bad", "button"))
    assert bad_job.decision == "unreachable" and reason in bad_job.reason
    assert good_job.decision == "assigned" and good_job.timing.steps
    controller.finish(.1)

    schedule = SimpleNamespace(trials=(trial, QteTrial("button", "a", "press_n", 1.5, 1., n=1, lead_L=1.4)),
                               end_s=2.6, control_hz=73, profile_id="test", seed=0)
    plan = plan_record(schedule, attached, {"left": 0., "right": 0.})
    assert plan["header"]["excluded_entries"] == {key: reason}
    bad_row, good_row = plan["cues"]
    assert bad_row["decision"] == "unreachable" and reason in bad_row["reason"]
    assert good_row["decision"] == "assigned"

    with pytest.raises(ValueError, match=f"{phase} IK missed"):
        source.FreeAutopilotSource(None, library, scene=None, control_hz=73)
    if stick:
        rows[key] = {"model": SCAFFOLD}
    else:
        rows[key] = rows[entry_key("right", "R1", good_reach)]
    record = json.loads(path.read_text())
    path.write_text(json.dumps({**record, "entries": rows}))
    stale = replace(library, primitives=load_primitives(path, library))
    with pytest.raises(ValueError, match=f"{phase} IK missed"):
        source.FreeAutopilotSource(None, stale, scene=None, control_hz=73)

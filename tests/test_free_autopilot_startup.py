"""A10 keeps the home arm command until the hand has been staged."""

from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import FINGER_JOINTS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import constants as c, source as runtime
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import parse_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import PlayPose
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.plan import plan_record, startup_durations
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import PredictedArm

from test_free_autopilot import entry, library_doc, posture


def startup_doc(flag=True):
    neutral = posture("L0", entry(), arm_deg=30.)
    for finger, names in FINGER_JOINTS.items():
        neutral["approach"]["away_fingers"][finger] = [.15] * len(names)
    doc = library_doc([neutral], [posture("R0")], settle=.4)
    stored = dict(waypoints=[[0.] * 7, neutral["arm_q"]], duration_s=1.)
    if flag is not None:
        stored["fingers_first"] = flag
    doc["sides"]["left"]["paths"] = {"home": {"L0": stored}}
    doc["sides"]["right"]["paths"] = {"home": {"R0": dict(waypoints=[[0.] * 7] * 2, duration_s=0.)}}
    return doc


@pytest.fixture
def startup_source(monkeypatch):
    joints = [.002 * (i + 1) for i in range(len(G20_JOINT_NAMES))]
    spec = SimpleNamespace(left_hand=SimpleNamespace(home_q=joints))
    home = {finger: np.asarray([joints[G20_JOINT_NAMES.index(name)] for name in names])
            for finger, names in FINGER_JOINTS.items()}
    monkeypatch.setattr(runtime, "scene_geometry", lambda *_: None)
    monkeypatch.setattr(runtime, "ArmModel", lambda *_: SimpleNamespace(home=np.zeros(7), hand_pose=lambda _: None,
                                                                      side="synthetic"))
    monkeypatch.setattr(runtime, "HandModel", lambda *_: None)
    monkeypatch.setattr(runtime, "prepare_play_pose",
                        lambda _arm, _geometry, posture: PlayPose(np.asarray(posture.arm_q), ()))
    monkeypatch.setattr(runtime, "prepare_finger", lambda *_: None)

    def build(flag=True):
        library = parse_library(startup_doc(flag))
        return runtime.FreeAutopilotSource(spec, library, scene=None, control_hz=60), home

    return build


def test_fingers_first_commands_home_arm_and_interpolated_hand(startup_source):
    subject, home = startup_source()
    away = subject.library.sides["left"].postures["L0"].away
    for fraction in (0., .25, .5, 1.):
        now = c.TRANSIT_S * fraction
        arm_command, hand_command, *_ = subject.poll(now)
        assert arm_command.positions == (0.,) * 7
        expected = {finger: q + (np.asarray(away[finger]) - q) * c.smooth(fraction)
                    for finger, q in home.items()}
        targets, _ = subject._finger_targets("left", now)
        for finger in home:
            np.testing.assert_allclose(targets[finger], expected[finger], rtol=0, atol=1e-12)
        assert hand_command == runtime.hand_command("left", now, expected)


def test_fingers_first_delays_arm_path_and_both_startup_predictions(startup_source):
    subject, _ = startup_source()
    arm = subject.arms["left"]
    durations = startup_durations(subject.library, None)
    assert durations == {"left": 1., "right": 0.}
    offline = PredictedArm(subject.library.sides["left"], .4, durations["left"])
    ready = .4 + 1. + c.TRANSIT_S
    # Streaming predicts the follow-up poll after goal admission. This old
    # fixture has only the nominal duration-plus-dwell startup cost.
    assert arm.predicted_ready(0.) == pytest.approx(1.55)
    assert offline.predicted_ready(0.) == pytest.approx(ready)

    subject.poll(0.)
    subject.poll(c.TRANSIT_S)
    arm_command, hand_command, *_ = subject.poll(c.TRANSIT_S + .05)
    assert arm.move_start == pytest.approx(c.TRANSIT_S)
    assert arm_command.positions[0] == pytest.approx(np.radians(1.))
    away = subject.library.sides["left"].postures["L0"].away
    assert hand_command == runtime.hand_command("left", c.TRANSIT_S + .05, away)

    schedule = SimpleNamespace(trials=(QteTrial("test", "a", "press_n", 2., 1., 1, lead_L=2.),),
                               end_s=3.5, control_hz=100, profile_id="synthetic", seed=0)
    plan = plan_record(schedule, subject.library, durations)
    assert plan["header"]["fingers_first"] == {"left": True, "right": False}
    assert plan["cues"][0]["predicted_arm_ready_s"] == pytest.approx(ready)


def test_fingers_first_handoff_holds_home_when_poll_crosses_boundary(startup_source):
    subject, _ = startup_source()
    arm = subject.arms["left"]
    offline = PredictedArm(subject.library.sides["left"], .4, 1.)
    for now in (0., .1, .18):
        arm_command, hand_command, *_ = subject.poll(now)
        offline.advance(now)
        assert arm_command.positions == (0.,) * 7
    away = subject.library.sides["left"].postures["L0"].away
    assert hand_command == runtime.hand_command("left", .18, away)
    assert offline.predicted_ready(.18) == pytest.approx(1.58)
    assert arm.predicted_ready(.18) == pytest.approx(1.60)
    assert subject.poll(.23)[0].positions[0] == pytest.approx(np.radians(1.))


@pytest.mark.parametrize("flag", [None, False])
def test_unflagged_startup_keeps_original_hand_and_arm_stream(startup_source, flag):
    subject, _ = startup_source(flag)
    arm = subject.arms["left"]
    away = subject.library.sides["left"].postures["L0"].away
    assert arm.predicted_ready(0.) == pytest.approx(1.417)
    for now, degrees in ((0., 0.), (.06, 1.), (.12, 3.), (1., 30.)):
        arm_command, hand_command, *_ = subject.poll(now)
        assert arm_command.positions[0] == pytest.approx(np.radians(degrees))
        assert hand_command == runtime.hand_command("left", now, away)


def test_fingers_first_rejects_true_on_a_posture_switch():
    doc = library_doc([posture("L0"), posture("L1", arm_deg=30.)], [posture("R0")])
    doc["sides"]["left"]["paths"] = {"L0": {"L1": dict(
        waypoints=[[0.] * 7, doc["sides"]["left"]["postures"][1]["arm_q"]],
        duration_s=1., fingers_first=True)}}
    with pytest.raises(ValueError, match="left path L0->L1: fingers_first is only supported on home paths"):
        parse_library(doc)


@pytest.mark.parametrize("value", [1, None, "true"])
def test_fingers_first_requires_a_boolean(value):
    doc = startup_doc()
    doc["sides"]["left"]["paths"]["home"]["L0"]["fingers_first"] = value
    with pytest.raises(ValueError, match="fingers_first must be a boolean"):
        parse_library(doc)


def test_zero_length_self_paths_are_checked_and_ignored():
    """FREE-POSTURES lists every ordered pair, including zero-length self paths (interim 9f9da06)."""
    import copy
    import json
    from pathlib import Path

    import pytest

    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import parse_library

    stub = json.loads((Path(__file__).parent / "fixtures/free_postures_stub.json").read_text())
    side = stub["sides"]["right"]
    posture = side["postures"][0]
    side.setdefault("paths", {}).setdefault(posture["id"], {})[posture["id"]] = dict(
        model="direct-joint", waypoints=[posture["arm_q"], posture["arm_q"]], duration_s=0.0)
    library = parse_library(copy.deepcopy(stub))
    assert (posture["id"], posture["id"]) not in library.sides["right"].paths
    moved = list(posture["arm_q"])
    moved[0] += 0.01
    side["paths"][posture["id"]][posture["id"]] = dict(
        model="direct-joint", waypoints=[posture["arm_q"], moved], duration_s=0.0)
    with pytest.raises(ValueError):
        parse_library(stub)

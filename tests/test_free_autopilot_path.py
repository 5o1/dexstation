"""A11 certified approach geometry and its shared command schedule."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.cues import QteRevelation
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import constants as c, source
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.decisions import decision_record
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import parse_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import PlayPose
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.plan import plan_record, poll_grid
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import PredictedArm, QueueController, ScheduledStep

from test_free_autopilot import cue, entry, library_doc, posture, streaming_arm, streaming_doc
from test_free_autopilot_timing import primitive, timed_library


def certified_entry(control="a", *, rest=-.012):
    stick = control == "rs"
    row = entry(control, "thumb", state="tilt:0:0.5" if stick else "press")
    row["finger_q"] = [.1, .2, .2, 0.]
    labels = ["rest", "land", "switch", "loaded"] if stick else ["rest", "switch", "loaded"]
    positions = {"rest": [rest, 0., 0., 0.], "land": [0., .2, 0., 0.],
                 "switch": [0., .2, .2, 0.] if stick else [0., .2, 0., 0.],
                 "loaded": [.02, .2, .2, 0.]}
    row["path"] = dict(model="piecewise-joint-linear", held="rest (away_fingers) for all other fingers",
                       certified=True, minimum_mm={"environment": .1},
                       waypoints=[dict(label=label, arm_q=[.01 if label == "loaded" else 0.] * 7,
                                       finger_q=positions[label], control={}) for label in labels])
    return row


def document(row):
    right = posture("R1", row)
    if "path" in row:
        right["approach"]["away_fingers"]["thumb"] = row["path"]["waypoints"][0]["finger_q"].copy()
    doc = library_doc([posture("L0")], [right])
    for side, name in (("left", "L0"), ("right", "R1")):
        doc["sides"][side]["paths"] = {"home": {name: dict(waypoints=[[0.] * 7] * 2, duration_s=0.)}}
    return doc


class Geometry:
    def target(self, control, *, depth=0.):
        return np.array([depth, 0., 0.]), np.array([1., 0., 0.])


CHAIN = SimpleNamespace(point=lambda q, palm, local: (np.array([q[0], 0., 0.]) + local, palm, ()))


def pose_for(doc):
    library = parse_library(doc)
    post = library.sides["right"].postures["R1"]
    hand = SimpleNamespace(side="right", fingers={"thumb": CHAIN})
    return source.prepare_finger(Geometry(), hand, np.eye(4), post, post.reach[0])


@pytest.mark.parametrize("error", ["missing", "order", "rest_finger", "rest_arm", "uncertified", "model"])
def test_loader_rejects_bad_certified_paths(error):
    row = certified_entry("rs")
    doc = document(row)
    path = row["path"]
    waypoints = path["waypoints"]
    if error == "missing":
        waypoints.pop()
    elif error == "order":
        waypoints[1], waypoints[2] = waypoints[2], waypoints[1]
    elif error == "rest_finger":
        waypoints[0]["finger_q"][0] += .001
    elif error == "rest_arm":
        waypoints[0]["arm_q"][0] += .002
    elif error == "uncertified":
        path["certified"] = False
    else:
        path["model"] = "cubic"
    with pytest.raises(ValueError, match="path"):
        parse_library(doc)


@pytest.mark.parametrize("control", ["a", "rs"])
@pytest.mark.parametrize("rest", [-.012, -.003])
def test_hover_uses_fk_along_the_certified_segment(monkeypatch, control, rest):
    monkeypatch.setattr(source, "solve_point", lambda *a, **kw: pytest.fail("certified path called IK"))
    pose = pose_for(document(certified_entry(control, rest=rest)))
    fraction = min(1., max(0., (-.006 - rest) / -rest))
    np.testing.assert_allclose(pose.q_hover, [max(rest, -.006), .2 * fraction, 0., 0.], atol=.00005)
    point, _, _ = CHAIN.point(pose.q_hover, np.eye(4), np.zeros(3))
    assert point[0] == pytest.approx(max(rest, -.006), abs=.00005)


def test_stick_schedule_follows_each_segment_and_reverses(monkeypatch):
    monkeypatch.setattr(source, "solve_point", lambda *a, **kw: pytest.fail("certified path called IK"))
    pose = pose_for(document(certified_entry("rs")))
    step = ScheduledStep(0, 0, "rs", "right", "thumb", "tilt", .3, .7, ramp_s=.1)
    rest, hover, land = pose.q_away, pose.q_hover, pose.q_land
    switch = np.array([0., .2, .2, 0.])
    segments = ((rest, hover), (hover, land), (land, switch), (switch, pose.q_cmd))

    def lies_on(q, a, b):
        delta = b - a
        scale = np.clip((q - a) @ delta / (delta @ delta), 0, 1)
        return np.linalg.norm(q - a - scale * delta) < 1e-9

    def joints(now):
        return source.finger_at(pose, (step,), 0., now)[0]

    for now in np.linspace(0., 1., 400):
        assert any(lies_on(joints(now), a, b) for a, b in segments)
    np.testing.assert_allclose(joints(.3), land)
    np.testing.assert_allclose(joints(.4), pose.q_cmd)
    np.testing.assert_allclose(joints(.33), joints(.77))
    np.testing.assert_allclose(joints(.8), land, atol=1e-12)
    np.testing.assert_allclose(joints(.8 + c.RAMP_S), hover, atol=1e-12)


def test_old_entries_use_the_scaffold_builder(monkeypatch):
    calls = []

    def solve(chain, q, palm, point, normal, target, push, **kwargs):
        calls.append(target[0])
        return SimpleNamespace(q=np.array(q), error_m=0.)

    monkeypatch.setattr(source, "solve_point", solve)
    pose_for(document(entry("rs", "thumb", state="tilt:0:0.5")))
    assert calls == [-.006, c.DISH_TILT_M]


def test_modeled_ramp_keeps_optional_land_on_a_capped_press(monkeypatch):
    row = certified_entry("rs")
    row.update(control="a", state="press")
    monkeypatch.setattr(source, "solve_point", lambda *a, **kw: pytest.fail("certified path called IK"))
    pose = pose_for(document(row))
    step = ScheduledStep(0, 0, "a", "right", "thumb", "press", .3, .35, ramp_s=.1)
    joints = lambda now: source.finger_at(pose, (step,), .18, now)[0]
    np.testing.assert_allclose(joints(.3), pose.q_hover, atol=1e-12)
    np.testing.assert_allclose(joints(.35), pose.q_cmd, atol=1e-12)
    # Segment distances sum to approximately 0.40018 rad, so half of
    # the capped ramp has passed land and is moving toward switch.
    point = joints(.325)
    assert point[0] == 0.
    assert point[1] == .2
    assert 0. < point[2] < .2


def test_path_plan_and_runtime_share_the_modeled_cue(monkeypatch):
    library = timed_library(document(certified_entry()), {("right", "R1", "thumb"): primitive()})
    monkeypatch.setattr(source, "scene_geometry", lambda *_: Geometry())
    monkeypatch.setattr(source, "ArmModel", lambda _, side: SimpleNamespace(
        side=side, home=np.zeros(7), hand_pose=lambda q: np.eye(4)))
    monkeypatch.setattr(source, "HandModel", lambda _, side: SimpleNamespace(side=side, fingers={"thumb": CHAIN}))
    monkeypatch.setattr(source, "prepare_play_pose", lambda *_: PlayPose(np.zeros(7), ()))
    monkeypatch.setattr(source, "solve_point", lambda *a, **kw: pytest.fail("certified path called IK"))
    runtime = source.FreeAutopilotSource(None, library, scene=None, control_hz=60)
    trial = QteTrial("button", "a", "press_n", .4, .4, n=2, lead_L=.2, T_s=1/60)
    schedule = SimpleNamespace(trials=(trial,), end_s=1., control_hz=60, profile_id="synthetic", seed=1)
    plan = plan_record(schedule, library, {"left": 0., "right": 0.})
    row, = plan["cues"]
    assert list(plan["header"]["primitive_basis"].values()) == ["certified-path"]
    for now, cues in poll_grid(schedule, QteRevelation(schedule.trials)):
        runtime.deliver(cues, origin_s=0.)
        runtime.poll(now)
    runtime.finish(1.)
    job = runtime.controller.jobs[row["cue_id"]]
    assert job.decision == row["decision"] == "assigned"
    assert job.timing.first_start == row["simulated_first_contact_s"]
    assert job.timing.predicted_closure == row["simulated_closure_s"]
    assert job.timing.release == row["simulated_release_s"]


@pytest.mark.parametrize(("offset", "state"), [(1., "deflected"), (.4, "ready")])
def test_arm_rest_uses_station_deadband_and_logs_signed_deflection(offset, state):
    library, arm = streaming_arm(streaming_doc())
    right = PredictedArm(library.sides["right"], library.settle_s, 0.)
    queue = QueueController(library, {"left": arm, "right": right}, 60)
    queue.tick(0., [])
    queue.tick(.01, [])
    queue.tick(.411, [])
    queue.tick(.5, [cue(start=2.2)])
    queue.tick(1.501, [])
    deviation = [offset, -offset / 2, 0., 0., 0., 0., 0.]
    arm.measured = arm.target + np.radians(deviation)
    queue.tick(1.51, [])
    queue.tick(1.511, [])
    queue.tick(1.90, [])
    assert arm.state == "settle"
    queue.tick(1.912, [])
    assert arm.state == state
    job = queue.jobs["cue"]
    assert job.timing.steps
    queue.finish()
    row = decision_record(job, True)
    assert row["arm_ready_s"] == 1.912
    assert row["arm_deflected"] is (state == "deflected")
    assert row["arm_deflection_deg"] == pytest.approx(deviation)
    if state == "deflected":
        assert row["final_predicted_satisfied"] is False
        assert row["final_predicted_shortfall"]["reason"] == "arm_deflected"

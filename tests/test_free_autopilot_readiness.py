"""Replay synthetic arm observations at the runtime's polling boundary."""

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.control.joint_motion import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import constants
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import DEFAULT_LIBRARY, load_library, parse_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import ArmPath, PlayPose, StreamingArm

from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import PredictedArm, QueueController

from test_free_autopilot import cue, entry, library_doc, posture


def transition_doc(multiplier=1 / 2):
    deadband_deg = load_profile("station")["arm"]["deadband_deg"]
    origin = posture("R0")
    destination = posture("R1", entry(), arm_deg=deadband_deg * multiplier)
    speed, settle_s = 30., .4
    duration = math.degrees(destination["arm_q"][0]) / speed
    doc = library_doc([posture("L0")], [origin, destination], speed=speed, settle=settle_s,
                      switch=duration + settle_s)
    doc["sides"]["right"]["paths"] = {
        "R0": {"R1": {"waypoints": [origin["arm_q"], destination["arm_q"]], "duration_s": duration}},
    }
    return doc


def ready_arm(multiplier=1 / 2):
    doc = transition_doc(multiplier)
    speed, settle_s = doc["motion"]["arm_speed_deg_s"], doc["motion"]["settle_s"]
    library = parse_library(doc)
    side = library.sides["right"]
    poses = {name: PlayPose(np.asarray(value.arm_q), ()) for name, value in side.postures.items()}
    arm = StreamingArm(SimpleNamespace(side="right", home=np.zeros(7)), side, poses, speed, settle_s)
    for now in (0., .01, settle_s + .02):
        arm.advance(now)
    assert arm.state == "ready"
    return arm


def test_sub_deadband_switch_reuses_completed_stillness_dwell():
    arm = ready_arm()
    start = .8
    arm.advance(start)
    arm.switch("R1", start)
    assert arm.state == "ready"
    assert arm.ready_at == arm.predicted_ready(start) == start
    assert arm.target[0] == 0.
    complete = arm.move_end + .001
    arm.advance(complete)
    assert arm.state == "ready"
    assert arm.target[0] == pytest.approx(arm.poses["R1"].q[0])


def test_sub_deadband_switch_waits_only_for_remaining_stillness():
    arm = ready_arm()
    motion_poll = .7
    arm.measured = np.radians([2 * constants.SETTLE_MOTION_DEG, 0., 0., 0., 0., 0., 0.])
    arm.advance(motion_poll)
    start = .8
    arm.advance(start)
    arm.switch("R1", start)
    complete = arm.move_end + .001
    arm.advance(complete)
    assert arm.state == "settle"
    expected = start + arm.settle_s
    estimated = arm.predicted_ready(complete)
    arm.advance(expected - .001)
    assert arm.state == "settle"
    arm.advance(expected)

    assert arm.state == "ready"
    assert arm.ready_at == expected
    assert estimated == pytest.approx(expected)


def test_exactly_at_deadband_is_admitted():
    arm = ready_arm(multiplier=1.)
    start = .8
    arm.advance(start)
    arm.switch("R1", start)
    assert arm.state == "moving"
    changed_at = arm.move_end + .001
    arm.advance(changed_at)

    assert arm.admitted_at == changed_at
    assert arm.admitted_target_deg[0] == arm.deadband_deg
    assert arm.state == "settle"


def test_near_endpoint_does_not_hide_an_admitted_intermediate_reference():
    arm = ready_arm()
    excursion = arm.target.copy()
    excursion[0] += math.radians(2 * constants.APPROACH_STEP_DEG)
    path = ArmPath(np.array([arm.target, excursion, arm.poses["R1"].q]), 0., True)
    now = .8
    arm.advance(now)
    arm._start(path, "R0", "R1", now, False)
    assert not arm.writer_held
    arm.advance(now + 2 * constants.APPROACH_STEP_DEG / arm.speed)
    assert arm.admitted_at is not None
    assert arm.state == "moving"


@pytest.mark.parametrize(("outside", "state"), [(False, "ready"), (True, "deflected")])
def test_real_move_still_waits_for_measured_stillness_after_last_reference(outside, state):
    arm = ready_arm(multiplier=4)
    start = .8
    arm.advance(start)
    arm.switch("R1", start)
    last_reference = arm.move_end + .001
    offset = np.radians([arm.deadband_deg * 2 if outside else 0., 0., 0., 0., 0., 0., 0.])
    arm.measured = arm.poses["R1"].q + offset
    arm.advance(last_reference)
    first_still = last_reference + .01
    arm.advance(first_still)
    assert arm.state == "settle"
    assert arm.predicted_ready(first_still) == pytest.approx(first_still + arm.settle_s)
    arm.advance(first_still + arm.settle_s - .001)
    assert arm.state == "settle"
    ready = first_still + arm.settle_s + .001
    arm.advance(ready)
    assert arm.state == state
    assert arm.ready_at == ready
    arm.measured = np.zeros(7)
    arm.advance(ready + .02)
    assert arm.state == state and arm.ready_at == ready


def switch_cost(doc, cost):
    doc["sides"]["right"]["switch_s"]["R0"]["R1"] = cost
    return doc


def test_reader_accepts_zero_switch_cost_with_nonzero_stream_duration():
    side = parse_library(switch_cost(transition_doc(), 0.)).sides["right"]
    assert side.travel("R0", "R1") == 0.
    assert side.stream_duration("R0", "R1") > 0.


def queue_for(doc, *, control_hz=60):
    library = parse_library(doc)
    arms = {side: PredictedArm(record, library.settle_s, 0.) for side, record in library.sides.items()}
    return QueueController(library, arms, control_hz)


def test_null_switch_is_explicitly_unavailable():
    subject = queue_for(switch_cost(transition_doc(), None))
    subject.tick(1., [cue(start=1.2)])
    job = subject.jobs["cue"]
    assert job.decision == "unreachable"
    assert "no timing certificate" in job.reason
    assert subject.arms["right"].posture == "R0"


def test_null_home_switch_leaves_the_side_unavailable():
    doc = transition_doc()
    doc["sides"]["right"]["switch_s"]["home"] = {"R0": None}
    subject = queue_for(doc)
    subject.tick(1., [cue(start=1.2)])
    job = subject.jobs["cue"]
    assert job.decision == "unreachable"
    assert "right/home->R0: no timing certificate" in job.reason


def switch_evidence(doc):
    return dict(model="declared-drive-readiness", deadband_deg=load_profile("station")["arm"]["deadband_deg"],
                motion_tolerance_deg=constants.SETTLE_MOTION_DEG, dwell_s=doc["motion"]["settle_s"],
                command_hz=60, require_target_deadband=False, skip_writer_held=True)


@pytest.mark.parametrize("field", ["deadband_deg", "dwell_s", "command_hz",
                                   "motion_tolerance_deg", "require_target_deadband", "skip_writer_held"])
def test_switch_model_rejects_incompatible_readiness(field):
    doc = transition_doc()
    model = switch_evidence(doc)
    model[field] = not model[field] if isinstance(model[field], bool) else model[field] + 1
    doc["sides"]["right"]["paths"]["R0"]["R1"]["switch_model"] = model
    with pytest.raises(ValueError, match=rf"switch_model\.{field}"):
        queue_for(doc)


def test_reader_keeps_current_asset_costs_and_reads_separate_stream_time():
    supplied = json.loads(DEFAULT_LIBRARY.read_text())["sides"]["right"]
    library = load_library(DEFAULT_LIBRARY)
    side = library.sides["right"]
    path = supplied["paths"]["R0"]["R1"]
    assert side.paths["R0", "R1"].switch_model == path.get("switch_model")
    assert side.travel("R0", "R1") == supplied["switch_s"]["R0"]["R1"]
    assert side.stream_duration("R0", "R1") == path["duration_s"]
    assert side.travel("home", "R0") == supplied["switch_s"]["home"]["R0"]


def test_planner_uses_zero_cost_at_delivery_with_stream_time_kept():
    doc = switch_cost(transition_doc(), 0.)
    path = doc["sides"]["right"]["paths"]["R0"]["R1"]
    path["switch_model"] = switch_evidence(doc)
    subject = queue_for(doc)
    now = 1.
    subject.tick(now, [cue(start=1.2)])
    job = subject.jobs["cue"]
    assert job.decision == "assigned"
    assert job.planned_ready == job.arm_ready == job.delivered == now
    assert subject.arms["right"].move_end == pytest.approx(now + path["duration_s"])


def test_certified_home_cost_starts_on_first_stream_poll_after_finger_staging():
    from test_free_autopilot_startup import startup_doc

    doc = startup_doc()
    record = doc["sides"]["left"]
    path = record["paths"]["home"]["L0"]
    path["switch_model"] = switch_evidence(doc)
    record["switch_s"]["home"] = {"L0": 1.7}
    library = parse_library(doc)
    arm = PredictedArm(library.sides["left"], library.settle_s, path["duration_s"])
    assert arm.predicted_ready(0.) == pytest.approx(.134 + 1.7)
    arm.advance(.134)
    assert arm.move_end == pytest.approx(.134 + path["duration_s"])

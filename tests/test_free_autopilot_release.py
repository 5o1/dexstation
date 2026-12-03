"""Poll-driven release and recovery without a simulator."""

from dataclasses import replace
import math
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS, INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.free import make_free_controller
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import source
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.decisions import decision_record
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import PlayPose

from test_free_autopilot import cue, entry, library_doc, posture
from test_free_autopilot_timing import primitive, timed_library


@pytest.fixture
def controller(tmp_path, monkeypatch, request):
    doc = library_doc([posture("L0", entry(finger="thumb"))], [posture("R0")])
    library = timed_library(doc, {("left", "L0", "thumb"): primitive(cycle=.08)})
    if getattr(request, "param", True) is False:
        library = replace(library, primitives=None)
    monkeypatch.setattr(source, "scene_geometry", lambda *_: None)
    monkeypatch.setattr(source, "ArmModel", lambda *_: SimpleNamespace(home=np.zeros(7), hand_pose=lambda _: None))
    monkeypatch.setattr(source, "HandModel", lambda *_: None)
    monkeypatch.setattr(source, "prepare_play_pose", lambda *_: PlayPose(np.zeros(7), (np.zeros(7),) * 2))
    monkeypatch.setattr(source, "prepare_finger", lambda *_: source.FingerPose(
        np.zeros(4), np.ones(4) * .02, None, np.ones(4) * .1, "test", None))
    return make_free_controller(SimpleNamespace(spec=None), None, end_s=2., flatten=lambda obs: obs,
                                library_path=library, decisions_path=tmp_path / "decisions.jsonl",
                                control_hz=60)


def run(controller, request, high, *, until=1.4):
    controller.deliver((replace(request, T_s=1 / 60),), origin_s=0.)
    for poll in range(1 + int(until * 60)):
        now = math.ceil(poll * 1000 / 60) / 1000
        signals = np.zeros(len(CHANNELS))
        signals[INDICES["a"][0]] = high(now)
        controller.observe(SimpleNamespace(arm_q=[np.zeros(7)] * 2, gamepad_signal=signals))
        controller.poll(now)
    controller.finish(until)
    return controller.source.controller.jobs[request.id]


def test_late_rise_releases_after_first_high_poll_not_forecast(controller):
    job = run(controller, cue(start=.3), lambda now: .5 if .36 <= now < .45 else 0.)
    assert job.predicted.release == .347
    assert job.release == .384
    row = decision_record(job, True)
    assert row["measured_onsets_s"] == [.367]
    assert row["measured_releases_s"] == [.384]
    assert row["release_fallback"] == {"count": 0, "press_indices": [], "reasons": []}
    frames = {event["scheduled_sim_time_s"]: event["header"]["frame_id"]
              for event in controller.source.events if event["channel"] == "left_hand"}
    assert frames[.367].endswith(":press")
    assert frames[.384].endswith(":release")


@pytest.mark.parametrize(("hold", "release"), [(None, .4), (.2, .6)])
def test_no_rise_releases_at_the_deadline_poll_and_finishes(controller, hold, release):
    job = run(controller, cue(start=.3, hold=hold), lambda _: False)
    # 330 ms forecast onset + the high budget + 40 ms, rounded up to a poll.
    assert job.release == release and job.final
    row = decision_record(job, True)
    assert row["measured_onsets_s"] == [None]
    assert row["release_fallback"] == {"count": 1, "press_indices": [0], "reasons": ["no_rise"]}
    assert row["final_predicted_satisfied"] is False


def test_hold_restarts_qualification_after_a_low_poll(controller):
    job = run(controller, cue(start=.3, hold=.2), lambda now: .36 <= now < .39 or .41 <= now < .7)
    row = decision_record(job, True)
    assert row["measured_onsets_s"] == [.367]
    assert row["measured_releases_s"] == [.634]


@pytest.mark.parametrize(("hold", "release"), [(None, .434), (.2, .634)])
def test_single_high_poll_releases_at_hard_deadline_and_finishes(controller, hold, release):
    job = run(controller, cue(start=.3, hold=hold), lambda now: now == .367)
    row = decision_record(job, True)
    assert row["measured_onsets_s"] == [.367]
    assert row["measured_releases_s"] == [release]
    assert row["release_fallback"] == {"count": 1, "press_indices": [0], "reasons": ["not_sustained"]}
    assert job not in controller.source.controller.queues["left"]


def test_same_finger_train_waits_for_measured_release_opening_and_off_time(controller):
    job = run(controller, cue(start=.3, n=2), lambda now: .36 <= now < .4 or .46 <= now < .55)
    row = decision_record(job, True)
    assert row["measured_releases_s"] == [.384, .484]
    assert job.timing.steps[1].start == pytest.approx(.384 + .010 + .017)
    assert job.timing.steps[1].start >= job.predicted.steps[1].start
    assert row["first_contact_s"] == .3 and row["release_s"] == .484


def test_delay_omits_unstarted_press_that_would_close_outside_window(controller):
    job = run(controller, cue(start=.3, window=.12, n=2), lambda now: .36 <= now < .4)
    assert len(job.predicted.steps) == 2
    assert len(job.timing.steps) == 1
    row = decision_record(job, True)
    assert row["measured_releases_s"] == [.384, None]
    assert row["final_predicted_shortfall"]["missing_edges"] == 1


@pytest.mark.parametrize("controller", [False], indirect=True)
def test_scaffold_without_timing_table_keeps_open_loop_release(controller):
    job = run(controller, cue(start=.3), lambda _: False)
    assert job.release == pytest.approx(.8)
    assert job.release_state is None

"""Fixed cue translation and external-clock wiring without a simulator."""

from dataclasses import replace
from fractions import Fraction
from math import pi
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_plan import DIRECTIONS
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_source import _direction_name
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_tasks import Step, direction_vector
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS, INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte import legacy
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.cues import QteCue, QteRevelation
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.decode import binary_states
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial


def cue(**changes):
    return replace(QteCue("opaque", "a", "press_n", 2.0, 0.1, 1, None, 1 / 60,
                          None, None, None, None), **changes)


@pytest.mark.parametrize(("count", "window", "intervals"), [
    (1, 0.05, [(2.0, 2.2)]),
    (1, 1.0, [(2.0, 2.5)]),
    (2, 1.0, [(2.0, 2.25), (2.5, 2.75)]),
    (20, 5.0, [(start, start + 0.125) for start in (
        2.0, 2.25, 2.5, 2.75, 3.0, 3.25, 3.5, 3.75, 4.0, 4.25,
        4.5, 4.75, 5.0, 5.25, 5.5, 5.75, 6.0, 6.25, 6.5, 6.75,
    )]),
])
def test_press_steps(count, window, intervals):
    timeline = legacy.QteLegacyTimeline(end_s=2.0 + window)
    assert timeline.steps() == []
    timeline.deliver([cue(n=count, T_w=window)], origin_s=0.0)
    assert timeline.steps() == [
        Step(0, k, "a", "right", "thumb", "press", start, end, None, 1.0)
        for k, (start, end) in enumerate(intervals)
    ]
    assert timeline.current()["end"] == 2.0 + window


@pytest.mark.parametrize(("control", "side", "finger"), [
    ("a", "right", "thumb"), ("lt", "left", "index"),
])
def test_hold_end_and_trigger_amount(control, side, finger):
    timeline = legacy.QteLegacyTimeline(end_s=6.0)
    timeline.deliver([
        cue(id="press", control="rt"),
        cue(control=control, kind="hold_t", t_c=3.0, T_w=0.5, n=None, t=2.0),
    ], origin_s=0.0)
    assert timeline.steps() == [
        Step(0, 0, "rt", "right", "index", "press", 2.0, 2.2, None, 1.0),
        Step(0, 1, control, side, finger, "hold", 3.0, 5.5, None, 1.0),
    ]


@pytest.mark.parametrize(("theta", "xy"), [
    (pi / 2, (0.0, 1.0)),
    (5 * pi / 4, (-2**-0.5, -2**-0.5)),
])
def test_stick_direction_and_amount(theta, xy):
    timeline = legacy.QteLegacyTimeline(end_s=6.0)
    timeline.deliver([cue(control="ls", kind="hold_t", T_w=0.25, n=None, t=1.5,
                          target_r=0.75, target_theta_rad=theta)], origin_s=0.0)
    step, = timeline.steps()
    assert step.direction == pytest.approx(xy)
    assert replace(step, direction=None) == Step(
        0, 0, "ls", "left", "thumb", "tilt", 2.0, 3.75, None, 0.75,
    )
    if theta == pi / 2:
        assert step.direction == pytest.approx(direction_vector("up"))
        assert _direction_name(step.direction) == "up"
        raw = np.zeros((1, len(CHANNELS)))
        raw[0, list(INDICES["ls"])] = (0.0, -0.75)
        _, sticks, errors = binary_states([0.0], raw, SDL3_LAYOUT_ID, CHANNELS)
        assert errors == []
        assert sticks["ls"][0] == pytest.approx(np.array(DIRECTIONS["up"]) * step.amount)


def test_unsupported_control_and_legacy_gap_leave_no_steps():
    timeline = legacy.QteLegacyTimeline(end_s=6.0)
    timeline.deliver([
        cue(id="unknown", control="guide"),
        cue(id="dense", n=20, T_w=2.0),
        cue(control="a", t_c=5.0),
    ], origin_s=0.0)
    assert [step.start for step in timeline.steps()] == [5.0]
    assert timeline.cue_results["unknown"]["reason"] == "unsupported_control"
    assert timeline.cue_results["dense"]["reason"] == "same_finger_gap"
    assert timeline.cue_results["dense"]["step_count"] == 20
    assert timeline.cue_results["opaque"]["status"] == "scheduled"


def test_cue_ids_are_opaque_and_never_part_of_legacy_steps_or_catalog():
    trial = QteTrial(id="evaluator-secret", control="a", kind="press_n", t_c=2.0,
                     T_w=0.1, n=1, lead_L=0.2, T_s=Fraction(1, 60))
    revelation = QteRevelation([trial])
    assert revelation.visible(1.79) == ()
    disclosed, = revelation.visible(1.8)
    assert disclosed.id != trial.id
    first = legacy.QteLegacyTimeline(end_s=4.0)
    second = legacy.QteLegacyTimeline(end_s=4.0)
    first.deliver([disclosed, disclosed], origin_s=0.0)
    second.deliver([replace(disclosed, id="deliberately-not-numeric")], origin_s=0.0)
    assert first.steps() == second.steps() == [
        Step(0, 0, "a", "right", "thumb", "press", 2.0, 2.2),
    ]
    assert first.doc == second.doc
    assert first.current() == second.current()
    assert trial.id not in repr((first.steps(), first.doc, first.current(), first.cue_results))
    assert disclosed.id not in repr((first.steps(), first.doc, first.current()))
    assert set(first.cue_results) == {disclosed.id}


@pytest.mark.parametrize("phase", ["observe", "poll"])
def test_factory_recovers_from_source_error_and_delivers_later_cue(monkeypatch, phase):
    class Source:
        def __init__(self, spec, tasks_path, *, scene, external_clock):
            assert spec is scene.spec and tasks_path is None
            assert external_clock.steps() == [] and external_clock.origin == 0.0
            self.timeline = external_clock
            self.controls = {"a": {}}
            self.modes = {"left": [], "right": [{"controls": ["a"]}]}

        def contact_reader(self, backend):
            return backend

        def sense_contacts(self, reader):
            assert reader == "contact reader"

        def observe(self, observation):
            assert observation == "flat"
            if phase == "observe" and any(step.start == 2.0 for step in self.timeline.steps()):
                raise ValueError("rejected by source")

        def poll(self, now):
            if phase == "poll" and now == 2.0:
                raise ValueError("rejected by source")
            return tuple(step.start for step in self.timeline.steps())

    monkeypatch.setattr(legacy, "IkAutopilotSource", Source)
    controller = legacy.make_legacy_controller(SimpleNamespace(spec=object()), "contact reader",
                                               end_s=6.0, flatten=lambda observation: observation[0])
    controller.deliver([cue(), cue(id="uncovered", control="b")], origin_s=0.0)
    controller.observe(("flat",))
    assert controller.poll(2.0) == ()
    result = controller.actuation_record()["cues"]
    assert result["uncovered"]["reason"] == "unsupported_control"
    assert result["opaque"] == {
        "status": "not_actuated", "step_count": 1, "reason": "legacy_source_error",
        "detail": f"{phase} at 2.000 s: ValueError: rejected by source",
    }
    controller.deliver([cue(id="later", t_c=3.0)], origin_s=0.0)
    controller.observe(("flat",))
    assert controller.poll(3.0) == (3.0,)

"""Primitive-table validation and shared offline/runtime actuation timing."""

from dataclasses import replace
import json
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import FREE_PRIMITIVES_SCHEMA
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.decisions import decision_record
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import load_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.plan import plan_record
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import PredictedArm, QueueController, step_ramps
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.primitives import (
    MODEL, NO_FEASIBLE_RAMP, SCAFFOLD, entry_key, load_primitives, select_ramp, solve_primitive,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.source import FingerPose, finger_at

from test_free_autopilot import cue, entry, library_doc, posture


def test_bisects_an_uncertified_boundary_and_keeps_an_evaluated_pass():
    visited = []

    def predicate(ticks):
        visited.append(ticks)
        return ticks >= 73

    assert select_ramp(predicate)[0] == 73
    assert visited[:2] == [200, 1]
    assert len(visited) <= 10
    visited.clear()
    def nonmonotone(ticks):
        visited.append(ticks)
        return ticks == 2 or ticks >= 73

    assert select_ramp(nonmonotone)[0] == 73
    assert 73 in visited and 2 not in visited
    assert select_ramp(lambda ticks: ticks == 1)[0] is None
    assert select_ramp(lambda ticks: True)[0] == 1


def test_primitive_records_largest_evaluated_failure(monkeypatch):
    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import source

    monkeypatch.setattr(source, "finger_references",
                        lambda motion, side, finger, away, pose, steps, start, ticks, hz: np.zeros((ticks, 3)))

    class Model:
        robot_q = np.zeros(10)
        arm_dofs = 7
        off = .55

        def equilibrium(self):
            return np.zeros(1)

        def evaluate(self, schedule, ticks, *, initial_state):
            duration = (ticks - 120 - 500) // 2
            travel = np.zeros(ticks + 1)
            rises, falls = (), ()
            if duration >= 73:
                rises, falls = (120 + duration,), (120 + duration + 251,)
                travel[rises[0]:falls[0]] = 1.
            return SimpleNamespace(rises=rises, falls=falls, first_rise_tick=rises[0] if rises else None,
                                   travel=travel, peak_force_n=.5, approach_speed_m_s=.2)

    result = solve_primitive(Model(), None, 2., motion=None, side="left",
                             entry=SimpleNamespace(control="a", finger="index"), away={}, control_hz=60)
    assert result["ramp_s"] == pytest.approx(.073)
    assert result["largest_failing_ramp_s"] == pytest.approx(.072)
    assert result["minimality"] == "uncertified"
    assert any(row["ramp_ticks"] == 73 and row["predicate"] for row in result["predicate_trace"])


@pytest.fixture
def table_files(tmp_path):
    doc = library_doc(
        [posture("L0", entry("a", "middle"), entry("a", "pinky"),
                 entry("ls", "index", "tilt:0:0.5"))], [posture("R0")],
    )
    library_path = tmp_path / "library.json"
    library_path.write_text(json.dumps(doc))
    library = load_library(library_path)
    middle, pinky, stick = library.sides["left"].postures["L0"].reach
    record = dict(schema=FREE_PRIMITIVES_SCHEMA, library_sha256=library.sha256, model=MODEL,
                  parameter_sources={"test": "synthetic"}, entries={
        entry_key("left", "L0", middle): dict(model=MODEL, status="feasible", ramp_s=.080,
                                             closure_delay_s=.051, fall_delay_s=.061),
        entry_key("left", "L0", pinky): dict(model=MODEL, status=NO_FEASIBLE_RAMP),
        entry_key("left", "L0", stick): dict(model=SCAFFOLD),
    })
    return tmp_path / "primitives.json", library, record


def test_primitive_schema_and_digest(table_files):
    path, library, record = table_files
    path.write_text(json.dumps(record))
    table = load_primitives(path, library)
    assert len(table.sha256) == 64
    middle, pinky, stick = library.sides["left"].postures["L0"].reach
    assert table.get("left", "L0", middle).ramp_s == .080
    assert table.get("left", "L0", pinky).model == NO_FEASIBLE_RAMP
    assert table.get("left", "L0", stick).model == SCAFFOLD
    path.write_text(json.dumps({**record, "schema": "wrong"}))
    with pytest.raises(ValueError, match="primitive schema"):
        load_primitives(path, library)
    path.write_text(json.dumps({**record, "library_sha256": "wrong"}))
    with pytest.raises(ValueError, match="different posture library"):
        load_primitives(path, library)


def test_runtime_ramp_and_plan_delay_use_the_same_table(table_files):
    from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial

    path, library, record = table_files
    path.write_text(json.dumps(record))
    library = replace(library, primitives=load_primitives(path, library))
    arms = {side: PredictedArm(item, library.settle_s, 0.) for side, item in library.sides.items()}
    planner = QueueController(library, arms, 60)
    request = cue(n=2, start=1., window=.24)
    planner.tick(0., [request])
    job = planner.jobs[request.id]
    assert [item.finger for item in job.entries] == ["middle"]
    step, following = job.timing.steps
    assert step.ramp_s == .080
    assert step_ramps(step, following) == pytest.approx((.060, .060))
    assert step_ramps(following, None) == pytest.approx((.060, .080))
    pose = FingerPose(np.array([0.]), np.array([1.]), None, np.array([2.]), "away_fingers", None)
    assert finger_at(pose, job.timing.steps, job.timing.materialized, step.start + .030)[0] == pytest.approx([1.5])
    assert finger_at(pose, job.timing.steps, job.timing.materialized, following.end + .040)[0] == pytest.approx([1.5])
    assert decision_record(job, False)["predicted_closure_s"] is None

    trial = QteTrial("trial", "a", "press_n", 1., .4, 2, None, 1., 1/30)
    schedule = SimpleNamespace(trials=(trial,), end_s=2., control_hz=60, profile_id="test", seed=0)
    plan = plan_record(schedule, library, {"left": 0., "right": 0.})
    row, = plan["cues"]
    assert row["predicted_first_contact_s"] == pytest.approx(1.)
    assert row["predicted_closure_s"] == pytest.approx(1.051)
    assert plan["header"]["primitives_sha256"] == library.primitives.sha256

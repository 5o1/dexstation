import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import FREE_PRIMITIVES_TIMING_SCHEMA
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.cues import QteRevelation
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import _press
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import source
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.decisions import decision_record
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import parse_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import PlayPose
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.plan import plan_record, poll_grid
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import (
    PredictedArm, QueueController, translate,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.primitives import (
    MODEL, PressTrain, Primitive, entry_key, load_primitives,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.release import EventRelease

from test_free_autopilot import cue, entry, library_doc, posture


def timed_library(doc, timing):
    library = parse_library(doc)
    return replace(library, primitives=SimpleNamespace(
        get=lambda side, posture, reach: timing[side, posture, reach.finger],
        path=Path("synthetic"), sha256="synthetic", excluded_entries={}, timed=True,
    ))


def primitive(delay=.030, cycle=.130, ramp=.010, opening=.010):
    return Primitive(ramp, delay, opening, MODEL,
                     {17: PressTrain(delay, opening, cycle), 34: PressTrain(delay, opening, cycle)})


def test_v2_loads_isolated_and_sustained_edge_delays(tmp_path):
    library = parse_library(library_doc([posture("L0", entry())], [posture("R0")]), digest="abc")
    reach, = library.sides["left"].postures["L0"].reach
    table = tmp_path / "primitives.json"
    table.write_text(json.dumps(dict(schema=FREE_PRIMITIVES_TIMING_SCHEMA, library_sha256="abc",
                                     entries={entry_key("left", "L0", reach): dict(
                                         model=MODEL, status="feasible", ramp_s=.020, closure_delay_s=.031,
                                         opening_delay_s=.016, press_trains={"17": dict(
                                             status="verified", closure_delay_s=.042, opening_delay_s=.020,
                                             cycle_min_s=.1)})})))
    result = load_primitives(table, library).get("left", "L0", reach)
    assert result.fall_delay_s == .016
    assert result.trains[17] == PressTrain(.042, .020, .1)


def test_one_press_and_hold_use_model_edge_plus_required_high_time():
    reach, = parse_library(library_doc([posture("L0", entry())], [posture("R0")])).sides["left"].postures["L0"].reach
    entry_model = {reach: primitive(delay=.060)}
    press = translate(replace(cue(window=.060), T_s=1/60), "left", (reach,), 0., 0, entry_model)
    assert press.predicted_closure == 1.060
    assert press.release == 1.077
    assert press.outcome.press_on_s == (.027,)
    late = translate(replace(cue(window=.059), T_s=1/60), "left", (reach,), 0., 0, entry_model)
    assert not late.steps
    assert late.outcome.record()["predicted_infeasible_late"]
    assert late.outcome.lateness_s == .001
    hold = translate(replace(cue(window=.060, hold=.2), T_s=1/30), "left", (reach,), 0., 0, entry_model)
    assert hold.release == 1.294


@pytest.mark.parametrize(("window", "count", "missing"), [(.170, 3, 0), (.170, 4, 1)])
def test_later_two_finger_set_beats_earlier_single_and_minimizes_shortfall(window, count, missing):
    doc = library_doc([posture("L0", entry(finger="thumb"))],
                      [posture("R0", entry(finger="index", margin=5), entry(finger="middle"))])
    library = timed_library(doc, {("left", "L0", "thumb"): primitive(),
                                  ("right", "R0", "middle"): primitive(),
                                  ("right", "R0", "index"): primitive()})
    arms = {side: PredictedArm(data, 0., .89 if side == "right" else 0.)
            for side, data in library.sides.items()}
    queue = QueueController(library, arms, 60)
    queue.tick(0., [replace(cue(window=window, n=count), T_s=1/60)])
    chosen = queue.jobs["cue"]
    assert chosen.decision == "assigned" and chosen.side == "right"
    assert [step.finger for step in chosen.predicted.steps] == ["index", "middle", "index"]
    assert chosen.predicted.outcome.onsets == (1.040, 1.097, 1.170)
    assert chosen.predicted.outcome.missing_edges == missing
    assert chosen.minimum_predicted_fingers == (None if missing else 2)
    assert all(gap >= .017 for gap in chosen.predicted.outcome.press_off_s)
    observed = np.zeros(1300, dtype=bool)
    rises = np.rint(np.array(chosen.predicted.outcome.onsets) * 1000).astype(int)
    for rise, duration in zip(rises, chosen.predicted.outcome.press_on_s):
        observed[rise:rise + round(duration * 1000)] = True
    flags, _ = _press(QteTrial("test", "a", "press_n", 1., window, count, T_s=1/60), observed, rises)
    assert flags == (["insufficient_edges"] if missing else [])
    assert chosen.runner_up["side"] == "left"
    assert chosen.runner_up["predicted_onset_s"] < chosen.predicted.predicted_closure
    assert decision_record(chosen, False)["predicted_infeasible_cadence"] == bool(missing)


def test_tied_missing_counts_prefer_least_lateness():
    doc = library_doc([posture("L0", entry())], [posture("R0", entry())])
    library = timed_library(doc, {("left", "L0", "middle"): primitive(delay=.060),
                                  ("right", "R0", "middle"): primitive(delay=.030)})
    arms = {side: PredictedArm(data, 0., .395 if side == "right" else 0.)
            for side, data in library.sides.items()}
    queue = QueueController(library, arms, 60)
    queue.tick(0., [replace(cue(start=.5, window=.04), T_s=1/60)])
    chosen = queue.jobs["cue"]
    assert chosen.side == "right"
    assert chosen.predicted.outcome.lateness_s == .005
    assert chosen.runner_up["predicted_shortfall"] == dict(missing_edges=1, lateness_s=.020)


def test_offline_and_runtime_decisions_match_through_synthetic_press_sequence(monkeypatch):
    doc = library_doc([posture("L0", entry(finger="thumb"))],
                      [posture("R0", entry(finger="index", margin=5), entry(finger="middle"))])
    for side, name in (("left", "L0"), ("right", "R0")):
        doc["sides"][side]["paths"] = {"home": {name: dict(waypoints=[[0.] * 7] * 2, duration_s=0.)}}
    library = timed_library(doc, {("left", "L0", "thumb"): primitive(),
                                  ("right", "R0", "middle"): primitive(),
                                  ("right", "R0", "index"): primitive()})
    monkeypatch.setattr(source, "scene_geometry", lambda *_: None)
    monkeypatch.setattr(source, "ArmModel", lambda *_: SimpleNamespace(home=np.zeros(7), hand_pose=lambda _: None))
    monkeypatch.setattr(source, "HandModel", lambda *_: None)
    monkeypatch.setattr(source, "prepare_play_pose", lambda *_: PlayPose(np.zeros(7), (np.zeros(7),)))
    monkeypatch.setattr(source, "prepare_finger", lambda *args: source.FingerPose(
        np.zeros(len(args[-1].finger_q)), np.zeros(len(args[-1].finger_q)), None,
        np.asarray(args[-1].finger_q), "test", None))
    runtime = source.FreeAutopilotSource(None, library, scene=None, control_hz=60, feedback=EventRelease())
    schedule = SimpleNamespace(trials=(
        QteTrial("first", "a", "press_n", 1., .16, 3, T_s=1/60, lead_L=.5),
        QteTrial("second", "a", "press_n", 1.5, .20, 4, T_s=1/30, lead_L=.1),
        QteTrial("hold", "a", "hold_t", 2., .16, t=.2, T_s=1/60, lead_L=.2),
    ), control_hz=60, end_s=3., profile_id="synthetic", seed=1)
    plan = plan_record(schedule, library, {"left": 0., "right": 0.})
    for now, requests in poll_grid(schedule, QteRevelation(schedule.trials)):
        runtime.observe(SimpleNamespace(arm_q=[arm.target for arm in runtime.arms.values()],
                                        gamepad_signal=np.zeros(len(CHANNELS))))
        runtime.deliver(requests, origin_s=0.)
        runtime.poll(now)
    runtime.finish(schedule.end_s)
    for row in plan["cues"]:
        live = runtime.controller.jobs[row["cue_id"]]
        log = decision_record(live, True)
        # The offline forecast is open-loop. Live fallback and recovery
        # change timing and final satisfaction without changing these assignments.
        for key in ("decision", "side", "posture"):
            assert log[key] == row[key], (row["cue_id"], key)
        assert [reach.finger for reach in live.entries] == row["fingers"]
    assert runtime.controller.jobs[plan["cues"][0]["cue_id"]].release_state.fallback

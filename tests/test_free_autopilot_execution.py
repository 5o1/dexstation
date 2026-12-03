"""The plan and final log describe the timing the queue actually selected."""

import json
from types import SimpleNamespace

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.cues import QteRevelation
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.decisions import DecisionLog
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.plan import plan_record, poll_grid
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import (
    EXPIRED, PredictedArm, QueueController, offline_plan,
)

from test_free_autopilot import entry, library_doc, posture
from test_free_autopilot_timing import primitive, timed_library


def test_later_revealed_earlier_window_expires_the_first_cue_in_plan_and_final_log(tmp_path):
    library = timed_library(library_doc([posture("L0")], [posture("R1", entry("x", "thumb"))]),
                            {("right", "R1", "thumb"): primitive(delay=.043, ramp=.001)})
    schedule = SimpleNamespace(trials=(
        QteTrial("earlier-window", "x", "press_n", 174.631, .050, 1, lead_L=.8, T_s=1 / 30),
        QteTrial("first-reveal", "x", "press_n", 174.682, .075, 1, lead_L=1., T_s=1 / 30),
    ), control_hz=60, end_s=175., profile_id="synthetic", seed=5)
    home_durations = {"left": 0., "right": 174.517}

    simulation = offline_plan(library, schedule.control_hz, poll_grid(schedule, QteRevelation(schedule.trials)),
                              home_durations)
    first, second = simulation
    assert (first.delivered, second.delivered) == (173.684, 173.834)
    assert first.predicted.first_start == 174.682 and first.predicted.outcome.satisfied
    assert first.reason == EXPIRED and first.timing is None
    assert (second.timing.first_start, second.timing.release) == (174.637, 174.714)

    path = tmp_path / "controller-decisions.jsonl"
    log = DecisionLog(path)
    arms = {side: PredictedArm(item, library.settle_s, home_durations[side])
            for side, item in library.sides.items()}
    runtime = QueueController(library, arms, schedule.control_hz, log.write)
    for now, fresh in poll_grid(schedule, QteRevelation(schedule.trials)):
        runtime.tick(now, fresh)
    runtime.finish()
    log.close()
    snapshots = [json.loads(line) for line in path.read_text().splitlines()]
    decisions = {row["cue_id"]: row for row in snapshots}
    assert decisions[first.cue.id]["reason"] == EXPIRED

    plan = plan_record(schedule, library, home_durations)
    rows = {row["trial_id"]: row for row in plan["cues"]}
    row = rows["first-reveal"]
    assert row["predicted_satisfied"] is True
    assert row["predicted_first_contact_s"] == 174.682
    assert row["simulated_expired"] is True
    assert row["simulated_first_contact_s"] is row["simulated_release_s"] is row["simulated_closure_s"] is None
    assert row["final_predicted_satisfied"] is False
    assert row["final_predicted_shortfall"] == {"missing_edges": 1, "lateness_s": None}
    assert plan["header"]["prediction_fields_stage"] == "decision_time"

    row = rows["earlier-window"]
    assert row["simulated_expired"] is False
    assert (row["simulated_first_contact_s"], row["simulated_release_s"]) == (174.637, 174.714)
    assert row["simulated_closure_s"] == 174.680
    assert row["final_predicted_satisfied"] is True
    assert row["final_predicted_shortfall"] == {"missing_edges": 0, "lateness_s": 0.}

    for row in rows.values():
        matching = [item for item in snapshots if item["cue_id"] == row["cue_id"]]
        start, final = matching
        assert "final_predicted_satisfied" not in start
        for key in ("predicted_satisfied", "final_predicted_satisfied", "final_predicted_shortfall"):
            assert row[key] == final[key]

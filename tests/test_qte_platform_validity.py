"""Episode clock evidence and QTE decision intervals."""

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS, INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import score_trials
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial


TRIALS = (QteTrial("first", "a", "press_n", .99, .05, n=1),
          QteTrial("second", "a", "press_n", 1.4, .05, n=1))


def clock_break(reason, start, end):
    # These are 60 Hz platform ticks. They are not QTE's 1 kHz tick IDs.
    return dict(reason=reason, first_tick=58, last_tick=66, count=9,
                start_sim_time_s=start, end_sim_time_s=end)


def scale_bin(start, end, wall, minimum, p5):
    return dict(start_sim_time_s=start, end_sim_time_s=end, sim_duration_s=end - start,
                wall_duration_s=wall, mean=(end - start) / wall, min=minimum, p5=p5)


def episode(*breaks, status="invalid", **fields):
    return {"format": "dexhand-episode-v4", "platform_validity": {
        "run_id": "example", "status": status, "ticks": 180, "invalid_intervals": list(breaks),
    }, **fields}


def score(declaration=None, *, native=True, run_id="example"):
    ticks = np.arange(1601)
    times = ticks / 1000
    values = np.zeros((len(ticks), len(CHANNELS)))
    for onset in (1000, 1410):
        values[onset:onset + 34, INDICES["a"][0]] = 1
    options = {"native_clock": np.column_stack((ticks, ticks, times)), "physics_dt": .001} if native else {}
    return score_trials(times, values, SDL3_LAYOUT_V2_ID, TRIALS, .02,
                        inventory=CHANNELS, run_id=run_id,
                        platform_declaration=declaration, **options)


def statuses(result):
    return [(trial["condition"]["id"], trial["status"]) for trial in result["trials"]]


@pytest.mark.parametrize(("reason", "start", "end", "overlap"), [
    ("live_input_stale", .9, .98, (.956, .98)),  # Only the lookback overlaps.
    ("live_input_missing", 1, 1.02, (1, 1.02)),
    ("recording_frame_lost", 1.06, 1.12, (1.06, 1.073)),  # Only the pulse tail overlaps.
    ("session_failure", 1.073, 1.073, (1.073, 1.073)),
])
def test_genuine_break_voids_only_overlapping_trial(reason, start, end, overlap):
    result = score(episode(clock_break(reason, start, end)))
    assert result["void"] is False
    assert statuses(result) == [("second", "satisfied")]
    assert result["scored_trials"] == 1
    assert result["void_trials"] == [{
        "id": "first", "reasons": [reason], "time_scale": "unavailable",
        "platform_invalid_intervals": [{"reason": reason, "start_sim_time_s": overlap[0],
                                        "end_sim_time_s": overlap[1]}],
    }]


def test_break_between_trials_voids_nothing():
    result = score(episode(clock_break("recording_frame_lost", 1.074, 1.365)))
    assert statuses(result) == [("first", "satisfied"), ("second", "satisfied")]
    assert result.get("void_trials", []) == []


def test_bare_declaration_applies_to_timestamp_only_scoring():
    validity = episode(clock_break("session_failure", 1, 1))["platform_validity"]
    result = score(validity, native=False)
    assert statuses(result) == [("second", "satisfied")]
    assert result["void_trials"][0]["reasons"] == ["session_failure"]


def test_legacy_deadline_accounting_and_raw_deadline_miss_void_nothing():
    deadline = clock_break("realtime_deadline_miss", .9, 1.6)
    manifest = episode(deadline, format="dexhand-episode-v3")
    manifest["platform_validity"]["legacy_deadline_accounting"] = {
        "count": 9, "intervals": [{key: value for key, value in deadline.items() if key != "reason"}],
    }
    result = score(manifest)
    assert statuses(result) == [("first", "satisfied"), ("second", "satisfied")]
    assert result.get("void_trials", []) == []
    assert all(trial["time_scale"] == "unavailable" for trial in result["trials"])


@pytest.mark.parametrize("declaration", [
    None,
    {"format": "dexhand-episode-v4", "session": {"clock": "lockstep"}},
    episode(clock_break("session_failure", 1, 1), status="unavailable",
            time_scale={"intervals": [scale_bin(0, 1, 2, .3, .4)]}),
    episode({"reason": "session_failure", "start_sim_time_s": 1}, time_scale="unavailable"),
])
def test_lockstep_and_missing_interval_fields_void_nothing(declaration):
    result = score(declaration)
    assert statuses(result) == [("first", "satisfied"), ("second", "satisfied")]
    assert result.get("void_trials", []) == []
    assert all(trial["time_scale"] == "unavailable" for trial in result["trials"])


def test_unmatched_manifest_supplies_no_trial_evidence():
    manifest = episode(clock_break("session_failure", 1, 1),
                       time_scale={"intervals": [scale_bin(0, 1, 2, .3, .4)]})
    assert score(manifest, run_id="another-run") == score(run_id="another-run")


def test_time_scale_uses_covering_bins_and_never_changes_a_verdict():
    bins = [scale_bin(0, 1, 2, .3, .4), scale_bin(1, 2, 4, .1, .2),
            scale_bin(2, 3, 8, .05, .06)]
    manifest = episode(status="valid", time_scale={"intervals": bins})
    result = score(manifest)
    assert statuses(result) == statuses(score())
    first, second = result["trials"]
    assert first["time_scale"] == {"mean": 2 / 6, "min": .1, "intervals": bins[:2]}
    assert second["time_scale"] == {"mean": .25, "min": .1, "intervals": bins[1:2]}

    manifest["platform_validity"]["invalid_intervals"] = [clock_break("session_failure", 1, 1)]
    assert score(manifest)["void_trials"][0]["time_scale"] == first["time_scale"]

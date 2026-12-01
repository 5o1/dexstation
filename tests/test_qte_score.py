"""Hand-derived QTE verdicts on complete 1 ms traces."""

from dataclasses import replace
from fractions import Fraction
import math

import numpy as np
import pytest

from dexstation.contracts.versions import QTE_PROFILE, SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS, INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.decode import binary_states
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import (
    PROFILE_DIRECTORY, QteSchedule, generate, load_profile,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.runner import add_session_summary
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import score_trials
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import BUTTONS, QteSessionTrial, QteTrial


def trace(end=500):
    return np.arange(end + 1) / 1000, np.zeros((end + 1, len(CHANNELS)))


def down(signal, control, start, end=None, value=1):
    signal[start:end, INDICES[control][0]] = value


def press(**changes):
    return replace(QteTrial(id="internal", control="a", kind="press_n", t_c=.1,
                            T_w=.1, n=1, T_s=Fraction(1, 30)), **changes)


def hold(**changes):
    trial = QteTrial(id="internal", control="a", kind="hold_t", t_c=.1, T_w=.1,
                     t=.25, T_s=Fraction(1, 30))
    return replace(trial, **changes)


def stick(**changes):
    trial = QteTrial(id="internal", control="ls", kind="hold_t", t_c=.1, T_w=.1,
                     t=.25, T_s=Fraction(1, 30), target_r=.75,
                     target_theta_rad=0, eps_theta_rad=math.pi / 4, eps_r=.10)
    return replace(trial, **changes)


def score(data, trial, contract=SDL3_LAYOUT_ID, **kwargs):
    return score_trials(*data, contract, [trial], .02, **kwargs)


def outcome(data, trial, **kwargs):
    report = score(data, trial, **kwargs)
    assert not report["void"]
    return report["trials"][0]


@pytest.mark.parametrize("tick, expected", [(99, False), (100, True), (200, True), (201, False)])
def test_window_bound(tick, expected):
    # The closed 100..200 ms window includes only the middle two test ticks.
    # All candidate pulses are 34 samples and all preceding samples are low.
    data = trace()
    down(data[1], "a", tick, tick + 34)
    result = outcome(data, press())
    assert result["predicate"] is expected
    assert result["diagnostics"]["rising_edges_s"] == ([tick / 1000] if expected else [])


@pytest.mark.parametrize("starts, expected", [
    ([100, 170], []),
    ([100, 170, 240], ["extra_edges"]),
    ([100], ["insufficient_edges"]),
    ([], ["not_initiated"]),
    ([90], ["not_initiated"]),
])
def test_press_counts(starts, expected):
    # Each high pulse is 34 ms and successive gaps are 36 ms. For n=2 in
    # [100, 300] ms, 2/3/1/0 in-window rises give the four count outcomes.
    # The last case is already held at opening, with its only edge at 90 ms.
    data = trace()
    for start in starts:
        down(data[1], "a", start, start + 34)
    result = outcome(data, press(n=2, T_w=.2))
    assert result["flags"] == expected
    assert result["predicate"] is (not expected)


@pytest.mark.parametrize("period, length, expected", [
    (Fraction(30, 1000), 29, ["short_pulse"]),
    (Fraction(1, 30), 33, ["short_pulse"]),
    (Fraction(1, 30), 34, []),
    (Fraction(1, 60), 17, []),
])
def test_short_pulse(period, length, expected):
    # A run of m 1 ms samples lasts m ms. This includes an exact T_s-1 ms
    # case and the ceiling of each fractional game-read period.
    data = trace()
    down(data[1], "a", 100, 100 + length)
    assert outcome(data, press(T_s=period))["flags"] == expected


@pytest.mark.parametrize("period, gap, expected", [
    (Fraction(1, 30), 33, ["short_gap"]), (Fraction(1, 30), 34, []),
    (Fraction(1, 60), 16, ["short_gap"]), (Fraction(1, 60), 17, []),
])
def test_pre_window_low_gap(period, gap, expected):
    # A is already high at tick 0 and falls before W. Its 100 ms rise is
    # counted, but exactly 33/34 (or 16/17) preceding low samples determine
    # failure/success at 30 (or 60) Hz. Its subsequent pulse is long enough.
    data = trace()
    down(data[1], "a", 0, 100 - gap)
    down(data[1], "a", 100, 134)
    result = outcome(data, press(T_s=period))
    assert result["flags"] == expected
    assert result["predicate"] is (not expected)


def test_each_edge_checked_and_pulse_extends_past_window():
    # Rises at 100 and 170 are 70 ms apart. A 37 ms first pulse leaves only
    # 33 low samples before the second. The second pulse extends past the
    # inclusive closing tick at 170, and its entire 34 ms pulse still counts.
    data = trace()
    down(data[1], "a", 100, 137)
    down(data[1], "a", 170, 204)
    trial = press(n=2, T_w=.07)
    result = outcome(data, trial)
    assert result["flags"] == ["short_gap"]
    assert result["diagnostics"]["short_gap_onsets_s"] == [.17]
    data[1][136, INDICES["a"][0]] = 0
    assert outcome(data, trial)["predicate"]


@pytest.mark.parametrize("second_rise, flags", [
    (None, ["not_initiated"]),
    (1167, ["short_gap"]),
    (1168, []),
])
def test_zero_gap_same_control_requires_a_new_edge_after_34_low_samples(second_rise, flags):
    # Trial one's edge at its closing tick, 1100, needs high samples through
    # 1133. Trial two opens at 1101. A continuing high is not a new edge.
    # The low samples from 1134 through 1166 total 33. Adding tick 1167
    # brings that to the required ceil(1000 / 30) = 34 low samples.
    times, signals = trace(1250)
    first = press(t_c=1, gap_before_s=1)
    second = press(id="next", t_c=1.101, gap_before_s=0)
    down(signals, "a", 1100, 1134)
    if second_rise is not None:
        down(signals, "a", second_rise, second_rise + 34)
    report = score_trials(times, signals, SDL3_LAYOUT_ID, (first, second), .02)
    assert not report["void"]
    left, right = report["trials"]
    assert left["predicate"] and left["diagnostics"]["rising_edges_s"] == [1.1]
    assert right["flags"] == flags
    assert right["predicate"] is (not flags)
    assert right["diagnostics"]["rising_edges_s"] == ([] if second_rise is None else [second_rise / 1000])
    assert right["condition"]["gap_before_s"] == 0


def test_zero_gap_different_control_ignores_previous_continuing_high():
    # A rises at trial one's closing tick and stays high during trial two.
    # B rises at trial two's opening tick. A has no new rising edge there.
    times, signals = trace(1250)
    first = press(t_c=1, gap_before_s=1)
    second = press(id="next", control="b", t_c=1.101, gap_before_s=0)
    down(signals, "a", 1100, 1134)
    down(signals, "b", 1101, 1135)
    report = score_trials(times, signals, SDL3_LAYOUT_ID, (first, second), .02)
    assert not report["void"]
    left, right = report["trials"]
    assert left["predicate"] and right["predicate"]
    assert right["diagnostics"]["rising_edges_s"] == [1.101]
    assert right["diagnostics"]["wrong_control_edges"] == []


def test_score_accepts_generated_v1_schedule_with_overlapping_decision_horizon():
    profile = load_profile(CHANNELS, PROFILE_DIRECTORY / f"{QTE_PROFILE}.json")
    for seed in range(30):
        schedule = generate(seed, profile, "development")
        if any(trial.t_c < previous.decision_point
               for previous, trial in zip(schedule.trials, schedule.trials[1:])):
            break
    else:
        pytest.fail("expected a generated v1 schedule with an overlapping decision horizon")
    assert schedule.gap_before_s == 0
    times, signals = trace(round(schedule.end_s * 1000))
    report = score_trials(times, signals, SDL3_LAYOUT_ID, schedule.trials, .02,
                          inventory=CHANNELS, recording_end=schedule.end_s)
    assert not report["void"]
    assert len(report["trials"]) == 13
    assert all(result["flags"] == ["not_initiated"] for result in report["trials"])


def test_session_positioning_edge_and_independent_episode_windows():
    trials = (
        QteSessionTrial("first", "a", "press_n", 12.0, .1, n=1,
                        session=1, episode=1, episode_start_s=10.0, lead_in_s=2.0),
        QteSessionTrial("second", "a", "press_n", 14.101, .1, n=1,
                        session=1, episode=2, episode_start_s=12.101, lead_in_s=2.0),
    )
    schedule = QteSchedule(trials, 14.235, 60, "home", 1, "qte-v2", "development",
                           CHANNELS, 1, None, positioning_s=10.0)
    times, signals = trace(14235)
    down(signals, "a", 1000, 1034)
    down(signals, "a", 12100, 12134)
    down(signals, "a", 14101, 14135)
    report = score_trials(times, signals, SDL3_LAYOUT_V2_ID, schedule.trials, .02,
                          recording_end=schedule.end_s)
    assert not report["void"]
    add_session_summary(report, schedule)
    session = report["session"]
    assert session["positioning_button_edges"] == [{"control": "a", "time_s": 1.0}]
    assert [(episode["episode"], episode["trial_ids"], episode["satisfied"])
            for episode in session["episodes"]] == [(1, ["first"], 1), (2, ["second"], 1)]
    assert [outcome["diagnostics"]["rising_edges_s"] for outcome in report["trials"]] == [
        [12.1], [14.101],
    ]


@pytest.mark.parametrize("release, expected", [
    (349, ["interrupted_hold"]),
    (350, []),
    (420, []),
    (None, []),
])
def test_interrupted_hold(release, expected):
    # Onset at 100 needs every sample at 100..349 inclusive. The record ends
    # at 450, exactly t_c+T_w+t. A release at 350 or later, or no release,
    # leaves all 250 required samples high.
    data = trace(450)
    down(data[1], "a", 100, release)
    result = outcome(data, hold())
    assert result["flags"] == expected
    assert result["predicate"] is (not expected)
    assert result["diagnostics"]["release_s"] == (None if release is None else release / 1000)


def test_hold_first_onset_cannot_restart():
    # The rise at 170 could sustain 250 ms, but the first rise at 100
    # terminates at 120. The first onset is the only eligible anchor.
    data = trace()
    down(data[1], "a", 100, 120)
    down(data[1], "a", 170)
    result = outcome(data, hold())
    assert result["flags"] == ["interrupted_hold"]
    assert result["diagnostics"]["rising_edges_s"] == [.1, .17]
    assert result["diagnostics"]["release_s"] == .12


def test_hold_short_gap_overrides_continuous_high():
    # Ruling 1 counterexample. Tick 100 starts an uninterrupted hold of at
    # least 250 samples. Of the 34 required preceding low samples, only
    # tick 99 is low, so the predicate fails solely with short_gap.
    data = trace(450)
    down(data[1], "a", 0, 99)
    down(data[1], "a", 100)
    result = outcome(data, hold())
    assert result["flags"] == ["short_gap"]
    assert result["predicate"] is False


def test_trigger_is_button_class_and_hold_duration_validated():
    # In v2 the analog trigger crosses 0.50 at tick 100 and stays high for
    # all 250 required samples. With a 30 Hz read period a 33 ms hold is invalid.
    data = trace()
    down(data[1], "lt", 0, 100, .49)
    down(data[1], "lt", 100, 350, .50)
    assert outcome(data, hold(control="lt"), contract=SDL3_LAYOUT_V2_ID)["predicate"]
    with pytest.raises(ValueError, match="at least T_s"):
        hold(t=.033)
    with pytest.raises(ValueError, match="button-class"):
        press(control="ls")


def test_stick_wrap():
    # +179° and -179° are separated by 2°, inside a 3° tolerance.
    data = trace()
    theta = math.radians(-179)
    x, y = INDICES["ls"]
    data[1][100:350, x] = .75 * math.cos(theta)
    data[1][100:350, y] = -.75 * math.sin(theta)
    result = outcome(data, stick(target_theta_rad=math.radians(179),
                                 eps_theta_rad=math.radians(3)))
    assert result["predicate"]
    assert result["diagnostics"]["max_angular_error_rad"] == pytest.approx(math.radians(2))


@pytest.mark.parametrize("radius", [.65, .85])
def test_radial_bound_inclusive(radius):
    # Rightward samples at r=.75-.10 and r=.75+.10 are on the inclusive band.
    data = trace()
    down(data[1], "ls", 100, 350, radius)
    assert outcome(data, stick())["predicate"]


def test_angular_bound_inclusive_and_no_stick_game_read_check():
    # (.5,.5) is exactly 45° and has r=sqrt(.5) in [.65,.85]. The samples
    # before 100 are out of band and only one is neutral, irrelevant to sticks.
    data = trace()
    down(data[1], "ls", 0, 99, -.75)
    data[1][100:350, INDICES["ls"]] = [.5, -.5]
    result = outcome(data, stick())
    assert result["predicate"]
    assert result["diagnostics"]["entry_s"] == .1
    assert result["diagnostics"]["first_exit_s"] == .35


@pytest.mark.parametrize("radius, expected", [
    (0, ["not_initiated"]), (.02, ["not_initiated"]), (.10, []),
])
def test_direction_only(radius, expected):
    # The rightward radius .10 is far below requested .75 and still passes
    # direction-only. Radius zero and the exact neutral threshold never enter.
    data = trace()
    down(data[1], "ls", 100, 350, radius)
    assert outcome(data, stick(eps_r=None))["flags"] == expected


def test_stick_single_sample_exit_fails_and_non_target_motion_is_diagnostic():
    # RS radius .5 is reported during W without affecting LS. At tick 349
    # one zero sample breaks the 100..349 LS hold. Tick 350 reentry is too late.
    data = trace()
    down(data[1], "ls", 100, None, .75)
    down(data[1], "rs", 130, 150, .5)
    result = outcome(data, stick())
    assert result["predicate"]
    assert result["diagnostics"]["non_target_stick_max_radius"] == {"rs": .5}
    data[1][349, INDICES["ls"][0]] = 0
    result = outcome(data, stick())
    assert result["flags"] == ["out_of_band"]
    assert result["diagnostics"]["first_exit_s"] == .349
    assert result["diagnostics"]["max_radial_error"] == .75


@pytest.mark.parametrize("tick", [150, 201])
def test_wrong_button_or_trigger_edges(tick):
    # A's sole 34 ms press meets the game-read condition. RT at .5 rises
    # inside W at 150 or outside every W at 201. Only the former fails A.
    data = trace()
    down(data[1], "a", 100, 134)
    down(data[1], "rt", tick, None, .50)
    report = score(data, press(), contract=SDL3_LAYOUT_V2_ID)
    result, = report["trials"]
    edge = {"control": "rt", "time_s": tick / 1000}
    assert result["diagnostics"]["would_have_succeeded_without_wrong_control_edges"]
    if tick == 150:
        assert result["predicate"] is False
        assert result["flags"] == ["wrong_control_edges"]
        assert result["diagnostics"]["wrong_control_edges"] == [edge]
    else:
        assert result["predicate"] is True
        assert report["outside_window_button_edges"] == [edge]


@pytest.mark.parametrize("control, exclusions, excluded", [
    ("l3", ("l3", "r3"), True),
    ("r3", ("l3", "r3"), True),
    ("r3", (), False),
    ("view", ("l3", "r3"), False),
    ("menu", ("l3", "r3"), False),
    ("guide", ("l3", "r3"), False),
])
def test_misoperation_exclusion_preserves_valid_target(control, exclusions, excluded):
    data = trace()
    down(data[1], "a", 100, 134)
    down(data[1], control, 150, 151)
    result = outcome(data, press(), contract=SDL3_LAYOUT_V2_ID, inventory=CHANNELS[:21],
                     misoperation_exclusions=exclusions)
    edge = {"control": control, "time_s": .15}
    diagnostics = result["diagnostics"]
    assert result["predicate"] is excluded
    assert result["flags"] == ([] if excluded else ["wrong_control_edges"])
    assert diagnostics["excluded_control_edges"] == ([edge] if excluded else [])
    assert diagnostics["wrong_control_edges"] == ([] if excluded else [edge])
    assert diagnostics["would_have_succeeded_without_wrong_control_edges"] is True


@pytest.mark.parametrize("problem, reason", [
    ("drop", "nonunit_physics_clock"), ("nan", "nonfinite_or_nonnumeric_signals"),
    ("v2", "nonbinary_v2_digital_signal"), ("range", "signal_outside_contract"),
    ("end", "recording_ends_before_required_tick"), ("id", "unknown_contract_id"),
])
def test_void_has_no_outcomes(problem, reason):
    # Every row 0..450 is required for this 450 ms hold decision point.
    # Removing an internal/end tick or violating the contract voids the run.
    ts, signals = trace(450)
    contract = SDL3_LAYOUT_V2_ID
    if problem == "drop":
        ts, signals = np.delete(ts, 70), np.delete(signals, 70, axis=0)
    elif problem == "nan":
        signals[70, INDICES["a"][0]] = np.nan
    elif problem == "v2":
        signals[70, INDICES["a"][0]] = .5
    elif problem == "range":
        signals[70, INDICES["lt"][0]] = 1.01
    elif problem == "end":
        ts, signals = ts[:-1], signals[:-1]
    else:
        contract = "unrecognized"
    assert score((ts, signals), hold(), contract=contract) == {
        "void": True, "void_reasons": [reason]
    }


def test_v1_predicate_and_exact_clock():
    # In v1 the .49 sample is up and .50 begins a press. Both exact encodings
    # of tick time are accepted, but a timestamp moved by one float ULP is not.
    ts, signals = trace()
    down(signals, "a", 99, 100, .49)
    down(signals, "a", 100, 134, .50)
    b, _, reasons = binary_states(ts, signals, SDL3_LAYOUT_ID, None)
    assert reasons == []
    assert b[99:101, BUTTONS.index("a")].tolist() == [False, True]
    assert outcome((np.arange(len(ts)) * .001, signals), press())["predicate"]
    ts[100] = np.nextafter(ts[100], 1)
    assert score((ts, signals), press())["void"]


def test_platform_declaration_is_independent_and_run_linked():
    # A valid button press is satisfied in both cases. Only a matching
    # declaration may supply platform validity, and its verdict is preserved.
    data = trace()
    down(data[1], "a", 100, 134)
    declaration = {"run_id": "run-1", "verdict": "invalid", "limitations": ["sample"]}
    result = outcome(data, press(), run_id="run-1", platform_declaration=declaration)
    assert result["predicate"] and result["platform_validity"] == declaration
    result = outcome(data, press(), run_id="run-2", platform_declaration=declaration)
    assert result["predicate"] and result["platform_validity"] == "unavailable"


def test_condition_counts_keep_scheduled_failures():
    # The same condition occurs twice at separate openings. Only the first
    # trial receives a 34-sample press. Both trials belong in the denominator.
    data = trace()
    down(data[1], "a", 100, 134)
    trials = [press(), press(id="next", t_c=.3)]
    report = score_trials(*data, SDL3_LAYOUT_ID, trials, .02)
    counts, = report["condition_counts"]
    assert counts["scheduled"] == 2
    assert counts["satisfied"] == counts["failed"] == 1
    assert counts["flags"] == {"not_initiated": 1}

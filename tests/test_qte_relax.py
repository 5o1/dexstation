"""Controls for QTE 1.2 evidence coverage, identity, and reporting."""

from dataclasses import replace
from fractions import Fraction
from pathlib import Path
import runpy
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS, INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.evidence import PhysicalEvidence
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import (
    QteSchedule, generate, load_profile,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.runner import (
    NullController, run_qte_session,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import score_trials
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.stats import paired_cluster_bootstrap
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteSessionTrial, QteTrial


TRIALS = (QteTrial("first", "a", "press_n", .1, .05, n=1),
          QteTrial("second", "a", "press_n", .4, .05, n=1))
END = .6


def schedule(trials=TRIALS, end=END):
    return QteSchedule(tuple(trials), end, 1000, "home", 1, "test", "development",
                       CHANNELS, 2, None)


def trace():
    ticks = np.arange(round(END * 1000) + 1)
    times = ticks / 1000
    signals = np.zeros((len(ticks), len(CHANNELS)))
    signals[110:144, INDICES["a"][0]] = 1
    signals[410:444, INDICES["a"][0]] = 1
    return ticks, times, signals, np.column_stack((ticks, ticks, times))


def recorded(times, signals, clock, *, trials=TRIALS, **kwargs):
    options = {"inventory": CHANNELS, "recording_end": END, "physics_dt": .001}
    return score_trials(times, signals, SDL3_LAYOUT_V2_ID, trials, .02,
                        native_clock=clock, **(options | kwargs))


def statuses(report):
    return {trial["condition"]["id"]: trial["status"] for trial in report["trials"]}


def test_serialized_seconds_and_explicit_native_ticks_are_equivalent():
    ticks, times, signals, clock = trace()
    expected = recorded(times, signals, clock)
    times[120] = np.nextafter(times[120], 1)
    times[300] = .30000000000000004
    clock[300, 2] = .30000000000000004
    assert statuses(expected) == {"first": "satisfied", "second": "satisfied"}
    assert recorded(times, signals, clock) == expected
    assert recorded(times, signals, clock, recording_end=np.nextafter(END, 1)) == expected
    assert recorded(None, signals, clock, tick_ids=ticks) == expected
    assert recorded(times, signals, clock, tick_ids=ticks) == expected
    assert recorded(None, signals, None, tick_ids=ticks)["void"]
    assert recorded(None, signals, clock, tick_ids=ticks.astype(float))["void"]
    assert recorded(None, signals, clock, tick_ids=ticks, physics_dt=.002)["void"]


def test_schedule_accepts_only_serialization_equivalent_grid_values():
    expected = schedule(trials=(), end=.3)
    assert replace(expected, end_s=.30000000000000004,
                   physics_dt=np.nextafter(.001, 1)).to_record() == expected.to_record()
    with pytest.raises(ValueError, match="nonnegative physics tick"):
        replace(expected, end_s=.3001)
    with pytest.raises(ValueError, match="1 ms physics clock"):
        replace(expected, physics_dt=.001001)


@pytest.mark.parametrize(("defect", "reason"), [
    ("skip", "missing_physics_samples"),
    ("repeat", "nonunit_physics_clock"),
    ("drift", "native_timer_mismatch"),
    ("executed_tick", "nonunit_physics_clock"),
    ("timestamp", "physics_timestamp_mismatch"),
    ("nan", "nonfinite_or_nonnumeric_signals"),
])
def test_material_fault_affects_only_its_trial(defect, reason):
    ticks, times, signals, clock = trace()
    if defect == "skip":
        ticks, times, signals, clock = (np.delete(rows, 120, axis=0)
                                        for rows in (ticks, times, signals, clock))
    elif defect == "repeat":
        ticks[120] = ticks[119]
        clock[120] = clock[119]
        times[120] = times[119]
    elif defect == "drift":
        clock[100:151, 2] *= 1.001
    elif defect == "executed_tick":
        clock[120, 1] += 1
    elif defect == "timestamp":
        times[120] += .0006
    else:
        signals[120, INDICES["a"][0]] = np.nan
    report = recorded(times, signals, clock, tick_ids=ticks)
    assert not report["void"]
    assert statuses(report) == {"second": "satisfied"}
    assert report["scored_trials"] == 1
    void, = report["void_trials"]
    assert void["id"] == "first" and reason in void["reasons"]


@pytest.mark.parametrize("tick", [70, 170])
def test_pre_window_and_pulse_tail_evidence_are_required(tick):
    _, times, signals, clock = trace()
    signals[tick, INDICES["a"][0]] = np.nan
    report = recorded(times, signals, clock)
    assert statuses(report) == {"second": "satisfied"}
    assert report["void_trials"][0]["id"] == "first"


def test_gap_between_trials_does_not_void_either_or_invent_edges():
    _, times, signals, clock = trace()
    signals[300, INDICES["b"][0]] = np.nan
    signals[301:306, INDICES["b"][0]] = 1
    report = recorded(times, signals, clock)
    assert not report["void"]
    assert report["void_trials"] == []
    assert report["scored_trials"] == 2
    assert report["evidence_defects"] == {"nonfinite_or_nonnumeric_signals": 1}
    assert statuses(report) == {"first": "satisfied", "second": "satisfied"}
    assert report["outside_window_button_edges"] == []


def test_unusable_session_metadata_is_still_a_session_void():
    _, times, signals, clock = trace()
    assert recorded(times, signals, clock, trials=None) == {
        "void": True, "void_reasons": ["missing_schedule"],
    }
    assert recorded(times, signals, clock, inventory=None) == {
        "void": True, "void_reasons": ["missing_asset_inventory"],
    }
    assert score_trials(times, signals, "unrecognized", TRIALS, .02) == {
        "void": True, "void_reasons": ["unknown_contract_id"],
    }


def test_missing_cue_is_scoped_to_its_trial():
    _, times, signals, clock = trace()
    report = recorded(times, signals, clock, deliveries=[{"id": "second", "delivered_s": .4}])
    assert statuses(report) == {"second": "satisfied"}
    assert report["void_trials"] == [{"id": "first", "reasons": ["missing_cue_delivery"]}]
    malformed = recorded(times, signals, clock, deliveries=[
        {"id": "first", "delivered_s": None}, {"id": "second", "delivered_s": .4},
    ])
    assert statuses(malformed) == {"second": "satisfied"}
    assert malformed["void_trials"] == [{"id": "first", "reasons": ["invalid_cue_delivery"]}]


def test_unavailable_filler_is_visible_and_active_channels_are_checked():
    _, times, signals, clock = trace()
    share = INDICES["share"][0]
    inventory = tuple(channel for channel in CHANNELS if channel != CHANNELS[share])
    expected = recorded(times, signals, clock, inventory=inventory)
    signals[120:123, share] = 12.5
    filler = recorded(times, signals, clock, inventory=inventory)
    assert filler.pop("nonzero_unavailable_channels") == {CHANNELS[share]: 3}
    assert filler == expected
    # The same filler, when the channel is available, must fail the v2 contract.
    active = recorded(times, signals, clock)
    assert active["void_trials"] == [{
        "id": "first", "reasons": ["signal_outside_contract", "nonbinary_v2_digital_signal"],
    }]
    assert statuses(active) == {"second": "satisfied"}


class Plant:
    def __init__(self):
        _, _, self.signals, _ = trace()
        self._ticks = 0
        self._requested_time = 0.0
        self.motion = None
        self.robots = {}
        self.objects = {}
        self._fixed_actors = []
        self.body = SimpleNamespace(
            name="pad", entity=object(), get_collision_shapes=lambda: [],
            get_pose=lambda: SimpleNamespace(p=np.zeros(3), q=np.array([1, 0, 0, 0])),
        )
        self.joint = SimpleNamespace(name="x", get_max_velocity=lambda: 100., get_drive_target=lambda: 0.)
        articulation = SimpleNamespace(
            get_active_joints=lambda: [self.joint], get_links=lambda: [self.body],
            get_qpos=lambda: np.zeros(1), get_qvel=lambda: np.zeros(1),
        )
        self.gamepad = SimpleNamespace(articulation=articulation, gamepad_state=self.state)
        self.scene = SimpleNamespace(get_contacts=lambda: [])
        self.bad_mask_tick = None

    def state(self):
        mask = np.ones(len(CHANNELS), dtype=bool)
        if self._ticks == self.bad_mask_tick:
            mask[0] = False
        return SimpleNamespace(available_mask=mask, values=self.signals[self._ticks])

    def observe(self):
        return None

    def apply(self, commands):
        pass

    def step(self, dt):
        self._ticks += 1
        self._requested_time = self._ticks / 1000


def fail():
    raise OSError("injected evidence failure")


def rescore(output, execution):
    count = execution["captured_samples"]
    raw = np.load(output / "signals.npy", mmap_mode="r")[:count]
    clock = np.load(output / "physics_clock.npy", mmap_mode="r")[:count]
    return recorded(raw[:, 0], raw[:, 1:], clock, deliveries=execution["deliveries"],
                    execution_error=execution["error"], run_id="test",
                    platform_declaration={"run_id": "test", "verdict": "invalid"})


def test_diagnostic_failures_preserve_required_artifacts_and_score(tmp_path, monkeypatch):
    control_dir = tmp_path / "control"
    clean = Plant()
    baseline = run_qte_session(schedule(), clean, NullController(),
                               PhysicalEvidence(clean, control_dir, qte=True))
    fault_dir = tmp_path / "fault"
    broken = Plant()
    broken.body.get_pose = fail
    broken.scene.get_contacts = fail
    monkeypatch.setattr(np, "savez", lambda *args, **kwargs: fail())
    evidence = PhysicalEvidence(broken, fault_dir, qte=True)
    execution = run_qte_session(schedule(), broken, NullController(), evidence)
    assert execution["evidence_complete"] and not execution["aborted"]
    assert execution["captured_samples"] == baseline["captured_samples"]
    assert (fault_dir / "adapter.json").read_bytes() == (control_dir / "adapter.json").read_bytes()
    for name in ("signals.npy", "physics_clock.npy"):
        assert (fault_dir / name).read_bytes() == (control_dir / name).read_bytes()
    missing = execution["diagnostics_coverage"]["missing"]
    assert set(missing) == {"body_pose", "contacts", "force", "contact_min_separation",
                            "numerical", "game_stream"}
    for name in ("body_pose", "contacts", "force", "game_stream"):
        assert missing[name]["message"] == "injected evidence failure"
    assert missing["game_stream"]["phase"] == "write"
    actual, expected = rescore(fault_dir, execution), rescore(control_dir, baseline)
    assert actual == expected
    assert actual["platform_validity"]["verdict"] == "invalid"
    assert statuses(actual) == {"first": "satisfied", "second": "satisfied"}


def test_historical_archive_writer_remains_strict(tmp_path):
    plant = Plant()
    plant.scene.get_contacts = fail
    execution = run_qte_session(schedule(), plant, NullController(),
                                PhysicalEvidence(plant, tmp_path))
    assert execution["aborted"]
    assert not execution["evidence_complete"]
    assert execution["captured_samples"] == 0


def test_essential_capture_failure_stops_and_preserves_earlier_trial(tmp_path):
    plant = Plant()
    plant.bad_mask_tick = 410
    execution = run_qte_session(schedule(), plant, NullController(),
                                PhysicalEvidence(plant, tmp_path, qte=True))
    assert plant._ticks == 410
    assert execution["aborted"] and not execution["evidence_complete"]
    assert execution["captured_samples"] == 410
    assert execution["error"]["sample_tick"] == 410
    assert execution["diagnostics_coverage"]["missing"] == {}
    report = rescore(tmp_path, execution)
    assert statuses(report) == {"first": "satisfied"}
    assert report["void_trials"] == [{
        "id": "second", "reasons": ["missing_physics_samples", "failed_physics_sample"],
    }]


def test_terminal_callback_failure_leaves_completed_trials_scoreable(tmp_path):
    class Controller(NullController):
        def poll(self, now):
            if now == END:
                fail()
            return ()

    plant = Plant()
    execution = run_qte_session(schedule(), plant, Controller(),
                                PhysicalEvidence(plant, tmp_path, qte=True))
    assert execution["aborted"] and execution["error"]["phase"] == "callback"
    assert execution["captured_samples"] == 601
    report = rescore(tmp_path, execution)
    assert statuses(report) == {"first": "satisfied", "second": "satisfied"}
    assert report["void_trials"] == []


def test_gitless_revision_record_and_exploratory_comparison_gate(tmp_path, monkeypatch):
    cli = Path(__file__).resolve().parents[1] / "scripts/tasks/xbox_gamepad_v3_4/qte_run.py"
    run_identity = runpy.run_path(str(cli))["run_identity"]

    def no_git(*args, **kwargs):
        raise FileNotFoundError("git")

    monkeypatch.setitem(run_identity.__globals__, "subprocess", SimpleNamespace(
        run=no_git, CalledProcessError=RuntimeError,
    ))
    args = SimpleNamespace(controller="external:factory", build_revision=None,
                           controller_revision=None, provenance_file=None)
    exploratory = run_identity(args)
    assert exploratory == {"revision": None, "controller_revision": None, "identity": "exploratory"}
    args.build_revision, args.controller_revision = "archive", "controller-v1"
    known = run_identity(args)
    assert known == {"revision": "archive", "controller_revision": "controller-v1", "identity": "known"}
    args.build_revision = args.controller_revision = None
    args.provenance_file = tmp_path / "source.json"
    args.provenance_file.write_text('{"revision": "archive", "controller_revision": "controller-v1"}')
    assert run_identity(args) == known

    trials = {"episode": {"trial": 1}}
    options = dict(seed=42, population="test", endpoint="satisfied", comparison="official")
    with pytest.raises(ValueError, match="known build and controller"):
        paired_cluster_bootstrap(trials, trials, provenance=(known, exploratory), **options)
    assert paired_cluster_bootstrap(trials, trials, provenance=(known, known), **options)["delta"] == 0

    profile = load_profile(CHANNELS, frozen_controller_revision="controller-v1")
    with pytest.raises(ValueError, match="known build and controller"):
        generate(1, profile, "held_out", provenance=exploratory)
    with pytest.raises(ValueError, match="match the frozen controller"):
        generate(1, profile, "held_out", provenance=known | {"controller_revision": "other"})
    assert generate(1, profile, "held_out", provenance=known).split == "held_out"


@pytest.mark.parametrize("control", ["a", "lt"])
def test_read_period_consolidation_is_only_for_sticks(control):
    slow, fast = Fraction(1, 30), Fraction(1, 60)
    first = QteTrial("stick-slow", "ls", "hold_t", .1, .03, t=.25,
                     T_s=slow, target_r=.75, target_theta_rad=0., eps_theta_rad=.1)
    second = replace(first, id="stick-fast", t_c=.5, T_s=fast)
    button = QteTrial("press-slow", control, "press_n", .9, .05, n=1, T_s=slow)
    faster = replace(button, id="press-fast", t_c=1.1, T_s=fast)
    other_stratum = replace(first, id="stick-other", t_c=1.3, target_r=1.)
    schedule_record = schedule((first, second, button, faster, other_stratum), end=1.6).to_record()
    times = np.arange(1601) / 1000
    values = np.zeros((len(times), len(CHANNELS)))
    values[100:350, INDICES["ls"][0]] = .75
    values[500:750, INDICES["ls"][0]] = .75
    values[900:920, INDICES[control][0]] = 1
    values[1100:1120, INDICES[control][0]] = 1
    report = score_trials(times, values, SDL3_LAYOUT_V2_ID,
                          (first, second, button, faster, other_stratum), .02)
    assert statuses(report) == {
        "stick-slow": "satisfied", "stick-fast": "satisfied",
        "press-slow": "failed", "press-fast": "satisfied", "stick-other": "failed",
    }
    sticks = [row for row in report["condition_counts"] if row["condition"]["control"] == "ls"]
    assert [(row["condition"]["target_r"], row["scheduled"]) for row in sticks] == [(.75, 2), (1., 1)]
    assert all(row["condition"]["T_s"] is None and not row["condition"]["read_period_applicable"]
               for row in sticks)
    others = [row for row in report["condition_counts"] if row["condition"]["control"] == control]
    assert [row["condition"]["T_s"] for row in others] == [float(slow), float(fast)]
    assert [item["T_s"] for item in schedule_record["trials"][:2]] == [float(slow), float(fast)]


def test_stick_report_groups_across_episodes_with_the_same_lead_in():
    first = QteSessionTrial("stick-one", "ls", "hold_t", .1, .03, t=.25,
                            T_s=Fraction(1, 30), target_r=.75, target_theta_rad=0.,
                            eps_theta_rad=.1, session=1, episode=1, episode_start_s=0.,
                            lead_in_s=.1)
    second = replace(first, id="stick-two", t_c=.5, T_s=Fraction(1, 60),
                     episode=2, episode_start_s=.4)
    third = replace(first, id="stick-three", t_c=.9, episode=3, episode_start_s=.6, lead_in_s=.3)
    times = np.arange(1301) / 1000
    values = np.zeros((len(times), len(CHANNELS)))
    report = score_trials(times, values, SDL3_LAYOUT_V2_ID, (first, second, third), .02)
    assert [(cell["condition"]["lead_in_s"], cell["scheduled"])
            for cell in report["condition_counts"]] == [(.1, 2), (.3, 1)]

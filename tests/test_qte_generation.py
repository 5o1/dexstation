"""Evaluator schedules and public disclosure on the exact 1 ms clock."""

from dataclasses import asdict, replace
from fractions import Fraction
from itertools import groupby
import hashlib
import json
import math
from unittest.mock import Mock

import numpy as np
import pytest

from dexstation.contracts.versions import (
    QTE_DEFAULT_PROFILE, QTE_DEV_PROFILE, QTE_PROFILE, QTE_REQUIREMENT_END_SPACING,
    QTE_SESSION_PROFILE,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte import generator
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.cues import QteRevelation
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.generator import (
    PROFILE_DIRECTORY, QteSchedule, _conditions, generate, load_profile,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.runner import NullController, run_qte_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial, seconds


CAPABILITIES_1708 = CHANNELS[:21]

# Full records from main at d4c6566, with NumPy provenance fixed at 2.5.4.
MAIN_NUMPY_VERSION = "2.5.4"
MAIN_DEV_SCHEDULE_SHA256 = {
    242: "0c5edd6a0bdd9c34a708729e6c1a5821d54fc2eda5b4f8bdb220cf7ef54cbfc9",
    1: "975a62ff9acdc9089471af282d779b58a3326bc30552e5bee5bf6fb8288bf335",
    2: "de2bf9d8abfd3c0371a7d65be2b7142074ef94c4b5c4ed76e4e7e25b47292d1c",
    3: "5f6aef46fff3afe3e6eefa9f2cc8ad98f542772cc1fc90563ed7d8efbe4a9e52",
    4: "e56aef74ee49e7414170c6f5cf72f61ea659bb87d27431e2773810d56b15d6da",
    5: "b70e34452b64ae728d98baa764e9e81ac1f7e08299f4ca9a3cc3a6d9e5aee1d0",
    6: "157efab228f319e7a60f2f5b088fac012da0829e587ea8cf516a086f3b8b155e",
    7: "4c6d9b82013fb23587231f23b1f30f0aacd0a467ba5ca123d6a3ff19824a02a1",
    8: "46c4927c5ca602b00d1cb653a8af658574bada0c18af0568025d0b8c3c5b728e",
    9: "eafa694771d5260cbb8b17aaec2aad73c986a80be168c0b65d2b696d56a669b4",
    10: "9199153a7b568b8e68f3bfc4f27de9a1828b65b46f0f4a88b764a26b4279481f",
    11: "ad0a88a11c35b4e8d33863424c6f52812bf7f0561308b4a7beb38627bcc16b73",
    12: "b1cfe84715e7b161163e0b6d2905c185ef0e647423232bd8dc671b187c0a7717",
    13: "39c76b8bbb84bab10b1270e6b461e1e068ed735626651e470c15d78957a5db36",
    14: "af92ed7f2ec0124aa0e5ec06e38fa758a325569c18b6c3607360cf7b2c444f31",
    15: "bf2fa61a62148afcce7726d1b397e20ad200c6481d3f987a27c6902976680972",
    16: "3def3d58d19e69d67c2e7463ac52355a1915f8fe2e7358e74a5c22d525668073",
    17: "d447dbc756bbd450da50a09f399606f4aa5b17ea711e29629052706f01891242",
    18: "0b2a7b44022aec5274bf38a0288687e2ffcff3c6f001ecfb8c31e4c05ebf3789",
    19: "4159d1ade6d8f6720194af1ce7aeb77aba2db3a5ecfa09efb69d0b22afd38b9e",
    20: "f3cab74314b7ee960ae25eb566e1d4b1f19910476312f4b6d503f78e99a2779d",
    21: "04f9cebf1077a9e19ac55a873baa3df5494309d45dd8a3562380b3ec6744a8fa",
    22: "f6ffa704c7f119a5fe7c50fabb2c742cd0494c4239a63afe25663610331e2095",
    23: "a1d060130d2a740f047de7379f058349559379c7d46cacad2ac3d8989a2be2f7",
    24: "770a338ffbf6caf377db3f9c628b4da20be69d595ad99f9031a652821f16c079",
    25: "c7e03c2cc8812cc7c9a6fc5a72db8d3c80e3dab061c3bbdf29a6d1b38f91f13a",
    26: "74cf0f14837bf3b09543948d6aeabad205ae0067dc5e44f71c2ac3982e2c5d1c",
    27: "82f7ecf8c96d36ef6580f6a9cc8d21a089d6acf502724bbbad2adeefbaf1ce7e",
    28: "8845a84981797351207f5c0315fe7e9f4ff24ece6e30465b5e627a0f0732bef2",
    29: "c1aa388c11c457227a7995a2ba5ddd2b44a4f54a1db8b71d2f6bed7f59f65ce1",
    30: "e88978ed08dec74576c8509e29e53717ef48f3e4d654825d6cabbe915b90f209",
}
MAIN_V1_SCHEDULE_SHA256 = {
    242: "31554b325924659bdf9997e8b830961a0f88824bfbbb61166f29e31d63be2a5d",
    1: "a553fe15916f56c2c3ae69e56028bd3e16b37c539c57221ef9be1eaec177c4df",
    2: "7cf7ea72ec910ba81e6e6e23c9ddc0c5fc6822b987db225a797e71e9fed802bf",
    3: "564edb6f3074b526c543198b5269c7dffa53ef8f34ebfaa4768ed729ff97294a",
    4: "cbcbd75ad4e66842a1259844ec173f6958ae82981c8aba32dc11bbffb0ce84e4",
    5: "d267ec60ee8485a0a78696e461cada5c841683304267e7553c54c34672521781",
    6: "80f4fec4693a304fe5057d62714ecdf0d4925e1028e00520569fc082ff11abba",
    7: "6e66e83cbf1a7f50127eadfdd6e4a508bca4600f99e7938bf2f28b00eadc5ee2",
    8: "41add88f92f82e156e467e42868dfc20c4e21c38fa1b65f40258d36247676143",
    9: "3336a0dd0e2a409a8234231cb5b0e40c95db125b6da30e0f10668530f787471a",
    10: "f9deb87a3d2b9a9bfa73f9793bcb6fdb61bfe5c759534c29b3b537580bc72a15",
    11: "666bd2c9b26d141fa02f15945039906e1f85da8d67923059ba3f90928ee853bb",
    12: "26a50cc525cc51a3ae94b78b933e2d3f1dca824019e5b4fde443636c01981fd9",
    13: "de1f504d2129a8f335f3d7a4b4609a05243bd0846eb9d37d6c5b81ceed4612bc",
    14: "a3a180d9320d527e5678006ad698075d087cc85bd06b74b470b1b76e914cb37c",
    15: "6118c5c8469334cb0be3a22b9b7511cf161671b718b7a617bc7a9741b67ec10f",
    16: "3df507b6ad0962e5c4b3f2b06ce697933ce4a44c3806fd06c2cc9dba8fa92443",
    17: "0745a7d105d25e9dbce04bb6e880f275f8ad6cf12daf82bb5917a08cfd18cf6a",
    18: "5eb1dff52b05945048274b9b803c2f53d7edffa2a7af2ae383a8eb2aacb54bd5",
    19: "9c3dfb3bad25191645b574a67231c83608da8f4278a4ce316767ae2a0a66479a",
    20: "cb510ef942622421af6a918e0e62fa7cab55010a31d119212e48aa77d80e10d9",
    21: "ef590ca6c452c529a667f5752110e1296c34e98d88a8d3f1ad2d4e7ff851f046",
    22: "4dc22207fc349ef0a27951e76f7f68da5afc3e1f253b152b2e224d073d7d6b6f",
    23: "9b27787fb863fa5ab7a6a2e0b9e5569532e3da24b7234c51a59c0cbca227a72e",
    24: "0187c6049eed9f7e0ef546ee8447542fb4dd6a9a1500a2ea7f20eeca10ff58b1",
    25: "6ac74eaf568f7863019d11a5e6bbea914a8dbac6d461c98392811962ce378fbe",
    26: "5563f2ad641746d3b6ea8c7ef3844d789a842987e94d383db2d2a19ee118fca7",
    27: "634fa900ae6c2125e13507c1b85ecd2d9dba83fd733cb68a158bb16387d31407",
    28: "8a761ded72c976e360ea67b23e0f30c0558f41daac005ce91716f4dec2d78029",
    29: "2207790c4e159f4236ffa9c0e7b7b79c9d6834156932a6d4d927539ac200f4c0",
    30: "fa8795ad489346f1467e1defd72f8dcd41206dc6a9c096e2e46fcfb8f976aebc",
}

MAIN_V2_SCHEDULE_SHA256 = {
    242: "b0a4ed347e0440403fbd1d2eaf80875c22ac2ab5763d7c01ba18b163cde4edeb",
    1: "1e1cdcda5410b1b44aecc7b21434f25e536f68c2e5ac08bca654d98eaefceee2",
    2: "478eaa31123e1bd9e9b73e2ed0ef9a0b9918d9a1ef4601c6ccdd826f4e1be9a9",
    3: "e50b12f6f962defe72cb31a921588ccf4a21d0a2d7c66e3e4ee43119977db0e9",
    4: "770e8c5906c275ef10acad851737e0b3ea563ac43bf4a45b56187ae57550b5d4",
    5: "402be469c6826f65d8364546fc8a673a38c209fefcc3fe65aa4009db7f050f5e",
    6: "b40717cac0aa30ee5a79289b31dcff52c3436160245d2119874117ae92c65290",
    7: "5c3103ef5050a465cdc4065b180250d05537a500521315649dfb3be32bc40e44",
    8: "f2feec656b6fa8e3d2763f8a63eb0fca590a107a03efce658896ef42d6dbd0df",
    9: "9d2247616a49ccfaf0d397e9b9caf8eb8b9408d7dd893fec9bf5db67807012c5",
    10: "f4f3da45eb3ffc0a5f407c27c21f0b5942a584d8ae8597e268a725b947382064",
    11: "d25d0033227117e382f83b747d8d0b93712b895636df4d8039a21a53c07338ff",
    12: "e9e5302436c98a9ed93f857ba67d2b3c46dfff59f351426464589532b33c81d7",
    13: "18837ed0aa9656f7a9780a4ee630ebdab9c51ec419ab8e77a0bd47ac4762c10c",
    14: "1bccf110a4e47388b72d74431eb2de703d8981a7bff94a4767dce40887e08b3f",
    15: "e88f41b94429ff87301173890291f95867b0a998f19be5bd0920feb43f7515b2",
    16: "4318b4a02869741e766392965872449fc441096ad08e3cd9067a3608249167c6",
    17: "9372ffdaa3f7426d96824d5fb95ed59252b8772dde37263a7ba2cd892aa0a4fb",
    18: "32cf79488a279abfba8dd39e6db1ca3d7ff096b4038b080fc4d8b3cd98baedf0",
    19: "4d8cff5e27064f9f7be1edef5fca9914b70dd3f1b7075b0cd1ec38d891967208",
    20: "a1326a214b0aa9db79e5fc40b4866d5163e27e2036b18339223832457c9f14a2",
    21: "ad7cd352f845f41f2c1b6185891ed5d528b8fe9003b9ab832dac1127a523eccb",
    22: "54b9bffeabdab19141dd00c03c3c3c86346bcc2005cda555e9fb430441377b24",
    23: "a23b341c7b5019dd0ee20106b578ed6d1a444e48233aa784a24e87ca9c707874",
    24: "f4da9e8c04cb8aefe54574bcb77198b7751e28377dc98a3e813d254390a73b01",
    25: "3afce7191c9720b55e3d6bc8739ffa2e28b51e67baa15cb93c5b29f813599fe1",
    26: "e1cf48b4b3be4700f137479445a99c844d7f5584a2e0e9545a356defb86e6e14",
    27: "b3a10fa782d24a5afa0c929c661b018d647756a31d77815d31c9ef84b43ada03",
    28: "1688826f67f036a31595eefb5408a09d6f2ce4d7a29f415718c3899651366120",
    29: "35b04f195e5cddb2373a26e93f8e4a25f1c59f59644cf862977eccbe85813ae6",
    30: "a40ffe7e146724b52bae6ba53b3b5a17bb0bc316a94e7b934e2a0640d72a108a",
}


@pytest.mark.parametrize("profile_id, seed, expected_hash", [
    (profile, seed, digest)
    for profile, hashes in ((QTE_DEV_PROFILE, MAIN_DEV_SCHEDULE_SHA256),
                            (QTE_PROFILE, MAIN_V1_SCHEDULE_SHA256),
                            (QTE_SESSION_PROFILE, MAIN_V2_SCHEDULE_SHA256))
    for seed, digest in hashes.items()
])
def test_legacy_schedules_match_main(profile_id, seed, expected_hash):
    profile = load_profile(CAPABILITIES_1708, PROFILE_DIRECTORY / f"{profile_id}.json")
    schedule = generate(seed, profile, "development")
    record = schedule.to_record()
    assert record["prng"] == {"name": "PCG64", "numpy_version": np.__version__}
    # NumPy's runtime version is provenance. Fix it to the baseline version
    # when hashing so a supported NumPy release can verify the schedule bytes.
    record["prng"]["numpy_version"] = MAIN_NUMPY_VERSION
    encoded = json.dumps(record, sort_keys=True, separators=(",", ":")).encode()
    assert hashlib.sha256(encoded).hexdigest() == expected_hash
    if profile_id == QTE_DEV_PROFILE:
        for previous, trial in zip(schedule.trials, schedule.trials[1:]):
            expected = previous.decision_time_exact + Fraction(1, 10) + seconds(trial.lead_L)
            assert seconds(trial.t_c) == Fraction(math.ceil(expected * 1000), 1000)


def test_v1_schedule_spacing_gap_metadata_and_recording_horizon():
    profile = load_profile(CAPABILITIES_1708, PROFILE_DIRECTORY / f"{QTE_PROFILE}.json")
    assert profile.record["id"] == QTE_PROFILE
    assert profile.record["population"]["pilot_episodes"]["value"] == 30
    coverage = set()
    preview_reorders_reveals = False
    for seed in range(30):
        schedule = generate(seed, profile, "development")
        assert schedule == generate(seed, profile, "development")
        assert schedule.profile_id == QTE_PROFILE
        assert schedule.start_pose == "composed_scene_home"
        assert schedule.spacing_rule == QTE_REQUIREMENT_END_SPACING
        assert schedule.available_channels == CAPABILITIES_1708
        assert len(schedule.trials) == 13
        assert all(trial.control != "share" for trial in schedule.trials)
        earliest = min(trial.reveal_time_exact for trial in schedule.trials)
        assert earliest >= 1
        assert schedule.trials[0].gap_before_s is None
        preview_reorders_reveals |= earliest < schedule.trials[0].reveal_time_exact
        record = schedule.to_record()
        assert record["gap_before_s"] == schedule.gap_before_s
        assert "gap_before_s" not in record["trials"][0]
        gap = seconds(schedule.gap_before_s)
        for previous, trial, row in zip(schedule.trials, schedule.trials[1:], record["trials"][1:]):
            coverage.add((previous.kind, gap))
            requirement_end = seconds(previous.t_c) + seconds(previous.T_w) + seconds(previous.t or 0)
            assert previous.requirement_end_exact == requirement_end
            expected = Fraction(math.floor(requirement_end * 1000) + 1, 1000) + gap
            assert seconds(trial.t_c) == expected
            assert row["gap_before_s"] == trial.gap_before_s == schedule.gap_before_s
        last_decision = max(trial.decision_time_exact for trial in schedule.trials)
        assert seconds(schedule.end_s) == Fraction(math.ceil(last_decision * 1000), 1000)
    assert coverage == {(kind, gap) for kind in ("press_n", "hold_t")
                        for gap in (0, Fraction(1134, 1000))}
    assert preview_reorders_reveals


@pytest.mark.parametrize("profile_id", [QTE_SESSION_PROFILE, QTE_DEFAULT_PROFILE])
def test_session_timing_and_episode_strata(profile_id):
    profile = load_profile(CAPABILITIES_1708, PROFILE_DIRECTORY / f"{profile_id}.json")
    assert profile.record["id"] == profile_id
    leads, gaps = set(), set()
    for seed in (242, *range(1, 31)):
        schedule = generate(seed, profile, "development")
        assert schedule == generate(seed, profile, "development")
        assert schedule.positioning_s == 10.0
        assert len(schedule.trials) == 65
        assert not QteRevelation(schedule.trials).visible(schedule.positioning_s)
        rows = schedule.to_record()["trials"]
        episode_start = seconds(schedule.positioning_s)
        episodes = []
        for episode, group in groupby(schedule.trials, key=lambda trial: trial.episode):
            episodes.append(episode)
            trials = list(group)
            assert len(trials) == 13
            first, second = trials[:2]
            lead, gap = seconds(first.lead_in_s), seconds(second.gap_before_s)
            leads.add(lead)
            gaps.add(gap)
            assert seconds(first.t_c) == episode_start + lead
            assert first.gap_before_s is None
            for trial, row in zip(trials, rows[(episode - 1) * 13:episode * 13]):
                assert trial.reveal_time_exact >= episode_start
                assert (row["session"], row["episode"]) == (seed, episode)
                assert seconds(row["episode_start_s"]) == episode_start
                assert seconds(row["lead_in_s"]) == lead
                assert row["gap_before_s"] == trial.gap_before_s
            for previous, trial in zip(trials, trials[1:]):
                tick = math.floor(previous.requirement_end_exact * 1000) + 1
                assert seconds(trial.t_c) == Fraction(tick, 1000) + gap
                assert seconds(trial.gap_before_s) == gap
            episode_start = Fraction(math.floor(trials[-1].requirement_end_exact * 1000) + 1, 1000)
        assert episodes == [1, 2, 3, 4, 5]
        last_decision = max(trial.decision_time_exact for trial in schedule.trials)
        assert seconds(schedule.end_s) == Fraction(math.ceil(last_decision * 1000), 1000)
    assert leads == {seconds(value) for value in (2.0, 6.273, 8.543)}
    assert gaps == {seconds(value) for value in (0, 1.134)}


def test_v3_default_schedules_only_owner_controls():
    expected = (
        "a", "b", "x", "y", "lb", "rb", "lt", "rt",
        "dpad_up", "dpad_down", "dpad_left", "dpad_right", "ls", "rs",
    )
    profile = load_profile(CAPABILITIES_1708)
    assert profile.record["id"] == "qte-v3"
    assert tuple(profile.record["qte_controls"]["value"]) == expected
    assert profile.misoperation_exclusions == ("l3", "r3")
    scheduled = {
        trial.control
        for seed in (242, *range(1, 31))
        for trial in generate(seed, profile, "development").trials
    }
    assert scheduled == set(expected)


def test_v3_rejects_missing_target_capability():
    # A stick needs both axes. Declaring just the right X axis cannot supply RS.
    profile = load_profile(tuple(channel for channel in CAPABILITIES_1708 if channel != "right_y"))
    with pytest.raises(ValueError, match="QTE controls not declared by the loaded asset: rs"):
        generate(242, profile, "development")


def test_generator_rejects_excluded_target():
    profile = load_profile(CAPABILITIES_1708)
    profile.record["qte_controls"]["value"].append("r3")
    with pytest.raises(AssertionError, match="QTE target controls must not be"):
        generate(242, profile, "development")


@pytest.mark.parametrize("profile_id, builder, rule", [
    (QTE_DEV_PROFILE, "_decision_spaced_trials", "decision_point"),
    (QTE_PROFILE, "_requirement_spaced_trials", "requirement_end"),
])
def test_generator_rejects_opening_that_does_not_match_profile(monkeypatch, profile_id, builder, rule):
    profile = load_profile(CAPABILITIES_1708, PROFILE_DIRECTORY / f"{profile_id}.json")
    build_trials = getattr(generator, builder)

    def delay_last_opening(*args):
        trials = build_trials(*args)
        last = trials[-1]
        trials[-1] = replace(last, t_c=float(seconds(last.t_c) + Fraction(1, 1000)))
        return trials

    monkeypatch.setattr(generator, builder, delay_last_opening)
    with pytest.raises(ValueError, match=rule):
        generate(242, profile, "development")


def test_v1_same_control_repeat_rate_and_branch_choices(monkeypatch):
    profile = load_profile(CAPABILITIES_1708, PROFILE_DIRECTORY / f"{QTE_PROFILE}.json")
    make_generator = np.random.Generator
    draws = []

    def record_generator(bit_generator):
        rng = make_generator(bit_generator)

        def record_draw():
            draw = rng.random()
            draws.append(draw)
            return draw

        return Mock(wraps=rng, random=record_draw)

    monkeypatch.setattr(np.random, "Generator", record_generator)
    target_pairs = 20_000
    pairs = repeats = 0
    for seed in range(math.ceil(target_pairs / 12)):
        draws.clear()
        trials = generate(seed, profile, "development").trials
        assert len(draws) == len(trials) - 1
        for previous, trial, draw in zip(trials, trials[1:], draws):
            same_control = previous.control == trial.control
            assert same_control == (draw < .42)
            if pairs < target_pairs:
                pairs += 1
                repeats += same_control
    rate = repeats / pairs
    print(f"Same-control transitions: {repeats}/{pairs} ({rate:.5f})")
    assert pairs == target_pairs
    assert rate == pytest.approx(.42, abs=.01)


def test_grid_keeps_demanding_rows_and_exact_stick_strata():
    # Every row and its matched preview/read settings are possible.
    # Easy sticks have 4 directions x 3 radii and all others 8 x 3.
    profile = load_profile(CAPABILITIES_1708)
    cells = list(_conditions(profile.record, ("lt", "ls")))
    actual_rows = {cell["stratum"] for cell in cells}
    assert {("demo", "repeated_press", 2, 20), ("demo", "repeated_press", 10, 100),
            ("specialist", "repeated_press", 2, 29), ("endurance", "button_hold", 2, 26),
            ("demo", "timed_press", .05, 1)} <= actual_rows
    for difficulty, expected in (("easy", 4), ("intermediate", 8), ("fast", 8), ("demo", 8)):
        stick_cells = [cell for cell in cells if cell["stratum"][0] == difficulty and cell["control"] == "ls"]
        assert len(stick_cells) == expected * 3 * 5 * 2
        assert len({cell["target_theta_rad"] for cell in stick_cells}) == expected
        assert {cell["target_r"] for cell in stick_cells} == {.50, .75, 1.0}
        assert {cell["eps_r"] for cell in stick_cells} == {
            None if difficulty in ("easy", "intermediate") else .10
        }
    # QTE §3.4: timed presses only exist with positive lead; other rows keep L=0.
    assert {cell["lead_L"] for cell in cells} == {0, .2, .5, .8, 1.0}
    assert {cell["T_s"] for cell in cells} == {Fraction(1, 30), Fraction(1, 60)}
    timed = {cell["lead_L"] for cell in cells if cell["stratum"][1] == "timed_press"}
    assert timed == {.2, .5, .8, 1.0}
    assert 0 in {cell["lead_L"] for cell in cells if cell["stratum"][1] == "single_press"}
    assert any(cell["control"] == "share" for cell in _conditions(profile.record, ("share",)))
    with pytest.raises(ValueError, match="capability"):
        load_profile(None)
    with pytest.raises(ValueError, match="frozen controller"):
        generate(242, profile, "held_out")


def test_revelation_and_late_poll_keep_original_window():
    # Reveal at 1001 ms. The 60 Hz poll at 1000 ms is too early and the next
    # poll is 1017 ms. With L=0 the delivered lead is therefore -16 ms.
    trial = QteTrial("private evaluator id", "a", "press_n", 1.001, .1, n=1)
    revelation = QteRevelation([trial])
    assert revelation.visible(1) == ()
    cue, = revelation.visible(1.001)
    fields = asdict(cue)
    assert fields["id"] != trial.id
    assert set(fields) == {"id", "control", "kind", "t_c", "T_w", "n", "t", "T_s",
                           "target_r", "target_theta_rad", "eps_theta_rad", "eps_r"}
    assert trial.id not in str(fields)

    class Plant:
        def __init__(self):
            self._ticks = 0

        def step(self, dt):
            assert dt == .001
            self._ticks += 1

        def observe(self):
            return self._ticks

        def apply(self, commands):
            assert commands == ()

    class Controller(NullController):
        def __init__(self):
            self.fresh = []

        def deliver(self, cues, *, origin_s):
            assert origin_s == 0
            self.fresh.extend(cues)

    class Evidence:
        def begin(self, schedule, samples):
            self.ticks = []
            self.samples = samples

        def capture(self, tick, now):
            assert now == tick * .001
            self.ticks.append(tick)

        def finish(self, result):
            assert self.ticks == list(range(self.samples))
            assert result["planned_samples"] == self.samples == 1136

    schedule = QteSchedule((trial,), 1.135, 60, "home", 242, "example",
                           "development", CAPABILITIES_1708, 1, None)
    controller = Controller()
    result = run_qte_episode(schedule, Plant(), controller, Evidence())
    assert not result["aborted"]
    assert controller.fresh == [cue] and cue.t_c == 1.001
    delivery, = result["deliveries"]
    assert delivery["cue"] == fields
    assert delivery["nominal_reveal_s"] == 1.001
    assert delivery["delivery_physics_tick"] == 1017
    assert delivery["delivered_lead_s"] == -.016

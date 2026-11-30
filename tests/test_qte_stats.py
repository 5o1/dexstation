"""Paired episode-level resampling against small, known populations."""

import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte import stats
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.stats import paired_cluster_bootstrap


def bootstrap(x, y):
    return paired_cluster_bootstrap(x, y, seed=117, population="synthetic",
                                    endpoint="satisfied", planned_episodes=3,
                                    planned_trials=6, demo=True)


def test_paired_cluster_bootstrap_known_difference():
    # Cluster 1 has two +1 pairs and cluster 2 has one -1 and one 0.
    # Delta=(2-1)/4=.25. Drawing two clusters gives means -0.5, .25, 1.
    # The extreme draws each have probability .25, so both are CI endpoints.
    x = {"e1": {"a": 1, "b": 1}, "e2": {"a": 0, "b": 0}}
    y = {"e1": {"a": 0, "b": 0}, "e2": {"a": 1, "b": 0}}
    report = bootstrap(x, y)
    assert report == bootstrap(x, y)
    assert report["resamples"] == 10_000
    assert report["delta"] == .25
    assert report["interval_95"] == [-.5, 1]
    assert report["half_width"] == .75 and report["target_met"] is False
    assert report["discordant_pairs"] == 3
    assert (report["planned_episodes"], report["planned_trials"]) == (3, 6)
    assert (report["achieved_episodes"], report["achieved_trials"]) == (2, 4)


def test_session_resampling_keeps_opposite_episode_outcomes_together(monkeypatch):
    # Each session has one success and one failure against an all-failure
    # controller. Every whole-session resample has a difference of 0.5.
    x = {session: {"e1": {"a": 1}, "e2": {"a": 0}} for session in ("s1", "s2", "s3")}
    y = {session: {"e1": {"a": 0}, "e2": {"a": 0}} for session in x}
    percentile = stats.np.percentile

    def verify_estimates(estimates, quantiles):
        assert len(estimates) == 10_000
        assert (estimates == 0.5).all()
        return percentile(estimates, quantiles)

    monkeypatch.setattr(stats.np, "percentile", verify_estimates)
    report = paired_cluster_bootstrap(x, y, seed=117, population="synthetic",
                                      endpoint="satisfied", cluster="session", planned_sessions=3)
    assert report["delta"] == 0.5
    assert report["interval_95"] == [0.5, 0.5]
    assert report["achieved_sessions"] == 3
    assert report["achieved_episodes"] == report["achieved_trials"] == 6


@pytest.mark.parametrize("y", [{}, {"e1": {"other": 1}}, {"e1": {"a": None}}])
def test_incomplete_pairs_refused(y):
    # The X row has one enrolled observation. A missing episode, missing
    # matching trial identity, or missing binary outcome leaves it unpaired.
    with pytest.raises(ValueError, match="pair|binary"):
        bootstrap({"e1": {"a": 1}}, y)

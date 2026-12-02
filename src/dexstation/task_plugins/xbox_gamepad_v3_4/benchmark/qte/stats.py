"""Paired percentile intervals by whole-episode or whole-session resampling."""

import numpy as np

from dexstation.contracts.versions import QTE_STATS_VERSION

from .provenance import require_known_identity


RESAMPLES = 10_000
DEMO_TARGET_HALF_WIDTH = 0.01


def paired_cluster_bootstrap(x, y, *, seed, population, endpoint,
                             planned_episodes=None, planned_trials=None, demo=False,
                             cluster="episode", planned_sessions=None,
                             comparison="development", provenance=None):
    """Compare matched episode -> trial mappings of binary outcomes.

    With cluster="session", provide session -> episode -> trial mappings.
    Both inputs must contain the full enrolled design and complete outcomes.
    Official and held-out comparisons require the provenance of both inputs.
    """
    if comparison not in ("development", "official", "held_out"):
        raise ValueError("comparison must be development, official, or held_out")
    if comparison != "development":
        if provenance is None or len(provenance) != 2:
            raise ValueError("comparison requires provenance for both inputs")
        for record in provenance:
            require_known_identity(record)
    if cluster == "session":
        if not x or x.keys() != y.keys():
            raise ValueError("session pairs must be complete and nonempty")
        episode_groups = ((x[session], y[session]) for session in sorted(x))
    elif cluster == "episode":
        if not x or x.keys() != y.keys():
            raise ValueError("episode pairs must be complete and nonempty")
        episode_groups = (({episode: x[episode]}, {episode: y[episode]}) for episode in sorted(x))
    else:
        raise ValueError("cluster must be episode or session")

    clusters = []
    episodes = 0
    for first, second in episode_groups:
        totals = _paired_counts(first, second)
        clusters.append(totals)
        episodes += len(first)

    sums, sizes, discordant = np.asarray(clusters, dtype=np.int64).T
    cluster_count = len(clusters)
    trials = int(sizes.sum())
    rng = np.random.Generator(np.random.PCG64(seed))
    estimates = np.empty(RESAMPLES)
    for i in range(RESAMPLES):
        draw = rng.integers(cluster_count, size=cluster_count)
        estimates[i] = sums[draw].sum() / sizes[draw].sum()
    lower, upper = map(float, np.percentile(estimates, [2.5, 97.5]))
    half_width = (upper - lower) / 2
    report = {
        "version": QTE_STATS_VERSION,
        "population": population,
        "endpoint": endpoint,
        "delta": float(sums.sum() / trials),
        "interval_95": [lower, upper],
        "half_width": half_width,
        "target_half_width": DEMO_TARGET_HALF_WIDTH if demo else None,
        "target_met": half_width <= DEMO_TARGET_HALF_WIDTH if demo else None,
        "discordant_pairs": int(discordant.sum()),
        "planned_episodes": planned_episodes,
        "planned_trials": planned_trials,
        "achieved_episodes": episodes,
        "achieved_trials": trials,
        "resamples": RESAMPLES,
        "seed": int(seed),
    }
    if cluster == "session":
        report.update(cluster=cluster, planned_sessions=planned_sessions,
                      achieved_sessions=cluster_count)
    if comparison != "development":
        report.update(comparison=comparison, provenance=provenance)
    return report


def _paired_counts(x, y):
    if not x or x.keys() != y.keys():
        raise ValueError("episode pairs must be complete and nonempty")
    total, count, discordant = 0, 0, 0
    for episode in sorted(x):
        if not x[episode] or x[episode].keys() != y[episode].keys():
            raise ValueError(f"trial pairs are incomplete in episode {episode}")
        for trial, first in x[episode].items():
            second = y[episode][trial]
            if first not in (0, 1) or second not in (0, 1):
                raise ValueError(f"expected two binary outcomes for episode {episode}, trial {trial}")
            total += int(first) - int(second)
            count += 1
            discordant += first != second
    return total, count, discordant

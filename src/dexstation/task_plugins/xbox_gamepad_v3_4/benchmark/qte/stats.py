"""Paired percentile intervals by whole-episode resampling."""

import numpy as np

from dexstation.contracts.versions import QTE_STATS_VERSION


RESAMPLES = 10_000
DEMO_TARGET_HALF_WIDTH = 0.01


def paired_cluster_bootstrap(x, y, *, seed, population, endpoint,
                             planned_episodes=None, planned_trials=None, demo=False):
    """Compare episode ID -> trial ID -> binary outcome mappings.

    Pass the full enrolled design as keys in both mappings, with a missing
    outcome represented by None. Every cluster and trial must be paired.
    """
    if not x or x.keys() != y.keys():
        raise ValueError("episode pairs must be complete and nonempty")
    clusters = []
    for episode in sorted(x):
        if not x[episode] or x[episode].keys() != y[episode].keys():
            raise ValueError(f"trial pairs are incomplete in episode {episode}")
        differences = []
        for trial, first in x[episode].items():
            second = y[episode][trial]
            if first not in (0, 1) or second not in (0, 1):
                raise ValueError(f"expected two binary outcomes for episode {episode}, trial {trial}")
            differences.append(int(first) - int(second))
        clusters.append((sum(differences), len(differences), sum(d != 0 for d in differences)))

    sums, sizes, discordant = np.asarray(clusters, dtype=np.int64).T
    episodes = len(sizes)
    trials = int(sizes.sum())
    rng = np.random.Generator(np.random.PCG64(seed))
    estimates = np.empty(RESAMPLES)
    for i in range(RESAMPLES):
        draw = rng.integers(episodes, size=episodes)
        estimates[i] = sums[draw].sum() / sizes[draw].sum()
    lower, upper = map(float, np.percentile(estimates, [2.5, 97.5]))
    half_width = (upper - lower) / 2
    return {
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

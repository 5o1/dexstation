"""Expose only public cue data once its evaluator reveal time has arrived."""

from bisect import bisect_right
from dataclasses import dataclass

from .trials import seconds


@dataclass(frozen=True)
class QteCue:
    id: str
    control: str
    kind: str
    t_c: float
    T_w: float
    n: int | None
    t: float | None
    T_s: float
    target_r: float | None
    target_theta_rad: float | None
    eps_theta_rad: float | None
    eps_r: float | None


class QteRevelation:
    """Return the cumulative public cue view at a given observer time."""

    def __init__(self, trials):
        # Reveal order can differ from window order when leads differ.
        ordered = sorted(trials, key=lambda trial: trial.reveal_time_exact)
        self._times = tuple(trial.reveal_time_exact for trial in ordered)
        self._cues = tuple(QteCue(
            f"q{i:08d}", trial.control, trial.kind, trial.t_c, trial.T_w,
            trial.n, trial.t, float(trial.T_s), trial.target_r,
            trial.target_theta_rad, trial.eps_theta_rad, trial.eps_r,
        ) for i, trial in enumerate(ordered))

    def visible(self, now):
        return self._cues[:bisect_right(self._times, seconds(now))]

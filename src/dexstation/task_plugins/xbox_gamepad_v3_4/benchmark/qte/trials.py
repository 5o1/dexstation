"""Trial definitions and exact timing on the 1 ms observer grid."""

from dataclasses import dataclass
from fractions import Fraction
import math
from numbers import Integral, Real

from ..inventory import INDICES


PHYSICS_HZ = 1000
PHYSICS_DT = 1 / PHYSICS_HZ
STICKS = ("ls", "rs")
BUTTONS = tuple(control for control in INDICES if control not in STICKS)
# Preserve the original trial default and exact aliases for historical float
# records. The generator and primitive builder use the selected profile.
READ_PERIODS = (Fraction(1, 30), Fraction(1, 60))


def seconds(value):
    """Interpret a declared decimal time, or preserve an explicit fraction."""
    if isinstance(value, Fraction):
        return value
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError("time must be a finite number of seconds")
    return Fraction(str(value))


def read_period(value):
    # JSON/float callers can supply the standard periods without losing their
    # rational identity. Other explicit periods keep their declared precision.
    exact = seconds(value)
    for period in READ_PERIODS:
        if exact == period or exact == Fraction(str(float(period))):
            return period
    return exact


def first_tick_after(time):
    return Fraction(math.floor(time * PHYSICS_HZ) + 1, PHYSICS_HZ)


@dataclass(frozen=True)
class QteTrial:
    id: str
    control: str
    kind: str
    t_c: float
    T_w: float
    n: int | None = None
    t: float | None = None
    lead_L: float = 0
    T_s: float | Fraction = READ_PERIODS[0]
    target_r: float | None = None
    target_theta_rad: float | None = None
    eps_theta_rad: float | None = None
    eps_r: float | None = None
    stratum: tuple = ()
    gap_before_s: float | None = None

    def __post_init__(self):
        if not isinstance(self.id, str) or not self.id or self.control not in INDICES:
            raise ValueError("trial requires an ID and a control from the signal layout")
        if not isinstance(self.stratum, tuple) or any(
            not isinstance(value, (str, Real)) for value in self.stratum
        ):
            raise ValueError("stratum must be a tuple of labels and numeric values")
        if self.reveal_time_exact < 0 or seconds(self.lead_L) < 0:
            raise ValueError("trial reveal and lead must be nonnegative")
        if self.gap_before_s is not None and seconds(self.gap_before_s) < 0:
            raise ValueError("gap before trial must be nonnegative")
        if seconds(self.T_w) <= 0 or read_period(self.T_s) <= 0:
            raise ValueError("response window and game-read period must be positive")
        if self.kind == "press_n":
            if (self.control in STICKS or self.t is not None or isinstance(self.n, bool)
                    or not isinstance(self.n, Integral) or self.n < 1):
                raise ValueError("press_n requires a button-class control and positive integer n")
        elif self.kind == "hold_t":
            if self.n is not None or self.t is None or seconds(self.t) <= 0:
                raise ValueError("hold_t requires a positive duration")
            if self.control in BUTTONS and seconds(self.t) < read_period(self.T_s):
                raise ValueError("button-class hold duration must be at least T_s")
        else:
            raise ValueError("unsupported QTE kind")
        if self.control in STICKS:
            if any(not isinstance(value, Real) or isinstance(value, bool) or not math.isfinite(value)
                   for value in (self.target_r, self.target_theta_rad, self.eps_theta_rad)):
                raise ValueError("stick requires a finite radius, angle, and angular tolerance")
            if not 0 < self.target_r <= 1 or not 0 <= self.eps_theta_rad <= math.pi:
                raise ValueError("invalid stick radius or angular tolerance")
            if self.eps_r is not None and (
                isinstance(self.eps_r, bool) or not isinstance(self.eps_r, Real)
                or not math.isfinite(self.eps_r) or self.eps_r < 0
            ):
                raise ValueError("radial tolerance must be nonnegative")
        elif any(value is not None for value in
                 (self.target_r, self.target_theta_rad, self.eps_theta_rad, self.eps_r)):
            raise ValueError("stick conditions require a stick control")

    @property
    def reveal_time_exact(self):
        return seconds(self.t_c) - seconds(self.lead_L)

    @property
    def close_time_exact(self):
        return seconds(self.t_c) + seconds(self.T_w)

    @property
    def requirement_end_exact(self):
        return self.close_time_exact + seconds(self.t or 0)

    @property
    def decision_time_exact(self):
        return self.close_time_exact + max(seconds(self.t or 0), read_period(self.T_s))

    @property
    def decision_point(self):
        return float(self.decision_time_exact)

    @property
    def game_read_samples(self):
        return math.ceil(read_period(self.T_s) * PHYSICS_HZ)


@dataclass(frozen=True, kw_only=True)
class QteSessionTrial(QteTrial):
    session: int
    episode: int
    episode_start_s: float
    lead_in_s: float


def validate_timeline(trials):
    """Check the timing and identity invariants shared by all QTE schedules."""
    if len({trial.id for trial in trials}) != len(trials):
        raise ValueError("trial IDs must be unique")
    for previous, trial in zip(trials, trials[1:]):
        if seconds(trial.t_c) <= previous.requirement_end_exact:
            raise ValueError("each window must open after the previous requirement end")

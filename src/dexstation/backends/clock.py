"""Exact requested-time accounting for fixed-rate SAPIEN backends."""
from fractions import Fraction
import math


def exact_time(value):
    """Recover ordinary float inputs; retain an accumulated rational unchanged."""
    return value if isinstance(value, Fraction) else Fraction(value).limit_denominator(10**9)


def advance_requested_time(requested, dt):
    value = float(dt)
    if not math.isfinite(value) or value <= 0:
        raise ValueError("step duration must be finite and positive")
    return exact_time(requested) + exact_time(dt if isinstance(dt, Fraction) else value)

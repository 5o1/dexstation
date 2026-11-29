"""A one-shot measurement and its simulation initialization contract."""

from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True)
class PartMeasurement:
    """Joint radians in model order, with null for reserved slots.

    Provenance records measured or derived values per joint. The acquisition
    interval uses host monotonic nanoseconds, and raw holds JSON audit data.
    """

    part: str
    joints: tuple[str, ...]
    q: tuple[float | None, ...]
    provenance: tuple[str, ...]
    acquired_start_ns: int
    acquired_end_ns: int
    stationary: str
    raw: dict
    source: str


@dataclass(frozen=True)
class MeasuredPose:
    """The parts returned by one acquisition, identified by a unique ID."""

    parts: tuple[PartMeasurement, ...]
    acquisition_id: str


class MeasurementError(Exception):
    """A part could not supply a complete stationary measurement."""

    def __init__(self, part: str, reason: str):
        self.part = part
        self.reason = reason
        super().__init__(f'{part}: {reason}')


class MeasuredPoseProvider(Protocol):
    def acquire(self, parts: tuple[str, ...]) -> MeasuredPose:
        """Acquire the requested parts once, or raise MeasurementError."""
        ...


class InitialPoseConsumer(Protocol):
    def required_parts(self) -> tuple[str, ...]: ...

    def initialize(self, pose: MeasuredPose) -> None:
        """Install the complete pose atomically, or raise on a mismatch."""
        ...

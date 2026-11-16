"""Arm-only takeover types; pose decisions add measurements to the legacy fake.

Pose takeover accepts mapper-space gaps and palm orientation. Missing gaps
mean no fresh input/current state and return WAITING with release=False.
The legacy FakeTakeover retains its replay/autopilot call signature.
Stop belongs to the session, which discards this object; it is not an ArmState.
"""

from dataclasses import dataclass, field
from enum import Enum
from typing import Protocol, runtime_checkable


class ArmState(str, Enum):
    WAITING = "waiting"
    MATCHING = "matching"
    CAPTURE = "capture"
    FOLLOWING = "following"
    HOLD = "hold"


@dataclass
class ArmDecision:
    state: ArmState
    release: bool
    deviation_deg: list[float]
    reason: str | None


@dataclass
class PoseArmDecision(ArmDecision):
    gaps_m: dict[str, float] = field(default_factory=dict)
    orientation_rad: float | None = None
    dwell_progress: float = 0.0


@runtime_checkable
class ArmTakeover(Protocol):
    def update(self, t: float, side: str, gaps_m: dict[str, float] | None, orientation_rad: float | None, limit_ok: bool = True, **certificates) -> ArmDecision: ...
    def snapshot(self) -> dict: ...
    def restore(self, state: dict) -> None: ...


class FakeTakeover:
    """Always following/released, even if limit_ok is false; tests only.

    Empty deviations mean unmeasured, not measured zero. Snapshot has no state.
    """

    def update(self, t: float, side: str, master_target_rad: list[float] | tuple[float, ...] | None, current_reference_rad, limit_ok: bool) -> ArmDecision:
        return ArmDecision(ArmState.FOLLOWING, True, [], None)

    def snapshot(self) -> dict:
        return {}

    def restore(self, state: dict) -> None:
        pass

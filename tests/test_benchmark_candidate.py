"""Candidate analog attainment is observable even on a short, on-time pulse."""
import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode


@pytest.mark.parametrize("control,channel,direction", [("lt", 4, None), ("ls", 0, "right")])
def test_short_analog_overshoot_requires_observed_target(control, channel, direction):
    # Supply the policy explicitly so the regression runs against the old scorer.
    profile = load_profile("owner-same-group-tiers-v1")
    profile["O1"]["value"].update(amount_tolerance=0.125, require_analog_attainment=True)
    times = np.arange(121) / 60
    signal = np.zeros((len(times), 32))
    event = Event("s", "g", control, "tilt" if direction else "pull", 0.5, 0.6, direction, 0.5)
    signal[30:36, channel] = 1
    kwargs = dict(contract_id=SDL3_LAYOUT_ID,fixture=True,end_s=2, y_down=False, physics_rate_hz=60, profile=profile,
                  telemetry={"coverage": ["engine_clamp", "non_finite", "penetration"]})
    step = score_episode([event], times, signal, **kwargs)["step_results"][0]
    assert step["primary_failure"] == "wrong_level"
    assert "not_held" not in step["flags"]

    # One real in-band interval suffices for attainment. Hold life is unchanged.
    signal[31, channel] = 0.625
    step = score_episode([event], times, signal, **kwargs)["step_results"][0]
    assert step["success"]

"""Validate and decode versioned device samples, without repairing a trace."""

from numbers import Real

import numpy as np

from dexstation.contracts.versions import SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID

from ..inventory import CHANNELS, INDICES
from .trials import BUTTONS, PHYSICS_DT, PHYSICS_HZ, STICKS


PRESS_POINT = 0.5


def declared_controls(available_channels):
    """Map loaded asset capability names to evaluator control names."""
    if available_channels is None:
        raise ValueError("asset capability declaration is required")
    names = set(available_channels)
    if not names <= set(CHANNELS):
        raise ValueError("asset declares channels outside the SDL3 layout")
    return tuple(control for control, columns in INDICES.items()
                 if all(CHANNELS[i] in names for i in columns))


def binary_states(times, signals, contract_id, inventory):
    """Return an N by C boolean array in BUTTONS order and a stick XY mapping.

    Times are episode seconds. Inventory is a sequence of asset channel names,
    or None for a raw trace with unknown capability. SDL3 Y points down, so the
    returned stick coordinates use right-positive X and up-positive Y.
    Invalid traces return (None, None, reasons).
    """
    if contract_id not in (SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID):
        return None, None, ["unknown_contract_id"]

    reasons = []
    timestamps = np.asarray(times)
    values = np.asarray(signals)
    if timestamps.ndim != 1 or not len(timestamps):
        reasons.append("missing_physics_samples")
    elif timestamps.dtype.kind not in "fiu" or not np.isfinite(timestamps).all():
        reasons.append("nonfinite_or_nonnumeric_timestamps")
    else:
        ticks = np.arange(len(timestamps))
        # The existing writer uses tick * dt. Tick / Hz is the other canonical
        # float encoding. Match each exactly and never round arbitrary inputs.
        if not np.all((timestamps == ticks * PHYSICS_DT) | (timestamps == ticks / PHYSICS_HZ)):
            reasons.append("nonunit_physics_clock")

    if values.shape != (timestamps.size, len(CHANNELS)):
        reasons.append("invalid_signal_shape")
    elif values.dtype.kind not in "bifu" or not np.isfinite(values).all():
        reasons.append("nonfinite_or_nonnumeric_signals")
    else:
        lower = np.r_[np.full(4, -1), np.zeros(len(CHANNELS) - 4)]
        if np.any((values < lower) | (values > 1)):
            reasons.append("signal_outside_contract")
        if contract_id == SDL3_LAYOUT_V2_ID:
            digital = values[:, 6:]
            if np.any((digital != 0) & (digital != 1)):
                reasons.append("nonbinary_v2_digital_signal")
        if inventory is not None:
            available = set(inventory)
            if not available <= set(CHANNELS):
                reasons.append("invalid_asset_inventory")
            else:
                absent = [i for i, channel in enumerate(CHANNELS) if channel not in available]
                if np.any(values[:, absent] != 0):
                    reasons.append("nonzero_unavailable_channel")

    if reasons:
        return None, None, reasons
    button_columns = [INDICES[control][0] for control in BUTTONS]
    b = values[:, button_columns] >= PRESS_POINT
    if contract_id == SDL3_LAYOUT_V2_ID:
        b[:, 2:] = values[:, button_columns[2:]] == 1
    stick_xy = {stick: values[:, INDICES[stick]] * np.array([1, -1]) for stick in STICKS}
    return b, stick_xy, []


def stick_neutral_thresholds(value):
    """Use either a shared asset threshold or per-stick declared thresholds."""
    thresholds = dict.fromkeys(STICKS, value) if isinstance(value, Real) else dict(value)
    if set(thresholds) != set(STICKS) or any(
        not isinstance(delta, Real) or isinstance(delta, bool) or not 0 <= delta < 1
        for delta in thresholds.values()
    ):
        raise ValueError("asset must declare neutral thresholds for both sticks")
    return thresholds

"""Validate and decode versioned device samples, without repairing a trace."""

import math
from numbers import Real

import numpy as np

from dexstation.contracts.versions import SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID

from ..inventory import CHANNELS, INDICES
from .trials import BUTTONS, PHYSICS_DT, PHYSICS_HZ, STICKS


PRESS_POINT = 0.5
_SERIALIZATION_RTOL = 4 * np.finfo(float).eps


def serialized_grid_time(value, expected):
    """Allow floating-point serialization error on a declared clock value."""
    return (
        isinstance(value, Real) and not isinstance(value, bool)
        and math.isclose(value, expected, rel_tol=_SERIALIZATION_RTOL)
    )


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
    else:
        if inventory is not None and not set(inventory) <= set(CHANNELS):
            reasons.append("invalid_asset_inventory")
        else:
            defects, _ = signal_defects(values, contract_id, inventory)
            reasons.extend(reason for reason, rows in defects.items() if rows.any())

    if reasons:
        return None, None, reasons
    return (*decode_values(values, contract_id), [])


def signal_defects(values, contract_id, inventory):
    """Return per-row signal defects and finite filler by unavailable channel."""
    if values.dtype.kind not in "bifu":
        return {"nonfinite_or_nonnumeric_signals": np.ones(len(values), dtype=bool)}, {}
    absent = [] if inventory is None else [
        i for i, channel in enumerate(CHANNELS) if channel not in inventory
    ]
    active = np.ones(len(CHANNELS), dtype=bool)
    active[absent] = False
    finite = np.isfinite(values).all(axis=1)
    lower = np.r_[np.full(4, -1), np.zeros(len(CHANNELS) - 4)]
    outside = np.any(((values < lower) | (values > 1)) & active, axis=1)
    defects = {
        "nonfinite_or_nonnumeric_signals": ~finite,
        "signal_outside_contract": finite & outside,
    }
    if contract_id == SDL3_LAYOUT_V2_ID:
        digital = values[:, 6:]
        defects["nonbinary_v2_digital_signal"] = finite & np.any(
            (digital != 0) & (digital != 1) & active[6:], axis=1
        )
    filler = {}
    for index in absent:
        column = values[:, index]
        count = int(np.count_nonzero(np.isfinite(column) & (column != 0)))
        if count:
            filler[CHANNELS[index]] = count
    return defects, filler


def decode_values(values, contract_id):
    button_columns = [INDICES[control][0] for control in BUTTONS]
    b = values[:, button_columns] >= PRESS_POINT
    if contract_id == SDL3_LAYOUT_V2_ID:
        b[:, 2:] = values[:, button_columns[2:]] == 1
    stick_xy = {stick: values[:, INDICES[stick]] * np.array([1, -1]) for stick in STICKS}
    return b, stick_xy


def align_native_rows(times, signals, native_clock, physics_dt, tick_ids, last_tick):
    """Place proven rows on the absolute tick grid and mark defective positions.

    The clock ledger stores evaluator tick, executed tick and requested seconds.
    A row must agree with all three. A duplicate or reversed row makes both
    involved ticks unusable. Missing rows retain their absolute position.
    """
    clock = np.asarray(native_clock)
    if not serialized_grid_time(physics_dt, PHYSICS_DT):
        raise ValueError("invalid_physics_cadence")
    if clock.shape != (len(signals), 3) or clock.dtype.kind not in "fiu":
        raise ValueError("invalid_native_step_proof")
    ids = clock[:, 0] if tick_ids is None else np.asarray(tick_ids)
    if ids.shape != (len(signals),) or (
        tick_ids is not None and ids.size and ids.dtype.kind not in "iu"
    ):
        raise ValueError("invalid_tick_ids")
    in_grid = np.isfinite(ids) & (ids >= 0) & (ids <= last_tick) & (ids == np.floor(ids))
    row_numbers = np.flatnonzero(in_grid)
    ticks = ids[in_grid].astype(np.int64)
    expected_time = ticks / PHYSICS_HZ
    proof = clock[in_grid]
    matches = (proof[:, 0] == ticks) & (proof[:, 1] == ticks)
    timer = np.isclose(proof[:, 2], expected_time, rtol=_SERIALIZATION_RTOL, atol=0)
    ordered = np.ones(len(ticks), dtype=bool)
    reversed_or_repeated = np.diff(ticks) <= 0
    ordered[:-1] &= ~reversed_or_repeated
    ordered[1:] &= ~reversed_or_repeated

    seconds_match = np.ones(len(ticks), dtype=bool)
    if times is not None:
        timestamps = np.asarray(times)
        if timestamps.shape != (len(signals),) or timestamps.dtype.kind not in "fiu":
            raise ValueError("invalid_physics_timestamps")
        timestamps = timestamps[in_grid]
        with np.errstate(over="ignore", invalid="ignore"):
            seconds_match = (timestamps >= 0) & (np.rint(timestamps * PHYSICS_HZ) == ticks)

    present = np.zeros(last_tick + 1, dtype=bool)
    present[ticks] = True
    defects = {"missing_physics_samples": ~present}
    for reason, accepted in (
        ("nonunit_physics_clock", matches & ordered),
        ("native_timer_mismatch", timer),
        ("physics_timestamp_mismatch", seconds_match),
    ):
        mask = np.zeros_like(present)
        mask[ticks[~accepted]] = True
        defects[reason] = mask
    return row_numbers, ticks, defects, bool((~in_grid).any())


def stick_neutral_thresholds(value):
    """Use either a shared asset threshold or per-stick declared thresholds."""
    thresholds = dict.fromkeys(STICKS, value) if isinstance(value, Real) else dict(value)
    if set(thresholds) != set(STICKS) or any(
        not isinstance(delta, Real) or isinstance(delta, bool) or not 0 <= delta < 1
        for delta in thresholds.values()
    ):
        raise ValueError("asset must declare neutral thresholds for both sticks")
    return thresholds


def asset_stick_neutral(controller):
    """Index the encoder's radial neutral thresholds by QTE control."""
    by_channel = {group.channels[0]: group.neutral_epsilon for group in controller.radial_groups}
    return {stick: by_channel[CHANNELS[INDICES[stick][0]]] for stick in STICKS
            if CHANNELS[INDICES[stick][0]] in by_channel}

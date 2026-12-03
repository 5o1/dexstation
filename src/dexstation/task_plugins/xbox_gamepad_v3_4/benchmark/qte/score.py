"""Score complete 1 kHz signal traces with the QTE predicates."""

from collections import Counter
from dataclasses import asdict
import math

import numpy as np

from dexstation.contracts.versions import QTE_SCORE_VERSION, SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID

from ..inventory import CHANNELS
from .decode import (
    align_native_rows, binary_states, declared_controls, decode_values, serialized_grid_time,
    signal_defects, stick_neutral_thresholds,
)
from .trials import BUTTONS, PHYSICS_HZ, STICKS, seconds, validate_timeline


PLATFORM_BREAKS = (
    "live_input_stale", "live_input_missing", "recording_frame_lost", "session_failure",
    "part_halted", "part_error", "measured_stale", "watchdog_stop",
)
TIME_SCALE_STATS = ("mean", "min", "p5", "sim_duration_s", "wall_duration_s")


def _edges(state, valid_pairs=True):
    return (np.flatnonzero(valid_pairs & ~state[:-1] & state[1:]) + 1,
            np.flatnonzero(valid_pairs & state[:-1] & ~state[1:]) + 1)


def _in_window(edges, start, stop):
    return edges[(edges >= start) & (edges <= stop)]


def _time(tick):
    return int(tick) / PHYSICS_HZ


def _times(ticks):
    return [_time(tick) for tick in ticks]


def _short_gap(state, onset, samples):
    return onset < samples or state[onset - samples:onset].any()


def _first_exit(exits, onset):
    index = exits.searchsorted(onset, side="right")
    return None if index == len(exits) else int(exits[index])


def _press(trial, state, onsets):
    if not len(onsets):
        return ["not_initiated"], {}
    flags = []
    if len(onsets) > trial.n:
        flags.append("extra_edges")
    if len(onsets) < trial.n:
        flags.append("insufficient_edges")
    samples = trial.game_read_samples
    short_pulses = [k for k in onsets if not state[k:k + samples].all()]
    short_gaps = [k for k in onsets if _short_gap(state, k, samples)]
    if short_pulses:
        flags.append("short_pulse")
    if short_gaps:
        flags.append("short_gap")
    return flags, {
        "inter_edge_intervals_s": _times(np.diff(onsets)),
        "short_pulse_onsets_s": _times(short_pulses),
        "short_gap_onsets_s": _times(short_gaps),
    }


def _hold(trial, onsets, exits):
    if not len(onsets):
        return ["not_initiated"], {}
    onset = int(onsets[0])
    stop = onset + math.ceil(seconds(trial.t) * PHYSICS_HZ)
    exit_tick = _first_exit(exits, onset)
    stick = trial.control in STICKS
    flags = []
    if exit_tick is not None and exit_tick < stop:
        flags.append("out_of_band" if stick else "interrupted_hold")
    return flags, {
        "first_exit_s" if stick else "release_s": None if exit_tick is None else _time(exit_tick)
    }


def _stick_band(trial, xy, radius, neutral_threshold):
    angle = np.arctan2(xy[:, 1], xy[:, 0])
    offset = angle - trial.target_theta_rad
    angular = np.abs(np.arctan2(np.sin(offset), np.cos(offset)))
    radial = np.abs(radius - trial.target_r)
    band = (radius > neutral_threshold) & (angular <= trial.eps_theta_rad)
    if trial.eps_r is not None:
        band &= ((radius >= trial.target_r - trial.eps_r)
                 & (radius <= trial.target_r + trial.eps_r))
    return band, angular, radial


def _edge_records(edges_by_control):
    return sorted(({"control": control, "time_s": _time(tick)}
                   for control, edges in edges_by_control.items() for tick in edges),
                  key=lambda edge: (edge["time_s"], edge["control"]))


def _condition_counts(outcomes):
    grouped = {}
    for outcome in outcomes:
        condition = {key: value for key, value in outcome["condition"].items()
                     if key not in ("id", "t_c")}
        if condition["control"] in STICKS:
            for field in ("session", "episode", "episode_start_s"):
                condition.pop(field, None)
        key = tuple(condition.items())
        counts = grouped.setdefault(key, {
            "condition": condition,
            "scheduled": 0,
            "satisfied": 0,
            "failed": 0,
            "flags": Counter(),
            "platform_validity": outcome["platform_validity"],
        })
        counts["scheduled"] += 1
        counts[outcome["status"]] += 1
        counts["flags"].update(outcome["flags"])
    return list(grouped.values())


def _trial_outcome(trial, button_states, button_edges, xy, radii, neutral, platform, delivery,
                   misoperation_exclusions, valid_pairs=True, next_defect=None):
    start = math.ceil(seconds(trial.t_c) * PHYSICS_HZ)
    stop = math.floor(trial.close_time_exact * PHYSICS_HZ)
    control = trial.control
    if control in STICKS:
        band, angular, radial = _stick_band(trial, xy[control], radii[control], neutral[control])
        entries, exits = _edges(band, valid_pairs)
        if next_defect is not None:
            exits = exits[:exits.searchsorted(next_defect)]
        onsets = _in_window(entries, start, stop)
        flags, diagnostics = _hold(trial, onsets, exits)
        if len(onsets):
            onset = int(onsets[0])
            hold_samples = slice(onset, onset + math.ceil(seconds(trial.t) * PHYSICS_HZ))
            diagnostics.update(entry_s=_time(onset),
                               max_angular_error_rad=float(angular[hold_samples].max()),
                               max_radial_error=float(radial[hold_samples].max()))
    else:
        rising, falling = button_edges[control]
        if next_defect is not None:
            falling = falling[:falling.searchsorted(next_defect)]
        onsets = _in_window(rising, start, stop)
        state = button_states[control]
        if trial.kind == "press_n":
            flags, diagnostics = _press(trial, state, onsets)
            diagnostics["falling_edges_s"] = _times(_in_window(falling, start, stop))
            diagnostics["counted_press_release_s"] = [
                None if (end := _first_exit(falling, onset)) is None else _time(end)
                for onset in onsets
            ]
        else:
            flags, diagnostics = _hold(trial, onsets, falling)
            if len(onsets) and _short_gap(state, onsets[0], trial.game_read_samples):
                flags.append("short_gap")
        diagnostics["rising_edges_s"] = _times(onsets)

    other_rises = {
        name: _in_window(rises, start, stop)
        for name, (rises, _) in button_edges.items() if name != control
    }
    wrong = _edge_records({name: edges for name, edges in other_rises.items()
                           if name not in misoperation_exclusions})
    excluded = _edge_records({name: edges for name, edges in other_rises.items()
                              if name in misoperation_exclusions})
    without_wrong = not flags
    if wrong:
        flags.append("wrong_control_edges")
    diagnostics.update(wrong_control_edges=wrong,
                       excluded_control_edges=excluded,
                       would_have_succeeded_without_wrong_control_edges=without_wrong,
                       non_target_stick_max_radius={
                           name: float(radius[start:stop + 1].max(initial=0))
                           for name, radius in radii.items() if name != control
                       })
    if len(onsets):
        onset = seconds(_time(onsets[0]))
        diagnostics.update(onset_s=float(onset),
                           onset_latency_s=float(onset - seconds(trial.t_c)),
                           reveal_to_onset_s=float(onset - trial.reveal_time_exact))
    if delivery is not None:
        diagnostics["delivery"] = delivery
        diagnostics["delivery_delay_s"] = float(
            seconds(delivery["delivered_s"]) - trial.reveal_time_exact
        )

    condition = asdict(trial)
    if control in STICKS:
        condition.update(T_s=None, read_period_applicable=False)
    else:
        condition["T_s"] = float(trial.T_s)
    return {
        "condition": condition,
        "decision_point_s": trial.decision_point,
        "predicate": not flags,
        "status": "failed" if flags else "satisfied",
        "flags": flags,
        "platform_validity": platform,
        "diagnostics": diagnostics,
    }


def _trial_interval(trial):
    """Inclusive decision support, including the latest possible pulse or hold."""
    start = math.ceil(seconds(trial.t_c) * PHYSICS_HZ)
    close = math.floor(trial.close_time_exact * PHYSICS_HZ)
    before = 1 if trial.control in STICKS else trial.game_read_samples
    after = (trial.game_read_samples if trial.kind == "press_n"
             else math.ceil(seconds(trial.t) * PHYSICS_HZ))
    return max(0, start - before), close + after - 1


def _sim_intervals(record, key, *, allow_open=False):
    intervals = record.get(key) if isinstance(record, dict) else None
    if not isinstance(intervals, (list, tuple)):
        return
    for interval in intervals:
        if not isinstance(interval, dict):
            continue
        try:
            start = seconds(interval.get("start_sim_time_s"))
            end = interval.get("end_sim_time_s")
            end = math.inf if allow_open and end is None else seconds(end)
        except ValueError:
            continue
        if 0 <= start <= end:
            yield start, end, interval


def _platform_evidence(declaration, run_id, *, os_observer=False):
    # The scorer also accepts the historical, bare platform declaration.
    declaration = declaration or {}
    validity = declaration.get("platform_validity", declaration)
    if not isinstance(validity, dict) or run_id is None or validity.get("run_id") != run_id:
        return "unavailable", [], []
    if validity.get("status") == "unavailable":
        return dict(validity), [], []

    reasons = (*PLATFORM_BREAKS, "gamepad_lost") if os_observer else PLATFORM_BREAKS
    breaks = [(start, end, interval["reason"]) for start, end, interval in _sim_intervals(
        validity, "invalid_intervals", allow_open=os_observer,
    ) if interval.get("reason") in reasons]
    scales = []
    for start, end, interval in _sim_intervals(declaration.get("time_scale"), "intervals"):
        try:
            stats = [seconds(interval.get(key)) for key in TIME_SCALE_STATS]
        except ValueError:
            continue
        if start < end and min(stats) >= 0 and interval["wall_duration_s"] > 0:
            scales.append((start, end, interval))
    return dict(validity), breaks, scales


def _trial_time_scale(scales, first, last):
    # Each platform bin covers elapsed sim time from its opening state to
    # its closing sample. Keep whole bins and their original percentiles.
    bins = [interval for start, end, interval in scales if start < last and first <= end]
    if not bins:
        return "unavailable"
    return {
        "mean": (math.fsum(interval["sim_duration_s"] for interval in bins)
                 / math.fsum(interval["wall_duration_s"] for interval in bins)),
        "min": min(interval["min"] for interval in bins),
        "intervals": bins,
    }


def _recorded_states(times, signals, contract_id, inventory, last_tick, *,
                     native_clock, physics_dt, tick_ids, execution_error):
    values = np.asarray(signals)
    if values.ndim != 2 or values.shape[1] != len(CHANNELS):
        raise ValueError("invalid_signal_shape")
    rows, ticks, defects, unplaced = align_native_rows(
        times, values, native_clock, physics_dt, tick_ids, last_tick,
    )
    signal_errors, filler = signal_defects(values, contract_id, inventory)
    for reason, bad_rows in signal_errors.items():
        bad_ticks = np.zeros(last_tick + 1, dtype=bool)
        bad_ticks[ticks[bad_rows[rows]]] = True
        defects[reason] = bad_ticks
    failed_tick = None if execution_error is None else execution_error.get("sample_tick")
    if isinstance(failed_tick, int) and 0 <= failed_tick <= last_tick:
        failed_capture = np.zeros(last_tick + 1, dtype=bool)
        failed_capture[failed_tick] = True
        defects["failed_physics_sample"] = failed_capture
    valid = ~np.logical_or.reduce(list(defects.values()))
    # Unobserved ticks have no decoded state. Mask them out of every edge and
    # exclude any trial that could use them before evaluating its predicate.
    if valid.all() and len(values) == len(valid):
        aligned = values
    else:
        aligned = np.zeros((last_tick + 1, len(CHANNELS)))
        good = valid[ticks]
        if good.any():
            aligned[ticks[good]] = values[rows[good]]
    return (*decode_values(aligned, contract_id), defects, valid, filler, unplaced)


def _cue_deliveries(deliveries):
    records, invalid = {}, set()
    for delivery in deliveries:
        if not isinstance(delivery, dict) or not isinstance(delivery.get("id"), str):
            continue
        trial_id = delivery["id"]
        try:
            when = seconds(delivery.get("delivered_s"))
        except ValueError:
            invalid.add(trial_id)
            continue
        if when < 0 or trial_id in records:
            invalid.add(trial_id)
        records[trial_id] = delivery
    return records, invalid


def _os_states(signals, contract_id, inventory, last_tick, os_stream):
    values = np.asarray(signals)
    if values.ndim != 2 or values.shape[1] != len(CHANNELS):
        raise ValueError("invalid_signal_shape")
    if len(values) <= last_tick:
        raise ValueError("recording_ends_before_required_tick")
    coverage = np.asarray(os_stream["valid"])
    if coverage.shape != (len(values),) or coverage.dtype.kind != "b":
        raise ValueError("invalid_os_stream_coverage")
    defects, filler = signal_defects(values, contract_id, inventory)
    defects = {"os_stream_gap": ~coverage, **defects}
    valid = ~np.logical_or.reduce(list(defects.values()))
    aligned = np.zeros(values.shape, dtype=np.float64)
    aligned[valid] = values[valid]
    return (*decode_values(aligned, contract_id), defects, valid, filler)


def score_trials(times, signals, contract_id, trials, neutral_threshold, *,
                 inventory=None, recording_end=None, run_id=None,
                 platform_declaration=None, deliveries=None, evidence_reasons=(),
                 misoperation_exclusions=(), native_clock=None, physics_dt=None,
                 tick_ids=None, execution_error=None, os_stream=None):
    """Score QTE trials from a raw trace or a proven native recording.

    Inventory is the asset's channel declaration. When capability is unknown,
    only the historical timestamp-only interface is available. Provide a
    native clock ledger and physics_dt for scoped scoring. Supply tick_ids
    for integer-encoded input, and pass times=None to omit redundant seconds.
    Deliveries, when supplied for a native recording, must cover scored cues.
    Pass the episode manifest or a bare validity record as platform_declaration.
    Platform interval times must share the trial schedule's clock. An OS input
    stream uses one row per 1 ms tick and declares a per-tick coverage mask.
    """
    os_observer = os_stream is not None
    clock_declared = any(value is not None for value in (native_clock, physics_dt, tick_ids))
    if os_observer and clock_declared:
        raise ValueError("os_stream_conflicts_with_native_clock")
    if os_observer and os_stream.get("observer") != "os_input_stream":
        raise ValueError("invalid_os_stream_observer")
    observer = {"observer": "os_input_stream"} if os_observer else {}
    if contract_id not in (SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID):
        return {"void": True, "void_reasons": ["unknown_contract_id"], **observer}
    if trials is None:
        return {"void": True, "void_reasons": ["missing_schedule"], **observer}
    recorded = os_observer or clock_declared
    if recorded and inventory is None:
        return {"void": True, "void_reasons": ["missing_asset_inventory"], **observer}
    inventory = None if inventory is None else tuple(inventory)
    if inventory is not None and not set(inventory) <= set(CHANNELS):
        return {"void": True, "void_reasons": ["invalid_asset_inventory"], **observer}

    trials = tuple(trials)
    if recorded and not trials:
        return {"void": True, "void_reasons": ["missing_schedule"], **observer}
    validate_timeline(trials)
    last_decision = max((trial.decision_time_exact for trial in trials), default=0)
    required_end = last_decision
    if recording_end is not None:
        end = seconds(recording_end)
        tick = round(end * PHYSICS_HZ)
        if recorded and serialized_grid_time(recording_end, tick / PHYSICS_HZ):
            end = seconds(tick / PHYSICS_HZ)
        required_end = max(last_decision, end)
    last_tick = math.ceil(required_end * PHYSICS_HZ)
    defects, filler, unplaced = {}, {}, False
    valid_pairs = True
    invalid_ticks = np.empty(0, dtype=int)
    if os_observer:
        try:
            b, xy, defects, valid, filler = _os_states(signals, contract_id, inventory, last_tick, os_stream)
        except ValueError as error:
            return {"void": True, "void_reasons": [*evidence_reasons, str(error)], **observer}
    elif recorded:
        try:
            b, xy, defects, valid, filler, unplaced = _recorded_states(
                times, signals, contract_id, inventory, max(last_tick, len(signals) - 1),
                native_clock=native_clock, physics_dt=physics_dt, tick_ids=tick_ids,
                execution_error=execution_error,
            )
        except ValueError as error:
            return {"void": True, "void_reasons": [*evidence_reasons, str(error)]}
    else:
        b, xy, decode_reasons = binary_states(times, signals, contract_id, inventory)
        reasons = [*evidence_reasons, *decode_reasons]
        if reasons:
            return {"void": True, "void_reasons": reasons}
        if len(b) - 1 < last_tick:
            return {"void": True, "void_reasons": ["recording_ends_before_required_tick"]}
        if inventory is not None:
            _, filler = signal_defects(np.asarray(signals), contract_id, inventory)
    if recorded:
        invalid_ticks = np.flatnonzero(~valid)
        valid_pairs = valid[:-1] & valid[1:]

    controls = None if inventory is None else declared_controls(inventory)
    if not recorded and controls is not None and any(trial.control not in controls for trial in trials):
        return {"void": True, "void_reasons": ["scheduled_control_not_declared_available"]}

    platform, platform_breaks, time_scales = _platform_evidence(
        platform_declaration, run_id, os_observer=os_observer,
    )
    neutral = None if neutral_threshold is None else stick_neutral_thresholds(neutral_threshold)
    button_states = {name: b[:, i] for i, name in enumerate(BUTTONS)
                     if controls is None or name in controls}
    button_edges = {name: _edges(state, valid_pairs) for name, state in button_states.items()}
    radii = {name: np.hypot(values[:, 0], values[:, 1]) for name, values in xy.items()
             if controls is None or name in controls}
    if recorded:
        delivery_by_id, invalid_delivery_ids = _cue_deliveries(deliveries or ())
    else:
        delivery_by_id = {delivery["id"]: delivery for delivery in deliveries or ()}
    misoperation_exclusions = frozenset(misoperation_exclusions)
    results, void_trials = [], []
    open_window = np.zeros(len(b), dtype=bool)
    for trial in trials:
        start = math.ceil(seconds(trial.t_c) * PHYSICS_HZ)
        stop = math.floor(trial.close_time_exact * PHYSICS_HZ)
        open_window[start:stop + 1] = True
        delivery = delivery_by_id.get(trial.id)
        first, last = _trial_interval(trial)
        first_s, last_s = seconds(_time(first)), seconds(_time(last))
        overlaps = [{"reason": reason, "start_sim_time_s": float(max(first_s, lo)),
                     "end_sim_time_s": float(min(last_s, hi))}
                    for lo, hi, reason in platform_breaks if lo <= last_s and first_s <= hi]
        time_scale = _trial_time_scale(time_scales, first_s, last_s)
        affected = []
        next_defect = None
        if recorded:
            affected = [reason for reason, mask in defects.items() if mask[first:last + 1].any()]
            if trial.control not in controls:
                affected.append("scheduled_control_not_declared_available")
            if trial.id in invalid_delivery_ids:
                affected.append("invalid_cue_delivery")
            elif deliveries is not None and delivery is None:
                affected.append("missing_cue_delivery")
            next_index = invalid_ticks.searchsorted(last, side="right")
            if next_index < len(invalid_ticks):
                next_defect = invalid_ticks[next_index]
        if trial.control in STICKS and neutral is None:
            affected.append("stick_neutral_undeclared")
        if affected or overlaps:
            void = {"id": trial.id, "reasons": list(dict.fromkeys(
                affected + [overlap["reason"] for overlap in overlaps]))}
            if overlaps:
                void["platform_invalid_intervals"] = overlaps
            if overlaps or time_scale != "unavailable":
                void["time_scale"] = time_scale
            void_trials.append(void)
            continue
        outcome = _trial_outcome(trial, button_states, button_edges, xy, radii, neutral,
                                 platform, delivery, misoperation_exclusions, valid_pairs, next_defect)
        outcome["time_scale"] = time_scale
        results.append(outcome)
    outside = _edge_records({
        name: rises[~open_window[rises]] for name, (rises, _) in button_edges.items()
    })
    report = {
        "version": QTE_SCORE_VERSION,
        "void": False,
        "run_id": run_id,
        "contract_id": contract_id,
        "declared_available_controls": controls,
        "neutral_threshold": neutral,
        "platform_validity": platform,
        "recorded_samples": len(signals),
        "recording_end_s": _time(len(b) - 1),
        "last_decision_point_s": float(last_decision),
        "trials": results,
        "condition_counts": _condition_counts(results),
        "outside_window_button_edges": outside,
        **observer,
    }
    if void_trials or (recorded and (len(invalid_ticks) or unplaced or execution_error or evidence_reasons)):
        report.update(void_trials=void_trials, scored_trials=len(results))
        counts = {reason: int(mask.sum()) for reason, mask in defects.items() if mask.any()}
        if counts:
            report["evidence_defects"] = counts
        if execution_error:
            report["execution_error"] = execution_error
        if unplaced:
            report["unplaced_physics_rows"] = True
        if evidence_reasons:
            report["evidence_reasons"] = list(evidence_reasons)
    if filler:
        report["nonzero_unavailable_channels"] = filler
    return report

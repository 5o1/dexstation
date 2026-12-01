"""Score complete 1 kHz signal traces with the QTE predicates."""

from collections import Counter
from dataclasses import asdict
import math

import numpy as np

from dexstation.contracts.versions import QTE_SCORE_VERSION

from .decode import binary_states, declared_controls, stick_neutral_thresholds
from .trials import BUTTONS, PHYSICS_HZ, STICKS, seconds, validate_timeline


def _edges(state):
    return (np.flatnonzero(~state[:-1] & state[1:]) + 1,
            np.flatnonzero(state[:-1] & ~state[1:]) + 1)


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
        key = tuple(condition.values())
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
                   misoperation_exclusions):
    start = math.ceil(seconds(trial.t_c) * PHYSICS_HZ)
    stop = math.floor(trial.close_time_exact * PHYSICS_HZ)
    control = trial.control
    if control in STICKS:
        band, angular, radial = _stick_band(trial, xy[control], radii[control], neutral[control])
        entries, exits = _edges(band)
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


def score_trials(times, signals, contract_id, trials, neutral_threshold, *,
                 inventory=None, recording_end=None, run_id=None,
                 platform_declaration=None, deliveries=(), evidence_reasons=(),
                 misoperation_exclusions=()):
    """Score a complete raw trace, optionally with its evaluator evidence metadata.

    Inventory is the asset's channel declaration. When capability is unknown,
    the trace still has the contract's named columns and physical values, but
    no availability claim is made. The recording endpoint defaults to the last
    required decision point when the caller has no separate endpoint declaration.
    In-window non-target rises on misoperation exclusions are diagnostic only.
    """
    inventory = None if inventory is None else tuple(inventory)
    b, xy, decode_reasons = binary_states(times, signals, contract_id, inventory)
    reasons = [*evidence_reasons, *decode_reasons]
    if reasons:
        return {"void": True, "void_reasons": reasons}

    trials = tuple(trials)
    validate_timeline(trials)
    last_decision = max((trial.decision_time_exact for trial in trials), default=0)
    required_end = last_decision if recording_end is None else max(last_decision, seconds(recording_end))
    if len(b) - 1 < math.ceil(required_end * PHYSICS_HZ):
        return {"void": True, "void_reasons": ["recording_ends_before_required_tick"]}

    controls = None if inventory is None else declared_controls(inventory)
    if controls is not None and any(trial.control not in controls for trial in trials):
        return {"void": True, "void_reasons": ["scheduled_control_not_declared_available"]}

    platform = "unavailable"
    if run_id is not None and platform_declaration is not None and platform_declaration.get("run_id") == run_id:
        platform = dict(platform_declaration)
    neutral = stick_neutral_thresholds(neutral_threshold)
    button_states = {name: b[:, i] for i, name in enumerate(BUTTONS)
                     if controls is None or name in controls}
    button_edges = {name: _edges(state) for name, state in button_states.items()}
    radii = {name: np.hypot(values[:, 0], values[:, 1]) for name, values in xy.items()
             if controls is None or name in controls}
    delivery_by_id = {delivery["id"]: delivery for delivery in deliveries}
    misoperation_exclusions = frozenset(misoperation_exclusions)
    results = [_trial_outcome(trial, button_states, button_edges, xy, radii, neutral,
                              platform, delivery_by_id.get(trial.id), misoperation_exclusions)
               for trial in trials]
    open_window = np.zeros(len(b), dtype=bool)
    for trial in trials:
        start = math.ceil(seconds(trial.t_c) * PHYSICS_HZ)
        stop = math.floor(trial.close_time_exact * PHYSICS_HZ)
        open_window[start:stop + 1] = True
    outside = _edge_records({
        name: rises[~open_window[rises]] for name, (rises, _) in button_edges.items()
    })
    return {
        "version": QTE_SCORE_VERSION,
        "void": False,
        "run_id": run_id,
        "contract_id": contract_id,
        "declared_available_controls": controls,
        "neutral_threshold": neutral,
        "platform_validity": platform,
        "recorded_samples": len(b),
        "recording_end_s": _time(len(b) - 1),
        "last_decision_point_s": float(last_decision),
        "trials": results,
        "condition_counts": _condition_counts(results),
        "outside_window_button_edges": outside,
    }

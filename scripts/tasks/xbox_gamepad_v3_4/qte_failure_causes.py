"""Classify scored QTE trials using recorded signals and controller evidence."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_plan import CONTROL_SIDE
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS, INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.decode import decode_values
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import _stick_band
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import (
    BUTTONS, PHYSICS_HZ, STICKS, seconds,
)

QUIET_SPEED = math.radians(1.0)
QUIET_SAMPLES = PHYSICS_HZ // 5 + 1
RESPONSE_THRESHOLD = 0.05
ARM_READY_BASES = {"legacy": "still", "free": "decision_log"}
CONTROLLER_FILES = {"legacy": "legacy-actuation.json", "free": "controller-decisions.jsonl"}
LEVELS = ("easy", "intermediate", "fast", "demo", "specialist", "endurance")
CONTROLS = (
    "a", "b", "x", "y", "lb", "rb", "lt", "rt",
    "dpad_up", "dpad_down", "dpad_left", "dpad_right", "ls", "rs",
)
def free_finger_late(evidence, close):
    """A9 (lead, 2026-12-03): a free cue whose finger could not start before the window closed arrived late,
    even when its arm was ready inside the window. Legacy evidence never matches."""
    record = evidence.get("decision")
    if evidence["run_kind"] == "legacy" or record is None:
        return False
    if str(record.get("reason") or "").startswith("expired"):
        return True
    first = record.get("first_contact_s")
    if first is None:
        return record.get("decision") == "assigned"
    return seconds(first) >= close


FAILURE_RULES = (
    ("not_actuated", lambda e, close: (
        e["actuation"]["status"] == "not_actuated" if e["run_kind"] == "legacy"
        else e["decision"] is None or e["decision"]["decision"] != "assigned"
    )),
    ("arm_deflected", lambda e, close: (
        e["run_kind"] == "free" and (e["decision"] or {}).get("arm_deflected") is True
    )),
    ("arrived_late", lambda e, close: (
        e["arrival_s"] is None or seconds(e["arrival_s"]) > close or free_finger_late(e, close)
    )),
    ("wrong_control", lambda e, close: "wrong_control_edges" in e["flags"]),
    ("no_response", lambda e, close: e["target_max"] <= RESPONSE_THRESHOLD),
    ("under_actuated", lambda e, close: (
        e["target_max"] > RESPONSE_THRESHOLD
        and not e.get("press_reached", e.get("band_entered"))
    )),
    ("timing", lambda e, close: bool(e["flags"])),
    ("other", lambda e, close: True),
)


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_free_decisions(path):
    decisions = {}
    with path.open(encoding="utf-8") as lines:
        for number, line in enumerate(lines, 1):
            record = json.loads(line)
            if not isinstance(record, dict) or not isinstance(record.get("cue_id"), str) or not record["cue_id"]:
                raise ValueError(f"{path.name}:{number}: missing or invalid cue_id")
            decisions[record["cue_id"]] = record
    for cue_id, record in decisions.items():
        decision = record.get("decision")
        if decision not in ("assigned", "unreachable", "conflict", "rejected"):
            raise ValueError(f"{cue_id}: invalid free controller decision")
        if decision == "assigned" and not isinstance(record.get("arm_move"), bool):
            raise ValueError(f"{cue_id}: assigned decision requires boolean arm_move")
    return decisions


def controller_kind(run):
    present = [kind for kind, filename in CONTROLLER_FILES.items() if (run / filename).exists()]
    return present[0] if len(present) == 1 else None


def arm_columns(run, workbench):
    layout = read_json(run / "physical-layout.json")["joints"]
    if workbench.is_dir():
        workbench = workbench / "workbench.json"
    robots = read_json(workbench)["robots"]
    columns = {}
    for side in ("left", "right"):
        names = [f"{side}:{name}" for name in robots[f"{side}_arm"]["joint_names"]]
        if len(names) != 7 or len(set(names)) != 7 or any(layout.count(name) != 1 for name in names):
            raise ValueError(f"{side} arm requires 7 distinct workbench joints in physical-layout.json")
        columns[side] = [layout.index(name) for name in names]
    return columns


def read_arrays(run, samples, columns):
    if type(samples) is not int or samples < 0:
        raise ValueError("recorded_samples must be a nonnegative integer")
    arrays = []
    for name in ("signals", "qvel", "qpos"):
        array = np.load(run / f"{name}.npy", mmap_mode="r")
        if array.ndim != 2 or len(array) < samples:
            raise ValueError(f"{name}.npy must be two-dimensional with at least {samples} rows")
        arrays.append(array[:samples])
    signals, qvel, qpos = arrays
    if signals.shape[1] != len(CHANNELS) + 1:
        raise ValueError("signals.npy must contain time and all signal channels")
    if not np.array_equal(np.rint(signals[:, 0] * PHYSICS_HZ), np.arange(samples)):
        raise ValueError("signals.npy does not have a dense 1 kHz tick grid")
    last_column = max(max(indices) for indices in columns.values())
    if min(qvel.shape[1], qpos.shape[1]) <= last_column:
        raise ValueError("qvel.npy or qpos.npy is missing arm columns from physical-layout.json")
    return signals, qvel, qpos


def quiet_intervals(speed):
    """Return the first and last eligible readiness ticks in each quiet interval."""
    quiet = speed < QUIET_SPEED
    edges = np.flatnonzero(np.diff(np.r_[False, quiet, False]))
    starts, ends = edges[::2], edges[1::2] - QUIET_SAMPLES
    eligible = starts <= ends
    return starts[eligible], ends[eligible]


def arm_ready_tick(intervals, delivery):
    """Find the first tick at or after delivery with 201 consecutive quiet samples."""
    starts, ends = intervals
    index = ends.searchsorted(delivery)
    if index < len(starts):
        return max(delivery, int(starts[index]))
    return None


def arm_evidence(side, delivery, stop, qpos, motion):
    evidence = dict.fromkeys((
        "measured_arm_ready_s", "arm_peak_speed_deg_s", "arm_travel_deg", "arm_moves_after_ready",
    ))
    if side is None:
        return evidence, None
    columns, speed, intervals = motion[side]
    ready = arm_ready_tick(intervals, delivery)
    if ready is not None:
        evidence["measured_arm_ready_s"] = ready / PHYSICS_HZ
        if ready <= stop:
            evidence["arm_moves_after_ready"] = bool((speed[ready + 1:stop + 1] >= QUIET_SPEED).any())
    if delivery <= stop:
        evidence["arm_peak_speed_deg_s"] = math.degrees(float(speed[delivery:stop + 1].max()))
    evidence["arm_travel_deg"] = math.degrees(
        float(np.abs(qpos[stop, columns] - qpos[delivery, columns]).max())
    )
    return evidence, ready


def target_evidence(window, condition, score):
    control = condition["control"]
    buttons, sticks = decode_values(window, score["contract_id"])
    if control in STICKS:
        raw = window[:, INDICES[control]]
        xy = sticks[control]
        radius = np.hypot(xy[:, 0], xy[:, 1])
        band, _, _ = _stick_band(SimpleNamespace(**condition), xy, radius,
                                 score["neutral_threshold"][control])
        return {
            "target_max": float(np.hypot(raw[:, 0], raw[:, 1]).max()),
            "band_entered": bool(band.any()),
        }
    return {
        "target_max": float(window[:, INDICES[control][0]].max()),
        "press_reached": bool(buttons[:, BUTTONS.index(control)].any()),
    }


def free_arrival(record):
    if record is None or not isinstance(record.get("arm_move"), bool):
        return None, None
    field = "arm_ready_s" if record["arm_move"] else "first_contact_s"
    if record["decision"] != "assigned" and field not in record:
        return None, None
    return record.get(field), f"controller:{field}"


def controller_evidence(run_kind, records, cue_id, control):
    if run_kind == "legacy":
        if cue_id not in records:
            raise ValueError(f"{cue_id}: missing legacy actuation record")
        record = records[cue_id]
        status = record["status"]
        if status not in ("scheduled", "not_actuated"):
            raise ValueError(f"{cue_id}: invalid legacy actuation status")
        side = CONTROL_SIDE.get(control)
        if side is None and (status != "not_actuated" or record.get("reason") != "unsupported_control"):
            raise ValueError(f"{cue_id}: no legacy side for {control}")
        return {"actuation": {key: record.get(key) for key in ("status", "reason", "detail")},
                "side": side}
    record = records.get(cue_id)
    side = None if record is None else record.get("side")
    if side is not None and side not in ("left", "right"):
        raise ValueError(f"{cue_id}: invalid free controller side")
    evidence = {"decision": record, "side": side}
    if record is None:
        evidence["reason"] = "no_decision_record"
    return evidence


def trial_row(run_dir, run_id, run_kind, condition, status, delivery=None, flags=None):
    delivery = {} if delivery is None else delivery
    opening = seconds(condition["t_c"])
    close = opening + seconds(condition["T_w"])
    level, family = condition["stratum"][:2]
    cue_id = delivery.get("cue_id")
    return {
        "run_id": run_id, "trial_id": condition["id"], "cue_id": cue_id,
        "control": condition["control"], "kind": condition["kind"], "level": level, "family": family,
        "status": status, "cause": status,
        "evidence": {
            "run_dir": run_dir, "cue_id": cue_id, "flags": [] if flags is None else flags,
            "window_s": [float(opening), float(close)], "delivered_s": delivery.get("delivered_s"),
            "arm_ready_basis": ARM_READY_BASES.get(run_kind),
        },
    }


def score_partition(schedule, score):
    outcomes = {}
    for entry in score["trials"]:
        trial_id = entry["condition"]["id"]
        if trial_id in outcomes or entry["status"] not in ("satisfied", "failed"):
            raise ValueError(f"{trial_id}: duplicate trial or invalid scored status")
        outcomes[trial_id] = (entry["status"], entry)
    for entry in score.get("void_trials", []):
        trial_id = entry["id"]
        if trial_id in outcomes:
            raise ValueError(f"{trial_id}: duplicate trial in score")
        outcomes[trial_id] = ("void", entry)
    if schedule.keys() != outcomes.keys():
        missing = sorted(schedule.keys() - outcomes.keys())
        extra = sorted(outcomes.keys() - schedule.keys())
        raise ValueError(f"score/schedule trial IDs differ (missing={missing}, extra={extra})")
    return outcomes


def classify_run(run_dir, workbench):
    run = Path(run_dir)
    score = read_json(run / "score.json")
    schedule_rows = read_json(run / "schedule.json")["trials"]
    schedule = {trial["id"]: trial for trial in schedule_rows}
    if len(schedule) != len(schedule_rows):
        raise ValueError("duplicate trial ID in schedule.json")
    provenance = None
    if "run_id" not in score or not score["void"]:
        provenance = read_json(run / "provenance.json")
    run_id = score["run_id"] if "run_id" in score else provenance["run_id"]
    run_kind = controller_kind(run)
    if score["void"]:
        reasons = score["void_reasons"]
        rows = [trial_row(run_dir, run_id, run_kind, condition, "void") for condition in schedule.values()]
        for row in rows:
            row["evidence"]["void_reasons"] = reasons
        return run_id, run_kind or "void", rows

    outcomes = score_partition(schedule, score)
    if run_kind is None:
        raise ValueError("expected exactly one of legacy-actuation.json and controller-decisions.jsonl")
    controller_path = run / CONTROLLER_FILES[run_kind]
    records = read_json(controller_path)["cues"] if run_kind == "legacy" else read_free_decisions(controller_path)
    if workbench is None:
        workbench = Path(provenance["workbench"])
    columns = arm_columns(run, workbench)
    signals, qvel, qpos = read_arrays(run, score["recorded_samples"], columns)
    motion = {}
    rows = []
    for trial_id, scheduled in schedule.items():
        status, entry = outcomes[trial_id]
        if status == "void":
            row = trial_row(run_dir, run_id, run_kind, scheduled, status)
            row["evidence"]["void_reasons"] = entry["reasons"]
            rows.append(row)
            continue

        condition = entry["condition"]
        delivery = entry["diagnostics"]["delivery"]
        cue_id = delivery["cue_id"]
        tick = delivery["delivery_physics_tick"]
        if not isinstance(cue_id, str) or not cue_id or type(tick) is not int or not 0 <= tick < len(signals):
            raise ValueError(f"{trial_id}: invalid cue_id or delivery_physics_tick")
        controller = controller_evidence(run_kind, records, cue_id, condition["control"])
        row = trial_row(run_dir, run_id, run_kind, condition, status, delivery, entry["flags"])
        rows.append(row)
        if status == "satisfied":
            continue

        opening = seconds(condition["t_c"])
        close = opening + seconds(condition["T_w"])
        start = math.ceil(opening * PHYSICS_HZ)
        stop = math.floor(close * PHYSICS_HZ)
        if not 0 <= start <= stop < len(signals):
            raise ValueError(f"{trial_id}: scorer window requires valid recorded ticks")
        side = controller["side"]
        if side is not None and side not in motion:
            speed = np.max(np.abs(qvel[:, columns[side]]), axis=1)
            motion[side] = (columns[side], speed, quiet_intervals(speed))
        arm, ready_tick = arm_evidence(side, tick, stop, qpos, motion)
        if run_kind == "legacy":
            arrival, source = arm["measured_arm_ready_s"], None if side is None else "qvel"
        else:
            arrival, source = free_arrival(controller["decision"])
        evidence = row["evidence"]
        evidence.update(controller, run_kind=run_kind, arrival_s=arrival, arrival_source=source, **arm)
        evidence.update(target_evidence(signals[start:stop + 1, 1:], condition, score))
        row["cause"] = next(cause for cause, matches in FAILURE_RULES if matches(evidence, close))
        if row["cause"] == "arm_deflected":
            evidence["arm_deflection_deg"] = controller["decision"].get("arm_deflection_deg")
        evidence["still_at_delivery_then_moved"] = (
            None if run_kind != "legacy" or side is None else
            row["cause"] != "not_actuated" and ready_tick == tick and arm["arm_moves_after_ready"] is True
        )
    return run_id, run_kind, rows


def count_table(rows, key, standard_columns, causes):
    counts = Counter((row[key], row["cause"]) for row in rows)
    columns = (*standard_columns, *sorted({row[key] for row in rows} - set(standard_columns)))
    lines = [
        "| Cause | " + " | ".join((*columns, "all")) + " |",
        "| " + " | ".join(["---"] * (len(columns) + 2)) + " |",
    ]
    for cause in (*causes, "trials"):
        cells = [
            sum(counts[column, name] for name in causes) if cause == "trials" else counts[column, cause]
            for column in columns
        ]
        lines.append(f"| {cause} | " + " | ".join(map(str, [*cells, sum(cells)])) + " |")
    return lines


def summary(runs, rows):
    lines = ["# QTE failure causes", "", "## Inputs", ""]
    for run_dir, run_id, run_kind, run_rows in runs:
        counts = Counter(row["status"] for row in run_rows)
        lines.append(f"- `{run_dir}` (run ID `{run_id}`, {run_kind}) — {len(run_rows)} trials, "
                     f"{counts['satisfied']} satisfied, {counts['void']} void, {counts['failed']} failed")
    statuses = Counter(row["status"] for row in rows)
    counts = Counter(row["cause"] for row in rows)
    has_free = any(kind == "free" for _, _, kind, _ in runs)
    failure_causes = tuple(cause for cause, _ in FAILURE_RULES if has_free or cause != "arm_deflected")
    failed_sum = sum(counts[cause] for cause in failure_causes)
    lines.extend([
        "", "## Totals", "", f"- Trials: {len(rows)}", f"- Satisfied: {statuses['satisfied']}",
        f"- Void: {statuses['void']}", f"- Failed: {statuses['failed']}",
        f"- Sum of the {'eight' if has_free else 'seven'} failure causes: {failed_sum}",
        f"- Sum equals failed: {'true' if failed_sum == statuses['failed'] else 'false'}",
    ])
    causes = (*failure_causes, "satisfied", "void")
    lines.extend(["", "## Cause × level", "", *count_table(rows, "level", LEVELS, causes)])
    lines.extend(["", "## Cause × control", "", *count_table(rows, "control", CONTROLS, causes)])
    lines.extend(["", "## Known limitation", ""])
    if any(run_kind == "legacy" for _, _, run_kind, _ in runs):
        lines.append("Legacy arm_ready_s marks the start of the first 0.2 s interval at or after delivery "
                     "with |qvel| < 1°/s on all seven arm joints of the cue's side, a measure of arm "
                     "stillness independent of whether the arm reached the pose the cue needs.")
        moved = [row for row in rows if row["evidence"].get("still_at_delivery_then_moved")]
        lines.extend(["", f"Still-at-delivery-then-moved trials: {len(moved)}"])
        lines.extend("- " + " ".join(row[key] for key in ("run_id", "trial_id", "control", "level", "cause"))
                     for row in moved)
    else:
        lines.append("No input run uses the still basis.")

    reasons, flags = Counter(), Counter()
    for row in rows:
        evidence = row["evidence"]
        if row["cause"] == "not_actuated":
            if evidence["run_kind"] == "legacy":
                reason = evidence["actuation"]["reason"]
            elif evidence["decision"] is None:
                reason = evidence["reason"]
            else:
                reason = evidence["decision"].get("reason")
            reasons["(unspecified)" if reason is None else reason] += 1
        elif row["cause"] == "timing":
            flags.update(set(evidence["flags"]))
    for title, breakdown in (("not_actuated reasons", reasons), ("timing flags", flags)):
        lines.extend(["", f"## {title}", ""])
        lines.extend([f"- {name}: {count}" for name, count in sorted(breakdown.items())] or ["None."])
    return "\n".join(lines) + "\n"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dirs", metavar="RUN_DIR", nargs="+")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workbench", type=Path)
    args = parser.parse_args(argv)

    causes_path, summary_path = args.out / "causes.jsonl", args.out / "summary.md"
    for path in (causes_path, summary_path):
        if path.exists() or path.is_symlink():
            parser.error(f"refusing to overwrite {path}")
    runs, rows, encoded = [], [], []
    for run_dir in args.run_dirs:
        try:
            run_id, run_kind, run_rows = classify_run(run_dir, args.workbench)
            encoded.extend(json.dumps(row, allow_nan=False) + "\n" for row in run_rows)
        except (OSError, TypeError, ValueError, KeyError, IndexError) as error:
            parser.error(f"{run_dir}: {error}")
        runs.append((run_dir, run_id, run_kind, run_rows))
        rows.extend(run_rows)

    report = summary(runs, rows)
    try:
        args.out.mkdir(parents=True, exist_ok=True)
        with causes_path.open("x", encoding="utf-8") as causes, summary_path.open("x", encoding="utf-8") as out:
            causes.writelines(encoded)
            out.write(report)
    except OSError as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

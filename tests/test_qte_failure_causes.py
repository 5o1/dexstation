"""Exercise the QTE classifier with scorer records and synthetic 1 kHz traces."""

import json
import math
from pathlib import Path
import runpy
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import CHANNELS, INDICES

SCRIPT = Path(__file__).resolve().parents[1] / "scripts/tasks/xbox_gamepad_v3_4/qte_failure_causes.py"
CLI = runpy.run_path(str(SCRIPT))
RUN_ID = "synthetic"


def write_json(path, value):
    path.write_text(json.dumps(value), encoding="utf-8")


def write_decisions(run, *records):
    (run / "controller-decisions.jsonl").write_text(
        "".join(json.dumps(record) + "\n" for record in records), encoding="utf-8",
    )


def condition(trial_id, control="a", **overrides):
    trial = {
        "id": trial_id, "control": control, "kind": "press_n", "n": 1,
        "t_c": 0.1, "T_w": 0.2, "stratum": ["easy", "single_press", 0.2, 1],
    }
    if control in ("ls", "rs"):
        trial.update(kind="hold_t", n=None, t=0.05, target_r=0.8, target_theta_rad=math.pi / 2,
                     eps_theta_rad=0.1, eps_r=0.1, stratum=["demo", "stick_hold", 0.2, 0.05])
    return trial | overrides


@pytest.fixture
def make_run(tmp_path):
    def build(specs, *, kind="legacy", name="run"):
        run = tmp_path / name
        run.mkdir()
        names = [f"axis{i}" for i in range(7)]
        joints = ["gamepad:dummy"]
        for joint in reversed(names):
            joints.extend([f"right:{joint}", f"left:{joint}", f"other:{joint}"])
        robots = {f"{side}_arm": {"joint_names": names} for side in ("left", "right")}
        write_json(run / "workbench.json", {"robots": robots})
        write_json(run / "physical-layout.json", {"joints": joints})
        write_json(run / "provenance.json", {"run_id": "provenance-id", "workbench": str(run)})

        valid_rows = 800 * len(specs)
        signals = np.zeros((valid_rows + 30, len(CHANNELS) + 1))
        signals[:valid_rows, 0] = np.arange(valid_rows) / 1000
        signals[valid_rows:] = np.nan
        qvel = np.zeros((len(signals), len(joints)))
        qpos = qvel.copy()
        qvel[:, 0] = qpos[:, 0] = 100  # Motion off the two arms does not count.
        qvel[valid_rows:] = qpos[valid_rows:] = np.nan
        schedule, scored, voided, legacy_records, free_records = [], [], [], {}, []
        locations = {}
        for index, (trial_id, spec) in enumerate(specs.items()):
            base = index * 800
            delivery, start, stop = base + 20, base + 100, base + spec.get("close", 300)
            cue = "cue-" + trial_id
            trial = condition(trial_id, spec.get("control", "a"), t_c=start / 1000,
                              T_w=(stop - start) / 1000)
            schedule.append(trial)
            locations[trial_id] = SimpleNamespace(delivery=delivery, start=start, stop=stop, cue=cue)
            status = spec.get("status", "failed")
            if status == "void":
                voided.append({"id": trial_id, "reasons": ["live_input_stale"]})
                continue
            scored.append({
                "condition": trial, "status": status, "flags": spec.get("flags", []),
                "diagnostics": {"delivery": {
                    "id": trial_id, "cue_id": cue, "delivery_physics_tick": delivery,
                    "delivered_s": delivery / 1000,
                }},
            })
            legacy_records[cue] = spec.get("actuation", {"status": "scheduled", "step_count": 1})
            if spec.get("decision") is not None:
                free_records.append({"cue_id": cue, **spec["decision"]})
            control = trial["control"]
            if "signal" in spec:
                raw = spec["signal"]
                signals[stop, [1 + column for column in INDICES[control]]] = raw
            if spec.get("late"):
                qvel[delivery:stop + 1, joints.index("right:axis6")] = math.radians(2)
            if spec.get("moves_after_ready"):
                qvel[delivery + 201, joints.index("right:axis6")] = math.radians(2)

        score = {
            "void": False, "run_id": RUN_ID, "recorded_samples": valid_rows,
            "contract_id": SDL3_LAYOUT_V2_ID, "neutral_threshold": {"ls": 0.02, "rs": 0.02},
            "trials": scored, "void_trials": voided,
        }
        legacy = {"version": "qte-legacy-actuation-v1", "cues": dict(reversed(list(legacy_records.items())))}
        write_json(run / "schedule.json", {"trials": schedule})
        write_json(run / "score.json", score)
        if kind == "legacy":
            write_json(run / "legacy-actuation.json", legacy)
        else:
            write_decisions(run, *reversed(free_records))

        def save_arrays():
            for name, array in (("signals", signals), ("qvel", qvel), ("qpos", qpos)):
                np.save(run / f"{name}.npy", array)

        save_arrays()
        return SimpleNamespace(path=run, score=score, legacy=legacy, signals=signals, qvel=qvel,
                               qpos=qpos, joints=joints, locations=locations, save_arrays=save_arrays)
    return build


def run_cli(out, *inputs, args=()):
    assert CLI["main"]([*map(str, inputs), "--out", str(out), *args]) == 0
    rows = [json.loads(line) for line in (out / "causes.jsonl").read_text().splitlines()]
    return rows, (out / "summary.md").read_text()


def test_legacy_causes_and_cue_join(make_run, tmp_path):
    """Pairing score order with actuation-file order would swap rejected and scheduled statuses."""
    run = make_run({
        "rejected": {"actuation": {"status": "not_actuated", "reason": "same_finger_gap", "detail": "gap"}},
        "late": {"late": True, "signal": 1},
        "wrong": {"flags": ["wrong_control_edges"], "signal": 1},
        "no_button": {},
        "no_stick": {"control": "ls", "signal": [0.05, 0]},
        "weak_trigger": {"control": "lt", "signal": 0.49},
        "weak_stick": {"control": "rs", "signal": [0, 0.8]},
        "timing": {"flags": ["short_pulse"], "control": "lt", "signal": 0.5},
        "other": {"control": "rs", "signal": [0, -0.8]},
        "satisfied": {"status": "satisfied"},
        "void": {"status": "void"},
    })
    # Keep the rejected trial first in score order and a scheduled failure last.
    run.score["trials"][-2:] = reversed(run.score["trials"][-2:])
    write_json(run.path / "score.json", run.score)
    rows, _ = run_cli(tmp_path / "out", run.path)
    assert [row["trial_id"] for row in rows] == list(run.locations)
    assert [row["cause"] for row in rows] == [
        "not_actuated", "arrived_late", "wrong_control", "no_response", "no_response",
        "under_actuated", "under_actuated", "timing", "other", "satisfied", "void",
    ]
    assert all(row["evidence"]["arm_ready_basis"] == "still" for row in rows)
    rejected, late, _, _, no_stick, weak_trigger, weak_stick, timing, other, _, void = rows
    assert rejected["cue_id"] == "cue-rejected"
    assert rejected["evidence"]["actuation"] == {
        "status": "not_actuated", "reason": "same_finger_gap", "detail": "gap",
    }
    assert rejected["evidence"]["measured_arm_ready_s"] == 0.02
    assert late["evidence"]["arrival_s"] == 1.101
    assert late["evidence"]["arrival_source"] == "qvel"
    assert late["evidence"]["arm_moves_after_ready"] is None
    assert no_stick["evidence"]["target_max"] == 0.05
    assert weak_trigger["evidence"]["press_reached"] is False
    assert weak_stick["evidence"]["band_entered"] is False
    assert timing["evidence"]["press_reached"] is True
    assert other["evidence"]["band_entered"] is True
    assert void["evidence"]["void_reasons"] == ["live_input_stale"]


def test_behavioral_rule_order(make_run, tmp_path):
    # Rules 4 and 5 cannot overlap because they partition target_max at 0.05.
    run = make_run({
        "one_over_two": {"late": True, "actuation": {"status": "not_actuated", "reason": "same_finger_gap"}},
        "two_over_three": {"late": True, "flags": ["wrong_control_edges"]},
        "three_over_four": {"flags": ["wrong_control_edges"]},
        "five_over_six": {"control": "lt", "signal": 0.2, "flags": ["not_initiated"]},
        "six_over_seven": {"signal": 1, "flags": ["short_pulse"]},
    })
    rows, _ = run_cli(tmp_path / "out", run.path)
    assert [row["cause"] for row in rows] == [
        "not_actuated", "arrived_late", "wrong_control", "under_actuated", "timing",
    ]


def test_declared_rule_order():
    assert tuple(cause for cause, _ in CLI["FAILURE_RULES"]) == (
        "not_actuated", "arm_deflected", "arrived_late", "wrong_control", "no_response",
        "under_actuated", "timing", "other",
    )


def test_arm_deflection_is_a_free_only_cause_before_lateness(make_run, tmp_path):
    offsets = [1., -1., 0., 0., 0., 0., 0.]
    deflected = dict(decision="assigned", side="right", arm_move=True, arm_ready_s=.11,
                     first_contact_s=None, arm_deflected=True, arm_deflection_deg=offsets)
    free = make_run({"miss": {"decision": deflected},
                     "rejected": {"decision": {**deflected, "decision": "rejected"}}}, kind="free", name="free")
    archive = make_run({"legacy": {"actuation": {"status": "scheduled", "arm_deflected": True}}},
                       name="legacy")
    rows, report = run_cli(tmp_path / "deflections", free.path, archive.path)
    assert [row["cause"] for row in rows] == ["arm_deflected", "not_actuated", "no_response"]
    assert rows[0]["evidence"]["arm_deflection_deg"] == offsets
    assert "arm_deflection_deg" not in rows[2]["evidence"]
    assert report.index("| not_actuated |") < report.index("| arm_deflected |") < report.index("| arrived_late |")


def test_free_causes_and_cue_join(make_run, tmp_path):
    """Pairing score order with decision-line order would give arm_late a rejected decision."""
    run = make_run({
        "conflict": {"decision": {"decision": "conflict", "reason": "busy", "side": "left"}},
        "arm_late": {"decision": {"decision": "assigned", "side": "right", "arm_move": True,
                                  "arm_ready_s": 1.101, "first_contact_s": 1.0}},
        "contact_late": {"decision": {"decision": "assigned", "arm_move": False, "first_contact_s": 1.901}},
        "contact_missing": {"decision": {"decision": "assigned", "arm_move": False}},
        "exact_close": {"decision": {"decision": "assigned", "arm_move": False, "first_contact_s": 3.5}},
        "missing": {},
        "rejected_with_times": {
            "decision": {"decision": "rejected", "arm_move": True, "arm_ready_s": 4.9, "side": "right"},
        },
    }, kind="free")
    scored = run.score["trials"]
    scored[0], scored[1] = scored[1], scored[0]
    write_json(run.path / "score.json", run.score)
    rows, summary = run_cli(tmp_path / "out", run.path)
    # A9: a first contact exactly at the window close counts as late for free runs.
    assert [row["cause"] for row in rows] == [
        "not_actuated", "arrived_late", "arrived_late", "arrived_late",
        "arrived_late", "not_actuated", "not_actuated",
    ]
    assert all(row["evidence"]["arm_ready_basis"] == "decision_log" for row in rows)
    assert all(row["evidence"]["still_at_delivery_then_moved"] is None for row in rows)
    conflict, arm, contact, missing_contact, exact_close, missing, rejected = [row["evidence"] for row in rows]
    assert conflict["decision"]["reason"] == "busy"
    assert conflict["side"] == "left"
    assert conflict["measured_arm_ready_s"] == 0.02
    assert conflict["arrival_s"] is conflict["arrival_source"] is None
    assert arm["arrival_s"] == 1.101
    assert arm["arrival_source"] == "controller:arm_ready_s"
    assert arm["measured_arm_ready_s"] == 0.82
    assert contact["arrival_source"] == "controller:first_contact_s"
    assert missing_contact["arrival_s"] is None
    assert missing_contact["arrival_source"] == "controller:first_contact_s"
    assert exact_close["arrival_s"] == exact_close["window_s"][1]
    assert missing["decision"] is missing["arrival_s"] is missing["arrival_source"] is missing["side"] is None
    assert missing["reason"] == "no_decision_record"
    assert rejected["arrival_s"] == 4.9
    assert rejected["arrival_source"] == "controller:arm_ready_s"
    assert "No input run uses the still basis." in summary
    assert "- no_decision_record: 1" in summary


def test_last_free_record_replaces_entire_record(make_run, tmp_path):
    run = make_run({"cue": {}}, kind="free")
    decided = {"cue_id": "cue-cue", "decision": "unreachable", "reason": "obsolete", "side": "left"}
    ended = {"cue_id": "cue-cue", "decision": "assigned", "side": "right", "arm_move": False,
             "first_contact_s": 0.15}
    write_decisions(run.path, decided, ended)
    rows, _ = run_cli(tmp_path / "out", run.path)
    assert rows[0]["cause"] == "no_response"
    assert rows[0]["evidence"]["decision"] == ended


def test_readiness_uses_closed_interval_strict_speed_and_named_columns(make_run, tmp_path):
    run = make_run({"arm": {"close": 600}, "tail": {}})
    arm, tail = (run.locations[name] for name in ("arm", "tail"))
    column = run.joints.index("right:axis3")
    run.qvel[arm.delivery + 200, column] = math.radians(1)
    run.qvel[arm.delivery + 402, column] = -math.radians(3)
    run.qpos[arm.delivery, column] = math.radians(4)
    run.qpos[arm.stop, column] = -math.radians(2)
    run.qvel[tail.delivery:1400, column] = math.radians(1)
    run.save_arrays()
    rows, _ = run_cli(tmp_path / "out", run.path)
    first, second = [row["evidence"] for row in rows]
    assert first["measured_arm_ready_s"] == 0.221
    assert first["arm_moves_after_ready"] is True
    assert first["arm_peak_speed_deg_s"] == pytest.approx(3)
    assert first["arm_travel_deg"] == pytest.approx(6)
    assert first["still_at_delivery_then_moved"] is False
    assert second["measured_arm_ready_s"] is None  # Only 200 valid quiet rows remain.
    assert second["arm_moves_after_ready"] is None


@pytest.mark.parametrize("files,basis", [
    ((), None),
    (("legacy-actuation.json",), "still"),
    (("controller-decisions.jsonl",), "decision_log"),
    (("legacy-actuation.json", "controller-decisions.jsonl"), None),
])
def test_whole_run_void_requires_no_trace_or_controller(tmp_path, files, basis):
    run = tmp_path / "run"
    run.mkdir()
    write_json(run / "schedule.json", {"trials": [condition("trial")]})
    write_json(run / "score.json", {"void": True, "run_id": RUN_ID, "void_reasons": ["unknown_contract_id"]})
    for file in files:
        (run / file).write_text("unused")
    rows, summary = run_cli(tmp_path / "out", run)
    row, = rows
    assert row["status"] == row["cause"] == "void"
    assert row["run_id"] == RUN_ID
    assert row["evidence"]["void_reasons"] == ["unknown_contract_id"]
    assert row["evidence"]["arm_ready_basis"] == basis
    assert row["evidence"]["cue_id"] is row["evidence"]["delivered_s"] is None
    assert ("No input run uses the still basis." in summary) == (basis != "still")


def test_void_run_id_falls_back_to_provenance(tmp_path):
    write_json(tmp_path / "schedule.json", {"trials": [condition("trial")]})
    write_json(tmp_path / "score.json", {"void": True, "void_reasons": ["invalid_physics_cadence"]})
    write_json(tmp_path / "provenance.json", {"run_id": "backup-id"})
    rows, _ = run_cli(tmp_path / "out", tmp_path)
    assert rows[0]["run_id"] == "backup-id"


def test_unsupported_control_has_no_legacy_side(make_run, tmp_path):
    run = make_run({"unsupported": {"control": "view", "actuation": {
        "status": "not_actuated", "reason": "unsupported_control", "detail": "view",
    }}})
    rows, _ = run_cli(tmp_path / "out", run.path)
    assert rows[0]["cause"] == "not_actuated"
    evidence = rows[0]["evidence"]
    for key in ("side", "measured_arm_ready_s", "arrival_s", "arm_peak_speed_deg_s",
                "arm_travel_deg", "arm_moves_after_ready", "still_at_delivery_then_moved"):
        assert evidence[key] is None


@pytest.mark.parametrize("problem,expected", [
    ("both", "expected exactly one"),
    ("neither", "expected exactly one"),
    ("legacy_missing", "missing legacy actuation record"),
    ("grid", "dense 1 kHz tick grid"),
    ("arm", "7 distinct workbench joints"),
    ("scheduled_no_side", "no legacy side"),
    ("assigned_no_arm_move", "requires boolean arm_move"),
    ("missing_delivery", "delivery_physics_tick"),
    ("missing_trial", "score/schedule trial IDs differ"),
    ("duplicate_trial", "duplicate trial in score"),
    ("short_array", "qpos.npy must be two-dimensional with at least"),
])
def test_structural_errors_name_run(make_run, tmp_path, capsys, problem, expected):
    spec = {"control": "view"} if problem == "scheduled_no_side" else {}
    run = make_run({"failure": spec})
    if problem == "both":
        write_decisions(run.path)
    elif problem == "neither":
        (run.path / "legacy-actuation.json").unlink()
    elif problem == "legacy_missing":
        run.legacy["cues"].clear()
        write_json(run.path / "legacy-actuation.json", run.legacy)
    elif problem == "grid":
        run.signals[1, 0] = 0
        run.save_arrays()
    elif problem == "arm":
        write_json(run.path / "physical-layout.json", {"joints": run.joints[2:]})
    elif problem == "assigned_no_arm_move":
        (run.path / "legacy-actuation.json").unlink()
        write_decisions(run.path, {"cue_id": "cue-failure", "decision": "assigned", "arm_move": 1})
    elif problem == "missing_delivery":
        del run.score["trials"][0]["diagnostics"]["delivery"]["delivery_physics_tick"]
    elif problem == "missing_trial":
        run.score["trials"].clear()
    elif problem == "duplicate_trial":
        run.score["void_trials"].append({"id": "failure", "reasons": ["invalid_cue_delivery"]})
    elif problem == "short_array":
        np.save(run.path / "qpos.npy", run.qpos[:10])
    write_json(run.path / "score.json", run.score)

    out = tmp_path / "out"
    with pytest.raises(SystemExit) as error:
        CLI["main"]([str(run.path), "--out", str(out)])
    assert error.value.code != 0
    stderr = capsys.readouterr().err
    assert str(run.path) in stderr and expected in stderr
    assert not out.exists()


def test_workbench_override_accepts_file(make_run, tmp_path):
    run = make_run({"trial": {}})
    write_json(run.path / "provenance.json", {"run_id": "unused", "workbench": "unavailable"})
    rows, _ = run_cli(tmp_path / "out", run.path, args=("--workbench", str(run.path / "workbench.json")))
    assert rows[0]["evidence"]["side"] == "right"


def test_summary_counts_known_limitation_and_determinism(make_run, tmp_path):
    legacy = make_run({
        "moved": {"moves_after_ready": True},
        "still": {},
        "timing": {"signal": 1, "flags": ["short_pulse", "short_pulse", "short_gap"]},
        "done": {"status": "satisfied", "control": "ls"},
    }, name="legacy")
    free = make_run({"failed": {}, "void": {"status": "void"}}, kind="free", name="free")
    out, repeat = tmp_path / "out", tmp_path / "repeat"
    rows, summary = run_cli(out, legacy.path, free.path)
    assert [row["evidence"]["run_dir"] for row in rows] == [str(legacy.path)] * 4 + [str(free.path)] * 2
    assert [row["evidence"].get("still_at_delivery_then_moved") for row in rows[:2]] == [True, False]
    run_cli(repeat, legacy.path, free.path)
    for file in ("causes.jsonl", "summary.md"):
        assert (out / file).read_bytes() == (repeat / file).read_bytes()
    assert "Sum equals failed: true" in summary
    assert "- short_pulse: 1" in summary
    assert "- short_gap: 1" in summary

    expected = dict(not_actuated=1, arm_deflected=0, arrived_late=0, wrong_control=0, no_response=2,
                    under_actuated=0, timing=1, other=0, satisfied=1, void=1, trials=6)
    tables = {}
    for heading in ("Cause × level", "Cause × control"):
        lines = summary.split(f"## {heading}\n\n")[1].split("\n\n")[0].splitlines()
        tables[heading] = [cell.strip() for cell in lines[-1].strip("|").split("|")]
        for line in lines[2:]:
            label, *cells = [cell.strip() for cell in line.strip("|").split("|")]
            *counts, total = map(int, cells)
            assert total == sum(counts) == expected[label]
    assert tables["Cause × level"] == ["trials", "5", "0", "0", "1", "0", "0", "6"]
    assert tables["Cause × control"] == ["trials", "5", *["0"] * 11, "1", "0", "6"]

    section = summary.split("## Known limitation\n\n")[1].split("\n## ")[0]
    assert "Still-at-delivery-then-moved trials: 1" in section
    assert [line for line in section.splitlines() if line.startswith("- ")] == [
        f"- {RUN_ID} moved a easy no_response",
    ]


@pytest.mark.parametrize("file", ["causes.jsonl", "summary.md"])
def test_output_files_are_not_overwritten(make_run, tmp_path, file):
    run = make_run({"trial": {}})
    out = tmp_path / "out"
    out.mkdir()
    saved = out / file
    saved.write_text("existing")
    with pytest.raises(SystemExit, match="2"):
        CLI["main"]([str(run.path), "--out", str(out)])
    assert saved.read_text() == "existing"
    assert list(out.iterdir()) == [saved]


def test_free_finger_late_rules_a9(make_run, tmp_path):
    """A9 (lead, 2026-12-03): the arm is ready inside every window here; each case is late only by its finger.
    Trial k opens at k * 0.8 + 0.1 s and closes at k * 0.8 + 0.3 s."""
    def ready(k, **record):
        return {"decision": {"decision": "assigned", "side": "right", "arm_move": True,
                             "arm_ready_s": round(k * 0.8 + 0.15, 3), **record}}
    run = make_run({
        "expired": ready(0, reason="expired: window closed before the first step", first_contact_s=0.2),
        "contact_at_close": ready(1, first_contact_s=1.1),
        "contact_after_close": ready(2, first_contact_s=1.95),
        "contact_missing": ready(3),
        "contact_in_window": ready(4, first_contact_s=3.45),
    }, kind="free")
    rows, _ = run_cli(tmp_path / "out", run.path)
    assert [row["cause"] for row in rows] == [
        "arrived_late", "arrived_late", "arrived_late", "arrived_late", "no_response",
    ]
    assert all(row["evidence"]["arrival_s"] < row["evidence"]["window_s"][1] for row in rows)


def test_free_finger_late_rules_do_not_touch_legacy(make_run, tmp_path):
    """A legacy cue whose arm is ready inside its window keeps its non-arrival cause."""
    run = make_run({"ready": {}, "late": {"late": True}})
    rows, _ = run_cli(tmp_path / "out", run.path)
    assert [row["cause"] for row in rows] == ["no_response", "arrived_late"]
    assert all(CLI["free_finger_late"](row["evidence"], 0) is False for row in rows)

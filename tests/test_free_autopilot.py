import ast
from dataclasses import replace
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.cues import QteCue
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import constants as c
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.decisions import DecisionLog, decision_record
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import (
    DEFAULT_LIBRARY, FINGERS, cue_state, load_library, parse_library,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import PlayPose, StreamingArm
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import (
    EXPIRED, Job, PredictedArm, QueueController, _predict, offline_plan,
)


STUB = Path(__file__).parent / "fixtures/free_postures_stub.json"


def entry(control="a", finger="middle", state="press", margin=2., other=None):
    return dict(control=control, state=state, finger=finger, contact="pad",
                finger_q=[0.] * (4 if finger == "thumb" else 3),
                contact_point=[0., 0., 0.], contact_normal=[1., 0., 0.],
                clearance_mm=margin, false_press_margin_mm=other)


def posture(name, *reach, arm_deg=0.):
    return dict(id=name, arm_q=[math.radians(arm_deg)] + [0.] * 6,
                hand_in_gamepad=np.eye(4).tolist(),
                approach=dict(direction=[0., 0., 1.], lift_m=0.,
                              away_fingers={finger: [0.] * (4 if finger == "thumb" else 3) for finger in FINGERS}),
                reach=list(reach))


def library_doc(left, right, *, switch=1., settle=0., speed=30.):
    def side(postures):
        return dict(neutral=postures[0]["id"], postures=postures,
                    switch_s={a["id"]: {b["id"]: switch for b in postures if a is not b} for a in postures},
                    paths={})

    return dict(schema="xgp-free-postures-v1", gamepad_root_pose=[0., 0., 0., 1., 0., 0., 0.],
                motion=dict(arm_speed_deg_s=speed, settle_s=settle),
                sides=dict(left=side(left), right=side(right)))


def cue(id="cue", control="a", *, start=1., window=1., n=1, hold=None, angle=None, radius=None):
    return QteCue(id, control, "hold_t" if hold is not None else "press_n", start, window,
                  n if hold is None else None, hold, 0.01, radius, angle, None, None)


def controller(doc, *, on_record=None, control_hz=60):
    library = parse_library(doc)
    arms = {s: PredictedArm(data, library.settle_s, 0.) for s, data in library.sides.items()}
    return QueueController(library, arms, control_hz, on_record)


def deliver(doc, request, *, now=0.):
    subject = controller(doc)
    subject.tick(now, [request])
    return subject.jobs[request.id]


def test_generated_stub_loads_and_has_a7_coverage():
    library = load_library(STUB)
    assert len(library.sha256) == 64
    assert not library.pending_sides
    for side in library.sides.values():
        assert len(side.postures) == 4
        assert not side.postures[side.neutral].reach
        assert ("home", side.neutral) in side.paths
        tilts = [e.state for posture in side.postures.values() for e in posture.reach if e.state[0] == "tilt"]
        assert len(tilts) == len(set(tilts)) == 24


@pytest.mark.parametrize(("error", "mutate"), [
    ("schema", lambda doc, side, p, reach: doc.update(schema="unknown")),
    ("contact_point", lambda doc, side, p, reach: reach.pop("contact_point")),
    ("contact_normal", lambda doc, side, p, reach: reach.pop("contact_normal")),
    ("unknown finger", lambda doc, side, p, reach: reach.update(finger="little")),
    ("unknown finger", lambda doc, side, p, reach: reach.update(contact="nail")),
    ("invalid state", lambda doc, side, p, reach: reach.update(state="tap")),
    ("neutral", lambda doc, side, p, reach: side.update(neutral="missing")),
    ("missing left switch_s L0->L1", lambda doc, side, p, reach: side["switch_s"]["L0"].pop("L1")),
])
def test_library_rejects_invalid_input(error, mutate):
    reach = entry()
    p = posture("L0", reach)
    doc = library_doc([p, posture("L1")], [posture("R0")])
    mutate(doc, doc["sides"]["left"], p, reach)
    with pytest.raises(ValueError, match=error):
        parse_library(doc)


@pytest.mark.parametrize("index", [0, -1])
def test_library_rejects_stored_path_endpoint_mismatch(index):
    p, q = posture("L0"), posture("L1", arm_deg=30.)
    doc = library_doc([p, q], [posture("R0")])
    points = [p["arm_q"][:], q["arm_q"][:]]
    points[index][1] = 0.003
    doc["sides"]["left"]["paths"] = {"L0": {"L1": dict(waypoints=points, duration_s=1.)}}
    with pytest.raises(ValueError, match=r"waypoint differs from arm_q by 0\.003 rad"):
        parse_library(doc)


def test_no_conventional_side_or_finger_is_required():
    doc = library_doc([posture("L0", entry("a", "middle"))],
                      [posture("R0", entry("lt", "thumb", "pull"))])
    qte = controller(doc)
    qte.tick(0., [cue("face", "a"), cue("trigger", "lt", start=3., hold=0.5)])
    assert (qte.jobs["face"].side, qte.jobs["face"].entries[0].finger) == ("left", "middle")
    assert (qte.jobs["trigger"].side, qte.jobs["trigger"].entries[0].finger) == ("right", "thumb")


def test_nonlegacy_candidate_beats_legacy_candidate_on_arrival_time():
    doc = library_doc([posture("L0", entry("a", "middle"))],
                      [posture("R0"), posture("R1", entry("a", "thumb", margin=10.))])
    result = deliver(doc, cue())
    assert (result.side, result.entries[0].finger) == ("left", "middle")


def test_forbidden_legacy_names_and_imports_are_absent():
    plugin = DEFAULT_LIBRARY.parents[1]
    files = sorted((plugin / "free_autopilot").rglob("*.py")) + [plugin / "benchmark/qte/free.py"]
    forbidden_names = {"ASSIGNMENT", "CONTROL_SIDE", "MIN_SAME_FINGER_GAP_S", "validate", "_check_fingers",
                       "load_tasks", "control_states", "IkAutopilotSource", "Timeline"}
    forbidden_modules = {"legacy", "runner", "legacy_controller"}
    violations = []
    for path in files:
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.Name) and node.id in forbidden_names:
                violations.append((path.name, node.lineno, node.id))
            if isinstance(node, ast.Attribute) and node.attr in forbidden_names:
                violations.append((path.name, node.lineno, node.attr))
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                names = [alias.name for alias in node.names]
                if isinstance(node, ast.ImportFrom):
                    names.append(node.module or "")
                for name in names:
                    if set(name.split(".")) & (forbidden_names | forbidden_modules):
                        violations.append((path.name, node.lineno, name))
    assert violations == []


@pytest.mark.parametrize("alternate", [False, True])
def test_fast_repeated_press_uses_every_step_at_requested_cadence(alternate):
    entries = [entry(finger="thumb")]
    if alternate:
        entries.append(entry(finger="middle", margin=5.))
    doc = library_doc([posture("L0", *entries)], [posture("R0")])
    job = deliver(doc, cue(n=20))
    assert job.decision == "assigned"
    steps = job.predicted.steps
    assert len(steps) == 20
    assert [step.start for step in steps] == pytest.approx([1. + k * .05 for k in range(20)])
    assert [step.finger for step in steps] == (["middle", "thumb"] * 10 if alternate else ["thumb"] * 20)
    assert job.predicted.finish == pytest.approx(steps[-1].end + c.RAMP_S + c.TRANSIT_S)


def test_allocation_waits_until_active_hold_release_tail_before_switch():
    doc = library_doc([posture("L0", entry("a")), posture("L1", entry("b"))], [posture("R0")])
    subject = controller(doc)
    subject.tick(0., [cue("hold", start=1., window=1., hold=1.)])
    subject.tick(1.5, [cue("after", "b", start=3.2, window=2.)])
    expected = 3. + c.RAMP_S + c.TRANSIT_S
    assert subject.jobs["after"].planned_ready == pytest.approx(expected + 1.)
    subject.tick(expected - .001, [])
    assert subject.arms["left"].posture == "L0"
    subject.tick(expected, [])
    assert subject.arms["left"].posture == "L1"
    assert subject.arms["left"].move_start == pytest.approx(expected)


def test_projection_preserves_materialized_cue_after_earlier_window_is_revealed():
    doc = library_doc([posture("L0", entry("a"), entry("x")), posture("L1", entry("b"))], [posture("R0")])
    subject = controller(doc)
    subject.tick(0., [cue("active", "a", start=3., hold=1.)])
    subject.tick(.1, [cue("early", "b", start=2., window=.5)])
    subject.tick(.2, [cue("later", "x", start=6.)])
    assert subject.jobs["early"].planned_ready == pytest.approx(6.15)
    # The early cue cannot start a move while the active cue is protected.
    # Its projection must leave the arm in L0 for the later cue.
    assert subject.jobs["later"].planned_move is False
    assert subject.jobs["later"].predicted.first_start == pytest.approx(6.)


def test_tie_prefers_busy_side_then_minimum_margin_then_order():
    left = posture("L0", entry("b", "middle"), entry("a", "index", margin=9., other=1.))
    right = posture("R0", entry("a", "pinky", margin=2.))
    doc = library_doc([left], [right])
    assert deliver(doc, cue()).side == "right"
    subject = controller(doc)
    subject.tick(0., [cue("busy", "b", hold=.5)])
    subject.tick(.1, [cue("target", "a", start=3.)])
    assert subject.jobs["target"].side == "left"
    right["reach"][0]["clearance_mm"] = 1.
    assert deliver(doc, cue()).side == "left"
    left["reach"].append(entry("a", "thumb", margin=1.))
    assert deliver(doc, cue()).entries[0].finger == "thumb"


def test_arrivals_within_a_period_tie_but_larger_gap_wins():
    doc = library_doc([posture("L0"), posture("L1", entry("a", margin=50.))],
                      [posture("R0", entry("a"))], switch=.01)
    assert deliver(doc, cue()).side == "left"
    doc["sides"]["left"]["switch_s"]["L0"]["L1"] = .03
    assert deliver(doc, cue()).side == "right"


@pytest.mark.parametrize("state", ["settle", "moving"])
def test_arrival_waits_for_path_model_readiness(state):
    doc = library_doc([posture("L0", entry(margin=50.))], [posture("R0", entry())], settle=.3)
    subject = controller(doc)
    now = 1.
    arm = subject.arms["left"]
    arm._start("home", "L0", now if state == "settle" else now - .1,
               0. if state == "settle" else .1, False)
    arm.advance(now)
    if state == "moving":
        # A target can still be streaming at the modeled transit boundary.
        arm.state = "moving"
    left = subject.library.sides["left"]
    request = cue(start=1.05)
    candidate = Job(request, now, 0, "left", "L0", left.postures["L0"].reach)
    arrival, move, ready, timing = _predict(candidate, left, arm, [], now, False)
    assert arrival == pytest.approx(now + .3 + c.TRANSIT_S)
    assert move and ready == pytest.approx(now + .3)
    assert timing.first_start == pytest.approx(arrival)

    subject.tick(now, [request])
    assert subject.jobs[request.id].side == "right"
    assert not subject.jobs[request.id].planned_move
    doc["sides"]["right"]["postures"][0]["reach"].clear()
    only_left = controller(doc)
    only_left.arms["left"] = arm
    only_left.tick(now, [request])
    row = decision_record(only_left.jobs[request.id], final=False)
    assert row["planned_arm_ready_s"] == pytest.approx(now + .3)
    assert row["predicted_closure_s"] == pytest.approx(now + .3 + c.TRANSIT_S)


def test_unreachable_rejected_and_late_assignment_are_distinct():
    doc = library_doc([posture("L0"), posture("L1", entry())], [posture("R0")], switch=3.)
    late = deliver(doc, cue(start=.2, window=.2))
    assert (late.decision, late.predicted.first_start) == ("assigned", None)
    missing = deliver(doc, cue(control="b"))
    assert missing.decision == "unreachable" and "b/press" in missing.reason
    assert deliver(doc, replace(cue(), kind="unknown")).decision == "rejected"


def test_pending_side_has_no_arm_and_explains_unreachable():
    doc = library_doc([posture("L0")], [posture("R0", entry())])
    doc["sides"]["right"] = dict(status="pending", neutral=None, postures=[], switch_s={}, paths={})
    subject = controller(doc)
    subject.tick(0., [cue()])
    assert list(subject.arms) == ["left"]
    assert subject.library.pending_sides == ["right"]
    assert subject.jobs["cue"].reason == "side left: no entry for a/press; side right pending"
    assert subject.jobs["cue"].decision == "unreachable"


def test_unreachable_reason_names_every_side_cause():
    """A cue the covered side lacks is not blamed on the pending side (8780 seed-1 review)."""
    left = posture("L0", entry(control="a"))
    doc = library_doc([left], [posture("R0", entry(control="a"))])
    subject = controller(doc)
    subject.tick(0., [cue(control="b")])
    assert subject.jobs["cue"].reason == "side left: no entry for b/press; side right: no entry for b/press"
    pending = library_doc([posture("L0", entry(control="a"))], [posture("R0", entry())])
    pending["sides"]["right"] = dict(status="pending", neutral=None, postures=[], switch_s={}, paths={})
    subject = controller(pending)
    subject.tick(0., [cue(control="b")])
    assert subject.jobs["cue"].reason == "side left: no entry for b/press; side right pending"


def test_uncertified_stick_scaffold_retains_exact_matching():
    left = posture("L0", entry("ls", "thumb", "tilt:0:0.75"), entry("ls", "middle", "tilt:315:1.0"))
    doc = library_doc([left], [posture("R0")])
    assert cue_state(cue(control="ls", angle=-math.pi / 4, radius=1.)) == ("tilt", 315, 1.)
    matched = deliver(doc, cue(control="ls", hold=.5, angle=-math.pi / 4, radius=1.))
    assert matched.entries[0].finger == "middle"
    assert matched.predicted.steps[0].direction == pytest.approx((math.sqrt(.5), -math.sqrt(.5)))
    assert matched.predicted.steps[0].amount == 1.
    absent = deliver(doc, cue(control="ls", hold=.5, angle=0., radius=1.))
    assert absent.decision == "unreachable"
    for theta, radius in ((math.pi / 8, .75), (0., .85)):
        outside = deliver(doc, cue(control="ls", hold=.5, angle=theta, radius=radius))
        assert outside.decision == "unreachable"


def test_stick_allocation_uses_certified_equilibrium_inside_cue_band():
    certified = entry("ls", "thumb", "tilt:90:0.75")
    certified["force_note"] = {"equilibrium_radius": .62, "equilibrium_direction_deg": 60.}
    doc = library_doc([posture("L0", certified)], [posture("R0")])
    target = replace(cue(control="ls", hold=.5, angle=math.pi / 3, radius=.65),
                     eps_theta_rad=math.radians(5.), eps_r=.05)
    matched = deliver(doc, target)
    assert matched.decision == "assigned"
    assert matched.entries[0].state == ("tilt", 90, .75)
    assert matched.predicted.steps[0].amount == .75
    assert deliver(doc, replace(target, target_r=.9, eps_r=None)).decision == "assigned"
    exact_nominal = replace(target, target_theta_rad=math.pi / 2, target_r=.75)
    assert deliver(doc, exact_nominal).decision == "unreachable"


def test_stick_path_without_certified_equilibrium_keeps_exact_matching():
    reach = entry("rs", "thumb", "tilt:270:0.75")
    waypoints = [dict(label=label, arm_q=[0.] * 7, finger_q=[0.] * 4, control={})
                 for label in ("rest", "land", "switch", "loaded")]
    reach["path"] = dict(model="piecewise-joint-linear", held="rest (away_fingers) for all other fingers",
                         waypoints=waypoints, certified=True, minimum_mm=0.)
    doc = library_doc([posture("L0")], [posture("R0", reach)])
    nominal = replace(cue(control="rs", hold=.5, angle=-math.pi / 2, radius=.75),
                      eps_theta_rad=math.radians(5.), eps_r=.03)
    assert deliver(doc, nominal).decision == "assigned"
    assert deliver(doc, replace(nominal, target_r=.71)).decision == "unreachable"


def streaming_doc():
    p, q = posture("L0"), posture("L1", entry(), arm_deg=15.)
    doc = library_doc([p, q], [posture("R0")], switch=1.4, settle=.4)
    mid = [0., math.radians(15.)] + [0.] * 5
    doc["sides"]["left"]["paths"] = {"L0": {"L1": dict(waypoints=[p["arm_q"], mid, q["arm_q"]],
                                                          duration_s=1.)}}
    return doc


def streaming_arm(doc):
    library = parse_library(doc)
    side = library.sides["left"]
    poses = {key: PlayPose(np.asarray(p.arm_q), ()) for key, p in side.postures.items()}
    arm = StreamingArm(SimpleNamespace(side="left", home=np.zeros(7)), side, poses,
                       library.arm_speed_deg_s, library.settle_s)
    return library, arm


def test_stored_path_streams_at_arc_speed_and_waits_for_measured_settle():
    _, arm = streaming_arm(streaming_doc())
    arm.advance(0.)
    arm.advance(.01)
    arm.advance(.411)
    assert arm.state == "ready"
    start = .411
    arm.switch("L1", start)
    assert arm.path.stored and len(arm.path.points) == 3
    assert arm.move_end - start == pytest.approx(1.)
    arm.advance(start + .5)
    assert arm.away_posture == "L1"
    np.testing.assert_allclose(arm.target, arm.path.points[1])
    arm.advance(start + 1.001)
    arm.measured = arm.target.copy()
    arm.advance(start + 1.01)
    arm.advance(start + 1.011)
    arm.advance(start + 1.409)
    assert arm.state == "settle"
    arm.advance(start + 1.412)
    assert arm.state == "ready"
    arm.switch("L0", start + 1.412)
    assert not arm.path.stored
    assert arm.path.length == pytest.approx(15.)


def test_neutral_return_and_reversal_use_only_the_travelled_path():
    doc = streaming_doc()
    doc["sides"]["left"]["paths"]["L1"] = {"L0": {
        "waypoints": doc["sides"]["left"]["paths"]["L0"]["L1"]["waypoints"][::-1], "duration_s": 1.}}
    library, arm = streaming_arm(doc)
    right = PredictedArm(library.sides["right"], .4, 0.)
    subject = QueueController(library, {"left": arm, "right": right}, 60)
    subject.tick(0., [])
    subject.tick(.01, [])
    subject.tick(.41, [cue("first", start=2., window=1.)])
    subject.tick(1.411, [])
    arm.measured = arm.target.copy()
    subject.tick(1.42, [])
    subject.tick(1.421, [])
    subject.tick(1.822, [])
    assert subject.jobs["first"].timing is not None
    finish = subject.jobs["first"].timing.finish
    subject.tick(finish + .001, [])
    assert arm.returning and arm.posture == "L0"
    path = arm.path
    now = finish + .601
    subject.tick(now, [cue("second", start=4.5, window=2.)])
    assert subject.jobs["second"].reverse
    assert arm.posture == "L1" and not arm.returning
    assert arm.move_start == now
    np.testing.assert_allclose(arm.path.points, [path.point(18.), path.points[1], path.points[0]], atol=1e-12)


def test_decision_log_two_rows_with_authoritative_expiry_and_finish(tmp_path):
    path = tmp_path / "decisions.jsonl"
    handle = DecisionLog(path)
    doc = library_doc([posture("L0", entry()), posture("L1", entry("b"))], [posture("R0")], switch=2.)
    subject = controller(doc, on_record=handle.write)
    subject.tick(0., [cue("executed", start=.2, window=.2)])
    assert len(path.read_text().splitlines()) == 1
    job = subject.jobs["executed"]
    job.first_contact, job.release = job.timing.first_start, job.timing.release
    subject.tick(.6, [cue("expired", "b", start=.7, window=.1)])
    subject.tick(.81, [cue("unfinished", "a", start=3.)])
    subject.finish()
    handle.close()
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    fields = {"cue_id", "control", "kind", "delivered_s", "decision", "reason", "side", "posture",
              "finger", "contact", "arm_move", "arm_move_start_s", "arm_ready_s", "planned_arm_ready_s",
              "first_contact_s", "release_s", "predicted_closure_s"}
    assert len(rows) == 6
    first = {row["cue_id"]: row for row in reversed(rows)}
    last = {row["cue_id"]: row for row in rows}
    assert all(set(row) == fields for row in first.values())
    assert all(set(row) == fields | {"final_predicted_satisfied", "final_predicted_shortfall",
                                     "arm_deflected", "arm_deflection_deg"}
               for row in last.values())
    assert last["executed"]["first_contact_s"] == .2
    assert last["executed"]["release_s"] == .4
    assert last["expired"]["decision"] == "assigned" and last["expired"]["reason"] == EXPIRED
    assert last["expired"]["arm_move_start_s"] == .6
    assert last["expired"]["planned_arm_ready_s"] == 2.6
    assert last["expired"]["first_contact_s"] is None
    assert last["expired"]["final_predicted_satisfied"] is False
    assert last["expired"]["final_predicted_shortfall"] == {"missing_edges": 1, "lateness_s": None}
    assert last["executed"]["final_predicted_satisfied"] is None  # Unmodeled scaffold.
    assert last["unfinished"]["first_contact_s"] is None


def test_offline_plan_and_queue_runtime_agree_with_predicted_arm_readiness():
    doc = library_doc([posture("L0"), posture("L1", entry(), entry("b")), posture("L2", entry("x"))],
                      [posture("R0", entry("x", "thumb"))], switch=.5)
    polls = [(i / 60, {0: [cue("first", start=.65, window=.8)],
                       75: [cue("second", "x", start=1.9)],
                       80: [cue("third", "b", start=1.6, window=.2)]}.get(i, [])) for i in range(200)]
    subject = controller(doc)
    for now, cues in polls:
        subject.tick(now, cues)
    offline = offline_plan(subject.library, 60, polls, {"left": 0., "right": 0.})
    online = list(subject.jobs.values())
    assert [(j.cue.id, j.side, j.posture, j.entries, j.predicted) for j in offline] == [
        (j.cue.id, j.side, j.posture, j.entries, j.predicted) for j in online]
    assert [j.cue.id for j in offline] == ["first", "second", "third"]

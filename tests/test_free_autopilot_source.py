import os
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import constants as c, source as runtime
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import load_library
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.planner import translate
from helpers import bench_spec
from test_free_autopilot import cue, entry, library_doc, posture, parse_library


FIXTURE = Path(__file__).parent / "fixtures/free_postures_stub.json"


@pytest.fixture
def bench_with_urdfs(monkeypatch):
    workspace = os.environ.get("FREE_AUTOPILOT_BENCH_WORKSPACE")
    if workspace:
        monkeypatch.setenv("DEXSTATION_WORKSPACE", workspace)
    spec = bench_spec()
    missing = [part.urdf for part in (spec.left_arm, spec.right_arm, spec.left_hand, spec.right_hand)
               if not Path(part.urdf).is_file()]
    if missing and not workspace:
        pytest.skip("bench URDFs require FREE_AUTOPILOT_BENCH_WORKSPACE")
    assert not missing, missing
    return spec


def test_bench_stub_preserves_exact_command_and_polls(bench_with_urdfs):
    library = load_library(FIXTURE)
    source = runtime.FreeAutopilotSource(bench_with_urdfs, library, scene=None, control_hz=60)
    for side, entries in source.finger_poses.items():
        for (posture, entry), pose in entries.items():
            np.testing.assert_array_equal(pose.q_cmd, entry.finger_q, err_msg=f"{side}/{posture}/{entry.control}")
    commands = source.poll(0.)
    assert [type(command) for command in commands] == [ArmCommand, HandCommand] * 2
    assert all(len(command.motor_positions) == 20 for command in commands if isinstance(command, HandCommand))
    assert all(len(command.positions) == 7 for command in commands if isinstance(command, ArmCommand))
    assert [event["source"] for event in source.drain_events()] == ["free_autopilot"] * 4


def test_pending_side_emits_no_commands(bench_with_urdfs):
    stub = load_library(FIXTURE)
    library = replace(stub, sides={"left": stub.sides["left"]}, pending_sides=["right"])
    source = runtime.FreeAutopilotSource(bench_with_urdfs, library, scene=None, control_hz=60)
    source.deliver([cue()], origin_s=0.)
    assert [(type(command), command.side) for command in source.poll(0.)] == [
        (ArmCommand, "left"), (HandCommand, "left")]
    assert source.controller.jobs["cue"].reason.endswith("side right pending")


def test_commands_follow_exact_primitive_during_a_bench_hold(bench_with_urdfs):
    library = load_library(FIXTURE)
    source = runtime.FreeAutopilotSource(bench_with_urdfs, library, scene=None, control_hz=60)
    request = cue(control="a", start=20., window=1., hold=.5)
    source.deliver([request], origin_s=0.)
    for tick in range(20 * 60 + 13):
        now = tick / 60
        source.observe(SimpleNamespace(arm_q=[source.arms[s].target for s in ("left", "right")]))
        commands = source.poll(now)
        source.drain_events()
        job = source.controller.jobs["cue"]
        if source.arms["right"].state != "ready":
            assert job.timing is None
            expected = library.sides["right"].postures[source.arms["right"].away_posture].away
            assert commands[3] == source._hand_command("right", now, expected)
    assert job.timing.first_start == 20.
    reach = job.entries[0]
    pose = source.finger_poses["right"][job.posture, reach]
    expected = dict(library.sides["right"].postures[job.posture].away)
    expected[reach.finger] = np.array(reach.finger_q)
    np.testing.assert_array_equal(pose.q_cmd, reach.finger_q)
    targets, _ = source._finger_targets("right", now)
    assert np.asarray(targets[reach.finger]).tobytes() == expected[reach.finger].tobytes()
    assert commands[3] == source._hand_command("right", now, expected)


@pytest.mark.parametrize(("control", "state"), [("a", "press"), ("lt", "pull")])
def test_short_ramps_preserve_continuity_and_final_release_tail(control, state):
    resolved = parse_library(library_doc([posture("L0", entry(control, state=state))], [posture("R0")]))
    reach = resolved.sides["left"].postures["L0"].reach
    timing = translate(cue(control=control, n=20), "left", reach, 0., 0)
    pose = runtime.FingerPose(np.array([0.]), np.array([1.]), None, np.array([2.]), "away_fingers", None)
    for index, step in enumerate(timing.steps):
        start, end = step.start, step.end
        for instant, expected in ((start, 1.), (start + 1e-7, 1.), (end - 1e-7, 2.),
                                  (end, 2.), (end + 1e-7, 2.)):
            actual, _, _ = runtime.finger_at(pose, timing.steps, timing.materialized, instant)
            assert actual == pytest.approx([expected], abs=1e-8)
        if index + 1 < len(timing.steps):
            next_start = timing.steps[index + 1].start
            actual, _, _ = runtime.finger_at(pose, timing.steps, timing.materialized, next_start - 1e-7)
            assert actual == pytest.approx([1.], abs=1e-8)
    tail = c.RAMP_S if control == "a" else c.TRIGGER_RAMP_S
    assert timing.finish == pytest.approx(timing.release + tail + c.TRANSIT_S)


def test_construction_seed_fallback_reports_seed_and_both_failures(monkeypatch):
    library = parse_library(library_doc([posture("L0", entry())], [posture("R0")]))
    p = library.sides["left"].postures["L0"]
    reach = replace(p.reach[0], finger_q=(.1, .2, .3))
    geometry = SimpleNamespace(target=lambda *a, **kw: (np.zeros(3), np.ones(3)))
    hand = SimpleNamespace(side="left", fingers={"middle": object()})
    calls = []

    def solve(chain, seed, *args, **kwargs):
        calls.append(tuple(seed))
        return SimpleNamespace(q=np.asarray(seed), error_m=.003 if len(calls) == 1 else .0005)

    monkeypatch.setattr(runtime, "solve_point", solve)
    pose = runtime.prepare_finger(geometry, hand, None, p, reach)
    assert calls == [p.away["middle"], reach.finger_q]
    assert pose.hover_seed == "finger_q"
    errors = iter((.003, .005))
    monkeypatch.setattr(runtime, "solve_point", lambda *a, **kw: SimpleNamespace(error_m=next(errors)))
    with pytest.raises(ValueError, match="hover IK missed \\(away_fingers 3.000 mm, finger_q 5.000 mm\\)"):
        runtime.prepare_finger(geometry, hand, None, p, reach)

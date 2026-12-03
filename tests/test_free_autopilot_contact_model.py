"""Archived M5 port gate and a slow-ramp force-balance check."""

import json
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("scipy")
from scipy.linalg import block_diag

from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.contact_model import (
    DT, ContactDynamics, ContactScene, ControlDrive, contact_basis,
)

from helpers import bench_spec

FIXTURE = Path(__file__).parent / "fixtures/free_contact/m5_a.json"


def m5_case(data, case, law):
    center = np.r_[data["center"], data["center_travel"]]
    jacobian = contact_basis(np.array(data["normal"])) @ np.column_stack((data["jacobian"], -np.array(data["axis"])))
    drive = data["drive"]
    control_drive = ControlDrive(drive["stiffness"], drive["damping"], drive["target"], drive["force_limit"], law)
    stiffness = case["stiffness"]
    stroke = data["travel"]
    model = ContactDynamics(
        block_diag(data["mass"], data["control_mass"]), data["hover"], 0,
        [stiffness] * 4, [stiffness / 30] * 4, (control_drive,), [(0., stroke)],
        lambda _: np.array([data["gravity"]]), lambda q: (jacobian, jacobian[0] @ (q - center)),
        lambda q: q[0] / stroke, .55, .55, (.8, .6),
    )
    ramp = case["ramp_ticks"]
    hover = np.asarray(data["hover"])
    delta = np.asarray(data["press"]) - hover

    def reference(t):
        tick = round(t / DT) - 250
        phase = min(1., max(0., tick / ramp), max(0., (2 * ramp + 250 - tick) / ramp))
        return hover + phase * delta

    return model.evaluate(reference, 2 * ramp + 750, initial_control=[0.])


@pytest.mark.parametrize("case_index", [0, 1])
@pytest.mark.parametrize("variant", ["snap", "linear"])
def test_m5_archive_signal_trajectory(case_index, variant):
    snap = pytest.importorskip("xbox_gamepad_physics.robotwin.snap")
    data = json.loads(FIXTURE.read_text())
    case = data["cases"][case_index]
    law, = snap.snap_laws(snap.packaged_snap_record(), {"a_press": (0., data["travel"])},
                          {"a_press": SimpleNamespace(**data["drive"])})
    trace = m5_case(data, case, law if variant == "snap" else None)
    on, off = (tick + 250 for tick in case[variant])
    assert trace.rises == pytest.approx((on,), abs=2)
    assert trace.falls == pytest.approx((off,), abs=2)
    expected = (np.arange(len(trace.signal)) >= on) & (np.arange(len(trace.signal)) < off)
    assert np.count_nonzero(trace.signal != expected) <= 4
    # Independent archived M5 Patch, evaluated from the fixture's frozen chart.
    samples = json.loads(FIXTURE.with_name("m5_a_travel_m.json").read_text())
    ticks, displacement_m = samples[f"{case['name']}/{variant}"]
    np.testing.assert_allclose(trace.displacement[ticks, 0], displacement_m, atol=1e-6, rtol=0.)
    # Primitive tables serialize these scalars as JSON.
    json.dumps([trace.peak_force_n, trace.approach_speed_m_s, trace.approach_speed_m_s < 1.])


def test_slow_ramp_matches_static_balance():
    stiffness, cap_stiffness = 200., 100.
    final_command = .003
    jacobian = np.column_stack((np.eye(3), [-1., 0., 0.]))
    drive = ControlDrive(cap_stiffness, 1., 0., 3.)
    model = ContactDynamics(np.diag([.01, .01, .01, .001]), np.zeros(3), 0,
                            [stiffness] * 3, [2.] * 3, (drive,), [(0., .005)],
                            lambda _: np.zeros(1), lambda q: (jacobian, jacobian[0] @ q - .001),
                            lambda q: q[0] / .005, .5, .5, (.8, .6))
    trace = model.evaluate(lambda t: [final_command * min(1., t / 2.), 0., 0.], 2500)
    expected = stiffness * (final_command - .001) / (stiffness + cap_stiffness)
    assert trace.displacement[-1, 0] == pytest.approx(expected, abs=1e-8)
    assert trace.peak_force_n == pytest.approx(cap_stiffness * expected, abs=2e-3)


def test_bench_contact_uses_arm_and_finger_inertia(monkeypatch):
    pytest.importorskip("sapien")
    pytest.importorskip("xbox_gamepad_physics.robotwin.snap")
    resources = os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES")
    if resources is None or not (Path(resources) / "robotwin/full_controls/manifest.json").is_file():
        pytest.skip("bench corroboration requires installed RoboTwin resources")
    workspace = os.environ.get("FREE_AUTOPILOT_BENCH_WORKSPACE")
    if workspace is not None:
        monkeypatch.setenv("DEXSTATION_WORKSPACE", workspace)
    spec = bench_spec()
    if any(not Path(part.urdf).is_file()
           for part in (spec.left_arm, spec.right_arm, spec.left_hand, spec.right_hand)):
        pytest.skip("bench corroboration requires AR5 and G20 URDFs")

    from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import ArmModel, HandModel
    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.library import load_library
    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.motion import prepare_play_pose
    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.source import prepare_finger

    library = load_library(Path(__file__).parent / "fixtures/free_postures_stub.json")
    posture = library.sides["right"].postures["R-face"]
    entry, = posture.matches("a", ("press",))
    scene = ContactScene(spec, resources=resources)
    with pytest.raises(ValueError, match="no validated model"):
        scene.predictor("right", None, SimpleNamespace(control="rs"), None, None)
    arm, hand = ArmModel(spec, "right"), HandModel(spec, "right")
    play_q = prepare_play_pose(arm, scene.geometry, posture).q
    pose = prepare_finger(scene.geometry, hand, arm.hand_pose(play_q), posture, entry)
    model = scene.predictor("right", play_q, entry, pose.q_hover, posture.away)
    assert model.mass.shape == (12, 12)
    assert np.linalg.eigvalsh(model.mass).min() > 0.
    assert np.linalg.norm(model.mass[:7, 7:11]) > 0.
    still = model.evaluate(lambda t: pose.q_hover, 10)
    assert not still.rises
    step_response = model.evaluate(lambda t: pose.q_cmd, 150)
    assert step_response.rises == (47,)
    assert step_response.peak_force_n > 0.


@pytest.mark.parametrize("limit", [0., 2., np.inf])
def test_robot_drive_limit_clips_the_same_implicit_effort_as_control_drives(limit):
    stiffness, damping = 50., 4.
    masses = np.array([.1, .01])
    drive = ControlDrive(5., 1., 0., 3.)
    model = ContactDynamics(np.diag(masses), [0.], 0, [stiffness], [damping],
                            (drive,), [(0., 1.)], lambda _: np.zeros(1),
                            lambda _: (np.zeros((3, 2)), -np.inf), lambda q: q[0],
                            .5, .5, (.8, .6), robot_force_limits=[limit])
    trace = model.evaluate(lambda _: [1.], 1, initial_control=[0.], record_contact=True)
    unconstrained_velocity = DT * stiffness / (masses[0] + DT * damping + DT ** 2 * stiffness)
    expected = min(unconstrained_velocity, DT * limit / masses[0])
    assert trace.robot_position[1, 0] == pytest.approx(DT * expected)


def test_coupled_patch_elimination_matches_m5_stick_and_slide():
    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.contact_model import (
        ContactBlock, contact_impulse,
    )

    matrix = np.array([[3., .2, -.1], [.2, .6, .09], [-.1, .09, .8]])
    block = ContactBlock(matrix)
    for closing in ([1., .01, -.01], [1., 5., 2.], [1., -6., -5.]):
        result = block.impulse(closing, .8, .6)
        np.testing.assert_allclose(result, contact_impulse(matrix, closing, .8, .6),
                                   rtol=1e-10, atol=1e-12)

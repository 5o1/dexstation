"""Asset-law and scorer checks for the shared contact plant."""

import json
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
import pytest

pytest.importorskip("scipy")

from dexstation.contracts.versions import SDL3_LAYOUT_V2_ID
from dexstation.model.mechanics import urdf_mass_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import load_asset
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.inventory import INDICES
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.decode import decode_values
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.score import _stick_band
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.qte.trials import QteTrial
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.contact_model import AssetControl, ContactDynamics
from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.stick_model import encoded_signals, score_replay


@pytest.fixture(scope="module")
def asset():
    resources = pytest.importorskip("xbox_gamepad_physics.resources")
    motion_source = pytest.importorskip("xbox_gamepad_physics.motion")
    errors = pytest.importorskip("xbox_gamepad_physics.errors")
    try:
        manifest_path = resources.resource_path("robotwin", "full_controls", prepare=False)
        manifest = json.loads(manifest_path.read_text())
        motion_path = manifest_path.parents[2] / manifest["motion_contract"]
        motion = motion_source.motion_from_dict(json.loads(motion_path.read_text()), "full_controls")
    except (FileNotFoundError, errors.MissingResourceError) as error:
        pytest.skip(f"installed full-controls resources are required: {error}")
    xml = ET.parse(manifest_path.with_name("mobility.urdf")).getroot()
    limits = {joint.name: (joint.lower, joint.upper) for joint in motion.joints}
    mass, names = urdf_mass_matrix(xml, dict.fromkeys(limits, 0.))
    return SimpleNamespace(
        geometry=SimpleNamespace(controls=load_asset("xbox_one_s_controls.json")["controls"], pose=np.eye(4)),
        controller_xml=xml, gravity=np.array([0., 0., -9.81]), motion_contract=motion,
        signal_controller=motion.signal_controller, drive_records={
            item["name"]: SimpleNamespace(**item) for item in manifest["joint_dynamics"]},
        manifest=manifest, relays={}, control_names=names, control_mass=mass, control_limits=limits)


def loaded_gimbal(asset, control, external_effort):
    law = AssetControl(asset, control)

    def travel(q):
        return encoded_signals(asset.signal_controller, asset.control_limits, law.names, q)

    def geometry(_):
        return np.zeros((3, len(law.names))), -np.inf

    plant = ContactDynamics(law.mass, [], 0, [], [], law.drives, law.limits,
                            lambda q: law.load(q) + external_effort,
                            geometry, travel, None, None, (.8, .6), cone=law.cone)
    return law, plant


@pytest.mark.parametrize("control", ["ls", "rs"])
def test_gimbal_static_torque_balance(asset, control):
    q = np.array([0., .15, -.08])
    law = AssetControl(asset, control)
    stiffness = np.array([asset.drive_records[name].stiffness for name in law.names])
    assert law.spring_effort(q) == pytest.approx(-stiffness * q)
    demand = -(law.spring_effort(q) + law.load(q))
    demand[0] = 0.  # The lower axial stop carries the unloaded preload.
    _, plant = loaded_gimbal(asset, control, demand)
    final = plant.evaluate(lambda _: [], 20, initial_control=q).displacement[-1]
    assert final == pytest.approx(q, abs=1e-10)
    assert law.cone(np.array([0., law.max_angle, 0.]))[0] == pytest.approx(0.)
    assert law.cone(np.array([0., law.max_angle, law.max_angle]))[0] < 0.


@pytest.mark.parametrize("control", ["ls", "rs"])
def test_stick_encoder_sign_before_and_after_scorer(asset, control):
    law = AssetControl(asset, control)
    row = encoded_signals(asset.signal_controller, asset.control_limits, law.names, [0., .15, .10])
    assert (row[list(INDICES[control])] > 0.).all()
    _, decoded = decode_values(row[None, :], SDL3_LAYOUT_V2_ID)
    assert decoded[control][0] == pytest.approx(row[list(INDICES[control])] * [1., -1.])


def test_replay_reuses_scorer_band_and_hold(monkeypatch):
    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot import stick_model

    assert stick_model._stick_band is _stick_band
    seen = []

    def band(*args):
        seen.append(args[-1])
        return _stick_band(*args)

    monkeypatch.setattr(stick_model, "_stick_band", band)
    trial = QteTrial("rs", "rs", "hold_t", .01, .02, t=.02, target_r=.5,
                     target_theta_rad=np.pi/2, eps_theta_rad=.1, eps_r=.05)
    signals = np.zeros((70, 32))
    signals[15:26, INDICES["rs"][1]] = -.5
    early = score_replay(trial, signals, SDL3_LAYOUT_V2_ID, (10, 30), .02)
    assert early["entry_in_window"] and early["first_entry_ms"] == 5
    assert early["flags"] == ["out_of_band"]
    signals[26:40, INDICES["rs"][1]] = -.5
    assert score_replay(trial, signals, SDL3_LAYOUT_V2_ID, (10, 30), .02)["satisfied"]
    assert seen == [.02, .02]


@pytest.mark.parametrize("control, click", [("ls", "l3"), ("rs", "r3")])
def test_axial_click_threshold_and_stops(asset, control, click):
    law = AssetControl(asset, control)
    stroke = law.limits[0, 1]
    threshold = asset.signal_controller.contact_thresholds[law.link]
    at_threshold = law.click_effort(np.array([stroke * threshold, 0., 0.]))
    bias = law.click_effort(np.zeros(3))
    assert at_threshold - bias == pytest.approx(law.drives[0].stiffness * stroke * threshold)
    for force, expected, pressed in [
        (bias - 1., 0., False),
        (at_threshold - .05, (at_threshold - .05 - bias) / law.drives[0].stiffness, False),
        (at_threshold + 1., stroke, True),
    ]:
        _, plant = loaded_gimbal(asset, control, [force, 0., 0.])
        trace = plant.evaluate(lambda _: [], 400, initial_control=[0., 0., 0.])
        assert trace.displacement[-1, 0] == pytest.approx(expected, abs=1e-6)
        assert bool(trace.signal[-1, INDICES[click][0]]) == pressed


def test_cooked_field_interpolates_native_coarse_and_fine_blocks(tmp_path):
    from dexstation.task_plugins.xbox_gamepad_v3_4.free_autopilot.stick_model import CookedField

    spacing = .001
    dims = np.array([4] * 3)
    centers = -1.e-3 + np.arange(3) * 2 * spacing
    coarse = np.broadcast_to(centers[:, None, None], (3, 3, 3)).astype(np.float32).copy()
    fine = np.broadcast_to(centers[0] + np.arange(3)[:, None, None] * spacing,
                           (3, 3, 3)).astype(np.float32).copy()
    slots = np.full((2, 2, 2), 0xffffffff, dtype=np.uint32)
    slots[0, 0, 0] = 0
    vertices = np.array([[.0001, .0002, .0003], [.003, .0034, .0025]])
    expected = vertices[:, 2] - spacing
    path = tmp_path / "linear_field.npz"
    np.savez(path, lower=np.zeros(3), dims=dims, spacing=spacing, subgrid=2, coarse=coarse,
             fine=fine.view(np.uint8).ravel(), slots=slots, tex_dims=np.ones(3, int),
             bytes_per_sample=4, pose=np.eye(4), scale=np.ones(3), vertices=vertices, check=expected)
    sdf = CookedField(path, dict(contact_offset_m=0., rest_offset_m=0.))
    value, normals = sdf.query(vertices)
    np.testing.assert_allclose(value, expected, atol=1e-10, rtol=0.)
    np.testing.assert_allclose(normals, [[0., 0., 1.]] * 2, atol=1e-7, rtol=0.)

"""Asset mechanisms and moving-surface adapters for the shared contact solver."""

import numpy as np
from scipy.linalg import block_diag

from ..benchmark.inventory import CHANNELS
from ..benchmark.qte.decode import decode_values
from ..benchmark.qte.score import _edges, _hold, _in_window, _press, _short_gap, _stick_band
from ..benchmark.qte.trials import BUTTONS
from .contact_model import AssetControl, ContactDynamics, ReplayGeometry
from .library import STICKS


class CapSurface:
    """Link-frame closest surface on the asset's SDF source triangle meshes."""

    def __init__(self, scene, link, style):
        import trimesh

        variant = scene.manifest["collision_variants"]["sdf"]
        self.meshes = [trimesh.load_mesh(scene.asset_directory / path)
                       for path in variant["links"][link]]
        self.style = style

    def closest(self, local):
        import trimesh

        candidates = []
        for mesh in self.meshes:
            points, distances, faces = trimesh.proximity.closest_point(mesh, local[None, :])
            point, distance, normal = points[0], distances[0], mesh.face_normals[faces[0]]
            # Signed normal distance from the nearest material surface.
            gap = np.copysign(distance, (point - local) @ normal)
            candidates.append((gap, point, normal))
        # The solid is the union of its authored collision pieces.
        gap, point, normal = max(candidates, key=lambda item: item[0])
        lateral = np.linalg.norm(normal[:2])
        allowed = {"rim": abs(normal[2]) <= lateral, "dish": normal[2] >= lateral}
        return point, normal, gap if allowed.get(self.style, True) else -np.inf


def encoded_signals(controller, all_names, names, q):
    positions = dict.fromkeys(all_names, 0.)
    positions.update(zip(names, q, strict=True))
    # The asset handles radial clipping and neutral dead zones first. The
    # canonical scorer decoder supplies the Y inversion.
    values = controller.encode_travel(positions)
    thresholds = controller.contact_thresholds
    return np.array([float(values.get(name, 0.) >= thresholds[name]) if name in thresholds
                     else values.get(name, 0.) for name in CHANNELS])


def replay_plant(scene, side, entry, arm_q, finger_q, away, witnesses, *, witness_override=None):
    """Use the shared T3 plant for arbitrary cap laws and fingertip witnesses."""
    robot_mass, stiffness, damping, chain, base = scene.robot_reduction(
        side, arm_q, entry, finger_q, away)
    controls = {w.control: AssetControl(scene, w.control) for w in witnesses}
    names = sum((c.names for c in controls.values()), ())
    drives = sum((c.drives for c in controls.values()), ())
    slices = {}
    end = len(chain.active)
    for key, item in controls.items():
        slices[key] = slice(end, end + len(item.names))
        end += len(item.names)
    surfaces = {w.control: CapSurface(scene, controls[w.control].link, w.style) for w in witnesses}
    geometry = ReplayGeometry(chain, base, controls, witnesses, slices, surfaces,
                              witness_override=witness_override)
    shafts = [key for key, item in controls.items() if item.shaft is not None]

    def cone(q):
        columns = slices[shafts[0]]
        gap, direction = controls[shafts[0]].cone(q[columns])
        gradient = np.zeros_like(q)
        gradient[columns] = direction
        return gap, gradient

    def gravity(q):
        split = len(chain.active)
        return np.concatenate([item.load(q[columns.start - split:columns.stop - split])
                               for item, columns in zip(controls.values(), slices.values())])

    def signal(q):
        return encoded_signals(scene.signal_controller, scene.control_limits, names, q)

    plant = ContactDynamics(block_diag(robot_mass, *(item.mass for item in controls.values())),
                            np.r_[arm_q, finger_q], len(arm_q), stiffness, damping, drives,
                            np.concatenate([item.limits for item in controls.values()]), gravity,
                            geometry, signal, None, None, scene.friction,
                            analog=True, cone=cone if shafts else None)
    return plant, names


def score_replay(trial, signals, contract_id, window, neutral, *, other_button=None, completed=True):
    """Reuse the benchmark's decoder, band, edge, and hold/press rules."""
    buttons, xy = decode_values(signals, contract_id)
    button_state = dict(zip(BUTTONS, buttons.T))
    start, stop = window
    result = {}
    if trial.control in STICKS:
        radius = np.linalg.norm(xy[trial.control], axis=1)
        active, _, _ = _stick_band(trial, xy[trial.control], radius, neutral)
        result["peak_radius"] = float(max(radius[start:stop + 1]))
    else:
        active = button_state[trial.control]
    rises, falls = _edges(active)
    in_window = _in_window(rises, start, stop)
    if trial.kind == "hold_t":
        flags, _ = _hold(trial, in_window, falls)
        if trial.control not in STICKS and len(in_window) and _short_gap(active, in_window[0], trial.game_read_samples):
            flags.append("short_gap")
        if not completed and len(in_window) and not flags:
            flags = ["incomplete_hold"]
    else:
        flags, _ = _press(trial, active, in_window)
    if other_button is not None:
        other, _ = _edges(button_state[other_button])
        result["neighbour_edges"] = len(_in_window(other, start, stop))
        if result["neighbour_edges"]:
            flags.append("wrong_control_edges")
    any_entries = rises[rises >= start]
    result.update(entered=bool(len(any_entries)), entry_in_window=bool(len(in_window)),
                  first_entry_ms=int(any_entries[0] - start) if len(any_entries) else None,
                  satisfied=not flags, flags=flags, count=len(in_window))
    return result


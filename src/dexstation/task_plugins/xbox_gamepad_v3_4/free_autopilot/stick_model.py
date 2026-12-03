"""Asset mechanisms and moving-surface adapters for the shared contact solver."""

import json
from pathlib import Path

import numpy as np
from scipy.linalg import block_diag

from dexstation.model.kinematics import Chain

from ..benchmark.inventory import CHANNELS
from ..benchmark.qte.decode import PRESS_POINT, decode_values
from ..benchmark.qte.score import _edges, _hold, _in_window, _press, _short_gap, _stick_band
from ..benchmark.qte.trials import BUTTONS
from .contact_model import AssetControl, ContactDynamics, contact_basis
from .library import STICKS, TRIGGERS


# Fine and coarse trilinear polynomials from the M4 ruling1 cooked binding.
_CORNERS = np.array([(i & 1, (i >> 1) & 1, i >> 2) for i in range(8)])


class CookedField:
    """The exact sparse samples exported by M4's version-checked PhysX binding."""

    def __init__(self, path, offsets):
        with np.load(path) as data:
            self.lower, self.dims = data["lower"], data["dims"]
            self.spacing = float(data["spacing"])
            self.subgrid = int(data["subgrid"])
            coarse_dims = self.dims // self.subgrid
            self.slots = data["slots"].reshape(tuple(coarse_dims[::-1]))
            self.coarse = data["coarse"].reshape(tuple(coarse_dims[::-1] + 1))
            bytes_per_sample = int(data["bytes_per_sample"])
            fine = data["fine"].view({1: np.uint8, 2: np.uint16, 4: np.float32}[bytes_per_sample])
            if bytes_per_sample < 4:
                width = np.float32(data["hi"]) - np.float32(data["lo"])
                scale = np.float32(1 / ((1 << (8 * bytes_per_sample)) - 1)) * width
                fine = fine.astype(np.float32) * scale + np.float32(data["lo"])
            self.fine = fine.reshape(tuple((data["tex_dims"] * (self.subgrid + 1))[::-1]))
            scale = data["scale"]
            if not np.array_equal(scale, np.ones(3)):
                raise ValueError(f"{path}: non-unit collision scale is unsupported")
            self.pose = data["pose"].astype(float)
            points = data["vertices"]
            self.bounds = np.stack((points.min(axis=0), points.max(axis=0)))
            # Cache the eight values of each cell separately. Neighboring
            # coarse and fine cells can disagree at texture-block seams.
            nx, ny, nz = self.dims
            self.cells = np.empty((nz, ny, nx, 8))
            plane = np.indices((ny, nx))[::-1].reshape(2, -1).T
            for z in range(nz):
                self.cells[z] = self._decode_cells(np.column_stack(
                    (plane, np.full(len(plane), z)))).reshape(ny, nx, 8)
            expected = data["check"]
            values, _ = self.query(points, gradient=False)
            tolerance = 8 * np.finfo(np.float32).eps * self.spacing * max(self.dims)
            if np.max(abs(values - expected), initial=0.) > tolerance:
                raise ValueError(f"{path}: cooked field disagrees with native point readback")
        self.contact_offset = offsets["contact_offset_m"]
        self.rest_offset = offsets["rest_offset_m"]

    def _decode_cells(self, cells):
        blocks, rel = np.divmod(cells, self.subgrid)
        s = self.slots[tuple(blocks.T[::-1])]
        fine = s != 0xffffffff
        corners = np.empty((len(cells), 8))
        if fine.any():
            slots = s[fine]
            start = np.column_stack((slots & 1023, (slots >> 10) & 1023, slots >> 20))
            texture = start * (self.subgrid + 1) + rel[fine]
            indices = texture[:, None, :] + _CORNERS
            corners[fine] = self.fine[indices[:, :, 2], indices[:, :, 1], indices[:, :, 0]]
        if (~fine).any():
            indices = blocks[~fine, None, :] + _CORNERS
            coarse = self.coarse[indices[:, :, 2], indices[:, :, 1], indices[:, :, 0]]
            local = (rel[~fine, None, :] + _CORNERS) / self.subgrid
            weights = np.where(_CORNERS, local[:, :, None, :], 1 - local[:, :, None, :])
            corners[~fine] = (weights.prod(axis=-1) * coarse[:, None, :]).sum(axis=-1)
        return corners

    def query(self, points, *, gradient=True):
        grid = (points - self.lower) / self.spacing
        inside = np.clip(grid, 0, self.dims)
        cells = np.minimum(inside.astype(int), self.dims - 1)
        corners = self.cells[tuple(cells.T[::-1])]
        fraction = inside - cells
        tx, ty, tz = fraction.T
        delta = (grid - inside) * self.spacing
        outside = np.linalg.norm(delta, axis=1)
        x0, x1, x2, x3 = (corners[:, ::2] * (1 - tx[:, None]) + corners[:, 1::2] * tx[:, None]).T
        lower = x0 * (1 - ty) + x1 * ty
        upper = x2 * (1 - ty) + x3 * ty
        values = lower * (1 - tz) + upper * tz + outside
        if not gradient:
            return values, None
        weights = np.where(_CORNERS, fraction[:, None, :], 1 - fraction[:, None, :])
        normals = np.empty_like(points)
        for axis in range(3):
            derivatives = weights[:, :, (axis + 1) % 3] * weights[:, :, (axis + 2) % 3]
            normals[:, axis] = (corners * derivatives * (2 * _CORNERS[:, axis] - 1)).sum(axis=1) / self.spacing
        off_grid = outside > 0.
        normals[off_grid] = np.where(delta[off_grid] == 0., normals[off_grid],
                                    delta[off_grid] / outside[off_grid, None])
        return values, normals


class TriangleField:
    """Authored source-mesh comparison, used only by the explicit SDF ablation."""

    def __init__(self, native, mesh_path):
        import trimesh

        self.mesh = trimesh.load_mesh(mesh_path)
        self.bounds = self.mesh.bounds
        self.pose = native.pose
        self.contact_offset = native.contact_offset
        self.rest_offset = native.rest_offset

    def query(self, points, *, gradient=True):
        import trimesh

        nearest, separation, faces = trimesh.proximity.closest_point(self.mesh, points)
        normals = self.mesh.face_normals[faces]
        value = np.copysign(separation, ((points - nearest) * normals).sum(axis=1))
        return value, normals if gradient else None


class DistalPiece:
    """A cooked G20 convex collision piece in the distal-link frame."""

    def __init__(self, record, spacing):
        if record["type"] != "PhysxCollisionShapeConvexMesh":
            raise ValueError(f"unsupported distal collision shape {record['type']}")
        pose = np.asarray(record["pose"])
        vertices = (np.asarray(record["vertices"]) * record["scale"]) @ pose[:3, :3].T + pose[:3, 3]
        self.bounds = np.stack((vertices.min(axis=0), vertices.max(axis=0)))
        self.contact_offset = record["contact_offset_m"]
        self.rest_offset = record["rest_offset_m"]
        triangles = vertices[np.asarray(record["triangles"])]
        points = [vertices]
        for triangle in triangles:
            a, b, c = triangle
            length = max(np.linalg.norm(b - a), np.linalg.norm(c - b), np.linalg.norm(c - a))
            divisions = int(np.ceil(length / spacing))
            if divisions > 1:
                ij = np.array([(i, j) for i in range(divisions + 1) for j in range(divisions + 1 - i)])
                points.append(a + ij @ np.array([b - a, c - a]) / divisions)
        self.points = np.unique(np.vstack(points), axis=0)


class CookedGeometry:
    """Read geometry exported from the same unstepped composed native scene."""

    def __init__(self, directory):
        self.directory = Path(directory)
        self.metadata = json.loads((self.directory / "geometry.json").read_text())
        self.distal = json.loads((self.directory / "finger-pieces.json").read_text())
        self.fields = {}
        self.fingers = {}

    def get(self, scene, link, ablate_triangles):
        paths = scene.manifest["collision_variants"]["sdf"]["links"][link]
        result = []
        for path in paths:
            key = path, ablate_triangles
            if key not in self.fields:
                stem = Path(path).stem
                offsets = self.metadata[stem]
                if offsets["link"] != link:
                    raise ValueError(f"{stem}: exported collision link disagrees with asset")
                sdf = CookedField(self.directory / (stem + ".npz"), offsets)
                self.fields[key] = TriangleField(sdf, scene.asset_directory / path) if ablate_triangles else sdf
            result.append(self.fields[key])
        return result

    def finger(self, side, finger, spacing):
        key = side, finger, spacing
        if key not in self.fingers:
            self.fingers[key] = [DistalPiece(record, spacing) for record in self.distal[f"{finger}_distal:{side}"]]
        return self.fingers[key]


class ShapeContacts:
    """One unilateral patch per distal collision piece and gamepad link."""

    def __init__(self, scene, side, entry, chain, base, controls, slices, witnesses, ablation):
        self.chain, self.base = chain, base
        self.geometry = scene.geometry
        self.controls, self.slices = controls, slices
        self.fields = {key: scene.cooked_geometry.get(scene, item.link, ablation == "sdf")
                       for key, item in controls.items()}
        if ablation != "shell":
            self.fields["controller_body"] = scene.cooked_geometry.get(scene, "controller_body", ablation == "sdf")
        # The native grid pitch sets the spacing of triangle feature candidates.
        spacing = scene.manifest["collision_variants"]["sdf"]["spacing_m"]
        self.pieces = scene.cooked_geometry.finger(side, entry.finger, spacing)
        self.point_witnesses = None
        if ablation == "finger":
            self.point_witnesses = {w.control: np.asarray(w.point) for w in witnesses}
            self.point_witnesses["controller_body"] = np.asarray(entry.contact_point)
        self.style = (entry.stick_style or "dish") if ablation == "style" and entry.control in STICKS else None
        self.target = entry.control
        self.npieces = len(self.pieces) if self.point_witnesses is None else 1
        bounds = np.asarray([p.bounds for p in self.pieces])
        self.centers = bounds.mean(axis=1)
        self.extents = (bounds[:, 1] - bounds[:, 0]) / 2
        self.contact_offsets = np.asarray([p.contact_offset for p in self.pieces])
        self.rest_offsets = np.asarray([p.rest_offset for p in self.pieces])
        self.patch_names = tuple(key for key in self.fields for _ in range(self.npieces))
        self.bases = None

    def _candidates(self, key, field, rotation, origin):
        if self.point_witnesses is not None:
            point = self.point_witnesses.get(key, self.point_witnesses[self.target])
            yield 0, point[None, :] @ rotation.T + origin, 0., 0.
            return
        center = self.centers @ rotation.T + origin
        extent = self.extents @ np.abs(rotation).T + (self.contact_offsets + field.contact_offset)[:, None]
        near = np.all((center + extent >= field.bounds[0]) & (center - extent <= field.bounds[1]), axis=1)
        for idx in np.flatnonzero(near):
            yield idx, self.pieces[idx].points @ rotation.T + origin, self.contact_offsets[idx], self.rest_offsets[idx]

    def __call__(self, q):
        robot_dofs = len(self.chain.active)
        _, tip, robot_motions = self.chain.point(q[:robot_dofs], self.base, (0., 0., 0.))
        rows = np.zeros((len(self.patch_names), 3, len(q)))
        gaps = np.full(len(self.patch_names), -np.inf)
        self.bases = np.zeros((len(self.patch_names), 3, 3))
        for body_idx, (key, fields) in enumerate(self.fields.items()):
            control = self.controls.get(key)
            columns = self.slices.get(key)
            pad, motions, _ = (control.mechanism.frames(q[columns]) if control is not None
                                else (self.geometry.pose, (), ()))
            for field in fields:
                shape = pad @ field.pose
                axis, base = shape[:3, :3], shape[:3, 3]
                rotation = axis.T @ tip[:3, :3]
                origin = axis.T @ (tip[:3, 3] - base)
                candidates = list(self._candidates(key, field, rotation, origin))
                if not candidates:
                    continue
                points = np.vstack([item[1] for item in candidates])
                values, _ = field.query(points, gradient=False)
                start = 0
                closest = []
                for i, batch, contact_offset, rest_offset in candidates:
                    end = start + len(batch)
                    local_idx = start + int(np.argmin(values[start:end]))
                    start = end
                    if values[local_idx] > field.contact_offset + contact_offset:
                        continue
                    closest.append((i, local_idx, rest_offset))
                if not closest:
                    continue
                indices = [local_idx for _, local_idx, _ in closest]
                _, normals = field.query(points[indices])
                for (i, local_idx, rest_offset), normal in zip(closest, normals, strict=True):
                    norm = np.linalg.norm(normal)
                    if norm <= np.finfo(float).eps:
                        continue
                    outward = normal / norm
                    lateral = np.linalg.norm(outward[:2])
                    if key == self.target and ((self.style == "rim" and abs(outward[2]) > lateral)
                                               or (self.style == "dish" and outward[2] < lateral)):
                        continue
                    distance = values[local_idx] / norm
                    gap = field.rest_offset + rest_offset - distance
                    patch = body_idx * self.npieces + i
                    if gap <= gaps[patch]:
                        continue
                    finger_pt = base + axis @ points[local_idx]
                    cap_pt = finger_pt - distance * (axis @ outward)
                    basis = contact_basis(-(axis @ outward))
                    robot_j = Chain.jacobian(robot_motions, finger_pt, None, robot_dofs)[0]
                    rows[patch, :, :robot_dofs] = basis @ robot_j
                    if control is not None:
                        rows[patch, :, columns] = -basis @ control.mechanism.jacobian(motions, cap_pt)
                    self.bases[patch] = basis
                    gaps[patch] = gap
        return rows, gaps


def encoded_signals(controller, all_names, names, q):
    positions = dict.fromkeys(all_names, 0.)
    positions.update(zip(names, q, strict=True))
    # The asset handles radial clipping and neutral dead zones first. The
    # canonical scorer decoder supplies the Y inversion.
    values = controller.encode_travel(positions)
    thresholds = controller.contact_thresholds
    return np.array([float(values.get(name, 0.) >= thresholds[name]) if name in thresholds
                     else values.get(name, 0.) for name in CHANNELS])


def replay_controls(control, witnesses):
    """Include the caps bordering each contact region on the pad."""
    face = ("a", "b", "x", "y")
    neighbors = (face if control in (*face, "rs") else
                 ("dpad_up", "lb") if control == "ls" else ())
    return tuple(dict.fromkeys((control, *(w.control for w in witnesses), *neighbors)))


def replay_plant(scene, side, entry, arm_q, finger_q, away, witnesses, *, ablation=None, signal_control=None):
    """Assemble cap laws and native collision geometry on the shared solver."""
    if scene.cooked_geometry is None:
        raise ValueError("replay requires exact M4 binding exports for the caps and shell")
    robot_mass, stiffness, damping, effort, chain, base = scene.robot_reduction(
        side, arm_q, entry, finger_q, away)
    controls = {control: AssetControl(scene, control) for control in replay_controls(entry.control, witnesses)}
    names = sum((c.names for c in controls.values()), ())
    drives = sum((c.drives for c in controls.values()), ())
    slices = {}
    end = len(chain.active)
    for key, item in controls.items():
        slices[key] = slice(end, end + len(item.names))
        end += len(item.names)
    geometry = ShapeContacts(scene, side, entry, chain, base, controls, slices, witnesses, ablation)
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

    if signal_control is None:
        threshold, analog = None, True

        def signal(q):
            return encoded_signals(scene.signal_controller, scene.control_limits, names, q)
    else:
        channel = scene.geometry.controls[signal_control]["channel"]
        analog = signal_control in TRIGGERS
        threshold = PRESS_POINT if analog else scene.signal_controller.contact_thresholds[channel]

        def signal(q):
            positions = dict.fromkeys(scene.control_limits, 0.)
            positions.update(zip(names, q, strict=True))
            return scene.signal_controller.encode_travel(positions)[channel]

    plant = ContactDynamics(block_diag(robot_mass, *(item.mass for item in controls.values())),
                            np.r_[arm_q, finger_q], len(arm_q), stiffness, damping, drives,
                            np.concatenate([item.limits for item in controls.values()]), gravity,
                            geometry, signal, threshold, threshold, scene.friction,
                            analog=analog, cone=cone if shafts else None,
                            robot_force_limits=None if ablation == "effort" else effort)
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


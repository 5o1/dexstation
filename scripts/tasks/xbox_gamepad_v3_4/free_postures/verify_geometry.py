"""Station geometry with a double-precision triangle verifier."""

import ctypes
from dataclasses import dataclass
from itertools import product
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

from autopilot_clearance import ExactPad
from hand_collision_meshes import collision_meshes, load_obj, load_stl
from dexstation.model.fixture_collision import convex_objects
from dexstation.model.kinematics import SerialChain, _origin
from dexstation.model.spec import pose_to_matrix


class TriangleQueries:
    def __init__(self, build_dir):
        source = Path(__file__).with_name("mesh_distance.cpp")
        library = Path(build_dir).resolve() / "mesh_distance.so"
        if not library.exists() or library.stat().st_mtime_ns < source.stat().st_mtime_ns:
            subprocess.run(
                ["c++", "-std=c++17", "-O3", "-shared", "-fPIC", str(source), "-o", str(library)],
                check=True,
            )
        api = self.api = ctypes.CDLL(str(library))
        doubles = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        api.freepose_mesh.argtypes = [doubles, ctypes.c_int]
        api.freepose_mesh.restype = ctypes.c_void_p
        api.freepose_delete.argtypes = [ctypes.c_void_p]
        api.freepose_delete.restype = None
        api.freepose_mesh_distance.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_double]
        api.freepose_mesh_distance.restype = ctypes.c_double
        api.freepose_point_distance.argtypes = [ctypes.c_void_p, doubles]
        api.freepose_point_distance.restype = ctypes.c_double

    def mesh(self, name, triangles):
        return Mesh(self.api, name, triangles)


class Mesh:
    def __init__(self, api, name, triangles):
        self.api = api
        self.name = name
        self.triangles = np.ascontiguousarray(triangles, dtype=float)
        self.vertices = self.triangles.reshape(-1, 3)
        self.low = self.vertices.min(axis=0)
        self.high = self.vertices.max(axis=0)
        self.handle = None

    def __del__(self):
        if self.handle is not None:
            self.api.freepose_delete(self.handle)

    def native(self):
        if self.handle is None:
            self.handle = self.api.freepose_mesh(self.triangles, len(self.triangles))
        return self.handle

    def point_clearance(self, point):
        return self.api.freepose_point_distance(self.native(), np.ascontiguousarray(point, dtype=float))

    def transform(self, matrix):
        return Mesh(self.api, self.name, self.triangles @ matrix[:3, :3].T + matrix[:3, 3])

    def distance(self, other, upper=np.inf):
        return self.api.freepose_mesh_distance(self.native(), other.native(), upper)


@dataclass(frozen=True)
class Clearance:
    distance: float
    first: str
    second: str


def minimum_clearance(first, second, excluded=()):
    """Euclidean separation or signed interior witness, with exact BVH queries."""
    first, second = tuple(first), tuple(second)
    if not first or not second:
        return Clearance(np.inf, "", "")
    low_a = np.array([m.low for m in first])
    high_a = np.array([m.high for m in first])
    low_b = np.array([m.low for m in second])
    high_b = np.array([m.high for m in second])
    delta = np.maximum(low_a[:, None] - high_b, low_b - high_a[:, None])
    lower = np.linalg.norm(np.maximum(delta, 0), axis=2)
    best = Clearance(np.inf, "", "")
    for flat_index in lower.argsort(axis=None):
        i, j = divmod(int(flat_index), len(second))
        if lower[i, j] > max(0.0, best.distance):
            break
        a, b = first[i], second[j]
        if (a.name.split(":")[0], b.name.split(":")[0]) in excluded:
            continue
        distance = a.distance(b, upper=best.distance if best.distance >= 0 else np.inf)
        if distance < best.distance:
            best = Clearance(distance, a.name, b.name)
    return best


def box_triangles(half_extents):
    vertices = np.asarray(list(product((-1, 1), repeat=3))) * half_extents
    # The rows traverse each of the six outward-facing quads.
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1),
             (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    return vertices[[row for a, b, c, d in quads for row in ((a, b, c), (a, c, d))]]


def asset_meshes(path):
    return {".obj": load_obj, ".stl": load_stl}[Path(path).suffix.lower()](Path(path))


class SceneGeometry:
    """Exact declared pieces and SDF source triangles in the gamepad frame."""

    def __init__(self, spec, resources, queries, arms, hands, control_links, native_links):
        self.spec = spec
        self.arms, self.hands = arms, hands
        self.queries = queries
        self.pad = pose_to_matrix(spec.gamepad.root_pose)
        self.inverse = np.linalg.inv(self.pad)
        self.urdf = Path(resources) / "mobility.urdf"
        self.pad_meshes = {
            link: tuple(queries.mesh(f"{link}:{part}", asset_meshes(Path(resources) / "collision/sdf" / f"{part}.obj"))
                        for part in parts)
            for link, parts in ExactPad.FILES.items()
        }
        self.pad_chains = {
            link: SerialChain(self.urdf, link) for link in self.pad_meshes if link != "controller_body"
        }
        self.rest_controls = {link: self.control(link) for link in self.pad_meshes}
        self.shell = tuple(
            mesh for link, meshes in self.rest_controls.items()
            if link not in control_links for mesh in meshes
        )
        self.environment = self._environment()
        self.arm_solids = {}
        self.hand_solids = {}
        self.hand_vertices = {}
        for side, arm in arms.items():
            distal_links = [link for link, count in arm.chain.moving_through.items() if count >= 5]
            self.arm_solids[side] = self._native_arm_meshes(native_links[side], distal_links)
            self.hand_solids[side] = self._robot_meshes(getattr(spec, side + "_hand").urdf)
            self.hand_vertices[side] = {link: np.unique(np.concatenate([m.vertices for m in group]), axis=0)
                                        for link, group in self.hand_solids[side].items()}

    def _environment(self):
        table = self.spec.table
        result = [self.queries.mesh("table", box_triangles(table.half_extents)).transform(
            self.inverse @ pose_to_matrix(table.pose)
        )]
        for fixture in self.spec.fixtures:
            if not fixture.collision:
                continue
            if fixture.type == "box":
                pieces = [box_triangles(fixture.half_extents)]
            elif fixture.type == "convex":
                pieces = [v[f] for v, f in convex_objects(fixture.mesh)]
            else:
                pieces = [asset_meshes(fixture.mesh)]
            pose = self.inverse @ pose_to_matrix(fixture.pose)
            result.extend(self.queries.mesh(f"{fixture.name}:{i}", tri).transform(pose)
                          for i, tri in enumerate(pieces))
        return tuple(result)

    def _native_arm_meshes(self, links, selected):
        # Adapted from m4posture_work/ruling1/arms.py. Keep each installed
        # primitive or cooked convex mesh in the link frame. The source STL
        # may contain concavities that the station's single hull fills in.
        result = {}
        for name in selected:
            shapes = []
            for i, shape in enumerate(links[name].get_collision_shapes()):
                if hasattr(shape, "vertices") and hasattr(shape, "triangles"):
                    vertices = np.asarray(shape.vertices, float) * np.asarray(shape.scale, float)
                    triangles = vertices[np.asarray(shape.triangles)]
                elif hasattr(shape, "half_size"):
                    triangles = box_triangles(np.asarray(shape.half_size, float))
                else:
                    raise ValueError(f"unsupported native arm solid on {name}: {type(shape).__name__}")
                model = self.queries.mesh(f"{name}:native-{i}", triangles)
                shapes.append(model.transform(shape.local_pose.to_transformation_matrix()))
            if shapes:
                result[name] = tuple(shapes)
        return result

    def _robot_meshes(self, urdf):
        result = {}
        for link in ET.parse(urdf).getroot().findall("link"):
            name = link.get("name")
            pieces = [self.queries.mesh(f"{name}:{file}", tri)
                      for file, tri in collision_meshes(urdf, link)]
            for collision in link.findall("collision"):
                if collision.find("geometry/mesh") is not None:
                    continue
                box = collision.find("geometry/box")
                if box is None:
                    raise ValueError(f"unsupported collision declaration on {name!r} in {urdf}")
                half = np.fromstring(box.get("size"), sep=" ") / 2
                pieces.append(self.queries.mesh(f"{name}:box", box_triangles(half)).transform(_origin(collision)))
            if pieces:
                result[name] = tuple(pieces)
        return result

    def control(self, link, coordinates=None):
        if link == "controller_body":
            return self.pad_meshes[link]
        chain = self.pad_chains[link]
        coordinates = {} if coordinates is None else coordinates
        pose = chain.forward([coordinates.get(n, 0.0) for n in chain.active])[0]
        return tuple(mesh.transform(pose) for mesh in self.pad_meshes[link])

    def arm(self, side, q, selected=None):
        arm = self.arms[side]
        frames = arm.chain.link_frames(q, self.inverse @ arm.base)
        return self.transformed(self.arm_solids[side], frames, selected)

    def hand_frames(self, side, fingers, palm):
        root = getattr(self.spec, side + "_hand").root_link
        frames = {root: self.inverse @ palm}
        for finger, chain in self.hands[side].fingers.items():
            frames.update(chain.link_frames(fingers[finger], frames[root]))
        return frames

    @staticmethod
    def transformed(solids, frames, selected=None):
        return tuple(mesh.transform(frames[link]) for link, pieces in solids.items() for mesh in pieces
                     if selected is None or mesh.name in selected)

    def hand(self, side, fingers, palm):
        return self.transformed(self.hand_solids[side], self.hand_frames(side, fingers, palm))

    def midline_from_frames(self, side, frames):
        sign = -1.0 if side == "left" else 1.0
        return min(float((points @ (sign * frames[link][0, :3])).min()) + sign * frames[link][0, 3]
                   for link, points in self.hand_vertices[side].items())

    @staticmethod
    def midline(side, shapes):
        if side == "left":
            return min(-m.high[0] for m in shapes)
        return min(m.low[0] for m in shapes)


def chain_sweep_radii(chain, shapes_by_link):
    """Bound all moving points' distances from the active axes, including mimics."""
    bound = np.zeros(len(chain.active))
    for link, (origin, axis, source, _) in reversed(list(zip(chain.links, chain.joints, strict=True))):
        local_radius = shapes_by_link.get(link, 0.0)
        if link == chain.links[-1]:
            descendant = local_radius
        else:
            descendant = max(local_radius, descendant)
        if axis is not None:
            index, gain = source
            bound[index] += abs(gain) * descendant
        descendant += np.linalg.norm(origin[:3, 3])
    return bound, descendant

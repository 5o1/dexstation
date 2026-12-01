"""Worker for offline convex cooking in the pinned station SAPIEN interpreter."""

import importlib.metadata
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
import sapien

from g20_collision_convex import canonical_hull, store_obj

VERSION = '3.0.3+concon.physx5.6.1.a5'
WHEEL_SHA256 = 'a1ab63c5f5f4062c8bd15f10ec395dff83205bf5e3cf39a5f7d021de6178d375'
OBJ_UNITS_PER_METRE = 1024
MAX_COOK_ATTEMPTS = 8
LOADER_MODES = (True, False)


def load_vertices(scene, path, multiple):
    builder = scene.create_actor_builder()
    scale = [1/OBJ_UNITS_PER_METRE] * 3
    if multiple:
        builder.add_multiple_convex_collisions_from_file(str(path), scale=scale, decomposition='none')
    else:
        builder.add_convex_collision_from_file(str(path), scale=scale)
    actor = builder.build_static()
    try:
        body = actor.find_component_by_type(sapien.physx.PhysxRigidStaticComponent)
        [shape] = body.get_collision_shapes()
        return np.unique(shape.get_vertices() * shape.scale, axis=0)
    finally:
        scene.remove_entity(actor)


def cook(scene, vertices, directory, piece_index):
    # Cook the serialized OBJ. The import path may visit vertices in a
    # different order than the native constructor that takes an array.
    mesh = canonical_hull(vertices)
    for attempt in range(MAX_COOK_ATTEMPTS):
        path = directory / f'{piece_index}_{attempt}.obj'
        store_obj(path, mesh, OBJ_UNITS_PER_METRE)
        expected = np.asarray(mesh.vertices, dtype=np.float32)
        for multiple in LOADER_MODES:
            cooked = load_vertices(scene, path, multiple)
            if not np.array_equal(expected, cooked):
                mesh = canonical_hull(cooked)
                break
        else:
            return expected.tolist()
    raise ValueError(f'Native OBJ vertex set did not reach a fixed point for piece {piece_index}')


def main():
    distribution = importlib.metadata.distribution('sapien')
    archive = json.loads(distribution.read_text('direct_url.json') or '{}').get('archive_info', {})
    if distribution.version != VERSION or archive.get('hashes', {}).get('sha256') != WHEEL_SHA256:
        raise ValueError('The convex cooker requires the project-pinned SAPIEN wheel')
    scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    with TemporaryDirectory(prefix='hand_convex_') as scratch:
        cooked = [cook(scene, piece, Path(scratch), index) for index, piece in enumerate(json.load(sys.stdin))]
    json.dump({'sapien': distribution.version, 'wheel_sha256': WHEEL_SHA256,
               'units_per_metre': OBJ_UNITS_PER_METRE, 'pieces': cooked,
               'loader_multiple_collisions_modes': LOADER_MODES, 'decomposition': 'none',
               'fixed_point_attempt_limit': MAX_COOK_ATTEMPTS}, sys.stdout)


if __name__ == '__main__':
    main()

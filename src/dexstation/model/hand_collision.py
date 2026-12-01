"""Declared link-local collision geometry for generated G20/L25 candidates."""

import hashlib
import json
from pathlib import Path

from dexstation.model.fixture_collision import convex_objects


def collision_sha256(record):
    """Hash a JSON declaration independently of indentation and key order."""
    data = json.dumps(record, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def hand_collision_path(urdf):
    return Path(urdf).with_suffix('.collision.json')


def read_hand_collision(urdf):
    """Read a candidate URDF's companion declaration, including vertices and faces.

    Link names are the standalone URDF names. Mesh vertices, sphere centres
    and offsets are in metres. Convex vertices already include the mesh pose
    and scale, so callers can use them directly in the link frame.
    """
    urdf = Path(urdf)
    declaration = json.loads(hand_collision_path(urdf).read_text())
    if declaration['version'] not in ('g20_l25_coll_v1', 'g20_l25_coll_v1b', 'g20_l25_coll_v1c'):
        raise ValueError('Unsupported hand collision declaration')
    for link in declaration['links'].values():
        for piece in link['pieces']:
            if piece['type'] == 'convex':
                mesh = urdf.parent / piece['file']
                [(vertices, faces)] = convex_objects(mesh)
                piece['vertices'] = (vertices * piece['mesh_scale']).tolist()
                piece['faces'] = faces.tolist()
    return declaration


def axial_tip_height(link):
    """Highest declared point along the distal link's positive Z axis."""
    heights = []
    for piece in link['pieces']:
        if piece['type'] == 'convex':
            heights.append(max(vertex[2] for vertex in piece['vertices']))
        else:
            height = piece['center_m'][2] + piece['radius_m']
            if piece['type'] == 'capsule':
                height += abs(piece['axis'][2]) * piece['length_m'] / 2
            heights.append(height)
    return max(heights)

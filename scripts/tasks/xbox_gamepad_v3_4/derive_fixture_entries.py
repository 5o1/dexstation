#!/usr/bin/env python3
"""Derive fixture JSON from upstream metadata, without loading any mesh.

The placement matrix and semantic proxy set are frozen integration inputs.
parts.json preserves upstream ordering and full-precision origins; fixture.urdf
cross-checks the mesh inventory and its rounded fixed-joint origins.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from dexstation.model.spec import matrix_to_pose


def derive(reference, placement, asset_prefix, version):
    reference = Path(reference)
    parts = json.loads((reference / 'parts.json').read_text())
    urdf = ET.parse(reference / 'fixture.urdf').getroot()
    meshes = {p.relative_to(reference).as_posix() for p in (reference / 'meshes').glob('*.stl')}
    if meshes != {part['stl'] for part in parts}:
        raise ValueError('Mesh inventory differs from parts.json')
    links = {link.attrib['name']: link for link in urdf.findall('link')}
    joints = {joint.find('child').attrib['link']: joint for joint in urdf.findall('joint')}
    proxies = set(placement['proxy_parts'])
    if any(part['part_id'] == 'base_aluminum' for part in parts):
        proxies.remove('base_acrylic')
        proxies.add('base_aluminum')
    if version == 'v3.5.0':
        # The former cradle proxy is now split between the frame and hub.
        proxies.remove('pad_back')
        proxies.add('cradle_hub')
    if not proxies <= {part['part_id'] for part in parts}:
        raise ValueError('A selected collision proxy is missing')
    world_from_fixture = np.array(placement['world_from_fixture'], dtype=float)
    entries, legacy = [], []
    for part in parts:
        name = part['part_id']
        visual = links[name].find('visual')
        mesh = visual.find('geometry/mesh')
        joint = joints[name]
        if (mesh.attrib != dict(filename=part['stl'], scale='1 1 1')
                or joint.attrib['type'] != 'fixed'
                or joint.find('parent').attrib['link'] != 'fixture_root'
                or joint.find('origin').attrib['rpy'] != '0 0 0'
                or visual.find('origin').attrib != dict(xyz='0 0 0', rpy='0 0 0')):
            raise ValueError(f'Unexpected upstream transform or mesh: {name}')
        origin = [float(v) for v in joint.find('origin').attrib['xyz'].split()]
        if not np.allclose(origin, part['origin_m'], rtol=0, atol=5.1e-13):
            raise ValueError(f'URDF/parts origin mismatch: {name}')
        transform = world_from_fixture.copy()
        transform[:3, 3] += world_from_fixture[:3, :3] @ part['origin_m']
        pose = list(matrix_to_pose(transform))
        uri = asset_prefix.rstrip('/') + '/' + part['stl']
        for proxy in ([True, False] if name in proxies else [False]):
            entry_name = ('v3_proxy_' if proxy else 'v3_visual_') + name
            visual_source = f'{version} frozen visual reference'
            if version != 'v3.5.0':
                visual_source += '; owner-edited slider preserved'
            source = (f'Exact {version} metre STL triangles; invisible static proxy; unchanged fixture/gamepad pair filter'
                      if proxy else visual_source)
            entries.append(dict(name=entry_name, type='static',
                geometry=dict(fixture_type='mesh', mesh=uri),
                initial_pose=dict(frame='world', pose=pose),
                collision=dict(robots=proxy, environment=False, objects=False),
                status='design', source=source))
            legacy.append(dict(name=entry_name, type='mesh', pose=pose, mesh=uri,
                collision=proxy, status='design', source=source))
    return entries, legacy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, required=True)
    parser.add_argument('--placement', type=Path, default=Path(__file__).with_name('fixture_placement.json'))
    parser.add_argument('--asset-prefix', required=True)
    parser.add_argument('--version', required=True, help='Provenance label, e.g. v3.4.0')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--base-scene', type=Path, help='Optionally replace only fixture entries in this legacy source')
    args = parser.parse_args()
    entries, legacy = derive(args.reference, json.loads(args.placement.read_text()), args.asset_prefix, args.version)
    args.output.write_text(json.dumps(entries, indent=2, ensure_ascii=False) + '\n')
    if args.base_scene:
        scene = json.loads(args.base_scene.read_text())
        scene['fixtures'] = [entry for entry in scene['fixtures']
                             if not entry['name'].startswith(('v3_proxy_', 'v3_visual_'))] + legacy
        args.base_scene.write_text(json.dumps(scene, indent=2, ensure_ascii=False) + '\n')
    print(f'{len(entries)} entries; {len(legacy)} legacy fixture entries; no meshes opened')


if __name__ == '__main__':
    main()

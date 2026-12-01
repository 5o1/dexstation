#!/usr/bin/env python3
r"""Derive station G20 hands from pinned PBR geometry and L25 component joints.

  python scripts/derive_g20_l25_hands.py --workspace WORKSPACE [--fetch] [--sync-retarget]

  python scripts/derive_g20_l25_hands.py --workspace WORKSPACE \
      --collision-output VERSIONED_STORE --collision-sapien-python SAPIEN_PYTHON
      [--collision-stage source|collision|assemble]

The optional P1 stages consume the existing pinned station hand derivation.
The collision stage reads only S0 and task inputs and uses the tooling lock.

Extract g20_pbr_description v0.1.1 under its ledger destination first. --fetch
downloads the two pinned vendor component URDFs. --sync-retarget updates the
bundled movable joints and retains the retarget-only anatomical frames.
"""
import argparse
from copy import deepcopy
from decimal import Decimal
import hashlib
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

from derive_ar5_08_arms import fetch, sha256, verify

ROOT = Path(__file__).resolve().parents[1]
RESOURCE_ID = 'g20_l25_joints'
SIDES = ('left', 'right')
RETARGET = ROOT / 'src/dexstation/inputs/retarget_assets'


def vector(element, attribute):
    return tuple(Decimal(value) for value in element.get(attribute).split())


def derive(pbr_urdf, vendor_urdf, side, output_dir):
    tree = ET.parse(pbr_urdf, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    root = tree.getroot()
    prefix = side[0] + 'h_'

    def local(name):
        if not name.startswith(prefix):
            raise ValueError(f'Unexpected {side} vendor name: {name}')
        name = name.removeprefix(prefix)
        return 'thumb_ip' if name == 'thumb_dip' else name

    vendors = {local(joint.get('name')): joint for joint in ET.parse(vendor_urdf).getroot().findall('joint')}
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    if joints.keys() != vendors.keys():
        raise ValueError(f'{side} PBR and vendor joint names differ')
    flips = []
    for name, joint in joints.items():
        vendor = vendors[name]
        if joint.get('type') != vendor.get('type') or any(
            joint.find(tag).get('link') != local(vendor.find(tag).get('link')) for tag in ('parent', 'child')
        ):
            raise ValueError(f'{side}/{name}: incompatible vendor joint topology')
        old_axis = vector(joint.find('axis'), 'xyz')
        new_axis = vector(vendor.find('axis'), 'xyz')
        if new_axis != old_axis:
            if new_axis != tuple(-value for value in old_axis):
                raise ValueError(f'{side}/{name}: vendor axis is neither parallel nor antiparallel')
            flips.append(name)
            limit = joint.find('limit')
            lower, upper = Decimal(limit.get('lower')), Decimal(limit.get('upper'))
            limit.set('lower', str(-upper))
            limit.set('upper', str(-lower))
        for field in ('origin', 'axis'):
            element = joint.find(field)
            element.attrib.clear()
            element.attrib.update(vendor.find(field).attrib)
        mimic, vendor_mimic = joint.find('mimic'), vendor.find('mimic')
        if vendor_mimic is not None:
            if mimic is None or local(vendor_mimic.get('joint')) != mimic.get('joint'):
                raise ValueError(f'{side}/{name}: incompatible vendor mimic leader')
            for field in ('multiplier', 'offset'):
                mimic.set(field, vendor_mimic.get(field))
        elif mimic is not None:
            raise ValueError(f'{side}/{name}: vendor mimic missing')
    for mesh in root.iter('mesh'):
        target = pbr_urdf.parent / mesh.get('filename')
        mesh.set('filename', Path(os.path.relpath(target, output_dir)).as_posix())
    ET.indent(tree)
    return tree, joints, flips


def joint_sections(joints):
    """Return the serialized movable joints in their file order."""
    sections = []
    for joint in joints:
        element = deepcopy(joint)
        element.tail = None
        sections.append(ET.tostring(element, encoding='utf-8'))
    return b'\n'.join(sections) + b'\n'


def sync_retarget(target, joints):
    # Keep the existing licensed XML header and retarget-only frames verbatim.
    text = target.read_text()
    header, _, body = text.partition('<robot ')
    root = ET.fromstring('<robot ' + body)
    for index, child in enumerate(root):
        if child.tag == 'joint' and child.get('type') != 'fixed':
            root[index] = deepcopy(joints[child.get('name')])
    ET.indent(root)
    if joint_sections(j for j in root.findall('joint') if j.get('type') != 'fixed') != joint_sections(joints.values()):
        raise ValueError(f'{target}: movable joints must match the simulation URDF')
    target.write_text(header + ET.tostring(root, encoding='unicode') + '\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--workspace', type=Path, required=True, help='directory that workspace:// resolves to')
    parser.add_argument('--manifest', type=Path, default=ROOT / 'references/external_resources.json')
    parser.add_argument('--fetch', action='store_true')
    parser.add_argument('--sync-retarget', action='store_true')
    parser.add_argument('--collision-output', type=Path, help='opt-in versioned P1 asset store')
    parser.add_argument('--collision-stage', choices=('all', 'source', 'collision', 'assemble'))
    parser.add_argument('--collision-sapien-python', type=Path, help='read-only interpreter with the project-pinned physics wheel')
    parser.add_argument('--collision-p1b-plan', type=Path, help='frozen P1b budget and contact-region plan')
    args = parser.parse_args()
    if (args.collision_stage or args.collision_sapien_python or args.collision_p1b_plan) and args.collision_output is None:
        parser.error('Collision options require --collision-output')
    if args.collision_output is not None:
        if args.fetch or args.sync_retarget:
            parser.error('The collision derivation consumes the pinned station asset without modifying it')
        from g20_collision_stages import run
        run(args.workspace, args.manifest, args.collision_output,
            args.collision_stage or 'all', args.collision_sapien_python, args.collision_p1b_plan)
        return
    resources = {entry['id']: entry for entry in json.loads(args.manifest.read_text())['resources']}
    entry = resources[RESOURCE_ID]
    pbr = resources[entry['geometry_resource']]
    source = args.workspace / entry['destination']
    pbr_root = args.workspace / pbr['destination']
    output = args.workspace / entry['derived']
    if args.fetch:
        fetch(entry, source)
    verify(entry, source)
    output.mkdir(parents=True, exist_ok=True)
    record = dict(resource=RESOURCE_ID, repository=entry['repository'], revision=entry['revision'],
                  geometry=dict(resource=pbr['id'], revision=pbr['revision'], sha256=pbr['files'][0]['sha256']),
                  hand_model=entry['hand_model'], rule=entry['purpose'], sides={})
    sections = hashlib.sha256()
    for item in entry['files']:
        side = item['path'].split('/')[0]
        pbr_item = entry['geometry_urdfs'][side]
        pbr_urdf = pbr_root / pbr_item['path']
        if sha256(pbr_urdf) != pbr_item['sha256']:
            raise ValueError(f'Unexpected PBR source URDF checksum: {pbr_urdf}')
        tree, joints, flips = derive(pbr_urdf, source / item['path'], side, output)
        target = output / f'g20_{side}.urdf'
        tree.write(target, encoding='utf-8', xml_declaration=True)
        joint_bytes = joint_sections(joints.values())
        sections.update(joint_bytes)
        record['sides'][side] = dict(source=item['path'], source_sha256=item['sha256'],
            pbr_urdf=pbr_item['path'], pbr_urdf_sha256=pbr_item['sha256'], axis_flips=flips,
            urdf=target.name, sha256=sha256(target), joint_sections_sha256=hashlib.sha256(joint_bytes).hexdigest())
        if args.sync_retarget:
            sync_retarget(RETARGET / target.name, joints)
    record['joint_sections_sha256'] = sections.hexdigest()
    if entry.get('joint_sections_sha256', sections.hexdigest()) != sections.hexdigest():
        raise ValueError('Derived joint sections differ from the pinned hand model')
    (output / 'provenance.json').write_text(json.dumps(record, indent=2) + '\n')
    print(json.dumps(record, indent=2))


if __name__ == '__main__':
    main()

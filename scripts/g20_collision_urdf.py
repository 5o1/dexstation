"""Assemble workbench-compatible candidate URDFs and their declarations."""

import os
import sys
import xml.etree.ElementTree as ET

from g20_collision_stages import ROOT, SIDES, read_json, record, sha256, upstream, write_json


def assemble_candidates(output, source, c2):
    sys.path.insert(0, str(ROOT / 'src'))
    from dexstation.model.fixture_collision import CONTACT_OFFSET
    from dexstation.model.hand_collision import collision_sha256

    reports = read_json(output / 'c2/links.json')
    files = {}
    for side in SIDES:
        for variant in next(iter(reports[side].values())):
            original = source / f'g20_{side}.urdf'
            urdf = output / f'g20_{side}_candidate_{variant}.urdf'
            root = ET.parse(original).getroot()
            declaration = {'version': c2['version'], 'candidate': variant, 'hand': side, 'links': {},
                           'stages': {stage: upstream(output, stage) for stage in ('s0','c1','c2','task')}}
            for link in root.findall('link'):
                name = link.get('name')
                for element in link.findall('collision'):
                    link.remove(element)
                for visual in link.findall('visual'):
                    for mesh in visual.iter('mesh'):
                        target = (original.parent / mesh.get('filename')).resolve()
                        mesh.set('filename', os.path.relpath(target, urdf.parent))
                shapes = []
                report = reports[side][name][variant]
                for piece in report['pieces']:
                    collision = ET.SubElement(link, 'collision', name=f'{name}_{piece["piece"]:03d}')
                    geometry = ET.SubElement(collision, 'geometry')
                    shape = {**piece, 'contact_offset': CONTACT_OFFSET, 'rest_offset': 0.0}
                    if piece['type'] == 'convex':
                        mesh_scale = " ".join([str(piece["mesh_scale"])] * 3)
                        ET.SubElement(geometry, "mesh", filename=piece["file"], scale=mesh_scale)
                        shape['geometry_sha256'] = c2['files'][piece['file'].removeprefix('c2/')]
                    elif piece['type'] == 'sphere':
                        centre = ' '.join(format(x, '.17g') for x in piece['center_m'])
                        collision.insert(0, ET.Element('origin', xyz=centre))
                        ET.SubElement(geometry, 'sphere', radius=format(piece['radius_m'], '.17g'))
                        shape['geometry_sha256'] = collision_sha256({
                            'center_m': piece['center_m'], 'radius_m': piece['radius_m']})
                    else:
                        centre = " ".join(format(x, ".17g") for x in piece["center_m"])
                        collision.insert(0, ET.Element("origin", xyz=centre))
                        ET.SubElement(geometry, "capsule", radius=format(piece["radius_m"], ".17g"),
                                      length=format(piece["length_m"], ".17g"))
                        shape["geometry_sha256"] = collision_sha256({
                            key: piece[key] for key in ("center_m", "radius_m", "length_m", "axis")})
                    shape['sha256'] = collision_sha256({k: v for k, v in shape.items()
                                                       if k not in ('error', 'structure')})
                    shapes.append(shape)
                declaration['links'][name] = {
                    'pieces': shapes, 'sha256': collision_sha256([shape['sha256'] for shape in shapes]),
                    'budget_class': report['budget_class'], 'error': report['link_error'],
                    'pad_regions': report['pad_regions'],
                }
            ET.indent(root)
            ET.ElementTree(root).write(urdf, encoding='utf-8', xml_declaration=True)
            manifest = urdf.with_suffix('.collision.json')
            declaration['urdf_sha256'] = sha256(urdf)
            write_json(manifest, declaration)
            files[urdf.name], files[manifest.name] = sha256(urdf), sha256(manifest)
    directory = output / 'urdf'
    directory.mkdir()
    record(directory, 'urdf', [upstream(output, stage) for stage in ('s0','r1','c2')], version_id=c2['version'],
           parameters={'outputs_at_store_root': files, 'contact_offset': CONTACT_OFFSET, 'rest_offset': 0.0,
                       'one_convex_object_per_file': True})

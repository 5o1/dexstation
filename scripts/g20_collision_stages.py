"""Offline stages for the G20/L25 contact-only collision asset."""

from importlib.metadata import version
import json
import os
from pathlib import Path
import platform
from shutil import copyfile
import xml.etree.ElementTree as ET

from derive_g20_l25_hands import ROOT, RESOURCE_ID, SIDES, sha256

SOURCE_VERSION = 'g20_l25_coll_v1'
COLLISION_VERSION = 'g20_l25_coll_v1c'
TOOLS = ('coacd', 'manifold3d', 'numpy', 'rtree', 'scipy', 'trimesh')
TASK = ROOT / 'src/dexstation/task_plugins/xbox_gamepad_v3_4'
CONTACT_MAP = Path(__file__).with_name('g20_collision_contacts.json')
RECIPE = Path(__file__).with_name('g20_collision_recipe.json')
# The published task manifest hashes the plan under this filename.
STORED_PLAN = 'p1b-plan.json'
BUDGET_MM = {'pad': 0.2, 'finger': 1.0, 'palm': 2.0}
SEED = 347


def normalize_repair_areas(reports):
    """Round diagnostic areas in C1 links.json to ten significant digits."""
    for links in reports.values():
        for link in links.values():
            for repair in link['repairs']:
                repair['area_m2'] = float(format(repair['area_m2'], '.10g'))


def write_json(path, value):
    path.write_text(json.dumps(value, sort_keys=True, indent=2, allow_nan=False) + '\n')


def read_json(path):
    return json.loads(path.read_text())


def inventory(directory):
    return {path.relative_to(directory).as_posix(): sha256(path)
            for path in sorted(directory.rglob('*')) if path.is_file() and path != directory / 'manifest.json'}


def upstream(store, stage):
    path = store / stage / 'manifest.json'
    return {'stage': stage, 'version': read_json(path)['version'], 'sha256': sha256(path)}


def record(directory, stage, parents=(), *, parameters, tools=(), version_id=COLLISION_VERSION):
    data = {
        'stage': stage, 'version': version_id, 'upstream': list(parents),
        'parameters': parameters, 'tool_versions': {
            'python': platform.python_version(), **{name: version(name) for name in tools}},
        'files': inventory(directory),
    }
    write_json(directory / 'manifest.json', data)


def source_stage(output, source):
    recipe = read_json(RECIPE)
    directory = output / 's0'
    directory.mkdir(parents=True)
    provenance = read_json(source / 'provenance.json')
    cad_hashes = {}
    for side in SIDES:
        urdf = source / f'g20_{side}.urdf'
        if sha256(urdf) != provenance['sides'][side]['sha256']:
            raise ValueError(f'{urdf} does not match its pinned derivation')
        root = ET.parse(urdf).getroot()
        side_dir = directory / side
        side_dir.mkdir()
        cad_hashes[side] = {}
        for link in root.findall('link'):
            name = link.get('name')
            for visual in link.findall('visual'):
                link.remove(visual)
            for i, mesh in enumerate(link.findall('collision/geometry/mesh')):
                asset = urdf.parent / mesh.get('filename')
                destination = side_dir / f'{name}_{i}.stl'
                copyfile(asset, destination)
                mesh.set('filename', destination.name)
                cad_hashes[side][name] = sha256(destination)
        ET.indent(root)
        ET.ElementTree(root).write(side_dir / 'kinematics.urdf', encoding='utf-8', xml_declaration=True)
    write_json(directory / 'mounts.json', recipe['source']['mounts'])
    record(directory, 's0', version_id=SOURCE_VERSION, parameters={
        'provenance_sha256': sha256(source / 'provenance.json'),
        'upstream_geometry': provenance['geometry'],
        'joint_sections_sha256': provenance['joint_sections_sha256'],
        'derived_urdf_sha256': {s: provenance['sides'][s]['sha256'] for s in SIDES},
        'cad_sha256': cad_hashes, 'workbench_sha256': recipe['source']['workbench_sha256'],
    })
    task = output / 'task'
    task.mkdir()
    pads = read_json(TASK / 'assets/g20_finger_pads.json')
    contacts = read_json(CONTACT_MAP)
    for side in SIDES:
        for finger, geometry in pads['pads'][side].items():
            contacts['pads'][side][finger + '_distal'].append({
                'region': 'distal', 'point_m': geometry['point'], 'normal': geometry['normal']})
    write_json(task / 'pads.json', contacts)
    write_json(task / STORED_PLAN, recipe['plan'])
    record(task, 'task', parameters={
        'contact_map_sha256': sha256(CONTACT_MAP),
        'distal_regions_sha256': sha256(TASK / 'assets/g20_finger_pads.json'),
        'task_actions_sha256': sha256(TASK / 'autopilot_plan.py'),
    })


def read_stage(store, stage):
    directory = store / stage
    data = read_json(directory / 'manifest.json')
    if inventory(directory) != data['files']:
        raise ValueError(f'Stage inventory mismatch: {directory}')
    if any(upstream(store, parent['stage']) != parent for parent in data['upstream']):
        raise ValueError(f'Stage ancestry mismatch: {directory}')
    return data


def derive_collision(output, sapien_python):
    # Set before importing native tooling. The same settings apply to regeneration.
    os.environ.update(OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
    if hasattr(os, "sched_setaffinity"):
        os.sched_setaffinity(0, {min(os.sched_getaffinity(0))})
    from g20_collision_geometry import build_c1
    from g20_collision_regions import build_c2
    read_stage(output, 's0')
    read_stage(output, 'task')
    plan = read_json(output / 'task' / STORED_PLAN)
    if plan != read_json(RECIPE)['plan']:
        raise ValueError('Task plan differs from the frozen contact-only recipe')
    build_c1(output)
    read_stage(output, "c1")
    build_c2(output, sapien_python, plan)


def assemble(output, source):
    c2 = read_stage(output, 'c2')
    directory = output / 'r1'
    directory.mkdir()
    visual_assets = {}
    for side in SIDES:
        urdf = source / f'g20_{side}.urdf'
        for visual in ET.parse(urdf).getroot().iter('visual'):
            for mesh in visual.iter('mesh'):
                path = (urdf.parent / mesh.get('filename')).resolve()
                visual_assets[os.path.relpath(path, output)] = sha256(path)
    record(directory, 'r1', [upstream(output, 's0')], parameters={
        'visual_sha256': visual_assets, 'format': 'existing G20 PBR visual GLB'}, version_id=c2['version'])
    from g20_collision_urdf import assemble_candidates
    assemble_candidates(output, source, c2)


def run(workspace, ledger, output, stage, sapien_python):
    workspace, output = workspace.resolve(), output.resolve()
    entries = {r['id']: r for r in read_json(ledger)['resources']}
    source = (workspace / entries[RESOURCE_ID]['derived']).resolve()
    if output == source or source in output.parents:
        raise ValueError('The collision asset store must be separate from the live hand asset')
    if stage in ("collision", "all") and sapien_python is None:
        raise ValueError("--collision-sapien-python is required for C2 native cooking")
    if stage in ('source', 'all'):
        output.mkdir(parents=True, exist_ok=False)
        source_stage(output, source)
    if stage in ('collision', 'all'):
        derive_collision(output, sapien_python.expanduser().absolute())
    if stage in ('assemble', 'all'):
        assemble(output, source)

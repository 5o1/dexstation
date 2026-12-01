"""Count native palm/SDF contact pairs at the frozen FT-MIMIC shell poses."""

import argparse
from collections import Counter
from importlib.metadata import version
import json
import os
from pathlib import Path
import struct

import numpy as np
from scipy.spatial.transform import Rotation

from g20_collision_stages import sha256, write_json

DT = 0.001
PROBE_MASS_KG = 0.05
PROBE_INERTIA_KG_M2 = 1e-5


def relative_poses(traces):
    poses = {}
    sources = {}
    for name in ('A', 'B'):
        path = traces / name
        schema_path = path / 'ft_schema.json'
        contacts_path = path / 'ft_pad_contacts.bin'
        states_path = path / 'ft_body.npy'
        schema = json.loads(schema_path.read_text())
        palm = schema['bodies'].index('right:right_hand_base_link')
        shell = schema['bodies'].index('gamepad:controller_body')
        ticks = [row[0] for row in struct.iter_unpack(schema['pair_struct'], contacts_path.read_bytes())
                 if row[1:3] == (palm, shell) and row[3]]
        state = np.load(states_path, mmap_mode='r')
        p, g = state[ticks, palm], state[ticks, shell]
        r = Rotation.from_quat(g[:, [4,5,6,3]]).inv()
        xyz = r.apply(p[:, :3] - g[:, :3])
        quat_xyzw = (r * Rotation.from_quat(p[:, [4,5,6,3]])).as_quat()
        poses[name] = (xyz, quat_xyzw[:, [3,0,1,2]])
        sources[name] = {'rows': len(ticks), 'ticks': ticks,
                         'file_sha256': {f.name: sha256(f) for f in
                                         (schema_path, contacts_path, states_path)}}
    return poses, sources


def measure(geometry, pieces, poses, work, contact_offset, rest_offset):
    import sapien
    from xbox_gamepad_physics.robotwin import load_into_scene, recommended_scene_config

    from dexstation.backends.sapien_physics import _PhysicsScene
    from dexstation.model.fixture_collision import configure_category_shapes, convex_objects
    from dexstation.profiles.sapien_scene import sapien_scene_config, validate_gamepad_scene

    work.mkdir()
    flags = recommended_scene_config(DT, profile='full_controls')
    options = {k: flags[k] for k in ('enable_tgs', 'enable_external_forces_every_iteration')}
    with sapien_scene_config(sapien, options):
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    scene.set_timestep(DT)
    gamepad = load_into_scene(_PhysicsScene(scene, work), sapien.Pose(), fixed_root=True,
                              profile='full_controls', attach_visual=False, collision='sdf')
    validate_gamepad_scene(scene, gamepad)
    links = gamepad.articulation.get_links()
    shell = next(link for link in links if link.name == 'controller_body')
    for link in links:
        if link is not shell:
            for shape in link.get_collision_shapes():
                shape.set_collision_groups([0, 0, 0, 0])
    configure_category_shapes(shell, 'object', {'robots': True, 'environment': True, 'objects': False})
    shell_shapes = shell.get_collision_shapes()
    if not shell_shapes:
        raise ValueError('The packaged controller body has no collision shapes')

    builder = scene.create_actor_builder()
    for part in pieces:
        path = geometry / part['name']
        if sha256(path) != part['sha256']:
            raise ValueError(f'Cooked piece checksum mismatch: {path}')
        builder.add_multiple_convex_collisions_from_file(str(path), scale=[part['mesh_scale']] * 3,
                                                         decomposition='none')
    builder.set_mass_and_inertia(PROBE_MASS_KG, sapien.Pose(), [PROBE_INERTIA_KG_M2] * 3)
    entity = builder.build(name='right_palm_contact_probe')
    probe = entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
    probe.set_disable_gravity(True)
    configure_category_shapes(entity, 'robot')
    palm_shapes = probe.get_collision_shapes()
    for shape, part in zip(palm_shapes, pieces, strict=True):
        shape.set_contact_offset(contact_offset)
        shape.set_rest_offset(rest_offset)
        [(vertices, _)] = convex_objects(geometry / part['name'])
        assert {tuple(p) for p in shape.get_vertices()} == {tuple(p) for p in vertices.astype('f4')}

    results = {}
    for name, (xyz, quat) in poses.items():
        totals = Counter()
        per_pose = []
        for p, q in zip(xyz, quat, strict=True):
            entity.set_pose(shell.entity.pose * sapien.Pose(p, q))
            probe.set_linear_velocity([0, 0, 0])
            probe.set_angular_velocity([0, 0, 0])
            probe.wake_up()
            scene.step()
            counts = Counter()
            for contact in scene.get_contacts():
                if {body.entity for body in contact.bodies} != {entity, shell.entity}:
                    continue
                counts['pair_observations'] += 1
                counts['active_pair_observations'] += any(point.separation <= 0 for point in contact.points)
            per_pose.append([counts['pair_observations'], counts['active_pair_observations']])
            totals.update(counts)
        results[name] = {'poses': len(xyz), 'counts_by_pose': per_pose,
                         'pair_observations': totals['pair_observations'],
                         'active_pair_observations': totals['active_pair_observations'],
                         'maximum_pairs_in_a_pose': max(row[0] for row in per_pose)}
    return {'piece_count': len(palm_shapes), 'shell_shapes': len(shell_shapes),
            'shell_contact_offsets_m': [s.contact_offset for s in shell_shapes],
            'shell_rest_offsets_m': [s.rest_offset for s in shell_shapes],
            'palm_contact_offsets_m': [s.contact_offset for s in palm_shapes],
            'palm_rest_offsets_m': [s.rest_offset for s in palm_shapes],
            'possible_shell_shape_pairs': len(palm_shapes) * len(shell_shapes),
            'pair_observations': sum(x['pair_observations'] for x in results.values()),
            'active_pair_observations': sum(x['active_pair_observations'] for x in results.values()),
            'runs': results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('traces', type=Path)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    resource = Path(os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'])
    if version('xbox-gamepad-physics') != '0.5.1' or not resource.is_dir() or os.access(resource, os.W_OK):
        raise ValueError('The replay requires the read-only 0.5.1 resource store')

    declaration = json.loads((args.store/'g20_right_candidate_b_contact.collision.json').read_text())
    original = [p for p in declaration['links']['hand_base_link']['pieces'] if p['region']=='palm_contact']
    [contact_offset] = {p['contact_offset'] for p in original}
    [rest_offset] = {p['rest_offset'] for p in original}

    poses, source = relative_poses(args.traces)
    outcomes = {}
    for label in ('baseline','corrected'):
        data = json.loads((args.run/f'{label}.json').read_text())
        outcomes[label] = measure(args.run/f'{label}-pieces', data['cooked_geometry'], poses,
                                  args.run/f'{label}-pair-work', contact_offset, rest_offset)
        print(label, {k: v for k, v in outcomes[label].items() if k != 'runs'}, flush=True)
    write_json(args.run/'pair-counts.json', {
        'sources': source, 'dt_s': DT, 'probe_mass_kg': PROBE_MASS_KG,
        'probe_inertia_kg_m2': PROBE_INERTIA_KG_M2, 'gamepad_resources': str(resource),
        'method': 'fixed v0.5.1 shell, reset palm pose and velocities, one CPU PhysX step per recorded pose',
        'baseline': outcomes['baseline'], 'corrected': outcomes['corrected']})


if __name__ == '__main__':
    main()

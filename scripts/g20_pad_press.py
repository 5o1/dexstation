"""Freeze and run the G20 pad derivative of the upstream XGP v0.5.1 T4 suite."""

import argparse
from dataclasses import replace
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from dexstation.model.hand_collision import read_hand_collision


SUITE_ID = 'ruling20_sdf303_v2_pad_g20'
UPSTREAM_COMMIT = 'c2cb1e6b5f192fd5791c2879d18e0219dce5824c'
UPSTREAM_HASHES = {
    'v1': 'fa6b38f77316f1dce959ce3ed23856d6a5c87d77f93ef48348e718797fff30fa',
    'v2': '6bc8e211b871064a9926f8c222c35fa314804565c6b7ed3c5741985173a3e72a',
}
SIDES = ('left', 'right')
DT_S = .001
G20_UNIFORM_TRAVEL = .95
EXTRAPOLATED_CONTROLS = {'View', 'Menu', 'Guide', 'Pair'}
EXTRAPOLATION_LABEL = 'extrapolation: no task mapping'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True, allow_nan=False) + '\n')


def sources(upstream):
    data = upstream / 'tests/acceptance/data'
    files = {drive: data / f'ruling20_sdf303_{drive}.json' for drive in UPSTREAM_HASHES}
    for drive, path in files.items():
        if digest(path) != UPSTREAM_HASHES[drive]:
            raise ValueError(f'Upstream T4 {drive} does not match the pinned v0.5.1 record')
    return files


def hand_urdf(store, side):
    return store / f'g20_{side}_candidate_b_contact.urdf'


def hand_declarations(store):
    declarations = {side: read_hand_collision(hand_urdf(store, side)) for side in SIDES}
    if any(d['version'] != 'g20_l25_coll_v1c' for d in declarations.values()):
        raise ValueError('The pad suite requires the final v1c geometry')
    return declarations


def quat(rotation):
    return rotation.as_quat(scalar_first=True, canonical=True).tolist()


def pad_assignment(case_id, plan, side):
    if case_id in EXTRAPOLATED_CONTROLS:
        return 'thumb_distal', 'distal'
    if case_id in {'LB', 'RB', 'LT', 'RT'}:
        return 'index_distal', 'distal'
    if plan['kind'] == 'stick':
        return ('thumb_proximal' if side == 'left' else 'thumb_distal'), 'stick_side'
    return 'thumb_distal', 'distal'


def frozen_pad(region, pieces, direction, sphere_radius):
    normal = np.array(region['normal'])
    normal /= np.linalg.norm(normal)
    axis = np.cross(normal, direction)
    angle = np.arctan2(np.linalg.norm(axis), np.dot(normal, direction))
    if np.linalg.norm(axis) == 0:
        axis = np.cross(normal, np.eye(3)[np.argmin(np.abs(normal))])
    rotation = Rotation.from_rotvec(axis * (angle / np.linalg.norm(axis)))
    offset = sphere_radius * direction - rotation.apply(region['point_m'])
    if not np.allclose(rotation.apply(-normal), -direction, rtol=0, atol=1e-12):
        raise ValueError('Frozen pad orientation does not face the press point')
    return {
        'rotation_wxyz': quat(rotation),
        'link_origin_from_probe_center_m': offset.tolist(),
        'inward_normal_local': (-normal).tolist(),
        'contact_point_local_m': region['point_m'],
        'pieces': [piece['geometry_sha256'] for piece in pieces],
    }


def freeze(upstream, store, output):
    files = sources(upstream)
    v1, v2 = (json.loads(files[drive].read_text()) for drive in ('v1', 'v2'))
    declarations = hand_declarations(store)
    task_file = store / 'task/pads.json'
    pads = json.loads(task_file.read_text())['pads']
    cases = []
    for case in v1['cases']:
        posed = {}
        direction = np.array(case['plan']['direction'])
        direction /= np.linalg.norm(direction)
        for side in SIDES:
            link, label = pad_assignment(case['case_id'], case['plan'], side)
            region = next(pad for pad in pads[side][link] if pad['region'] == label)
            pieces = [p for p in declarations[side]['links'][link]['pieces'] if p['region'] == label]
            if not pieces or any(p['type'] != 'convex' for p in pieces):
                raise ValueError(f'Missing declared convex pieces for {side} {link} {label}')
            posed[side] = {
                'link': link, 'region': label,
                **frozen_pad(region, pieces, direction, v1['settings']['radius_m']),
            }
        cases.append({k: case[k] for k in ('case_id', 'plan', 'root_pose', 'joint_limits')} |
                     {'pads': posed, 'upstream_v1_sphere_baseline': case['baseline']})
        if case['case_id'] in EXTRAPOLATED_CONTROLS:
            cases[-1].update(applicability=EXTRAPOLATION_LABEL, gates_acceptance=False)
    record = {
        'suite_id': SUITE_ID,
        'source': {
            'repository': 'https://github.com/5o1/xbox_gamepad_physics',
            'tag': 'v0.5.1', 'commit': UPSTREAM_COMMIT,
            'frozen_suite_sha256': UPSTREAM_HASHES,
            'contact_map_sha256': digest(task_file),
            'c2_manifest_sha256': digest(store / 'c2/manifest.json'),
        },
        'scene_config': 'production', 'timestep_s': DT_S,
        'settings': v1['settings'], 'press_stop': v1['press_stop'],
        'scoring': {
            'source': 'Pinned upstream T4 scorer: tests/acceptance/scoring.py',
            'hold_steps': 'The source hold_steps=125 is at 4 ms. The runner rescales it to 500 steps (0.5 s) at 1 ms.',
            'g20_uniform_travel_0p95': {'source': 'reviewer design target', 'minimum': G20_UNIFORM_TRAVEL},
        },
        'upstream_misfire_and_return_criteria': v1['criteria'],
        'fixture': {**v1['fixture'], 'dt_s': DT_S},
        'translation_drives': {
            'v1': 'Upstream per-step PD force, gravity compensation, and 16 N norm limit',
            'v2': v2['probe_actuation']['drive'],
        },
        'orientation_constraint': {
            'v1': 'PhysX rigid-body lock on angular X, Y, Z',
            'v2': 'Fixed joints replace the three undriven rotational probe joints',
            'stiffness': 'Hard DOF constraint throughout the case, no finite spring gain',
            'registration': 'Shortest rotation from outward pad normal to press direction. '
                            'The pad point coincides with the forward pole of the reference sphere.',
        },
        'contact_events': {
            'closure': 'First native digital closure or Pair event. Analog channels first reach the scored goal.',
            'bottom_out': 'Target contact at the signed frozen joint endpoint within 1e-6 m or rad.',
            'penetration': 'Largest negative PhysX separation with the target link, clipped at zero.',
            'shell_touch': 'First controller_body contact with nonpositive separation.',
        },
        'cases': cases,
    }
    write_json(output, record)


def pad_executor_class(parent, sapien):
    from tests.acceptance.probe_drive import for_case, frame_quaternion_wxyz

    class PadExecutor(parent):
        def __init__(self, store, declaration, placement):
            self.store = store
            self.placement = placement
            self.pieces = [p for p in declaration['links'][placement['link']]['pieces']
                           if p['region'] == placement['region']]
            if [p['geometry_sha256'] for p in self.pieces] != placement['pieces']:
                raise ValueError('The frozen pad pieces differ from the declaration')
            if any(digest(store / p['file']) != p['geometry_sha256'] for p in self.pieces):
                raise ValueError('A pad OBJ differs from its declared cooked geometry')
            self.maximum_orientation_error_rad = 0.
            self.desired_world_rotation = Rotation.from_quat(placement['rotation_wxyz'], scalar_first=True)

        def attach(self, builder, probe_quat, suite):
            probe_rotation = Rotation.from_quat(probe_quat, scalar_first=True)
            offset = probe_rotation.inv().apply(self.placement['link_origin_from_probe_center_m'])
            relative = probe_rotation.inv() * self.desired_world_rotation
            shape_pose = sapien.Pose(offset, quat(relative))
            self.shape_rotation = relative
            material = suite.fixture['sphere_material']
            material = self.scene.create_physical_material(
                material['static_friction'], material['dynamic_friction'], material['restitution'])
            for piece in self.pieces:
                builder.add_convex_collision_from_file(str(self.store / piece['file']), pose=shape_pose,
                    scale=(piece['mesh_scale'],)*3, material=material)
            mass, radius = suite.settings['mass_kg'], suite.settings['radius_m']
            builder.set_mass_and_inertia(mass, sapien.Pose(), [2*mass*radius**2/5]*3)

        def configure_shapes(self, suite):
            for piece, shape in zip(self.pieces, self.ball.get_collision_shapes(), strict=True):
                native = np.asarray(shape.get_vertices()) * shape.scale
                expected = np.asarray(piece['vertices'], dtype=np.float32)
                if len(native) != len(expected) or {tuple(v) for v in native} != {tuple(v) for v in expected}:
                    raise ValueError('Native pad shape failed exact cooked vertex parity')
                shape.set_collision_groups(suite.fixture['sapien_mapping']['collision_groups'])
                shape.set_contact_offset(piece['contact_offset'])
                shape.set_rest_offset(piece['rest_offset'])

        def add_ball(self, position, suite):
            builder = self.scene.create_actor_builder()
            orientation = self.placement['rotation_wxyz']
            self.attach(builder, orientation, suite)
            builder.set_initial_pose(sapien.Pose(position, orientation))
            entity = builder.build(name='test_ball')
            self.ball = entity.find_component_by_type(sapien.physx.PhysxRigidDynamicComponent)
            self.ball.set_locked_motion_axes([False]*3 + [True]*3)
            self.configure_shapes(suite)

        def add_probe_drive(self, suite, case):
            spec = suite.probe_actuation
            self.drive = for_case(suite, case)
            carrier = spec['carrier_links']
            orientation = frame_quaternion_wxyz(self.drive.frame)
            quarter = np.sqrt(.5)
            axes = (sapien.Pose(), sapien.Pose(q=[quarter, 0, 0, quarter]),
                    sapien.Pose(q=[quarter, 0, -quarter, 0]))
            builder = self.scene.create_articulation_builder()
            parent_link = builder.create_link_builder()
            parent_link.set_name('probe_anchor')
            mass = carrier['mass_kg']
            inertia = [carrier['principal_inertia_kg_m2']]*3
            parent_link.set_mass_and_inertia(mass, sapien.Pose(), inertia)
            for index, name in enumerate(('probe_slide_1', 'probe_slide_2', 'probe_slide_3',
                                         'probe_lock_1', 'probe_lock_2', 'test_ball')):
                link = builder.create_link_builder(parent_link)
                link.set_name(name)
                link.set_joint_name(name+'_joint')
                if index < 3:
                    link.set_joint_properties('prismatic', [[-np.inf, np.inf]],
                                              axes[index], axes[index], friction=0., damping=0.)
                else:
                    link.set_joint_properties('fixed', [], sapien.Pose(), sapien.Pose())
                if name == 'test_ball':
                    self.attach(link, orientation, suite)
                else:
                    link.set_mass_and_inertia(mass, sapien.Pose(), inertia)
                parent_link = link
            builder.set_initial_pose(sapien.Pose(self.drive.anchor, orientation))
            self.probe_art = builder.build(fix_root_link=True)
            self.probe_joints = self.probe_art.get_active_joints()
            if len(self.probe_joints) != 3:
                raise ValueError('Expected exactly three driven translations')
            drive = spec['drive']
            for joint in self.probe_joints:
                joint.set_drive_properties(drive['stiffness_n_per_m'], drive['damping_n_s_per_m'],
                                           force_limit=drive['force_limit_n'], mode='force')
                joint.set_drive_target(0.)
                joint.set_drive_velocity_target(drive['velocity_target_m_per_s'])
            for link in self.probe_art.get_links():
                link.set_disable_gravity(True)
                link.set_linear_damping(0.)
                link.set_angular_damping(.05)
            self.probe_art.set_solver_position_iterations(10)
            self.probe_art.set_solver_velocity_iterations(1)
            self.ball = self.probe_art.get_links()[-1]
            self.configure_shapes(suite)

        def sample(self):
            row = super().sample()
            actual = Rotation.from_quat(row['probe']['pose'][3:], scalar_first=True) * self.shape_rotation
            angle = (self.desired_world_rotation.inv() * actual).magnitude()
            self.maximum_orientation_error_rad = max(self.maximum_orientation_error_rad, angle)
            return row

    return PadExecutor


def penetration_at(rows, case, target):
    from tests.acceptance.scoring import target_value

    plan = case.plan
    link, joint = plan['link'], plan['joint']
    lo, hi = case.joint_limits[joint]
    stop = lo if plan['sign'] < 0 else hi
    sign = -1 if plan['sign'] < 0 else 1
    first_shell = closure = bottom_out = None
    for row in rows:
        probe = row['probe']
        if probe['phase'] in {'withdraw', 'observe', 'done'}:
            break
        pairs = [(next(n for n in pair['bodies'] if n != 'test_ball'), pair['points'])
                 for pair in row['contacts']]
        key_separation = [point['separation_m'] for name, points in pairs if name == link for point in points]
        shell_touch = any(p['separation_m'] <= 0 for name, points in pairs
                          if name == 'controller_body' for p in points)
        if shell_touch and first_shell is None:
            first_shell = row['step']
        reading = {
            'step': row['step'], 'time_s': (row['step']+1)*DT_S,
            'target_contact_penetration_mm': max(0., -min(key_separation))*1000 if key_separation else None,
        }
        if closure is None and target_value(plan, row['signals'], probe['events']) >= target:
            closure = reading
        if (bottom_out is None and key_separation
                and sign*(row['joints'][joint]-stop) >= -1e-6):
            bottom_out = reading
    return {
        'closure': closure, 'bottom_out': bottom_out, 'shell_first_step': first_shell,
        'shell_before_bottom_out': first_shell is not None and
                                   (bottom_out is None or first_shell < bottom_out['step']),
    }


def t4_result(result, rows, case):
    return {
        **result,
        'status': 'passed' if result['physics_passed'] else 'failed',
        'centered': result['return_passed'],
        'g20_uniform_travel_0p95': result['target_min'] >= G20_UNIFORM_TRAVEL,
        **penetration_at(rows, case, result['target_threshold']),
    }


class Trace:
    def __init__(self, sink):
        self.sink = sink
        self.rows = []

    def write(self, row):
        self.rows.append(row)
        self.sink.write(row)


def sphere_reference(directory, drive):
    runtime = json.loads((directory / 'runtime.json').read_text())
    receipt = json.loads((directory / 'input_receipt.json').read_text())
    results = json.loads((directory / 'results.json').read_text())
    if (runtime['scene_config'] != 'production' or results['suite_id'] != f'ruling20_sdf303_{drive}'
            or not receipt['cases'] or any(abs(case['dt'] - DT_S) > 1e-9 for case in receipt['cases'])):
        raise ValueError(f'Sphere reference must use frozen {drive} inputs and the production 1 ms scene')
    frozen = f'ruling20_sdf303_{drive}.json'
    hashes = {Path(path).name: checksum for path, checksum in receipt['sha256'].items()}
    if hashes.get(frozen) != UPSTREAM_HASHES[drive]:
        raise ValueError(f'Sphere reference used different upstream {drive} cases')
    return {row['case']: row for row in results['results']}


def run(upstream, store, fixture, resources, sphere_path, output, selected):
    files = sources(upstream)
    record = json.loads(fixture.read_text())
    if record['suite_id'] != SUITE_ID or record['source']['c2_manifest_sha256'] != digest(store / 'c2/manifest.json'):
        raise ValueError('The frozen pad suite requires its recorded v1c store')
    sys.path.insert(0, str(upstream))
    import sapien
    from tests.acceptance import load_suite, run_case
    from tests.acceptance.records import ResultSink
    from tests.acceptance.robotwin import executor, run_suite
    from tests.acceptance.robotwin.timestep_protocol import resample_suite

    os.environ['XBOX_GAMEPAD_PHYSICS_RESOURCES'] = str(resources.resolve())
    os.environ['XGP_ACCEPTANCE_PUBLIC_RESOURCES'] = '1'
    run_suite.scene_config = record['scene_config']
    pad_executor = pad_executor_class(executor.RobotwinPressExecutor, sapien)
    declarations = hand_declarations(store)
    output.mkdir(parents=True, exist_ok=False)
    results = []
    for drive, path in files.items():
        sphere = resample_suite(DT_S, load_suite(path))
        references = sphere_reference(sphere_path / drive, drive)
        for frozen in record['cases']:
            case = sphere.case(frozen['case_id'])
            if selected and case.case_id not in selected:
                continue
            root = [*case.root_pose.position_m, *case.root_pose.orientation_wxyz]
            if (dict(case.plan) != frozen['plan'] or dict(case.joint_limits) != frozen['joint_limits']
                    or root != frozen['root_pose']):
                raise ValueError(f'Frozen press location, direction or limits changed for {case.case_id}')
            for side, placement in frozen['pads'].items():
                reference = references[case.case_id]
                if reference['status'] not in {'passed', 'failed'}:
                    raise ValueError(f'Missing executed sphere reference for {drive} {case.case_id}')
                row = dict(case=case.case_id, hand=side, drive=drive, sphere_reference=reference)
                if 'applicability' in frozen:
                    row.update(applicability=frozen['applicability'], gates_acceptance=frozen['gates_acceptance'])
                if placement is None:
                    row['status'] = 'unmapped'
                else:
                    native = pad_executor(store, declarations[side], placement)
                    sink = ResultSink(output/side/drive/case.case_id/'trace.jsonl')
                    trace = Trace(sink)
                    try:
                        with patch.object(executor, 'create_scene', side_effect=run_suite.cpu_scene):
                            result = run_case(native, replace(sphere, suite_id=SUITE_ID), case, trace)
                    finally:
                        sink.close()
                    termination = result['termination']
                    final_force = trace.rows[termination['step']]['probe']['force_n']
                    direction = np.array(case.plan['direction'])
                    capped_force = float(np.linalg.norm(final_force) if drive == 'v1' else
                                         np.dot(final_force, direction / np.linalg.norm(direction)))
                    saturated = (termination['reason'] != 'signal_goal' and
                                 abs(capped_force - sphere.settings['force_limit_n']) <= 1e-6)
                    row.update(t4_result(result, trace.rows, case), goal_unreachable=saturated,
                               placement=placement, orientation_error_rad=float(native.maximum_orientation_error_rad),
                               native_probe={
                                   'scene': run_suite.scene_readback(native.scene),
                                   'timestep_s': native.scene.get_timestep(),
                                   'mass_kg': native.ball.mass,
                                   'inertia_kg_m2': native.ball.inertia.tolist(),
                               })
                results.append(row)
                write_json(output/'results.json', {'suite_id': SUITE_ID, 'results': results})
                print(drive, side, case.case_id, row['status'], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--upstream', type=Path, required=True)
    parser.add_argument('--store', type=Path, required=True)
    parser.add_argument('--fixture', type=Path, required=True)
    parser.add_argument('--freeze', action='store_true')
    parser.add_argument('--resources', type=Path)
    parser.add_argument('--sphere-reference', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--case', action='append')
    args = parser.parse_args()
    if args.freeze:
        freeze(args.upstream, args.store, args.fixture)
    else:
        if args.resources is None or args.output is None or args.sphere_reference is None:
            parser.error('Running the suite requires --resources, --sphere-reference and --output')
        run(args.upstream, args.store, args.fixture, args.resources, args.sphere_reference, args.output, args.case)


if __name__ == '__main__':
    main()

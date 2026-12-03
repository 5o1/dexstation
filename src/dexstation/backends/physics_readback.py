"""Public native physics inspection; no hardware, controller or task knowledge."""
from copy import deepcopy

import numpy as np

from dexstation.examples.ar5_g20.model import G20_JOINT_NAMES
from dexstation.model.physics import physics_manifest, quantity, material_pair_readback
from dexstation.model.fixture_collision import sapien_shapes


_UNLIMITED = float(np.finfo(np.float32).max)


def _value(obj, name):
    value = getattr(obj, name, None)
    value = value() if callable(value) else value
    return value.tolist() if hasattr(value, 'tolist') else value


def articulation_readback(articulation, model=None, *, hand_joints=()):
    model = model or {}
    joints = []
    for joint in articulation.get_joints():
        record = model.get(joint.name, {})
        unit = 'm/s' if record.get('type') == 'prismatic' else 'rad/s'
        source = record.get('source', 'native joint; original URDF metadata unavailable')
        mimic = record.get('mimic')
        drive_sources = record.get('drive_sources', {})
        item = dict(name=joint.name, type=str(joint.type), dof=joint.dof,
                    role='passive_follower' if mimic else 'actuated' if joint.dof else 'fixed',
                    source=source, coupling=deepcopy(mimic))
        if joint.dof:
            item.update(
                velocity_limit=quantity(_value(joint, 'get_max_velocity'), unit,
                    'native get_max_velocity; base native value retained; URDF velocity not enforced',
                    'representation_pending' if record.get('velocity') is not None else 'unknown',
                    declared=quantity(record.get('velocity'), unit, source+'/limit.velocity'),
                    enforced=False, pending_package='VEL-REP' if record.get('velocity') is not None else None,
                    native_status='sourced', physical_rating_status='unknown'),
                stiffness=quantity(_value(joint, 'stiffness'), 'N/m' if unit=='m/s' else 'N*m/rad',
                    'URDF passive coupling: no drive' if mimic else 'native drive getter; physical controller gain unidentified',
                    'sourced' if mimic else 'unknown'),
                damping=quantity(_value(joint, 'damping'), 'N*s/m' if unit=='m/s' else 'N*m*s/rad',
                    'URDF passive coupling: no drive' if mimic else 'native drive getter; physical controller damping unidentified',
                    'sourced' if mimic else 'unknown'),
                armature=quantity(_value(joint, 'armature'), 'kg' if unit=='m/s' else 'kg*m^2',
                    'native armature getter; existing numerical configuration, physical reflected inertia unidentified', 'unknown'))
            for key, provenance in drive_sources.items():
                if key in item and not mimic:
                    item[key]['source'] = provenance['source']+'; native '+key+' getter'
                    item[key]['status'] = provenance['status']
            force_limit = _value(joint, 'force_limit')
            force_limited = None if force_limit is None else force_limit not in (_UNLIMITED, float('inf'))
            effort_unit = 'N' if unit == 'm/s' else 'N*m'
            item.update(force_limit=force_limit if force_limited else None,
                        force_limited=force_limited, force_limit_unit=effort_unit)
            if joint.name in hand_joints:
                provenance = drive_sources.get('force_limit', {})
                item['physical_actuator_ceiling'] = quantity(
                    None, effort_unit, provenance.get('source', source), 'unknown', label='unidentified')
        joints.append(item)
    return dict(joints=joints,
        solver_position_iterations=quantity(_value(articulation, 'get_solver_position_iterations'), '1', 'native articulation getter'),
        solver_velocity_iterations=quantity(_value(articulation, 'get_solver_velocity_iterations'), '1', 'native articulation getter'))


def native_physics_readback(backend):
    import sapien.physx
    # Query the actual system, not mutable process-wide default settings.
    cfg = backend.scene.physx_system.get_config()
    materials = getattr(backend, 'material_record', dict(shapes={}, pairs=[]))
    models = getattr(backend, '_joint_models', {})
    robots = dict(getattr(backend, 'robots', {}))
    if not robots:
        robots = {'left': backend.robot}
        if getattr(backend, 'right_robot', None) is not None:
            robots['right'] = backend.right_robot
    objects = getattr(backend, 'objects', {})
    handle = getattr(backend, 'gamepad', None)
    if not objects and handle is not None:
        from types import SimpleNamespace
        objects = {handle.asset_id:SimpleNamespace(articulation=handle.articulation, links=handle.articulation.get_links)}
    articulations = {}
    for side, art in robots.items():
        prefix = 'right_' if side == 'right' else ''
        hand_joints = {prefix + name for name in G20_JOINT_NAMES}
        articulations[side] = articulation_readback(art, models.get(id(art)), hand_joints=hand_joints)
        if hasattr(art, 'get_mimic_joints'):
            articulations[side]['mimic_joints'] = art.get_mimic_joints()
    articulations.update({name: articulation_readback(obj.articulation, models.get(id(obj.articulation)))
                         for name, obj in objects.items() if obj.articulation is not None})
    bodies = []
    for side, art in robots.items():
        bodies.extend((side, link) for link in art.get_links())
    for name, obj in objects.items():
        bodies.extend((name, link) for link in obj.links())
    bodies.extend(('environment', actor) for actor in getattr(backend, '_fixed_actors', []))
    shapes, body_records = [], []
    for owner, body in bodies:
        native = body
        if not hasattr(body, 'get_max_depenetration_velocity') and hasattr(body, 'find_component_by_type'):
            native = next((c for cls in (sapien.physx.PhysxRigidStaticComponent, sapien.physx.PhysxRigidDynamicComponent)
                           if (c := body.find_component_by_type(cls)) is not None), body)
        name = body.name
        value = _value(native, 'get_max_depenetration_velocity')
        body_records.append(dict(id=f'{owner}:{name}',
            max_depenetration_velocity=quantity(value, 'm/s', 'native body getter' if value is not None else 'not exposed for this body',
                                               'sourced' if value is not None else 'unknown'),
            speculative_ccd=quantity(None, '1', 'no per-body speculative CCD getter in the pinned binding', 'unknown')))
        for i, shape in enumerate(sapien_shapes(body)):
            sid = f'{owner}:{name}:shape{i}'
            mat = shape.get_physical_material()
            encoding = materials['shapes'].get(sid)
            status = encoding['status'] if encoding else 'unknown'
            source = encoding['source'] if encoding else 'native material; physical material pair uncharacterized'
            shapes.append(dict(id=sid, type=type(shape).__name__,
                contact_offset=quantity(float(shape.contact_offset), 'm', 'native shape contact_offset'),
                rest_offset=quantity(float(shape.rest_offset), 'm', 'native shape rest_offset'),
                collision_groups=quantity(list(shape.get_collision_groups()), '1', 'native shape filter words'),
                material={key: quantity(float(getattr(mat, key)), '1', source, status,
                    owner=encoding['owner'] if encoding else 'uncharacterized',
                    asset_status=encoding.get('asset_status') if encoding else None,
                    range=encoding['encoding_ranges'].get(key) if encoding else None,
                    range_role=encoding['range_role'] if encoding else 'uncharacterized',
                    label=encoding['label'] if encoding else 'uncharacterized physical material')
                    for key in ('static_friction', 'dynamic_friction', 'restitution')},
                material_encoding=deepcopy(encoding)))
    return dict(schema='dexstation.physics-readback.v1', backend=backend.name, drive_set=backend.drive_set,
        ticks=backend._ticks, simulation_time_s=float(getattr(backend, 'time',
            backend._ticks*getattr(backend, 'timestep_s', backend.scene.get_timestep()))),
        source='native engine getters after final configuration; physical status is distinct from numerical readback',
        model=physics_manifest(backend.spec), articulations=articulations, bodies=body_records, shapes=shapes,
        materials=deepcopy(materials), contact_pairs=material_pair_readback(shapes, materials),
        rigid_attachments=deepcopy(getattr(backend, 'rigid_attachment_record', {})),
        step=quantity(float(backend.scene.get_timestep()), 's', 'native scene timestep'),
        collision_refresh_substeps=quantity(1, '1', 'one collision-generating native step per physics period; unchanged in B1'),
        ccd=dict(scene_enabled=quantity(bool(cfg.enable_ccd), '1', 'native PhysxSystem.get_config'),
                 mode=quantity('discrete' if not cfg.enable_ccd else 'scene sweep requested', '1',
                    'scene configuration; per-body speculative flag unavailable', 'unknown')),
        solver=dict(
            {key: quantity(getattr(cfg, key), '1' if key.startswith('enable_') else 'm/s',
                           'PhysxSceneConfig used at construction')
             for key in ('enable_pcm', 'bounce_threshold')},
            enable_tgs=(
                quantity(handle.scene_flags.enable_tgs, '1', 'gamepad handle scene_flags')
                if handle is not None else
                quantity(cfg.enable_tgs, '1', 'PhysxSceneConfig used at construction')),
            enable_external_forces_every_iteration=quantity(
                bool(backend.scene.physx_system.get_enable_external_forces_every_iteration()),
                '1', 'native PhysX scene flag')))

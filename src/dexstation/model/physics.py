"""Owner-declared simulation mechanics, independent of any native engine.

Declarations describe geometry roles and authored/estimated parameters. They
do not supply unidentified physical actuator ratings or select control modes.
"""
from copy import deepcopy
from pathlib import Path
import math
import xml.etree.ElementTree as ET

import numpy as np


def simulation_mechanics(spec):
    """Only an explicit owner declaration applies; standalone specs have none."""
    return deepcopy((getattr(spec, 'mechanics', None) or {}).get('simulation', {}))


def quantity(value, unit, source, status='sourced', **extra):
    if value is None and status == 'sourced':
        status = 'unknown'
    return dict(value=value, unit=unit, source=source, status=status, **extra)


def joint_model(path):
    """Authored URDF limits and coupling, keyed by names from the document."""
    path = Path(path)
    result = {}
    for joint in ET.parse(path).getroot().findall('joint'):
        limit, mimic = joint.find('limit'), joint.find('mimic')
        record = dict(type=joint.get('type'), source=f'{path}#joint/{joint.get("name")}',
                      velocity=None, effort=None, mimic=None)
        if limit is not None:
            for key in ('velocity', 'effort'):
                if limit.get(key) is not None:
                    value = float(limit.get(key))
                    if not math.isfinite(value) or value < 0:
                        raise ValueError(f'URDF {key} must be finite and nonnegative')
                    record[key] = value
        if mimic is not None:
            record['mimic'] = dict(joint=mimic.get('joint'),
                multiplier=float(mimic.get('multiplier', '1')),
                offset=float(mimic.get('offset', '0')),
                status='sourced', source=record['source']+'/mimic',
                label='authored kinematic relation; not measured linkage compliance')
        result[joint.get('name')] = record
    return result


def frame_only_links(spec, side):
    return simulation_mechanics(spec).get('frame_only_links', {}).get(side, [])


def fixed_interfaces(spec):
    """Detached declarations. Structural validation happens on model load."""
    return simulation_mechanics(spec).get('fixed_interfaces', [])


def rigid_attachment(spec, side, link, fixture):
    """No penetration tolerance has meaning inside one rigid assembly."""
    for record in fixed_interfaces(spec):
        if (record['kind'] == 'rigid_attachment' and record['side'] == side and
                record['link'] == link and record['fixture'] == fixture):
            return True
    return False


def validate_fixed_interfaces(spec):
    """Reject a declared attachment containing a relative degree of freedom.

    Arm roots and fixtures are fixed to world in the collision loader. Fixture
    parent metadata does not attach native bodies to robot links. All edges on
    the connecting path must be fixed; sampled poses/depths cannot prove this.
    """
    records = fixed_interfaces(spec)
    if not records:
        return records
    graph = {}
    def edge(a, b):
        graph.setdefault(a, set()).add(b)
        graph.setdefault(b, set()).add(a)
    for side in ('left', 'right'):
        arm = getattr(spec, side+'_arm', None)
        if arm is None:
            continue
        edge(('world',), (side, arm.base_link))
        for joint in ET.parse(arm.urdf).getroot().findall('joint'):
            if joint.get('type') == 'fixed':
                edge((side, joint.find('parent').get('link')),
                     (side, joint.find('child').get('link')))
        hand = getattr(spec, side+'_hand', None)
        if hand is not None:
            edge((side, arm.tip_link), (side, hand.root_link))
            for joint in ET.parse(hand.urdf).getroot().findall('joint'):
                if joint.get('type') == 'fixed':
                    edge((side, joint.find('parent').get('link')),
                         (side, joint.find('child').get('link')))
    for fixture in spec.fixtures:
        edge(('fixture', fixture.name), ('world',))
    for record in records:
        a, b = (record['side'], record['link']), ('fixture', record['fixture'])
        seen, pending = set(), [a]
        while pending:
            node = pending.pop()
            if node in seen:
                continue
            seen.add(node)
            pending.extend(graph.get(node, set()) - seen)
        if record['kind'] != 'rigid_attachment' or b not in seen:
            owner = simulation_mechanics(spec).get('source', getattr(spec, 'mechanics_source', None))
            raise ValueError(f"workcell {spec.name!r}, rigid attachment {record['id']!r} declared by {owner!r}: "
                f"{record['side']}:{record['link']} and fixture {record['fixture']!r} "
                'must connect bodies through a fixed joint chain; fixtures are world-static regardless of parent')
    return fixed_interfaces(spec)


def material_encoding(declaration):
    """Solve average-combine equations from declared anchors, without fitting.

    Each edge requires (a+b)/2=target. The owner supplies anchors to remove the
    algebraic freedom; anchors are encodings, not measured material constants.
    Inconsistent or out-of-range systems have no exact supported encoding.
    """
    if not declaration:
        return {}
    if declaration['combine'] != 'average':
        raise ValueError('unsupported material combine declaration')
    values = deepcopy(declaration['anchors'])
    pending = list(declaration['pairs'])
    while pending:
        remaining = []
        for pair in pending:
            for key in ('static_friction', 'dynamic_friction', 'restitution'):
                parameter = pair[key]
                lo, hi = parameter['range']
                if not 0 <= lo <= parameter['value'] <= hi or not math.isfinite(hi):
                    raise ValueError('invalid declared material estimate interval')
            a, b = pair['materials']
            if a not in values and b not in values:
                remaining.append(pair)
                continue
            if a not in values:
                a, b = b, a
            derived = {key: 2*pair[key]['value']-values[a][key]
                       for key in ('static_friction', 'dynamic_friction', 'restitution')}
            if b in values:
                if any(not math.isclose(values[b][k], v, abs_tol=1e-12, rel_tol=0)
                       for k, v in derived.items()):
                    raise ValueError('no exact material-pair encoding')
            else:
                values[b] = derived
        if len(remaining) == len(pending):
            raise ValueError('material graph requires a declared anchor in each component')
        pending = remaining
    for value in values.values():
        if (not all(math.isfinite(v) for v in value.values()) or
            value['dynamic_friction'] < 0 or
            value['static_friction'] < value['dynamic_friction'] or
            not 0 <= value['restitution'] <= 1):
            raise ValueError('no exact feasible native material encoding')
    return values


def physics_manifest(spec):
    """Pre-load owner declarations; effective native values are separate."""
    declaration = simulation_mechanics(spec)
    return dict(source=declaration.get('source', 'no simulation mechanics declaration'),
        frame_only_links=declaration.get('frame_only_links', {}),
        geometry_roles=[dict(side=side, link=link, role='frame_only', status='sourced',
            source=declaration['source']) for side, links in declaration.get('frame_only_links', {}).items() for link in links],
        fixed_interfaces=fixed_interfaces(spec), adapters=declaration.get('adapters', {}),
        contact=declaration.get('contact', {}),
        material_encoding=material_encoding(declaration.get('contact', {})))
